namespace Axol.Client

open System
open System.IO
open System.Text
open System.Threading
open System.Threading.Tasks
open Axol.LiveKit

/// The SSH supervisor passes the same fresh session nonce to the Jetson before connect.
module QuicSession =
    let prepareAt (root: string) planningPort =
        let camera = QuicCamera.load root |> QuicCamera.channelJson
        let profilePath = Path.Combine(root, "peer.json")
        let reservation, source = QuicClientBind.reserve profilePath
        let bootstrap = System.Text.Json.Nodes.JsonNode.Parse(camera) |> nonNull
        bootstrap["controllerPort"] <- System.Text.Json.Nodes.JsonValue.Create(source.Port)
        let id = Guid.NewGuid()
        let nonce = Encoding.ASCII.GetBytes("AXOL-QUIC-2 " + id.ToString("N"))
        // Bound reliable bulk ahead of live authority on the shared native input pipe.
        // A Jetson receipt releases one 8 KiB fragment from the session-wide window.
        let bulkWindow = new SemaphoreSlim(2, 2)
        let mutable peer: PinnedPeer option = None
        let lifetime = new CancellationTokenSource()

        let received =
            [ Control; Media; Bulk ]
            |> List.map (fun p -> p, Event<Guid * StreamMessage>())
            |> Map.ofList

        let failed = Event<string>()


        let reader (native: PinnedPeer) =
            task {
                let mutable assemblies = Map.empty
                let mutable videoPart: (Guid * uint32 * int) option = None
                let mutable previousFrame: (Guid * int64) option = None
                let mutable needKeyframe = true

                try
                    while not lifetime.IsCancellationRequested do
                        let! record = native.ReceiveAsync(lifetime.Token)

                        match record with
                        | Diagnostic _ -> ()
                        | Record(10us, false, payload) when payload.Length = 1 && payload[0] = 0xACuy ->
                            bulkWindow.Release() |> ignore
                        | Record(channel, _, payload) ->
                            let lane =
                                match channel with
                                | 2us
                                | 4us
                                | 5us -> Control
                                | 6us
                                | 12us -> Media
                                | 8us
                                | 10us -> Bulk
                                | _ -> invalidOp "Unexpected Jetson QUIC channel"

                            let part = Wire.decode payload

                            let acceptPart () =
                                let state = Map.tryFind channel assemblies |> Option.defaultValue Wire.empty
                                let updated, message = Wire.accept state part
                                assemblies <- Map.add channel updated assemblies
                                message

                            if channel = 5us && part.Count <> 1 then
                                invalidOp "Fragmented replaceable observation"

                            if channel <> 6us then
                                acceptPart () |> Option.iter received[lane].Trigger
                            else
                                if part.Kind <> 2uy || not part.Binary then
                                    invalidOp "Invalid QUIC video record"

                                let expected = Some(part.Stream, part.Sequence, part.Index)

                                if part.Index = 0 || videoPart = expected then
                                    if part.Index = 0 && videoPart.IsSome then
                                        needKeyframe <- true

                                    videoPart <- Some(part.Stream, part.Sequence, part.Index + 1)

                                    match acceptPart () with
                                    | Some((_, StreamData(data, true)) as msg) ->
                                        videoPart <- None

                                        let headerLength =
                                            System.Buffers.Binary.BinaryPrimitives.ReadInt32LittleEndian(
                                                ReadOnlySpan<byte>(data, 0, 4)
                                            )

                                        if
                                            headerLength < 1 || headerLength > 32768 || headerLength >= data.Length - 4
                                        then
                                            invalidOp "Invalid video header"

                                        use doc =
                                            System.Text.Json.JsonDocument.Parse(
                                                ReadOnlyMemory<byte>(data, 4, headerLength)
                                            )

                                        let head = doc.RootElement
                                        let generation = head.GetProperty("generation").GetGuid()
                                        let frame = head.GetProperty("frame_id").GetInt64()

                                        if previousFrame <> Some(generation, frame - 1L) then
                                            needKeyframe <- true

                                        previousFrame <- Some(generation, frame)

                                        if head.GetProperty("keyframe").GetBoolean() then
                                            needKeyframe <- false

                                        if not needKeyframe then
                                            received[lane].Trigger msg
                                    | None -> ()
                                    | _ -> invalidOp "Unexpected video message"
                                else
                                    needKeyframe <- true
                                    videoPart <- None
                                    assemblies <- Map.remove channel assemblies
                with error ->
                    if not lifetime.IsCancellationRequested then
                        lifetime.Cancel()
                        failed.Trigger error.Message
            }

        let send lane path stream sequence msg lossy (token: CancellationToken) =
            task {
                let native = peer |> Option.defaultWith (fun () -> invalidOp "QUIC peer has ended")

                let channel =
                    match lane, lossy with
                    | Control, true -> 3us
                    | Control, false -> 1us
                    | Media, _ -> 11us
                    | Bulk, _ when path = "/task-plan" -> 7us
                    | Bulk, _ -> 9us

                let packets = Wire.encode stream sequence msg

                if lane = Bulk then
                    use budget = CancellationTokenSource.CreateLinkedTokenSource(token, lifetime.Token)

                    for packet in packets do
                        do! bulkWindow.WaitAsync(budget.Token)
                        // Once admitted, finish this one fragment so the receipt count stays exact.
                        do! native.SendAsync(channel, false, ReadOnlyMemory<byte>(packet), lifetime.Token)
                else
                    for packet in packets do
                        do! native.SendAsync(channel, false, ReadOnlyMemory<byte>(packet), token)
            }
            :> Task

        let links =
            received
            |> Map.map (fun lane messages ->
                { Messages = messages.Publish
                  Failed = failed.Publish
                  StartAsync = fun _ -> Task.CompletedTask
                  StopAsync = fun () -> Task.CompletedTask
                  Send = send lane })

        let binding =
            { Session = id
              RobotIdentity = "jetson"
              DesktopIdentity = "controller"
              Server = Uri "tmows://localhost"
              RoomPrefix = id.ToString("N") }

        let session =
            RealtimeSession(binding, links, None, planningPort, videoTransport = EncodedDataChannel, scheme = "tmows")

        let start (token: CancellationToken) =
            task {
                use profile =
                    System.Text.Json.JsonDocument.Parse(File.ReadAllBytes(Path.Combine(root, "peer.json")))

                let endpoint = profile.RootElement.GetProperty("peer")

                if
                    endpoint.GetProperty("robot").GetBoolean()
                    || endpoint.GetProperty("authentication").GetProperty("mode").GetString()
                       <> "mutual-tls"
                then
                    invalidOp "Windows requires a pinned controller QUIC profile"

                // SDK inspection and service handoff can precede the Jetson listener by several seconds.
                let deadline = Diagnostics.Stopwatch.StartNew()

                let mutable connected = None

                reservation.Dispose()

                while connected.IsNone do
                    try
                        let! current =
                            QuicClientBind.withProfile profilePath source (fun profile ->
                                PinnedPeer.StartAsync(
                                    Path.Combine(root, "axol_peer.exe"),
                                    profile,
                                    token,
                                    cameraChannel = camera
                                ))

                        connected <- Some current
                    with :? EndOfStreamException when deadline.Elapsed < TimeSpan.FromSeconds 18. ->
                        do! Task.Delay(500, token)

                let native = connected.Value
                peer <- Some native

                try
                    do! native.SendAsync(1us, false, ReadOnlyMemory<byte>(nonce), token)
                    let mutable ready = false

                    while not ready do
                        let! response = native.ReceiveAsync(token)

                        match response with
                        | Diagnostic _ -> ()
                        | Record(2us, false, echo) when echo = nonce -> ready <- true
                        | _ -> invalidOp "QUIC peer session binding mismatch"

                    do! session.StartAsync token
                    reader native |> ignore
                with error ->
                    (native :> IDisposable).Dispose()
                    peer <- None
                    return raise error
            }

        let stop () =
            reservation.Dispose()
            lifetime.Cancel()
            peer |> Option.iter (fun native -> (native :> IDisposable).Dispose())
            peer <- None

        SessionBootstrap(session, id.ToString("N") + " " + bootstrap.ToJsonString()), start, stop


    let prepare planningPort =
        let root =
            Path.Combine(
                Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
                "Axol.Controller",
                "quic"
            )

        prepareAt root planningPort
