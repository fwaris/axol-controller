namespace Axol.Client

open System
open System.Buffers.Binary
open System.Diagnostics
open System.IO
open System.Net.WebSockets
open System.Text
open System.Text.Json
open System.Threading
open System.Threading.Tasks

type CameraSlot =
    | Head
    | LeftWrist
    | RightWrist

module CameraSlot =
    let all = [ Head; LeftWrist; RightWrist ]

    let parse =
        function
        | "overhead" -> Head
        | "left_arm" -> LeftWrist
        | "right_arm" -> RightWrist
        | _ -> raise (InvalidDataException "Unknown camera slot.")

    let label =
        function
        | Head -> "Head / downward stereo"
        | LeftWrist -> "Left wrist"
        | RightWrist -> "Right wrist"

type CameraCondition =
    | OpeningCamera
    | LiveCamera
    | StaleCamera
    | UnassignedCamera
    | DisabledCamera
    | CameraFault of string

type CameraFeed =
    { Serial: string
      Condition: CameraCondition
      Detail: string }

type VideoState =
    | VideoStopped
    | VideoConnecting
    | VideoStreaming of Map<CameraSlot, CameraFeed>
    | VideoFailed of string

type CameraFrame =
    { Session: Guid
      SourceId: Guid
      Slot: CameraSlot
      Sequence: int64
      Width: int
      Height: int
      ReceivedAt: int64
      Jpeg: byte array
      Bgra: byte array option }

type VideoPacket =
    { Feeds: Map<CameraSlot, CameraFeed>
      Frame: CameraFrame option }

module VideoProtocol =
    let maxPacket = 4 + 32768 + 1920 * 1200 * 4

    let private text name (value: JsonElement) =
        value.GetProperty(name: string).GetString()
        |> Option.ofObj
        |> Option.defaultWith (fun () -> raise (InvalidDataException "Null camera text."))

    let parse session (bytes: byte array) =
        if bytes.Length < 4 || bytes.Length > maxPacket then
            raise (InvalidDataException "Invalid video packet size.")

        let length = int (BinaryPrimitives.ReadUInt32LittleEndian(bytes.AsSpan(0, 4)))

        if length < 1 || length > 8192 || length > bytes.Length - 4 then
            raise (InvalidDataException "Invalid video header size.")

        use document = JsonDocument.Parse(bytes.AsMemory(4, length))
        let root = document.RootElement

        if root.GetProperty("version").GetInt32() <> 1 then
            raise (InvalidDataException "Unsupported video protocol.")

        let feeds =
            root.GetProperty("feeds").EnumerateArray()
            |> Seq.map (fun feed ->
                let slot = CameraSlot.parse (text "slot" feed)
                let detail = text "detail" feed

                if detail.Length > 512 then
                    raise (InvalidDataException "Invalid camera detail.")

                let condition =
                    match text "status" feed with
                    | "opening" -> OpeningCamera
                    | "live" -> LiveCamera
                    | "stale" -> StaleCamera
                    | "unassigned" -> UnassignedCamera
                    | "disabled" -> DisabledCamera
                    | "fault" -> CameraFault detail
                    | _ -> raise (InvalidDataException "Invalid camera status.")

                slot,
                { Serial = text "serial" feed
                  Condition = condition
                  Detail = detail })
            |> Seq.toList

        if feeds.Length <> 3 || (feeds |> List.map fst |> Set.ofList).Count <> 3 then
            raise (InvalidDataException "Expected three distinct camera slots.")

        let jpeg = bytes.AsSpan(4 + length).ToArray()

        let frame =
            match root.TryGetProperty "frame" with
            | true, value ->
                let width = value.GetProperty("width").GetInt32()
                let height = value.GetProperty("height").GetInt32()
                let sequence = value.GetProperty("sequence").GetInt64()
                let age = value.GetProperty("age_ms").GetInt32()
                let slot = CameraSlot.parse (text "slot" value)

                if
                    width < 1
                    || width > 640
                    || height < 1
                    || height > 640
                    || sequence < 1
                    || age < 0
                then
                    raise (InvalidDataException "Invalid camera frame metadata.")

                if
                    jpeg.Length < 4
                    || jpeg.Length > 512 * 1024
                    || jpeg[0] <> 0xFFuy
                    || jpeg[1] <> 0xD8uy
                    || jpeg[jpeg.Length - 2] <> 0xFFuy
                    || jpeg[jpeg.Length - 1] <> 0xD9uy
                then
                    raise (InvalidDataException "Invalid JPEG frame.")

                if age > 700 then
                    None
                else
                    Some
                        { Session = session
                          SourceId =
                            match value.TryGetProperty "source_id" with
                            | true, item -> Guid.Parse(item.GetString() |> Option.ofObj |> Option.defaultValue "")
                            | _ -> Guid.Empty
                          Slot = slot
                          Sequence = sequence
                          Width = width
                          Height = height
                          ReceivedAt = Stopwatch.GetTimestamp() - int64 (float age / 1000. * float Stopwatch.Frequency)
                          Jpeg = jpeg
                          Bgra = None }
            | _ when jpeg.Length = 0 -> None
            | _ -> raise (InvalidDataException "Frame payload has no metadata.")

        { Feeds = Map.ofList feeds
          Frame = frame }

    let isFresh frame =
        Stopwatch.GetElapsedTime(frame.ReceivedAt).TotalMilliseconds < 900.0

/// Bounded latest-frame cache; byte buffers and locks stay at the I/O boundary.
type private LatestFrames() =
    let gate = obj ()
    let mutable latest: Map<CameraSlot, CameraFrame> = Map.empty
    let mutable recent: Map<CameraSlot, CameraFrame> = Map.empty

    member _.Put frame =
        lock gate (fun () ->
            latest <- Map.add frame.Slot frame latest
            recent <- Map.add frame.Slot frame recent)

    member _.Peek() =
        lock gate (fun () -> recent |> Map.filter (fun _ frame -> VideoProtocol.isFresh frame))

    member _.Take() =
        lock gate (fun () ->
            let frames = latest in
            latest <- Map.empty
            frames)

type private VideoJob =
    { Id: Guid
      Cancellation: CancellationTokenSource
      Frames: LatestFrames }

type private VideoLifecycle =
    | IdleVideo of VideoState
    | RunningVideo of VideoJob * VideoState
    | ClosingVideo of VideoJob * AsyncReplyChannel<unit> list

type private VideoMessage =
    | StartVideo of CameraAccess * AsyncReplyChannel<unit>
    | ReportVideo of Guid * VideoState
    | VideoEnded of Guid * Result<unit, string>
    | EndVideo of AsyncReplyChannel<unit>


/// Immutable publication for the renderer. Lifecycle decisions stay in the mailbox;
/// frame reads must never synchronously wait for its worker or event subscribers.
type private VideoPresentation =
    { Generation: Guid option
      State: VideoState
      Frames: LatestFrames option }

module private VideoTransport =
    let receive (socket: Axol.LiveKit.SessionSocket) token =
        task {
            use message = new MemoryStream()
            let buffer = Array.zeroCreate<byte> 65536
            let mutable complete = false

            while not complete do
                let! result = socket.ReceiveAsync(buffer.AsMemory(), token)

                if result.MessageType <> WebSocketMessageType.Binary then
                    // Keep the pipeline outside raise: nested arguments generate invalid Debug IL.
                    let reason =
                        socket.CloseStatusDescription
                        |> Option.ofObj
                        |> Option.defaultValue "invalid packet"

                    if result.MessageType = WebSocketMessageType.Close then
                        raise (IOException("Camera stream ended: " + reason))
                    else
                        raise (InvalidDataException("Camera stream ended: " + reason))

                if message.Length + int64 result.Count > int64 VideoProtocol.maxPacket then
                    raise (InvalidDataException "Camera packet exceeds size limit.")

                message.Write(buffer, 0, result.Count)
                complete <- result.EndOfMessage

            return message.ToArray()
        }

    let legacy access job report =
        task {
            let token = job.Cancellation.Token

            use socket = new Axol.LiveKit.SessionSocket()
            socket.Options.KeepAliveInterval <- TimeSpan.FromSeconds 2.0
            do! socket.ConnectAsync(access.Endpoint, token)

            let send (text: string) =
                socket
                    .SendAsync(Encoding.UTF8.GetBytes(text).AsMemory(), WebSocketMessageType.Text, true, token)
                    .AsTask()

            do!
                send (
                    JsonSerializer.Serialize
                        {| version = 1
                           kind = "hello"
                           token = access.Token |}
                )

            let mutable sequences = Map.empty
            let mutable lastFeeds = None

            // Keep one credit per camera on the wire. Replenish a single
            // credit after each reply so a slow feed cannot stall a batch.
            for _ in CameraSlot.all do
                do! send "{\"kind\":\"next\"}"

            while not token.IsCancellationRequested do
                use budget = CancellationTokenSource.CreateLinkedTokenSource token
                budget.CancelAfter(TimeSpan.FromSeconds 2.0)
                let! bytes = receive socket budget.Token
                let packet = VideoProtocol.parse job.Id bytes

                if lastFeeds <> Some packet.Feeds then
                    lastFeeds <- Some packet.Feeds
                    report (VideoStreaming packet.Feeds)

                sequences <-
                    match packet.Frame with
                    | Some frame when frame.Sequence > (Map.tryFind frame.Slot sequences |> Option.defaultValue 0L) ->
                        job.Frames.Put frame
                        Map.add frame.Slot frame.Sequence sequences
                    | _ -> sequences

                do! send "{\"kind\":\"next\"}"
                do! Task.Delay((if packet.Frame.IsSome then 30 else 100), token)
        }

    let run access job report healthy =
        task {
            let token = job.Cancellation.Token
            use socket = new Axol.LiveKit.SessionSocket()
            let endpoint = UriBuilder(access.Endpoint, Path = "/stream").Uri
            use connectionBudget = CancellationTokenSource.CreateLinkedTokenSource token
            connectionBudget.CancelAfter(TimeSpan.FromSeconds 2.)
            do! socket.ConnectAsync(endpoint, connectionBudget.Token)

            let send value =
                socket
                    .SendAsync(Encoding.UTF8.GetBytes(value: string).AsMemory(), WebSocketMessageType.Text, true, token)
                    .AsTask()

            let helloSent = Stopwatch.GetTimestamp()

            do!
                send (
                    JsonSerializer.Serialize
                        {| version = 1
                           kind = "hello"
                           token = access.Token |}
                )

            let greeting = Array.zeroCreate<byte> 1024
            use budget = CancellationTokenSource.CreateLinkedTokenSource token
            budget.CancelAfter(TimeSpan.FromSeconds 2.)
            let! hello = socket.ReceiveAsync(greeting.AsMemory(), budget.Token)

            if hello.MessageType <> WebSocketMessageType.Text then
                raise (IOException "H.265 channel closed during negotiation")

            use capabilities = JsonDocument.Parse(greeting.AsMemory(0, hello.Count))

            if not (capabilities.RootElement.GetProperty("supported").GetBoolean()) then
                do! socket.CloseAsync(WebSocketCloseStatus.NormalClosure, "Legacy simulation", token)
                do! legacy access job report
            else
                let robotClock = capabilities.RootElement.GetProperty("clock").GetDouble()

                if
                    (match capabilities.RootElement.TryGetProperty "clock_version" with
                     | true, v -> v.GetInt32() <> 1
                     | _ -> true)
                then
                    invalidOp "Matching refreshed video clock support required; reconnect the updated adapter"

                let seconds stamp = float stamp / float Stopwatch.Frequency

                let mutable clocks =
                    StreamClock.observe (seconds (Stopwatch.GetTimestamp())) (seconds helloSent) robotClock []

                let mutable probes: Map<int64, float> = Map.empty
                let mutable lastProof = 0L
                StreamFrames.register access

                try
                    use decoder = new HevcDecoder()
                    let mutable generation = None
                    let mutable previous = 0L
                    let mutable metadata: Map<int64, string> = Map.empty
                    let mutable feeds = None
                    let mutable waitingKeyframe = true
                    let began = Stopwatch.GetTimestamp()
                    let mutable decodedCount = 0L
                    let mutable byteCount = 0L
                    let mutable maxAge = 0.
                    let mutable lastReport = began

                    let inspectionPath =
                        Environment.GetEnvironmentVariable "AXOL_VIDEO_INSPECTION_PATH" |> Option.ofObj

                    let mutable inspectionWritten = false

                    let diagnosticPath =
                        Environment.GetEnvironmentVariable "AXOL_VIDEO_DIAGNOSTICS_PATH" |> Option.ofObj

                    let timing =
                        if access.Endpoint.Scheme = "tmows" then
                            Some(QuicCamera.load QuicCamera.directory)
                        else
                            None

                    let markStale () =
                        let stale =
                            CameraSlot.all
                            |> List.map (fun slot ->
                                let serial =
                                    feeds
                                    |> Option.bind (Map.tryFind slot)
                                    |> Option.map _.Serial
                                    |> Option.defaultValue ""

                                slot,
                                { Serial = serial
                                  Condition = StaleCamera
                                  Detail = "Waiting for a complete QUIC camera frame" })
                            |> Map.ofList

                        feeds <- Some stale
                        healthy false
                        report (VideoStreaming stale)

                    while not token.IsCancellationRequested do
                        let! bytes =
                            match timing with
                            | Some settings -> QuicCamera.readFrame settings markStale (receive socket) token
                            | None ->
                                task {
                                    use budget = CancellationTokenSource.CreateLinkedTokenSource token
                                    budget.CancelAfter(TimeSpan.FromSeconds 3.)
                                    return! receive socket budget.Token
                                }

                        byteCount <- byteCount + int64 bytes.Length
                        let length = int (BinaryPrimitives.ReadUInt32LittleEndian(bytes.AsSpan(0, 4)))

                        if length < 1 || length > 32768 || length >= bytes.Length - 4 then
                            invalidOp "Invalid HEVC packet envelope"

                        use document = JsonDocument.Parse(bytes.AsMemory(4, length))
                        let root = document.RootElement

                        if
                            root.GetProperty("version").GetInt32() <> 2
                            || root.GetProperty("codec").GetString() <> "hevc"
                            || root.GetProperty("width").GetInt32() <> 1920
                            || root.GetProperty("height").GetInt32() <> 1200
                        then
                            invalidOp "Incompatible HEVC stream"

                        let current = root.GetProperty("generation").GetGuid()
                        let sequence = root.GetProperty("frame_id").GetInt64()

                        let nativeDecoded =
                            match root.TryGetProperty "native_decoded" with
                            | true, value when value.GetBoolean() ->
                                if access.Endpoint.Scheme <> "lkws" || bytes.Length - 4 - length <> 1920 * 1200 * 4 then
                                    invalidOp "Native decoded video is only accepted from the local LiveKit session"

                                true
                            | _ -> false

                        let keyframe = nativeDecoded || root.GetProperty("keyframe").GetBoolean()

                        if generation <> Some current then
                            StreamFrames.register access
                            probes <- Map.empty
                            lastProof <- 0L

                            clocks <-
                                StreamClock.observe
                                    (seconds (Stopwatch.GetTimestamp()))
                                    (seconds helloSent)
                                    robotClock
                                    []

                        let sentAt = root.GetProperty("sent_at").GetDouble()

                        match root.TryGetProperty "clock_proof" with
                        | true, proof when proof.ValueKind = JsonValueKind.Object ->
                            let id = proof.GetProperty("frame_id").GetInt64()
                            let stamp = proof.GetProperty("clock").GetDouble()

                            if not (Double.IsFinite stamp) || stamp > sentAt then
                                invalidOp "Invalid video clock proof"

                            match Map.tryFind id probes with
                            | Some sent when id > lastProof ->
                                clocks <- StreamClock.observe (seconds (Stopwatch.GetTimestamp())) sent stamp clocks
                                lastProof <- id
                            | _ -> ()
                        | _ -> ()

                        if not nativeDecoded && (generation <> Some current || sequence <> previous + 1L) then
                            decoder.Reset()
                            metadata <- Map.empty
                            waitingKeyframe <- true

                        generation <- Some current
                        previous <- sequence

                        let states =
                            root.GetProperty("feeds").EnumerateArray()
                            |> Seq.map (fun f ->
                                let slot =
                                    CameraSlot.parse (
                                        f.GetProperty("slot").GetString() |> Option.ofObj |> Option.defaultValue ""
                                    )

                                slot,
                                { Serial =
                                    f.GetProperty("serial").GetString() |> Option.ofObj |> Option.defaultValue ""
                                  Condition =
                                    (if f.GetProperty("status").GetString() = "live" then
                                         LiveCamera
                                     else
                                         StaleCamera)
                                  Detail =
                                    (match f.TryGetProperty "detail" with
                                     | true, d -> d.GetString() |> Option.ofObj |> Option.defaultValue ""
                                     | _ -> "H.265 continuous stream") })
                            |> Map.ofSeq

                        if keyframe then
                            waitingKeyframe <- false

                        if not waitingKeyframe then
                            metadata <- Map.add sequence (root.GetRawText()) metadata

                            if metadata.Count > 4 then
                                invalidOp "HEVC decoder metadata backlog exceeded"

                            let decoded =
                                if nativeDecoded then
                                    [ sequence, bytes[4 + length ..] ]
                                else
                                    decoder.Decode(sequence, bytes[4 + length ..])

                            for identity, pixels in decoded do
                                let raw =
                                    metadata
                                    |> Map.tryFind identity
                                    |> Option.defaultWith (fun () -> invalidOp "HEVC frame identity lost")

                                metadata <- Map.remove identity metadata
                                use matched = JsonDocument.Parse raw
                                let value = matched.RootElement

                                let cameraTimes =
                                    value.GetProperty("cameras").EnumerateArray()
                                    |> Seq.map (fun c -> c.GetProperty("seen").GetDouble())
                                    |> Seq.toList

                                let packetSent = value.GetProperty("sent_at").GetDouble()

                                for camera in value.GetProperty("cameras").EnumerateArray() do
                                    let seen = camera.GetProperty("seen").GetDouble()
                                    let latest = camera.GetProperty("latest_seen").GetDouble()

                                    if
                                        not (Double.IsFinite seen && Double.IsFinite latest)
                                        || seen <= 0.
                                        || latest < seen
                                        || latest > packetSent
                                    then
                                        invalidOp "HEVC camera capture timestamp invalid"

                                let ageEstimate =
                                    match cameraTimes with
                                    | [] -> None
                                    | times ->
                                        StreamClock.ageUpper
                                            (seconds (Stopwatch.GetTimestamp()))
                                            packetSent
                                            (List.min times)
                                            clocks

                                let age = ageEstimate |> Option.defaultValue 10.

                                let presentedStates =
                                    if age > 0.9 then
                                        states
                                        |> Map.map (fun _ feed ->
                                            if feed.Condition = LiveCamera then
                                                { feed with
                                                    Condition = StaleCamera
                                                    Detail = "Waiting for fresh video clock/frame" }
                                            else
                                                feed)
                                    else
                                        states

                                if feeds <> Some presentedStates then
                                    feeds <- Some presentedStates
                                    report (VideoStreaming presentedStates)

                                decodedCount <- decodedCount + 1L
                                ageEstimate |> Option.iter (fun value -> maxAge <- max value maxAge)

                                if Stopwatch.GetElapsedTime(lastReport).TotalSeconds >= 1. then
                                    diagnosticPath
                                    |> Option.iter (fun path ->
                                        File.WriteAllText(
                                            path,
                                            JsonSerializer.Serialize
                                                {| frames = decodedCount
                                                   seconds = Stopwatch.GetElapsedTime(began).TotalSeconds
                                                   transport =
                                                    (if nativeDecoded then
                                                         "native_livekit_h265_rtp"
                                                     else
                                                         "encoded_hevc")
                                                   local_delivery_bytes = byteCount
                                                   age_ms = ageEstimate |> Option.map (fun value -> value * 1000.)
                                                   clock_trusted = ageEstimate.IsSome
                                                   max_age_ms = maxAge * 1000.
                                                   fps =
                                                    (match value.TryGetProperty "fps" with
                                                     | true, f -> f.GetInt32()
                                                     | _ -> 10) |}
                                        ))

                                    lastReport <- Stopwatch.GetTimestamp()

                                healthy (age <= 0.9)

                                StreamFrames.publish access raw pixels age identity

                                if
                                    not inspectionWritten
                                    // The robot retains frame 1 for this explicit diagnostic.
                                    // Do not substitute a later frame when startup is slow:
                                    // native/decoded pixel comparisons require identical IDs.
                                    // Inference freshness checks remain in StreamFrames.
                                    && identity = 1L
                                then
                                    inspectionPath
                                    |> Option.iter (fun directory ->
                                        inspectionWritten <- true

                                        Task.Run(fun () ->
                                            try
                                                StreamFrames.exportInspection directory raw pixels
                                            with error ->
                                                eprintfn "Video inspection export failed: %s" error.Message)
                                        |> ignore)

                                for slot, index in [ Head, 0; LeftWrist, 2; RightWrist, 3 ] do
                                    let camera =
                                        value.GetProperty("cameras").EnumerateArray()
                                        |> Seq.tryFind (fun c ->
                                            CameraSlot.parse (
                                                c.GetProperty("slot").GetString()
                                                |> Option.ofObj
                                                |> Option.defaultValue ""
                                            ) = slot)

                                    match camera with
                                    | Some c ->
                                        job.Frames.Put
                                            { Session = job.Id
                                              SourceId = c.GetProperty("source_id").GetGuid()
                                              Slot = slot
                                              Sequence = identity
                                              Width = 960
                                              Height = 600
                                              ReceivedAt =
                                                Stopwatch.GetTimestamp() - int64 (age * float Stopwatch.Frequency)
                                              Jpeg = [||]
                                              Bgra = Some(StreamFrames.crop pixels index) }
                                    | None -> ()

                                probes <- Map.add identity (seconds (Stopwatch.GetTimestamp())) probes

                                if probes.Count > 32 then
                                    probes <- probes |> Map.remove (probes |> Map.toSeq |> Seq.head |> fst)

                                do!
                                    send (
                                        JsonSerializer.Serialize
                                            {| kind = "video_ack"
                                               generation = current
                                               frame_id = identity
                                               inspect_native = inspectionPath.IsSome && identity = 1L |}
                                    )
                finally
                    StreamFrames.remove access
        }

/// Immutable, generation-fenced lifecycle; only transport resources and frame buffers mutate.
type VideoRuntime() =
    let mutable policyAccess: CameraAccess option = None
    let changed = Event<VideoState>()

    let snapshot =
        function
        | IdleVideo state -> None, state
        | RunningVideo(job, state) -> Some job.Id, state
        | ClosingVideo _ -> None, VideoStopped

    let mutable presentation =
        { Generation = None
          State = VideoStopped
          Frames = None }

    let publish state =
        let generation, value = snapshot state

        let frames =
            match state with
            | RunningVideo(job, _) -> Some job.Frames
            | _ -> None

        Volatile.Write(
            &presentation,
            { Generation = generation
              State = value
              Frames = frames }
        )

    let agent =
        MailboxProcessor.Start(fun inbox ->
            let rec loop state =
                async {
                    let! message = inbox.Receive()

                    let next =
                        match state, message with
                        | IdleVideo _, StartVideo(access, reply) ->
                            let job =
                                { Id = Guid.NewGuid()
                                  Cancellation = new CancellationTokenSource()
                                  Frames = LatestFrames() }

                            Task.Run(
                                Func<Task>(fun () ->
                                    (task {
                                        let! result =
                                            task {
                                                try
                                                    let mutable lastFeeds: Map<CameraSlot, CameraFeed> = Map.empty

                                                    let report value =
                                                        match value with
                                                        | VideoStreaming f -> lastFeeds <- f
                                                        | _ -> ()

                                                        inbox.Post(ReportVideo(job.Id, value))

                                                    let mutable attempt = 0
                                                    let mutable completed = false
                                                    let mutable healthySince = None

                                                    let mutable lastHealthy = 0L

                                                    let healthy fresh =
                                                        let now = Stopwatch.GetTimestamp()

                                                        if not fresh then
                                                            healthySince <- None
                                                            lastHealthy <- 0L
                                                        else
                                                            if
                                                                lastHealthy = 0L
                                                                || Stopwatch
                                                                    .GetElapsedTime(lastHealthy, now)
                                                                    .TotalSeconds > 0.9
                                                            then
                                                                healthySince <- Some now

                                                            lastHealthy <- now

                                                            match healthySince with
                                                            | Some began when
                                                                Stopwatch.GetElapsedTime(began, now).TotalSeconds
                                                                >= 3.
                                                                ->
                                                                attempt <- 0
                                                            | _ -> ()

                                                    while not completed do
                                                        try
                                                            do! VideoTransport.run access job report healthy
                                                            completed <- true
                                                        with error ->
                                                            healthySince <- None
                                                            lastHealthy <- 0L

                                                            let transient =
                                                                error :? WebSocketException
                                                                || error :? IOException
                                                                || error :? OperationCanceledException

                                                            if
                                                                not job.Cancellation.IsCancellationRequested
                                                                && transient
                                                                && attempt < 3
                                                            then
                                                                attempt <- attempt + 1

                                                                let stale =
                                                                    CameraSlot.all
                                                                    |> List.map (fun slot ->
                                                                        let previous = Map.tryFind slot lastFeeds

                                                                        slot,
                                                                        { Serial =
                                                                            previous
                                                                            |> Option.map _.Serial
                                                                            |> Option.defaultValue ""
                                                                          Condition = StaleCamera
                                                                          Detail =
                                                                            $"Reconnecting video ({attempt}/3): {error.Message}" })
                                                                    |> Map.ofList

                                                                report (VideoStreaming stale)
                                                                do! Task.Delay(500 * attempt, job.Cancellation.Token)
                                                            else
                                                                raise error

                                                    return Ok()
                                                with error ->
                                                    let message =
                                                        if job.Cancellation.IsCancellationRequested then
                                                            ""
                                                        else
                                                            error.Message

                                                    return if message = "" then Ok() else Error message
                                            }

                                        inbox.Post(VideoEnded(job.Id, result))
                                    }
                                    :> Task))
                            )
                            |> ignore

                            let next = RunningVideo(job, VideoConnecting)
                            publish next
                            reply.Reply()
                            next
                        | _, StartVideo(_, reply) ->
                            reply.Reply()
                            state
                        | RunningVideo(job, _), ReportVideo(id, value) when id = job.Id -> RunningVideo(job, value)
                        | RunningVideo(job, _), EndVideo reply ->
                            job.Cancellation.Cancel()
                            ClosingVideo(job, [ reply ])
                        | ClosingVideo(job, waiters), EndVideo reply -> ClosingVideo(job, reply :: waiters)
                        | IdleVideo _, EndVideo reply ->
                            let next = IdleVideo VideoStopped
                            publish next
                            reply.Reply()
                            next
                        | RunningVideo(job, _), VideoEnded(id, result) when id = job.Id ->
                            job.Cancellation.Dispose()

                            IdleVideo(
                                match result with
                                | Ok() -> VideoStopped
                                | Error error -> VideoFailed error
                            )
                        | ClosingVideo(job, waiters), VideoEnded(id, _) when id = job.Id ->
                            job.Cancellation.Dispose()

                            publish (IdleVideo VideoStopped)

                            for reply in waiters do
                                reply.Reply()

                            IdleVideo VideoStopped
                        | _ -> state

                    publish next

                    if snd (snapshot next) <> snd (snapshot state) then
                        changed.Trigger(snd (snapshot next))

                    return! loop next
                }

            loop (IdleVideo VideoStopped))

    member _.Changed = changed.Publish

    member _.Snapshot =
        let current = Volatile.Read(&presentation)
        current.Generation, current.State

    member _.TakeFrames() =
        let current = Volatile.Read(&presentation)

        current.Frames
        |> Option.map (fun frames -> frames.Take())
        |> Option.defaultValue Map.empty

    member _.PeekFrames() =
        let current = Volatile.Read(&presentation)

        current.Frames
        |> Option.map (fun frames -> frames.Peek())
        |> Option.defaultValue Map.empty

    member _.PolicyAccess = policyAccess

    member _.Start(access) =
        policyAccess <- Some access
        agent.PostAndReply(fun reply -> StartVideo(access, reply))

    member _.StopAsync() =
        policyAccess <- None
        agent.PostAndAsyncReply EndVideo |> Async.StartAsTask :> Task
