namespace Axol.LiveKit

open System
open System.Threading
open System.Threading.Tasks
open LiveKit.Rtc

/// Thin stateful boundary. Core framing and binding rules remain pure functions.
type RoomLink(server: Uri, roomName: string, remoteIdentity: string, token: string, discoveryPort: int) =
    let room = new Room()
    let messages = Event<Guid * StreamMessage>()
    let failed = Event<string>()
    let gate = obj ()
    let reliableSend = new SemaphoreSlim(1, 1)
    let lifetime = new CancellationTokenSource()
    let mutable reassembly = Wire.empty
    let mutable stopped = false

    let fail reason =
        let first =
            lock gate (fun () ->
                if stopped then
                    false
                else
                    stopped <- true
                    true)

        if first then
            lifetime.Cancel()
            failed.Trigger reason

    do
        room.DataReceived.Add(fun packet ->
            if not stopped && packet.Topic = "axol.stream.v1" then
                try
                    let sender = packet.Participant |> Option.ofObj |> Option.map _.Identity

                    if sender <> Some remoteIdentity then
                        let known = room.RemoteParticipants.Keys |> String.concat ","
                        invalidOp $"Unexpected LiveKit sender {sender}; expected {remoteIdentity}; known {known}"

                    let completed =
                        lock gate (fun () ->
                            let updated, completed = Wire.accept reassembly (Wire.decode packet.Data)
                            reassembly <- updated
                            completed)

                    completed |> Option.iter messages.Trigger
                with error ->
                    fail error.Message)

        room.Reconnecting.Add(fun _ -> fail "LiveKit reconnecting; movement authority revoked")
        room.Disconnected.Add(fun reason -> fail $"LiveKit disconnected: {reason}")

        room.ParticipantDisconnected.Add(fun participant ->
            if participant.Identity = remoteIdentity then
                fail "Robot LiveKit participant disconnected")

    member _.Messages = messages.Publish
    member _.Failed = failed.Publish
    member _.IsStopped = lock gate (fun () -> stopped)

    member _.StartAsync(cancellation: CancellationToken) =
        // The SDK otherwise injects public discovery servers. Constrain ICE
        // discovery to the existing private SFU listener; host candidates work
        // without any additional STUN/TURN service.
        let rtc =
            LiveKit.Proto.RtcConfig(IceTransportType = LiveKit.Proto.IceTransportType.TransportAll)

        let discovery = LiveKit.Proto.IceServer()
        discovery.Urls.Add($"stun:{server.Host}:{discoveryPort}")
        rtc.IceServers.Add discovery

        task {
            do!
                room
                    .ConnectAsync(string server, token, RoomOptions(AutoSubscribe = false, RtcConfig = rtc))
                    .WaitAsync(cancellation)

            task {
                try
                    while not (room.RemoteParticipants.ContainsKey remoteIdentity) do
                        do! Task.Delay(10, lifetime.Token)

                    let participant = room.LocalParticipant |> Option.ofObj |> Option.get

                    do!
                        participant.PublishDataAsync(
                            Text.Encoding.UTF8.GetBytes("axol-ready-v1"),
                            DataPublishOptions(
                                Reliable = true,
                                Topic = "axol.ready.v1",
                                DestinationIdentities = [| remoteIdentity |]
                            )
                        )
                with
                | :? OperationCanceledException when lifetime.IsCancellationRequested -> ()
                | error -> fail error.Message
            }
            |> ignore
        }

    member _.SendAsync
        (stream: Guid, sequence: uint32, message: StreamMessage, lossy: bool, cancellation: CancellationToken)
        =
        task {
            if stopped then
                invalidOp "LiveKit link has ended"

            use budget =
                CancellationTokenSource.CreateLinkedTokenSource(lifetime.Token, cancellation)

            if not lossy then
                do! reliableSend.WaitAsync(budget.Token)

            try
                // A join acknowledgement precedes participant updates. Wait for
                // the authenticated peer before opening an application stream.
                while not (room.RemoteParticipants.ContainsKey remoteIdentity) do
                    do! Task.Delay(10, budget.Token)

                let participant =
                    room.LocalParticipant
                    |> Option.ofObj
                    |> Option.defaultWith (fun () -> invalidOp "LiveKit is not joined")

                let packets = Wire.encode stream sequence message

                if lossy && (packets.Length <> 1 || packets.Head.Length > 1200) then
                    invalidOp "Authority packet must fit a single bounded lossy datagram"

                for packet in packets do
                    do!
                        participant
                            .PublishDataAsync(
                                packet,
                                DataPublishOptions(
                                    Reliable = not lossy,
                                    Topic = "axol.stream.v1",
                                    DestinationIdentities = [| remoteIdentity |]
                                )
                            )
                            .WaitAsync(budget.Token)
            finally
                if not lossy then
                    reliableSend.Release() |> ignore
        }

    member _.StopAsync() =
        task {
            lock gate (fun () ->
                stopped <- true
                reassembly <- Wire.empty)

            lifetime.Cancel()
            do! room.DisconnectAsync()
        }
