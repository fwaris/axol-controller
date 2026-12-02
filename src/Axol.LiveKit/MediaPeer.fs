namespace Axol.LiveKit

open System
open System.Threading
open System.Threading.Tasks
open LiveKit.Rtc

/// Standard native LiveKit Room + VideoStream. No custom SDP, RTP peer or
/// encoded-video data channel. Native libwebrtc owns loss recovery and decoding.
type MediaPeer
    (server: Uri, roomName: string, identity: string, token: string, remoteIdentity: string, discoveryPort: int) =
    let room = new Room()
    let lifetime = new CancellationTokenSource()
    let frames = Event<byte array>()
    let failed = Event<string>()
    let gate = obj ()
    let mutable pairing = NativeFrames.empty
    let mutable stream: VideoStream option = None
    let mutable receiving: Task = Task.CompletedTask
    let mutable ended = false

    let fail reason =
        let first =
            lock gate (fun () ->
                if ended then
                    false
                else
                    ended <- true
                    true)

        if first then
            lifetime.Cancel()
            failed.Trigger reason

    let pair update =
        let output =
            lock gate (fun () ->
                if ended then
                    None
                else
                    let state, output = update pairing
                    pairing <- state
                    output)

        output |> Option.iter frames.Trigger

    let receive (video: VideoStream) =
        task {
            try
                let iterator = video.GetAsyncEnumerator(lifetime.Token)

                try
                    let mutable running = true

                    while running do
                        let! more = iterator.MoveNextAsync().AsTask()
                        running <- more

                        if more then
                            let frame = iterator.Current

                            let metadata =
                                frame.Metadata
                                |> Option.ofObj
                                |> Option.defaultWith (fun () ->
                                    invalidOp "Native H.265 frame lacks capture identity; matching publisher required")

                            let binding = metadata.UserData.ToByteArray()

                            if
                                binding.Length <> 48
                                || frame.Frame.Width <> 1920
                                || frame.Frame.Height <> 1200
                                || frame.Frame.Type <> LiveKit.Proto.VideoBufferType.Bgra
                            then
                                invalidOp "Invalid native H.265 capture binding or pixels"

                            pair (
                                NativeFrames.decoded
                                    { Generation = Guid(binding[..15])
                                      Sequence = int64 metadata.FrameId
                                      HeaderDigest = binding[16..]
                                      Bgra = frame.Frame.Data.ToArray() }
                            )
                finally
                    iterator.DisposeAsync().AsTask().GetAwaiter().GetResult()

                if not lifetime.IsCancellationRequested then
                    fail "Native LiveKit video track ended"
            with
            | :? OperationCanceledException when lifetime.IsCancellationRequested -> ()
            | error -> fail error.Message
        }

    do
        room.DataReceived.Add(fun packet ->
            if packet.Topic = "axol.video.frame.v1" then
                try
                    if
                        (packet.Participant |> Option.ofObj |> Option.map _.Identity)
                        <> Some remoteIdentity
                    then
                        invalidOp "Unexpected native video metadata sender"

                    pair (NativeFrames.header packet.Data)
                with error ->
                    fail error.Message)

        room.TrackSubscribed.Add(fun args ->
            try
                if
                    args.Participant.Identity <> remoteIdentity
                    || args.Publication.Name <> "axol-mosaic-h265"
                    || args.Track.Kind <> LiveKit.Proto.TrackKind.KindVideo
                then
                    invalidOp "Unexpected native video track"

                if
                    args.Publication.MimeType <> ""
                    && not (args.Publication.MimeType.Equals("video/H265", StringComparison.OrdinalIgnoreCase))
                then
                    invalidOp $"Native LiveKit negotiated {args.Publication.MimeType}, expected H.265"

                lock gate (fun () ->
                    if stream.IsSome then
                        invalidOp "Duplicate native video track"

                    let video =
                        new VideoStream(args.Track, Nullable LiveKit.Proto.VideoBufferType.Bgra, 1)

                    stream <- Some video
                    receiving <- receive video)
            with error ->
                fail error.Message)

        room.Reconnecting.Add(fun _ -> fail "Native LiveKit video reconnecting; reconnect explicitly")

        room.Disconnected.Add(fun reason ->
            if not lifetime.IsCancellationRequested then
                fail $"Native LiveKit video disconnected: {reason}")

    member _.Frames = frames.Publish
    member _.Failed = failed.Publish

    member _.StartAsync(cancellation: CancellationToken) =
        task {
            let rtc =
                LiveKit.Proto.RtcConfig(IceTransportType = LiveKit.Proto.IceTransportType.TransportAll)

            let discovery = LiveKit.Proto.IceServer()
            discovery.Urls.Add($"stun:{server.Host}:{discoveryPort}")
            rtc.IceServers.Add discovery

            do!
                room
                    .ConnectAsync(string server, token, RoomOptions(AutoSubscribe = true, RtcConfig = rtc))
                    .WaitAsync(cancellation)

            if
                room.Name <> roomName
                || (room.LocalParticipant |> Option.ofObj |> Option.map _.Identity)
                   <> Some identity
            then
                invalidOp "Native LiveKit media identity changed"
        }

    member _.StopAsync() =
        task {
            lock gate (fun () ->
                ended <- true
                pairing <- NativeFrames.empty)

            lifetime.Cancel()
            stream |> Option.iter _.Dispose()
            do! receiving
            do! room.DisconnectAsync()
            room.Dispose()
        }
