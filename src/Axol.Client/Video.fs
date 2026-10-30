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
      Jpeg: byte array }

type VideoPacket =
    { Feeds: Map<CameraSlot, CameraFeed>
      Frame: CameraFrame option }

module VideoProtocol =
    let maxPacket = 4 + 8192 + 512 * 1024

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
                          Jpeg = jpeg }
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
    | TakeFrames of AsyncReplyChannel<Map<CameraSlot, CameraFrame>>
    | PeekFrames of AsyncReplyChannel<Map<CameraSlot, CameraFrame>>
    | ReadVideo of AsyncReplyChannel<Guid option * VideoState>

module private VideoTransport =
    let receive (socket: ClientWebSocket) token =
        task {
            use message = new MemoryStream()
            let buffer = Array.zeroCreate<byte> 65536
            let mutable complete = false

            while not complete do
                let! result = socket.ReceiveAsync(buffer.AsMemory(), token)

                if result.MessageType <> WebSocketMessageType.Binary then
                    raise (InvalidDataException "Camera connection ended or returned an invalid packet.")

                if message.Length + int64 result.Count > int64 VideoProtocol.maxPacket then
                    raise (InvalidDataException "Camera packet exceeds size limit.")

                message.Write(buffer, 0, result.Count)
                complete <- result.EndOfMessage

            return message.ToArray()
        }

    let run access job report =
        task {
            let token = job.Cancellation.Token

            use socket = new ClientWebSocket()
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

/// Immutable, generation-fenced lifecycle; only transport resources and frame buffers mutate.
type VideoRuntime() =
    let mutable policyAccess: CameraAccess option = None
    let changed = Event<VideoState>()

    let snapshot =
        function
        | IdleVideo state -> None, state
        | RunningVideo(job, state) -> Some job.Id, state
        | ClosingVideo _ -> None, VideoStopped

    let agent =
        MailboxProcessor.Start(fun inbox ->
            let rec loop state =
                async {
                    let! message = inbox.Receive()

                    let next =
                        match state, message with
                        | _, ReadVideo reply ->
                            reply.Reply(snapshot state)
                            state
                        | RunningVideo(job, _), TakeFrames reply ->
                            reply.Reply(job.Frames.Take())
                            state
                        | RunningVideo(job, _), PeekFrames reply ->
                            reply.Reply(job.Frames.Peek())
                            state
                        | _, PeekFrames reply ->
                            reply.Reply Map.empty
                            state
                        | _, TakeFrames reply ->
                            reply.Reply Map.empty
                            state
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
                                                    do!
                                                        VideoTransport.run access job (fun value ->
                                                            inbox.Post(ReportVideo(job.Id, value)))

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

                            reply.Reply()
                            RunningVideo(job, VideoConnecting)
                        | _, StartVideo(_, reply) ->
                            reply.Reply()
                            state
                        | RunningVideo(job, _), ReportVideo(id, value) when id = job.Id -> RunningVideo(job, value)
                        | RunningVideo(job, _), EndVideo reply ->
                            job.Cancellation.Cancel()
                            ClosingVideo(job, [ reply ])
                        | ClosingVideo(job, waiters), EndVideo reply -> ClosingVideo(job, reply :: waiters)
                        | IdleVideo _, EndVideo reply ->
                            reply.Reply()
                            IdleVideo VideoStopped
                        | RunningVideo(job, _), VideoEnded(id, result) when id = job.Id ->
                            job.Cancellation.Dispose()

                            IdleVideo(
                                match result with
                                | Ok() -> VideoStopped
                                | Error error -> VideoFailed error
                            )
                        | ClosingVideo(job, waiters), VideoEnded(id, _) when id = job.Id ->
                            job.Cancellation.Dispose()

                            for reply in waiters do
                                reply.Reply()

                            IdleVideo VideoStopped
                        | _ -> state

                    if snd (snapshot next) <> snd (snapshot state) then
                        changed.Trigger(snd (snapshot next))

                    return! loop next
                }

            loop (IdleVideo VideoStopped))

    member _.Changed = changed.Publish
    member _.Snapshot = agent.PostAndReply ReadVideo
    member _.TakeFrames() = agent.PostAndReply TakeFrames
    member _.PeekFrames() = agent.PostAndReply PeekFrames

    member _.PolicyAccess = policyAccess

    member _.Start(access) =
        policyAccess <- Some access
        agent.PostAndReply(fun reply -> StartVideo(access, reply))

    member _.StopAsync() =
        policyAccess <- None
        agent.PostAndAsyncReply EndVideo |> Async.StartAsTask :> Task
