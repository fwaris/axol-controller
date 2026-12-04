namespace Axol.LiveKit

open System
open System.Collections.Concurrent
open System.IO
open System.Net.Sockets
open System.Net.WebSockets
open System.Threading
open System.Threading.Channels
open System.Threading.Tasks

module ControlWindow =
    // Includes the slot reserved for an immediate Stop.
    [<Literal>]
    let Capacity = 32

    [<Literal>]
    let MaximumReplyBytes = 65536

exception internal ReceiveBacklog of path: string

type internal LogicalChannel
    (send: StreamMessage -> bool -> CancellationToken -> Task, path: string, released: unit -> unit) =
    // Planner TCP forwarding uses 8 KiB reads. A normal reliable SCTP burst
    // (e.g. a 100 KiB trajectory response) must fit while its consumer wakes.
    // Wheel replies can arrive together for every request already in flight.
    let incoming =
        let options =
            BoundedChannelOptions(
                (if path = "/planner" then 128
                 elif path = "/control" then ControlWindow.Capacity
                 elif path = "/authority" then 1
                 else 4),
                FullMode =
                    (if path = "/authority" then
                         BoundedChannelFullMode.DropOldest
                     else
                         BoundedChannelFullMode.Wait)
            )

        Channel.CreateBounded<WebSocketMessageType * byte array>(options)

    let mutable ended = 0
    let videoGate = obj ()
    let mutable needsKeyframe = false
    member _.Path = path

    member _.State =
        if Volatile.Read(&ended) = 0 then
            WebSocketState.Open
        else
            WebSocketState.Closed

    member this.Post(binary, bytes) =
        if
            path = "/control"
            && (bytes: byte array).Length > ControlWindow.MaximumReplyBytes
        then
            invalidOp "Base reply exceeded 64 KiB"

        if path = "/planner" && bytes.Length > 8192 then
            invalidOp "LiveKit planner forwarding block exceeds 8 KiB"

        if path = "/stream" && binary then
            if bytes.Length < 5 then
                invalidOp "Truncated encoded video packet"

            let length =
                Buffers.Binary.BinaryPrimitives.ReadInt32LittleEndian(bytes.AsSpan(0, 4))

            if length < 1 || length > 32768 || bytes.Length <= 4 + length then
                invalidOp "Invalid encoded video envelope"

            use header = Text.Json.JsonDocument.Parse(ReadOnlyMemory(bytes, 4, length))
            this.PostVideo(header.RootElement.GetProperty("keyframe").GetBoolean(), bytes)
        elif
            Volatile.Read(&ended) = 0
            && not (
                incoming.Writer.TryWrite(
                    (if binary then
                         WebSocketMessageType.Binary
                     else
                         WebSocketMessageType.Text),
                    bytes
                )
            )
        then
            raise (ReceiveBacklog path)

    member _.PostVideo(keyframe, bytes) =
        lock videoGate (fun () ->
            if Volatile.Read(&ended) = 0 && (not needsKeyframe || keyframe) then
                // Dropping a predicted frame also drops subsequent dependent
                // frames. Resume only at a recovery keyframe, never grow a queue.
                needsKeyframe <- not (incoming.Writer.TryWrite(WebSocketMessageType.Binary, bytes)))

    member _.Read(token: CancellationToken) =
        task {
            try
                return! incoming.Reader.ReadAsync(token).AsTask()
            with :? ChannelClosedException ->
                return WebSocketMessageType.Close, [||]
        }

    member _.Write(bytes, binary, token) =
        send (StreamData(bytes, binary)) false token

    member _.End() =
        if Interlocked.Exchange(&ended, 1) = 0 then
            incoming.Writer.TryComplete() |> ignore
            released ()
            // Dispose/Abort must release the robot's loopback owner as well.
            task {
                use budget = new CancellationTokenSource(TimeSpan.FromSeconds 1.)

                try
                    do! send CloseStream false budget.Token
                with _ ->
                    ()
            }
            |> ignore

    member this.Close(token) =
        task {
            if Interlocked.Exchange(&ended, 1) = 0 then
                try
                    do! send CloseStream false token
                finally
                    incoming.Writer.TryComplete() |> ignore
                    released ()
        }

module internal Sessions =
    let private factories =
        ConcurrentDictionary<string, string -> CancellationToken -> Task<LogicalChannel>>()

    let register key factory =
        if not (factories.TryAdd(key, factory)) then
            invalidOp "LiveKit session already registered"

    let contains key = factories.ContainsKey key

    let remove (key: string) =
        let mutable previous =
            Unchecked.defaultof<string -> CancellationToken -> Task<LogicalChannel>>

        factories.TryRemove(key, &previous) |> ignore

    let connect (endpoint: Uri) token =
        match factories.TryGetValue endpoint.Host with
        | true, factory -> factory endpoint.AbsolutePath token
        | _ -> invalidOp "LiveKit session has ended; reconnect explicitly"

/// WebSocket-shaped boundary, preserving the current bounded application wire
/// protocols while choosing either a LiveKit logical stream or legacy WebSocket.
type SessionSocket() =
    inherit WebSocket()
    let mutable legacy: ClientWebSocket option = Some(new ClientWebSocket())
    let mutable channel: LogicalChannel option = None
    let mutable current: (WebSocketMessageType * byte array * int) option = None
    let outgoing = new MemoryStream()

    static member IsManagedEndpoint(endpoint: Uri) =
        (endpoint.Scheme = "lkws" || endpoint.Scheme = "tmows")
        && Sessions.contains endpoint.Host

    member _.Options =
        legacy
        |> Option.map _.Options
        |> Option.defaultWith (fun () -> invalidOp "LiveKit socket already connected")

    member _.ConnectAsync(endpoint: Uri, token: CancellationToken) =
        task {
            if endpoint.Scheme = "lkws" || endpoint.Scheme = "tmows" then
                legacy |> Option.iter _.Dispose()
                legacy <- None
                let! value = Sessions.connect endpoint token
                channel <- Some value
            else
                let socket =
                    legacy
                    |> Option.defaultWith (fun () -> invalidOp "Socket was already connected")

                do! socket.ConnectAsync(endpoint, token)
        }

    override _.State =
        match legacy, channel with
        | Some socket, _ -> socket.State
        | _, Some value -> value.State
        | _ -> WebSocketState.None

    override _.CloseStatus =
        legacy |> Option.map _.CloseStatus |> Option.defaultValue (Nullable())

    override _.CloseStatusDescription =
        legacy |> Option.map _.CloseStatusDescription |> Option.defaultValue null

    override _.SubProtocol = null

    override _.Abort() =
        legacy |> Option.iter _.Abort()
        channel |> Option.iter _.End()

    override _.Dispose() =
        legacy |> Option.iter _.Dispose()
        channel |> Option.iter _.End()
        outgoing.Dispose()

    override _.CloseAsync(status, description, token) =
        match legacy, channel with
        | Some socket, _ -> socket.CloseAsync(status, description, token)
        | _, Some value -> value.Close token
        | _ -> Task.CompletedTask

    override this.CloseOutputAsync(status, description, token) =
        this.CloseAsync(status, description, token)

    override _.ReceiveAsync(buffer: ArraySegment<byte>, token: CancellationToken) =
        task {
            match legacy, channel with
            | Some socket, _ -> return! socket.ReceiveAsync(buffer, token)
            | _, Some value ->
                let! kind, bytes, offset =
                    match current with
                    | Some value -> Task.FromResult value
                    | None ->
                        task {
                            let! kind, bytes = value.Read token
                            return kind, bytes, 0
                        }

                let length = min buffer.Count (bytes.Length - offset)
                bytes.AsMemory(offset, length).CopyTo(buffer.AsMemory())
                let complete = offset + length = bytes.Length

                current <-
                    if complete then
                        None
                    else
                        Some(kind, bytes, offset + length)

                return WebSocketReceiveResult(length, kind, complete)
            | _ -> return raise (IOException "Socket is not connected")
        }

    override _.SendAsync
        (buffer: ArraySegment<byte>, kind: WebSocketMessageType, complete: bool, token: CancellationToken)
        : Task =
        task {
            match legacy, channel with
            | Some socket, _ -> do! socket.SendAsync(buffer, kind, complete, token)
            | _, Some value ->
                outgoing.Write(buffer.AsSpan())

                if outgoing.Length > int64 Wire.maximumMessage then
                    invalidOp "LiveKit message exceeds bound"

                if complete then
                    let bytes = outgoing.ToArray()
                    outgoing.SetLength 0L
                    do! value.Write(bytes, (kind = WebSocketMessageType.Binary), token)
            | _ -> raise (IOException "Socket is not connected")
        }

/// A direction-preserving message link inside one managed controller session.
type SessionLink =
    { Messages: IEvent<Guid * StreamMessage>
      Failed: IEvent<string>
      StartAsync: CancellationToken -> Task
      StopAsync: unit -> Task
      Send: string -> Guid -> uint32 -> StreamMessage -> bool -> CancellationToken -> Task }

/// One connection lifetime, containing separately isolated room links and
/// logical channels within one room. Native SDK reconnects always end this lifetime.
type RealtimeSession
    (
        binding: SessionBinding,
        links: Map<LinkPurpose, SessionLink>,
        media: MediaPeer option,
        planningPort: int,
        ?videoTransport: EncodedVideoTransport,
        ?scheme: string
    ) =
    let scheme = defaultArg scheme "lkws"
    let videoTransport = defaultArg videoTransport EncodedRtp
    let channels = ConcurrentDictionary<Guid, LogicalChannel>()
    let closedGate = obj ()
    let closed = Collections.Generic.Queue<Guid>()
    let lifetime = new CancellationTokenSource()
    let failed = Event<string>()
    let key = binding.Session.ToString("N")
    let mutable ended = 0

    let purpose path =
        match path with
        | "/control"
        | "/arms"
        | "/authority" -> Control
        | "/stream" -> Media
        | "/task-plan"
        | "/planner"
        | "/policy"
        | "/depth" -> Bulk
        | _ -> invalidArg "path" "Unsupported LiveKit stream"

    let fail reason =
        if Interlocked.Exchange(&ended, 1) = 0 then
            lifetime.Cancel()
            Sessions.remove key

            for value in channels.Values do
                value.End()

            failed.Trigger reason

    let create stream path =
        let link = links[purpose path]
        let mutable sequence = 0

        let send message lossy (token: CancellationToken) =
            let id = Interlocked.Increment(&sequence)
            link.Send path stream (uint32 id) message lossy token

        let value =
            LogicalChannel(
                send,
                path,
                fun () ->
                    channels.TryRemove stream |> ignore

                    lock closedGate (fun () ->
                        if closed.Count = 64 then
                            closed.Dequeue() |> ignore

                        closed.Enqueue stream)
            )

        if channels.Count >= 16 || not (channels.TryAdd(stream, value)) then
            invalidOp "LiveKit stream capacity exceeded"

        value

    let openLocal path (token: CancellationToken) =
        task {
            token.ThrowIfCancellationRequested()

            if Volatile.Read(&ended) <> 0 then
                invalidOp "LiveKit session ended"

            let stream = Guid.NewGuid()
            let channel = create stream path
            do! links[purpose path].Send path stream 0u (OpenStream path) false token
            return channel
        }

    let servePlanner stream =
        task {
            try
                if planningPort = 0 then
                    invalidOp "Workstation planning is disabled for this session"

                let channel = create stream "/planner"
                use tcp = new TcpClient()
                do! tcp.ConnectAsync("127.0.0.1", planningPort, lifetime.Token)
                use socket = tcp.GetStream()

                let send =
                    task {
                        let buffer = Array.zeroCreate<byte> 8192
                        let mutable running = true

                        while running do
                            let! count = socket.ReadAsync(buffer.AsMemory(), lifetime.Token)

                            if count = 0 then
                                running <- false
                            else
                                do! channel.Write(buffer[.. count - 1], true, lifetime.Token)
                    }

                let receive =
                    task {
                        let mutable running = true

                        while running do
                            let! kind, bytes = channel.Read lifetime.Token

                            if kind = WebSocketMessageType.Close then
                                running <- false
                            elif kind <> WebSocketMessageType.Binary then
                                invalidOp "Binary planning stream required"
                            else
                                do! socket.WriteAsync(bytes.AsMemory(), lifetime.Token)
                    }

                let! _ = Task.WhenAny(send, receive)
                channel.End()
                tcp.Close()
            with
            | :? OperationCanceledException when lifetime.IsCancellationRequested -> ()
            | error -> fail error.Message
        }

    do
        for pair in links do
            pair.Value.Failed.Add(fun reason ->
                if scheme = "tmows" then
                    fail $"QUIC peer failure: {reason}"
                else
                    fail $"LiveKit {RoomNames.suffix pair.Key} failure: {reason}")

            pair.Value.Messages.Add(fun (stream, message) ->
                try
                    match message with
                    | OpenStream "/planner" when pair.Key = Bulk -> servePlanner stream |> ignore
                    | OpenStream _ -> invalidOp "Unexpected remote LiveKit stream"
                    | StreamData(bytes, binary) ->
                        match channels.TryGetValue stream with
                        | true, channel when purpose channel.Path = pair.Key -> channel.Post(binary, bytes)
                        | false, _ when lock closedGate (fun () -> closed.Contains stream) -> ()
                        | _ -> invalidOp "Unknown LiveKit stream"
                    | CloseStream ->
                        match channels.TryRemove stream with
                        | true, channel -> channel.End()
                        | _ -> ()
                with
                | ReceiveBacklog path ->
                    let transport = if scheme = "tmows" then "QUIC" else "LiveKit"
                    fail $"{transport} receive backlog exceeded: {path}"
                | error -> fail error.Message)

        media
        |> Option.iter (fun media ->
            media.Failed.Add(fun reason -> fail $"LiveKit media_peer failure: {reason}")

            media.Frames.Add(fun packet ->
                // Native decoded frames are independent; a dropped presentation frame
                // cannot corrupt the decoder's reference chain.
                for channel in channels.Values do
                    if channel.Path = "/stream" then
                        channel.PostVideo(true, packet)))

    member _.Failed = failed.Publish
    member _.Endpoint path = Uri $"{scheme}://{key}{path}"

    member _.StartAsync(token: CancellationToken) =
        task {
            for pair in links do
                do! pair.Value.StartAsync token

            match media with
            | Some receiver when videoTransport = EncodedRtp -> do! receiver.StartAsync token
            | _ -> ()

            Sessions.register key openLocal
        }

    member _.StopAsync() =
        task {
            fail (
                if scheme = "tmows" then
                    "QUIC session ending"
                else
                    "LiveKit session ending"
            )

            match media with
            | Some receiver -> do! receiver.StopAsync()
            | None -> ()

            for pair in links do
                do! pair.Value.StopAsync()
        }
