namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Net.WebSockets
open System.Text.Json
open System.Threading
open System.Threading.Tasks

type private RemoteBinding =
    | LiveAuthority of Guid * int64
    | RevokedAuthority of Guid * int64

type private RemoteAuthorityState =
    | AuthorityOpening of ArmAuthority
    | AuthorityOnline of
        generation: Guid *
        input: ArmAuthority *
        binding: RemoteBinding option *
        clocks: RobotClockObservation list
    | AuthorityClosed of string option

module private ArmRemoteClock =
    let deadline timeout now capturedAt (clocks: RobotClockObservation list) =
        let recent =
            clocks
            |> List.filter (fun value -> Stopwatch.GetElapsedTime(value.ReceivedAt, now).TotalSeconds < 5.)

        match recent with
        | [] -> invalidOp "Remote arm clock feedback expired"
        | _ ->
            recent
            |> List.map (fun value ->
                value.RobotTime
                + Stopwatch.GetElapsedTime(value.ReceivedAt, capturedAt).TotalSeconds
                + RemoteLinkTimeout.seconds timeout
                - 0.005)
            |> List.max

/// Separate bounded authority socket. It owns no robot commands or motor enable.
type ArmRemoteAuthority(access: ArmAccess, ?remoteTimeoutMilliseconds: int) =
    let timeout = RemoteLinkTimeout.require (defaultArg remoteTimeoutMilliseconds 500)
    let gate = obj ()
    let socket = new Axol.LiveKit.SessionSocket()
    let cancellation = new CancellationTokenSource()
    let failed = Event<string>()
    let mutable state = AuthorityOpening ArmAuthority.empty
    let mutable worker: Task option = None

    let read token =
        task {
            use data = new MemoryStream()
            let buffer = Array.zeroCreate<byte> 4096
            let mutable complete = false

            while not complete do
                let! frame = socket.ReceiveAsync(buffer.AsMemory(), token)

                if frame.MessageType <> WebSocketMessageType.Text then
                    raise (IOException "Remote authority channel closed")

                data.Write(buffer, 0, frame.Count)

                if data.Length > 4096L then
                    raise (IOException "Remote authority reply exceeds bounds")

                complete <- frame.EndOfMessage

            use document = JsonDocument.Parse(data.ToArray())
            return document.RootElement.Clone()
        }

    let send value token =
        task {
            let bytes = JsonSerializer.SerializeToUtf8Bytes value
            do! socket.SendAsync(bytes.AsMemory(), WebSocketMessageType.Text, true, token)
        }

    let clock generation (value: JsonElement) =
        if
            value.GetProperty("version").GetInt32() <> 1
            || Guid.Parse(
                value.GetProperty("generation").GetString()
                |> Option.ofObj
                |> Option.defaultValue ""
               )
               <> generation
        then
            raise (IOException "Remote authority session mismatch")

        let time = value.GetProperty("server_time").GetDouble()

        if not (Double.IsFinite time) || time < 0. then
            raise (IOException "Invalid remote authority clock")

        lock gate (fun () ->
            match state with
            | AuthorityOnline(current, input, binding, clocks) when current = generation ->
                let now = Stopwatch.GetTimestamp()

                let clocks =
                    { RobotTime = time; ReceivedAt = now }
                    :: (clocks
                        |> List.filter (fun item -> Stopwatch.GetElapsedTime(item.ReceivedAt, now).TotalSeconds < 5.)
                        |> List.truncate 255)

                state <- AuthorityOnline(current, input, binding, clocks)
            | _ -> ())

    member _.RemoteTimeout = timeout

    member _.AcknowledgementTimeout = RemoteLinkTimeout.acknowledgementTimeout timeout

    member _.Failed = failed.Publish

    member _.Capture input =
        lock gate (fun () ->
            state <-
                match state with
                | AuthorityOpening _ -> AuthorityOpening input
                | AuthorityOnline(generation, _, binding, clocks) ->
                    let binding =
                        match binding with
                        | Some(LiveAuthority(id, epoch)) when not input.CanMove -> Some(RevokedAuthority(id, epoch))
                        | _ -> binding

                    AuthorityOnline(generation, input, binding, clocks)
                | AuthorityClosed _ -> state)

    member _.Revoke() =
        lock gate (fun () ->
            match state with
            | AuthorityOnline(generation, input, Some(LiveAuthority(id, epoch)), clocks) ->
                state <- AuthorityOnline(generation, input, Some(RevokedAuthority(id, epoch)), clocks)
            | _ -> ())

    member _.TryBegin(epoch: int64, authority: ArmAuthority) : Result<ArmRemoteGrant, string> =
        lock gate (fun () ->
            match state with
            | AuthorityOnline(generation, input, _, clocks) ->
                let now = Stopwatch.GetTimestamp()

                if not (ArmAuthority.fresh now input && ArmAuthority.fresh now authority) then
                    Error "Fresh focused UI required before remote Start"
                else
                    try
                        let identifier = Guid.NewGuid()
                        let deadline = ArmRemoteClock.deadline timeout now authority.CapturedAt clocks
                        state <- AuthorityOnline(generation, input, Some(LiveAuthority(identifier, epoch)), clocks)

                        Ok
                            { Id = identifier
                              Epoch = epoch
                              Deadline = deadline }
                    with :? InvalidOperationException as error ->
                        Error error.Message
            | _ -> Error "Remote arm authority channel is unavailable")

    member _.StartAsync(generation: Guid, parentToken: CancellationToken) =
        task {
            use startup =
                CancellationTokenSource.CreateLinkedTokenSource(parentToken, cancellation.Token)

            startup.CancelAfter(TimeSpan.FromSeconds 5.)
            let endpoint = UriBuilder(access.Endpoint, Path = "/authority").Uri
            do! socket.ConnectAsync(endpoint, startup.Token)

            do!
                send
                    {| version = 1
                       kind = "authority_hello"
                       token = access.Token
                       generation = string generation |}
                    startup.Token

            let! hello = read startup.Token

            if
                hello.GetProperty("kind").GetString() <> "authority_hello"
                || hello.GetProperty("budget_ms").GetInt32()
                   <> RemoteLinkTimeout.milliseconds timeout
            then
                raise (IOException "Unsupported remote arm authority budget")

            lock gate (fun () ->
                let input =
                    match state with
                    | AuthorityOpening input -> input
                    | _ -> ArmAuthority.empty

                state <- AuthorityOnline(generation, input, None, []))

            clock generation hello

            let running =
                task {
                    use lifetime =
                        CancellationTokenSource.CreateLinkedTokenSource(parentToken, cancellation.Token)

                    let receiver =
                        task {
                            let mutable previous = 0L

                            while not lifetime.IsCancellationRequested do
                                let! reply = read lifetime.Token

                                if reply.GetProperty("kind").GetString() <> "authority_ack" then
                                    raise (IOException "Invalid remote authority reply")

                                let sequence = reply.GetProperty("sequence").GetInt64()

                                if sequence <= previous then
                                    raise (IOException "Replayed remote authority acknowledgement")

                                previous <- sequence
                                clock generation reply
                        }

                    let sender =
                        task {
                            let mutable sequence = 0L

                            while not lifetime.IsCancellationRequested do
                                let data = lock gate (fun () -> state)
                                sequence <- sequence + 1L
                                use budget = CancellationTokenSource.CreateLinkedTokenSource lifetime.Token

                                budget.CancelAfter(
                                    TimeSpan.FromMilliseconds(float (RemoteLinkTimeout.milliseconds timeout))
                                )

                                match data with
                                | AuthorityOnline(current, input, Some binding, clocks) ->
                                    let identifier, epoch, allowed =
                                        match binding with
                                        | LiveAuthority(id, epoch) -> id, epoch, true
                                        | RevokedAuthority(id, epoch) -> id, epoch, false

                                    let now = Stopwatch.GetTimestamp()
                                    let fresh = allowed && ArmAuthority.freshForRemoteLink timeout now input

                                    let deadline =
                                        if fresh then
                                            ArmRemoteClock.deadline timeout now input.CapturedAt clocks
                                        else
                                            0.

                                    do!
                                        send
                                            {| version = 1
                                               kind = "authority"
                                               generation = string current
                                               sequence = sequence
                                               authority_id = string identifier
                                               authority_epoch = epoch
                                               authority_deadline = deadline
                                               can_move = fresh
                                               age_ms = min 60000. (ArmAuthority.age now input) |}
                                            budget.Token
                                | AuthorityOnline(current, _, None, _) ->
                                    do!
                                        send
                                            {| version = 1
                                               kind = "authority"
                                               generation = string current
                                               sequence = sequence |}
                                            budget.Token
                                | _ -> ()

                                do! Task.Delay(20, lifetime.Token)
                        }

                    try
                        let! first = Task.WhenAny(receiver :> Task, sender :> Task)
                        do! first
                    with error ->
                        if not (parentToken.IsCancellationRequested || cancellation.IsCancellationRequested) then
                            let reason = "Remote arm authority channel ended: " + error.Message
                            lock gate (fun () -> state <- AuthorityClosed(Some reason))
                            failed.Trigger reason

                    lifetime.Cancel()
                    socket.Abort()

                    try
                        do! Task.WhenAll(receiver :> Task, sender :> Task)
                    with _ ->
                        ()
                }

            worker <- Some running
        }

    member _.StopAsync() =
        task {
            cancellation.Cancel()
            socket.Abort()

            match worker with
            | Some running ->
                try
                    do! running
                with _ ->
                    ()
            | None -> ()

            lock gate (fun () -> state <- AuthorityClosed None)
            socket.Dispose()
        }
