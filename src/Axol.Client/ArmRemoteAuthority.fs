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
    let pose = new NativeAuthority.Lease()
    let mutable state = AuthorityOpening ArmAuthority.empty
    let mutable controlSupported = false
    let mutable confirmed: (Guid * int64) option = None
    let mutable fallbackAttempt: (Guid * int64 * int64) option = None
    let mutable fallbackConfirmed: (Guid * int64) option = None
    let mutable firstRevoke: (Guid * int64) option = None
    let budgetMs = float (RemoteLinkTimeout.milliseconds timeout)

    let recentlyConfirmed sample id now fraction =
        sample
        |> Option.exists (fun (grant, at) ->
            grant = id
            && Stopwatch.GetElapsedTime(at, now).TotalMilliseconds < budgetMs * fraction)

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

    let recordClock generation time =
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

    let clock generation (value: JsonElement) =
        if
            value.GetProperty("version").GetInt32() <> 1
            || value.GetProperty("generation").GetGuid() <> generation
        then
            raise (IOException "Remote authority session mismatch")

        recordClock generation (value.GetProperty("server_time").GetDouble())

    member _.ControlRenewal() =
        lock gate (fun () ->
            let now = Stopwatch.GetTimestamp()

            match state with
            | AuthorityOnline(_, input, Some(LiveAuthority(id, epoch)), clocks) when
                controlSupported && not (recentlyConfirmed confirmed id now 0.25)
                ->
                let poseActive = NativeAuthority.matches pose id

                if poseActive || ArmAuthority.freshForRemoteLink timeout now input then
                    let captured = if poseActive then now else input.CapturedAt

                    Some(
                        { Id = id
                          Epoch = epoch
                          Deadline = ArmRemoteClock.deadline timeout now captured clocks },
                        Stopwatch.GetElapsedTime(captured, now).TotalMilliseconds,
                        now
                    )
                else
                    None
            | _ -> None)

    member _.ControlFeedback(reply: ArmReply, renewal: (ArmRemoteGrant * float * int64) option) =
        reply.ControlClock |> Option.iter (recordClock reply.Status.Generation)

        lock gate (fun () ->
            controlSupported <- reply.ControlClock.IsSome

            match state, renewal with
            | AuthorityOnline(generation, _, Some(LiveAuthority(id, _)), _), Some(grant, _, sent) when
                reply.Accepted
                && reply.RenewedControl
                && generation = reply.Status.Generation
                && id = grant.Id
                ->
                confirmed <- Some(id, sent)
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
                        | Some(LiveAuthority(id, epoch)) when not input.CanMove ->
                            NativeAuthority.reset pose Guid.Empty
                            Some(RevokedAuthority(id, epoch))
                        | _ -> binding

                    AuthorityOnline(generation, input, binding, clocks)
                | AuthorityClosed _ -> state)

    member _.Revoke() =
        lock gate (fun () ->
            match state with
            | AuthorityOnline(generation, input, Some(LiveAuthority(id, epoch)), clocks) ->
                NativeAuthority.reset pose Guid.Empty
                state <- AuthorityOnline(generation, input, Some(RevokedAuthority(id, epoch)), clocks)
            | _ -> ())

    member _.HasPoseGrant(generation, epoch) =
        lock gate (fun () ->
            match state with
            | AuthorityOnline(current, _, Some(LiveAuthority(id, boundEpoch)), _) ->
                current = generation && epoch = boundEpoch && NativeAuthority.matches pose id
            | _ -> false)

    member _.Observe(reply: ArmReply) =
        lock gate (fun () ->
            match state with
            | AuthorityOnline(current, input, Some(LiveAuthority(id, epoch)), clocks) when
                NativeAuthority.matches pose id
                ->
                let status = reply.Status

                let mutable ended =
                    current <> status.Generation
                    || epoch <> status.Epoch
                    || status.Fault.IsSome
                    || not reply.Accepted
                    || not status.Enabled
                    || not (
                        NativeAuthority.observeActive pose (status.Phase = PlanningArms || status.Phase = MovingArms)
                    )

                match reply.Policy with
                | Some raw ->
                    use document = JsonDocument.Parse(raw)
                    let root = document.RootElement

                    let field name =
                        match root.TryGetProperty(name: string) with
                        | true, v when v.ValueKind = JsonValueKind.String -> v.GetString() |> Option.ofObj
                        | _ -> None

                    if field "kind" = Some "task_operator" then
                        match field "stage", field "request_id" with
                        | Some "pose_preview", Some request when request = string id ->
                            let planId = root.GetProperty("preview").GetProperty("id").GetGuid()

                            if
                                not (
                                    root.GetProperty("execute").GetBoolean()
                                    && NativeAuthority.plan pose id planId true
                                )
                            then
                                ended <- true
                        | Some "failed", Some request when request = string id -> ended <- true
                        | Some "pose_complete", _ ->
                            match
                                field "plan_id"
                                |> Option.bind (fun v ->
                                    match Guid.TryParse v with
                                    | true, p -> Some p
                                    | _ -> None)
                            with
                            | Some p when NativeAuthority.plan pose id p false -> ended <- true
                            | _ -> ()
                        | _ -> ()
                | None -> ()

                if status.Phase = MovingArms then
                    ended <-
                        ended
                        || (status.Plan
                            |> Option.forall (fun p -> not (NativeAuthority.plan pose id p.Id false)))

                if ended then
                    NativeAuthority.reset pose Guid.Empty
                    state <- AuthorityOnline(current, input, Some(RevokedAuthority(id, epoch)), clocks)
            | _ -> ())

    member _.TryBegin(epoch: int64, authority: ArmAuthority, ?poseRequest: Guid) : Result<ArmRemoteGrant, string> =
        lock gate (fun () ->
            match state with
            | AuthorityOnline(generation, input, _, clocks) ->
                let now = Stopwatch.GetTimestamp()

                if not (ArmAuthority.fresh now input && ArmAuthority.fresh now authority) then
                    Error "Fresh focused UI required before remote Start"
                else
                    try
                        confirmed <- None
                        fallbackAttempt <- None
                        fallbackConfirmed <- None
                        firstRevoke <- None
                        let identifier = defaultArg poseRequest (Guid.NewGuid())
                        let deadline = ArmRemoteClock.deadline timeout now authority.CapturedAt clocks
                        NativeAuthority.reset pose (defaultArg poseRequest Guid.Empty)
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

                                lock gate (fun () ->
                                    match state, fallbackAttempt, reply.TryGetProperty "outcome" with
                                    | AuthorityOnline(current, _, Some(LiveAuthority(id, _)), _),
                                      Some(grant, first, sent),
                                      (true, outcome) when
                                        current = generation
                                        && id = grant
                                        && sequence >= first
                                        && outcome.ValueKind = JsonValueKind.String
                                        ->
                                        // Bound suppression by send time; a delayed acknowledgement cannot buy extra time.
                                        fallbackAttempt <- None

                                        match outcome.GetString() with
                                        | "renewed"
                                        | "superseded" -> fallbackConfirmed <- Some(id, sent)
                                        | _ -> ()
                                    | _ -> ()

                                    match state, firstRevoke, reply.TryGetProperty "outcome" with
                                    | AuthorityOnline(current, input, Some(RevokedAuthority(id, _)), clocks),
                                      Some(grant, first),
                                      (true, outcome) when
                                        current = generation
                                        && id = grant
                                        && sequence >= first
                                        && outcome.ValueKind = JsonValueKind.String
                                        ->
                                        match outcome.GetString() with
                                        | "revoked"
                                        | "inactive"
                                        | "stale"
                                        | "expired" ->
                                            firstRevoke <- None
                                            state <- AuthorityOnline(current, input, None, clocks)
                                        | _ -> ()
                                    | _ -> ())
                        }

                    let mutable lastSend = Stopwatch.GetTimestamp()
                    let mutable lastProbe = lastSend

                    let tick sequence =
                        task {
                            let choosePacket now sendGap =
                                match state with
                                | AuthorityOnline(current, input, Some(LiveAuthority(id, epoch)), clocks) when
                                    not (
                                        NativeAuthority.matches pose id
                                        || ArmAuthority.freshForRemoteLink timeout now input
                                    )
                                    ->
                                    firstRevoke <- Some(id, sequence)

                                    state <- AuthorityOnline(current, input, Some(RevokedAuthority(id, epoch)), clocks)

                                    Some state, None
                                | AuthorityOnline(_, input, Some(LiveAuthority(id, _)), _) when
                                    // A status acknowledgement must not silence the dedicated sender.
                                    recentlyConfirmed fallbackConfirmed id now 0.25
                                    && (NativeAuthority.matches pose id
                                        || ArmAuthority.freshForRemoteLink timeout now input)
                                    ->
                                    None, None
                                | AuthorityOnline(_, _, None, clocks) when
                                    Stopwatch.GetElapsedTime(lastProbe, now).TotalSeconds < 1.
                                    || clocks
                                       |> List.exists (fun sample ->
                                           Stopwatch.GetElapsedTime(sample.ReceivedAt, now).TotalSeconds < 1.)
                                    ->
                                    None, None
                                | AuthorityOnline(_, _, None, _) ->
                                    lastProbe <- now
                                    Some state, None
                                | AuthorityOnline(_, _, Some(RevokedAuthority(id, _)), _) ->
                                    if firstRevoke |> Option.forall (fun (grant, _) -> grant <> id) then
                                        firstRevoke <- Some(id, sequence)

                                    Some state, None
                                | AuthorityOnline(current, _, Some(LiveAuthority(id, epoch)), clocks) when
                                    NativeAuthority.matches pose id
                                    ->
                                    let deadline = ArmRemoteClock.deadline timeout now now clocks

                                    Some state,
                                    Some(NativeAuthority.heartbeat pose id current epoch sequence deadline sendGap)
                                | _ -> Some state, None

                            let now, sendGap, data, nativePacket =
                                lock gate (fun () ->
                                    // A concurrently captured input must never appear to come from the future.
                                    let now = Stopwatch.GetTimestamp()
                                    let gap = Stopwatch.GetElapsedTime(lastSend, now).TotalMilliseconds
                                    let data, packet = choosePacket now gap

                                    match data, fallbackAttempt with
                                    | Some(AuthorityOnline(_, _, Some(LiveAuthority(id, _)), _)), None ->
                                        fallbackAttempt <- Some(id, sequence, now)
                                    | _ -> ()

                                    now, gap, data, packet)

                            if data.IsSome then
                                lastSend <- now
                                use budget = CancellationTokenSource.CreateLinkedTokenSource lifetime.Token

                                budget.CancelAfter(
                                    TimeSpan.FromMilliseconds(float (RemoteLinkTimeout.milliseconds timeout))
                                )

                                match nativePacket, data with
                                | Some bytes, _ ->
                                    do! socket.SendAsync(bytes, WebSocketMessageType.Text, true, budget.Token)
                                | None, Some(AuthorityOnline(current, input, Some binding, clocks)) ->
                                    let identifier, epoch, allowed =
                                        match binding with
                                        | LiveAuthority(id, epoch) -> id, epoch, true
                                        | RevokedAuthority(id, epoch) -> id, epoch, false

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
                                               sender_unix_ms = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()
                                               sender_gap_ms = sendGap
                                               age_ms = min 60000. (ArmAuthority.age now input) |}
                                            budget.Token
                                | None, Some(AuthorityOnline(current, _, None, _)) ->
                                    do!
                                        send
                                            {| version = 1
                                               kind = "authority"
                                               generation = string current
                                               sequence = sequence |}
                                            budget.Token
                                | _ -> ()

                        }

                    let sender =
                        Task.Factory.StartNew(
                            (fun () ->
                                let mutable failure = None

                                NativeAuthority.run pose 20u (fun sequence ->
                                    if lifetime.IsCancellationRequested then
                                        0
                                    else
                                        try
                                            (tick sequence).GetAwaiter().GetResult()
                                            1
                                        with error ->
                                            failure <- Some error
                                            0)

                                failure |> Option.iter raise),
                            CancellationToken.None,
                            TaskCreationOptions.LongRunning,
                            TaskScheduler.Default
                        )

                    try
                        let! first = Task.WhenAny(receiver :> Task, sender)
                        do! first
                    with error ->
                        if not (parentToken.IsCancellationRequested || cancellation.IsCancellationRequested) then
                            let reason = "Remote arm authority channel ended: " + error.Message
                            lock gate (fun () -> state <- AuthorityClosed(Some reason))
                            failed.Trigger reason

                    lifetime.Cancel()
                    socket.Abort()

                    try
                        do! Task.WhenAll(receiver :> Task, sender)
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
            pose.Dispose()
        }
