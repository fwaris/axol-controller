namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Net.WebSockets
open System.Text
open System.Text.Json
open System.Threading
open System.Threading.Tasks

type private ArmJob =
    { Id: Guid
      Cancellation: CancellationTokenSource
      Socket: Axol.LiveKit.SessionSocket
      Access: ArmAccess
      Remote: ArmRemoteAuthority }

type private ArmSession =
    | ArmIdle of string * ArmStartupInspection option
    | ArmOpening of ArmJob
    | ArmOnline of ArmJob * ArmTelemetry * ArmCommand option
    | ArmClosing of ArmJob * AsyncReplyChannel<unit> list

type private ArmMessage =
    | OpenArms of ArmAccess * bool * RemoteLinkTimeout * AsyncReplyChannel<unit>
    | ArmFeedback of Guid * ArmTelemetry * string option
    | ArmEnded of Guid * string * ArmStartupInspection option
    | QueueArmCommand of ArmCommand
    | TryQueueArmCommand of ArmCommand * AsyncReplyChannel<Result<unit, string>>
    | RevokeArmMovementAuthority
    | ReadTaskArmAccess of Guid * AsyncReplyChannel<ArmAccess option>
    | NextArmCommand of
        Guid *
        AsyncReplyChannel<(ArmTelemetry * ArmCommand * ArmAuthority * ArmRemoteGrant option) option>
    | CloseArms of AsyncReplyChannel<unit>

module ArmRecovery =
    let private request kind side (access: ArmAccess) =
        task {
            use socket = new Axol.LiveKit.SessionSocket()
            use budget = new CancellationTokenSource(TimeSpan.FromSeconds 15.)
            let token = budget.Token
            do! socket.ConnectAsync(access.Endpoint, token)

            let payload =
                System.Text.Json.JsonSerializer.SerializeToUtf8Bytes(
                    {| version = 1
                       kind = kind
                       side = side
                       token = access.Token |}
                )

            do! socket.SendAsync(ReadOnlyMemory payload, WebSocketMessageType.Text, true, token)

            let buffer = Array.zeroCreate<byte> 8192
            let! reply = socket.ReceiveAsync(buffer.AsMemory(), token)

            if reply.MessageType <> WebSocketMessageType.Text || not reply.EndOfMessage then
                return Error "Torque release acknowledgment unavailable"
            else
                use body =
                    System.Text.Json.JsonDocument.Parse(ReadOnlyMemory(buffer, 0, reply.Count))

                let result = body.RootElement

                return
                    if result.GetProperty("ok").GetBoolean() then
                        Ok()
                    else
                        Error(
                            result.GetProperty("error").GetString()
                            |> Option.ofObj
                            |> Option.defaultValue "Robot refused to release torque"
                        )
        }

    let releaseTorque access = request "release_torque" "" access

    let releaseSingleArm side access =
        request "release_single_arm" (if side = LeftArm then "left" else "right") access

    let restorePair access = request "restore_arm_pair" "" access

module private ArmWire =
    let starts =
        function
        | StartArmPlan _
        | PolicyCommand(ExecutePolicySegment _) -> true
        | TaskCommand(kind, _) ->
            List.contains
                kind
                [ "task_preparation_start"
                  "task_begin"
                  "task_return"
                  "task_execute"
                  "task_operator_pose"
                  "task_operator_stereo_move"
                  "task_operator_splay_move" ]
        | _ -> false

    let poseRequest =
        function
        | TaskCommand("task_operator_pose", raw) ->
            try
                use doc = JsonDocument.Parse(raw)
                let root = doc.RootElement

                match root.TryGetProperty "destination", root.TryGetProperty "request_id" with
                | (true, destination), (true, id) when
                    destination.ValueKind = JsonValueKind.String
                    && id.ValueKind = JsonValueKind.String
                    ->
                    match destination.GetString(), id.TryGetGuid() with
                    | ("vr_ready" | "table_ready" | "table_ready_splayed"), (true, request) when request <> Guid.Empty ->
                        Some request
                    | _ -> None
                | _ -> None
            with :? JsonException ->
                None
        | _ -> None

    // As with the base handshake, validate outside the resumable continuation
    // to avoid the pinned compiler's invalid Debug IL for an inline raise.
    let requireHello simulation (reply: ArmReply) =
        if reply.Kind <> "hello" || not reply.Accepted then
            let message = reply.Error |> Option.defaultValue "Arm connection refused."
            raise (IOException message)

        if reply.RemoteAuthorityVersion <> Some 1 then
            raise (IOException "Matching adapter with negotiated independent arm authority is required")

        if reply.Status.Simulation <> simulation then
            raise (IOException "Arm adapter mode does not match this app session.")

    exception StartupInspection of string * ArmStartupInspection

    let receive (socket: Axol.LiveKit.SessionSocket) token =
        task {
            use stream = new MemoryStream()
            let buffer = Array.zeroCreate<byte> 8192
            let mutable finished = false

            while not finished do
                let! result = socket.ReceiveAsync(buffer.AsMemory(), token)

                if result.MessageType <> WebSocketMessageType.Text then
                    raise (IOException "Arm service disconnected.")

                stream.Write(buffer, 0, result.Count)

                if stream.Length > 1024L * 1024L then
                    raise (IOException "Arm reply exceeded bounds.")

                finished <- result.EndOfMessage

            let bytes = stream.ToArray()

            match ArmProtocol.decode bytes with
            | Ok reply -> return reply
            | Error error ->
                match ArmProtocol.tryStartupInspection bytes with
                | Some sample -> return raise (StartupInspection(error, sample))
                | None -> return raise (IOException error)
        }

type private ArmLiveFeed =
    { Snapshot: ArmSnapshot
      Input: ArmAuthority
      Remote: ArmRemoteAuthority option }

/// Command transport timing with no wire payload.
[<Struct>]
type ArmAcknowledgement =
    { Generation: Guid
      Epoch: int64
      Sequence: int64
      Command: string
      RoundtripMilliseconds: float
      BudgetMilliseconds: float
      Rejected: bool }

/// Serialized DU lifecycle; mutable sockets remain entirely at this IO boundary.
type ArmRuntime(?acknowledged: ArmAcknowledgement -> unit) =
    let mutable guardSettings: ConnectionSettings option = None
    let changed = Event<ArmSnapshot>()
    let statusChanged = Event<ArmTelemetry>()
    let policyReceived = Event<ArmTelemetry * string>()

    let snapshot =
        function
        | ArmIdle(reason, Some sample) -> ArmsInspected(reason, sample)
        | ArmIdle(reason, None) -> ArmsOffline reason
        | ArmOpening _ -> ArmsConnecting
        | ArmOnline(_, value, _) -> ArmsConnected value
        | ArmClosing _ -> ArmsOffline "Ending arm connection; torque is retained"

    // Latest immutable presentation/input values at the transport boundary.
    // Neither the dispatcher nor the independent heartbeat waits for the command mailbox.
    let feedGate = obj ()

    let mutable feed =
        { Snapshot = snapshot (ArmIdle("Connect to read arm positions; wheels and arms stay disarmed", None))
          Input = ArmAuthority.empty
          Remote = None }

    let publish state =
        let remote =
            match state with
            | ArmOpening job
            | ArmOnline(job, _, _) -> Some job.Remote
            | _ -> None

        lock feedGate (fun () ->
            if feed.Remote <> remote then
                feed.Remote |> Option.iter (fun value -> value.Revoke())
                remote |> Option.iter (fun value -> value.Capture feed.Input)

            feed <-
                { feed with
                    Snapshot = snapshot state
                    Remote = remote })

    let revoke () =
        lock feedGate (fun () ->
            let input = { feed.Input with CanMove = false }
            feed <- { feed with Input = input }

            feed.Remote
            |> Option.iter (fun remote ->
                remote.Capture input
                remote.Revoke()))

    let agent =
        MailboxProcessor.Start(fun inbox ->
            let run job (access: ArmAccess) simulation =
                Task.Run(
                    Func<Task>(fun () ->
                        (task {
                            let mutable reason = "Arms disconnected; torque retained"
                            let mutable inspection = None

                            try
                                use handshake =
                                    CancellationTokenSource.CreateLinkedTokenSource job.Cancellation.Token

                                handshake.CancelAfter(TimeSpan.FromSeconds 10.0)
                                do! job.Socket.ConnectAsync(access.Endpoint, handshake.Token)

                                let hello =
                                    JsonSerializer.SerializeToUtf8Bytes
                                        {| version = 1
                                           kind = "hello"
                                           token = access.Token |}

                                do!
                                    job.Socket.SendAsync(
                                        hello.AsMemory(),
                                        WebSocketMessageType.Text,
                                        true,
                                        handshake.Token
                                    )

                                let! response = ArmWire.receive job.Socket handshake.Token

                                ArmWire.requireHello simulation response
                                let generation = response.Status.Generation

                                job.Remote.Failed.Add(fun text ->
                                    reason <- text
                                    job.Cancellation.Cancel())

                                do! job.Remote.StartAsync(generation, job.Cancellation.Token)
                                inbox.Post(ArmFeedback(job.Id, response.Status, None))
                                let mutable sequence = 0L

                                while not job.Cancellation.IsCancellationRequested do
                                    let! next =
                                        inbox.PostAndAsyncReply(fun reply -> NextArmCommand(job.Id, reply))
                                        |> Async.StartAsTask

                                    match next with
                                    | None -> do! Task.Delay(20, job.Cancellation.Token)
                                    | Some(state, command, authority, grant) ->
                                        sequence <- sequence + 1L

                                        let renewal =
                                            match command with
                                            | ArmStatus
                                            | TaskCommand(("task_predict" | "task_observe"), _) ->
                                                job.Remote.ControlRenewal()
                                            | _ -> None

                                        let bytes =
                                            let renewal = renewal |> Option.map (fun (value, age, _) -> value, age)

                                            ArmProtocol.encodeWithGuards
                                                (lock feedGate (fun () -> guardSettings))
                                                renewal
                                                grant
                                                state
                                                sequence
                                                authority
                                                command

                                        use budget =
                                            CancellationTokenSource.CreateLinkedTokenSource job.Cancellation.Token

                                        // Stationary planning/status can be delayed by SDK startup.
                                        // Only an explicit lease envelope on an accepted request can renew authority.
                                        // A slow monitoring reply must not close its healthy authority channel.
                                        // Movement/Start replies retain their negotiated bounded allowance.
                                        let timeout =
                                            match state.Phase, command with
                                            | _, ArmStatus
                                            | _, TaskCommand("task_pulse", _) -> TimeSpan.FromSeconds 3.0
                                            | MovingArms, _
                                            | _, ArmPulse -> job.Remote.AcknowledgementTimeout
                                            | _, command when ArmWire.starts command ->
                                                job.Remote.AcknowledgementTimeout
                                            | _ -> TimeSpan.FromSeconds 3.0

                                        budget.CancelAfter timeout
                                        let sentAt = Stopwatch.GetTimestamp()

                                        let! reply =
                                            task {
                                                try
                                                    do!
                                                        job.Socket.SendAsync(
                                                            bytes.AsMemory(),
                                                            WebSocketMessageType.Text,
                                                            true,
                                                            budget.Token
                                                        )

                                                    return! ArmWire.receive job.Socket budget.Token
                                                with :? OperationCanceledException when
                                                    not job.Cancellation.IsCancellationRequested ->
                                                    return
                                                        raise (
                                                            TimeoutException
                                                                $"Arm acknowledgement timed out after {timeout.TotalMilliseconds:F0} ms for {command} during {state.Phase}. Arm channel closed; holding torque retained. Disconnect and reconnect before planning again."
                                                        )
                                            }

                                        if
                                            reply.Kind <> "ack"
                                            || reply.Sequence <> sequence
                                            || reply.Status.Generation <> generation
                                        then
                                            raise (IOException "Stale or reordered arm acknowledgement.")

                                        acknowledged
                                        |> Option.iter (fun record ->
                                            let name =
                                                match command with
                                                | TaskCommand(kind, _) -> kind
                                                | ArmStatus -> "status"
                                                | ArmPulse -> "pulse"
                                                | StopArmMovement -> "stop"
                                                | StartArmPlan _ -> "start"
                                                | _ -> "arm_command"

                                            record
                                                { Generation = generation
                                                  Epoch = reply.Status.Epoch
                                                  Sequence = sequence
                                                  Command = name
                                                  RoundtripMilliseconds =
                                                    Stopwatch.GetElapsedTime(sentAt).TotalMilliseconds
                                                  BudgetMilliseconds = timeout.TotalMilliseconds
                                                  Rejected = reply.Error.IsSome })

                                        job.Remote.ControlFeedback(reply, renewal)
                                        job.Remote.Observe(reply)
                                        inbox.Post(ArmFeedback(job.Id, reply.Status, reply.Error))

                                        reply.Policy
                                        |> Option.iter (fun raw -> policyReceived.Trigger(reply.Status, raw))

                                        do! Task.Delay(20, job.Cancellation.Token)
                            with
                            | :? OperationCanceledException when job.Cancellation.IsCancellationRequested -> ()
                            | ArmWire.StartupInspection(error, sample) ->
                                reason <- error
                                inspection <- Some sample
                            | error -> reason <- "Arm connection ended: " + error.Message

                            do! job.Remote.StopAsync()

                            try
                                if job.Socket.State = WebSocketState.Open then
                                    use budget = new CancellationTokenSource(TimeSpan.FromSeconds 2.0)

                                    do!
                                        job.Socket.CloseAsync(
                                            WebSocketCloseStatus.NormalClosure,
                                            "End arm session",
                                            budget.Token
                                        )
                            with _ ->
                                ()

                            job.Socket.Dispose()
                            inbox.Post(ArmEnded(job.Id, reason, inspection))
                        }
                        :> Task))
                )
                |> ignore

            let rec loop state =
                async {
                    let! message = inbox.Receive()
                    let previous = snapshot state

                    let next =
                        match state, message with
                        | ArmIdle _, OpenArms(access, simulation, timeout, reply) ->
                            let job =
                                { Id = Guid.NewGuid()
                                  Cancellation = new CancellationTokenSource()
                                  Socket = new Axol.LiveKit.SessionSocket()
                                  Access = access
                                  Remote =
                                    new ArmRemoteAuthority(
                                        access,
                                        remoteTimeoutMilliseconds = RemoteLinkTimeout.milliseconds timeout
                                    ) }

                            run job access simulation
                            reply.Reply()
                            ArmOpening job
                        | _, OpenArms(_, _, _, reply) ->
                            reply.Reply()
                            state
                        | ArmOpening job, ArmFeedback(id, value, _) when id = job.Id -> ArmOnline(job, value, None)
                        | ArmOnline(job, _, pending), ArmFeedback(id, value, error) when id = job.Id ->
                            let value =
                                match error with
                                | Some text -> { value with Reason = text }
                                | None -> value

                            ArmOnline(job, value, pending)
                        | ArmOnline(job, value, _), ReadTaskArmAccess(generation, reply) when
                            value.Generation = generation
                            ->
                            reply.Reply(Some job.Access)
                            state
                        | _, ReadTaskArmAccess(_, reply) ->
                            reply.Reply None
                            state
                        | ArmOnline(job, value, _), TryQueueArmCommand(StopArmMovement, reply) ->
                            job.Remote.Revoke()
                            reply.Reply(Ok())
                            ArmOnline(job, value, Some StopArmMovement)
                        | ArmOnline(_, _, Some StopArmMovement), TryQueueArmCommand(_, reply) ->
                            reply.Reply(
                                Error "Stop is pending. Wait for holding status, then apply the proposal again."
                            )

                            state
                        | ArmOnline(job, value, Some(TaskCommand("task_pulse", _))), TryQueueArmCommand(command, reply) ->
                            reply.Reply(Ok())
                            ArmOnline(job, value, Some command)
                        | ArmOnline(_, _, Some _), TryQueueArmCommand(_, reply) ->
                            reply.Reply(Error "Another arm command is pending. Wait for its status, then try again.")
                            state
                        | ArmOnline(job, value, None), TryQueueArmCommand(command, reply) ->
                            reply.Reply(Ok())
                            ArmOnline(job, value, Some command)
                        | _, TryQueueArmCommand(_, reply) ->
                            reply.Reply(
                                Error "The arm connection is not ready. Reconnect and wait for measured joints."
                            )

                            state
                        | ArmOnline(job, value, _), QueueArmCommand StopArmMovement ->
                            job.Remote.Revoke()
                            ArmOnline(job, value, Some StopArmMovement)
                        | ArmOnline(_, _, Some StopArmMovement), QueueArmCommand _ -> state
                        | ArmOnline(job, value, _), QueueArmCommand command -> ArmOnline(job, value, Some command)
                        | ArmOnline(job, value, pending), RevokeArmMovementAuthority when
                            value.Phase <> MovingArms && value.Phase <> EnablingArms
                            ->
                            // Idle previews and numerical work cannot move the robot. Drop pending movement,
                            // revoke authority, and retain an explicit operator Stop.
                            job.Remote.Revoke()
                            let pending = if pending = Some StopArmMovement then pending else None
                            ArmOnline(job, value, pending)
                        | ArmOnline(job, value, _), RevokeArmMovementAuthority ->
                            job.Remote.Revoke()
                            ArmOnline(job, value, Some StopArmMovement)
                        | ArmOnline(job, value, pending), NextArmCommand(id, reply) when id = job.Id ->
                            let authority = lock feedGate (fun () -> feed.Input)

                            let command =
                                match pending with
                                | Some command -> command
                                | None when
                                    value.Phase = MovingArms
                                    && not (job.Remote.HasPoseGrant(value.Generation, value.Epoch))
                                    && not (
                                        ArmAuthority.freshForRemoteLink
                                            job.Remote.RemoteTimeout
                                            (Stopwatch.GetTimestamp())
                                            authority
                                    )
                                    ->
                                    job.Remote.Revoke()
                                    StopArmMovement
                                | None -> ArmStatus

                            // Bind Start inside the same mailbox turn as dispatch. A subsequent Stop
                            // revokes this exact grant, even before its control acknowledgement.
                            let command, grant =
                                if ArmWire.starts command then
                                    match
                                        job.Remote.TryBegin(
                                            value.Epoch,
                                            authority,
                                            ?poseRequest = ArmWire.poseRequest command
                                        )
                                    with
                                    | Ok grant -> command, Some grant
                                    | Error reason ->
                                        inbox.Post(ArmFeedback(job.Id, value, Some reason))
                                        ArmStatus, None
                                else
                                    command, None

                            reply.Reply(Some(value, command, authority, grant))
                            ArmOnline(job, value, None)
                        | _, NextArmCommand(_, reply) ->
                            reply.Reply None
                            state
                        | ArmIdle(reason, _), CloseArms reply ->
                            reply.Reply()
                            ArmIdle(reason, None)
                        | ArmOpening job, CloseArms reply
                        | ArmOnline(job, _, _), CloseArms reply ->
                            job.Cancellation.Cancel()
                            ArmClosing(job, [ reply ])
                        | ArmClosing(job, waiters), CloseArms reply -> ArmClosing(job, reply :: waiters)
                        | ArmOpening job, ArmEnded(id, reason, sample)
                        | ArmOnline(job, _, _), ArmEnded(id, reason, sample) when id = job.Id ->
                            job.Cancellation.Dispose()
                            ArmIdle(reason, sample)
                        | ArmClosing(job, waiters), ArmEnded(id, reason, _) when id = job.Id ->
                            job.Cancellation.Dispose()

                            for reply in waiters do
                                reply.Reply()

                            ArmIdle(reason, None)
                        | _ -> state
                    // UI telemetry is sampled at 10 Hz by the caller; reads never emit.
                    let current = snapshot next
                    publish next

                    // Retain every status transition, including a rejection immediately
                    // followed by Stop. Joint samples still reach the UI at only 10 Hz.
                    let statusKey (value: ArmTelemetry) =
                        value.Generation, value.Epoch, value.Phase, value.Reason, value.Fault

                    match current.Telemetry with
                    | Some value when (previous.Telemetry |> Option.map statusKey) <> Some(statusKey value) ->
                        statusChanged.Trigger value
                    | _ -> ()

                    match message with
                    | ArmFeedback _
                    | OpenArms _
                    | ArmEnded _
                    | CloseArms _ when current <> previous -> changed.Trigger current
                    | _ -> ()

                    return! loop next
                }

            loop (ArmIdle("Connect to read arm positions; wheels and arms stay disarmed", None)))

    member _.ConfigureMotionGuards(settings) =
        lock feedGate (fun () -> guardSettings <- Some settings)

    member _.Changed = changed.Publish
    member _.StatusChanged = statusChanged.Publish
    member _.PolicyReceived = policyReceived.Publish
    member _.Snapshot = lock feedGate (fun () -> feed.Snapshot)

    member _.Connect(access, simulation, ?remoteTimeoutMilliseconds: int) =
        let timeout = RemoteLinkTimeout.require (defaultArg remoteTimeoutMilliseconds 500)
        agent.PostAndReply(fun reply -> OpenArms(access, simulation, timeout, reply))

    member _.Submit command =
        if command = StopArmMovement then
            revoke ()

        agent.Post(QueueArmCommand command)

    /// Queue acceptance is distinct from robot acknowledgement; Stop always wins.
    member _.TrySubmitAsync command =
        async {
            if command = StopArmMovement then
                revoke ()

            return! agent.PostAndAsyncReply(fun reply -> TryQueueArmCommand(command, reply))
        }

    member _.TaskAccessAsync generation =
        agent.PostAndAsyncReply(fun reply -> ReadTaskArmAccess(generation, reply))

    member _.CaptureAuthority authority =
        lock feedGate (fun () ->
            feed <- { feed with Input = authority }
            feed.Remote |> Option.iter (fun remote -> remote.Capture authority))

    member _.SuspendMovement() =
        revoke ()
        agent.Post RevokeArmMovementAuthority

    member _.Stop() =
        revoke ()
        agent.Post(QueueArmCommand StopArmMovement)

    member _.DisconnectAsync() =
        revoke ()
        agent.PostAndAsyncReply CloseArms |> Async.StartAsTask :> Task

    member this.ParkForOperatorAsync(runtime: ControllerRuntime) =
        let initial = this.Snapshot.Telemetry
        this.Stop()
        let parking = runtime.ParkPositioningAsync()

        backgroundTask {
            let! parked = parking

            let held =
                TaskCompletionSource<unit>(TaskCreationOptions.RunContinuationsAsynchronously)

            let observe (sample: ArmSnapshot) =
                match sample.Telemetry with
                | Some arm when
                    (initial
                     |> Option.forall (fun previous ->
                         arm.Generation = previous.Generation && arm.Epoch > previous.Epoch))
                    && (arm.Phase = HoldingArms || arm.Phase = ReadOnlyArms)
                    && Stopwatch.GetElapsedTime(arm.CapturedAt).TotalMilliseconds < 500.
                    ->
                    held.TrySetResult() |> ignore
                | _ -> ()

            use subscription = changed.Publish.Subscribe observe
            observe this.Snapshot

            try
                do! held.Task.WaitAsync(TimeSpan.FromSeconds 10.)
                return parked
            with :? TimeoutException ->
                return Error "Arm stop was not acknowledged; retry mode selection."
        }
