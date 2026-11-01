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
      Socket: ClientWebSocket
      Remote: ArmRemoteAuthority }

type private ArmSession =
    | ArmIdle of string
    | ArmOpening of ArmJob
    | ArmOnline of ArmJob * ArmTelemetry * ArmCommand option * ArmAuthority
    | ArmClosing of ArmJob * AsyncReplyChannel<unit> list

type private ArmMessage =
    | OpenArms of ArmAccess * bool * AsyncReplyChannel<unit>
    | ArmFeedback of Guid * ArmTelemetry * string option
    | ArmEnded of Guid * string
    | QueueArmCommand of ArmCommand
    | TryQueueArmCommand of ArmCommand * AsyncReplyChannel<Result<unit, string>>
    | RevokeArmMovementAuthority
    | CaptureArmAuthority of ArmAuthority
    | NextArmCommand of
        Guid *
        AsyncReplyChannel<(ArmTelemetry * ArmCommand * ArmAuthority * ArmRemoteGrant option) option>
    | ReadArmSnapshot of AsyncReplyChannel<ArmSnapshot>
    | CloseArms of AsyncReplyChannel<unit>

module private ArmWire =
    let starts =
        function
        | StartArmPlan _
        | PolicyCommand(ExecutePolicySegment _) -> true
        | TaskCommand(kind, _) ->
            List.contains kind [ "task_preparation_start"; "task_begin"; "task_return"; "task_execute" ]
        | _ -> false

    // As with the base handshake, validate outside the resumable continuation
    // to avoid the pinned compiler's invalid Debug IL for an inline raise.
    let requireHello simulation (reply: ArmReply) =
        if reply.Kind <> "hello" || not reply.Accepted then
            let message = reply.Error |> Option.defaultValue "Arm connection refused."
            raise (IOException message)

        if reply.RemoteAuthorityVersion <> Some 1 then
            raise (IOException "Matching adapter with independent 500 ms arm authority is required")

        if reply.Status.Simulation <> simulation then
            raise (IOException "Arm adapter mode does not match this app session.")

    let receive (socket: ClientWebSocket) token =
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

            match ArmProtocol.decode (stream.ToArray()) with
            | Ok reply -> return reply
            | Error error -> return raise (IOException error)
        }

/// Serialized DU lifecycle; mutable sockets remain entirely at this IO boundary.
type ArmRuntime() =
    let changed = Event<ArmSnapshot>()
    let statusChanged = Event<ArmTelemetry>()
    let policyReceived = Event<ArmTelemetry * string>()

    let snapshot =
        function
        | ArmIdle reason -> ArmsOffline reason
        | ArmOpening _ -> ArmsConnecting
        | ArmOnline(_, value, _, _) -> ArmsConnected value
        | ArmClosing _ -> ArmsOffline "Ending arm connection; torque is retained"

    let agent =
        MailboxProcessor.Start(fun inbox ->
            let run job (access: ArmAccess) simulation =
                Task.Run(
                    Func<Task>(fun () ->
                        (task {
                            let mutable reason = "Arms disconnected; torque retained"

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

                                        let bytes =
                                            match grant with
                                            | Some value ->
                                                ArmProtocol.encodeRemote value state sequence authority command
                                            | None -> ArmProtocol.encode state sequence authority command

                                        use budget =
                                            CancellationTokenSource.CreateLinkedTokenSource job.Cancellation.Token

                                        // Stationary planning/status can be delayed by SDK startup.
                                        // Never extend the acknowledgement budget for moving arms or Start.
                                        let timeout =
                                            match state.Phase, command with
                                            | MovingArms, _
                                            | _, ArmPulse -> TimeSpan.FromMilliseconds 750.0
                                            | _, command when ArmWire.starts command ->
                                                TimeSpan.FromMilliseconds 750.0
                                            | _ -> TimeSpan.FromSeconds 3.0

                                        budget.CancelAfter timeout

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

                                        inbox.Post(ArmFeedback(job.Id, reply.Status, reply.Error))

                                        reply.Policy
                                        |> Option.iter (fun raw -> policyReceived.Trigger(reply.Status, raw))

                                        do! Task.Delay(20, job.Cancellation.Token)
                            with
                            | :? OperationCanceledException when job.Cancellation.IsCancellationRequested -> ()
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
                            inbox.Post(ArmEnded(job.Id, reason))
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
                        | _, ReadArmSnapshot reply ->
                            reply.Reply(snapshot state)
                            state
                        | ArmIdle _, OpenArms(access, simulation, reply) ->
                            let job =
                                { Id = Guid.NewGuid()
                                  Cancellation = new CancellationTokenSource()
                                  Socket = new ClientWebSocket()
                                  Remote = new ArmRemoteAuthority(access) }

                            run job access simulation
                            reply.Reply()
                            ArmOpening job
                        | _, OpenArms(_, _, reply) ->
                            reply.Reply()
                            state
                        | ArmOpening job, ArmFeedback(id, value, _) when id = job.Id ->
                            ArmOnline(job, value, None, ArmAuthority.empty)
                        | ArmOnline(job, _, pending, authority), ArmFeedback(id, value, error) when id = job.Id ->
                            let value =
                                match error with
                                | Some text -> { value with Reason = text }
                                | None -> value

                            ArmOnline(job, value, pending, authority)
                        | ArmOnline(job, value, _, authority), TryQueueArmCommand(StopArmMovement, reply) ->
                            job.Remote.Revoke()
                            reply.Reply(Ok())
                            ArmOnline(job, value, Some StopArmMovement, { authority with CanMove = false })
                        | ArmOnline(_, _, Some StopArmMovement, _), TryQueueArmCommand(_, reply) ->
                            reply.Reply(
                                Error "Stop is pending. Wait for holding status, then apply the proposal again."
                            )

                            state
                        | ArmOnline(job, value, Some(TaskCommand("task_pulse", _)), authority),
                          TryQueueArmCommand(command, reply) ->
                            reply.Reply(Ok())
                            ArmOnline(job, value, Some command, authority)
                        | ArmOnline(_, _, Some _, _), TryQueueArmCommand(_, reply) ->
                            reply.Reply(Error "Another arm command is pending. Wait for its status, then try again.")
                            state
                        | ArmOnline(job, value, None, authority), TryQueueArmCommand(command, reply) ->
                            reply.Reply(Ok())
                            ArmOnline(job, value, Some command, authority)
                        | _, TryQueueArmCommand(_, reply) ->
                            reply.Reply(
                                Error "The arm connection is not ready. Reconnect and wait for measured joints."
                            )

                            state
                        | ArmOnline(job, value, _, authority), QueueArmCommand StopArmMovement ->
                            job.Remote.Revoke()
                            ArmOnline(job, value, Some StopArmMovement, { authority with CanMove = false })
                        | ArmOnline(_, _, Some StopArmMovement, _), QueueArmCommand _ -> state
                        | ArmOnline(job, value, _, authority), QueueArmCommand command ->
                            ArmOnline(job, value, Some command, authority)
                        | ArmOnline(job, value, pending, _), RevokeArmMovementAuthority when
                            value.Phase <> MovingArms && value.Phase <> EnablingArms
                            ->
                            // Idle previews and numerical work cannot move the robot. Drop pending movement,
                            // revoke authority, and retain an explicit operator Stop.
                            job.Remote.Revoke()
                            let pending = if pending = Some StopArmMovement then pending else None
                            ArmOnline(job, value, pending, ArmAuthority.empty)
                        | ArmOnline(job, value, _, _), RevokeArmMovementAuthority ->
                            job.Remote.Revoke()
                            ArmOnline(job, value, Some StopArmMovement, ArmAuthority.empty)
                        | ArmOnline(job, value, pending, _), CaptureArmAuthority authority ->
                            job.Remote.Capture authority
                            ArmOnline(job, value, pending, authority)
                        | ArmOnline(job, value, pending, authority), NextArmCommand(id, reply) when id = job.Id ->
                            let command =
                                match pending with
                                | Some command -> command
                                | None when
                                    value.Phase = MovingArms
                                    && not (ArmAuthority.fresh (Stopwatch.GetTimestamp()) authority)
                                    ->
                                    job.Remote.Revoke()
                                    StopArmMovement
                                | None -> ArmStatus

                            // Bind Start inside the same mailbox turn as dispatch. A subsequent Stop
                            // revokes this exact grant, even before its control acknowledgement.
                            let command, grant =
                                if ArmWire.starts command then
                                    match job.Remote.TryBegin(value.Epoch, authority) with
                                    | Ok grant -> command, Some grant
                                    | Error reason ->
                                        inbox.Post(ArmFeedback(job.Id, value, Some reason))
                                        ArmStatus, None
                                else
                                    command, None

                            reply.Reply(Some(value, command, authority, grant))
                            ArmOnline(job, value, None, authority)
                        | _, NextArmCommand(_, reply) ->
                            reply.Reply None
                            state
                        | ArmIdle _, CloseArms reply ->
                            reply.Reply()
                            state
                        | ArmOpening job, CloseArms reply
                        | ArmOnline(job, _, _, _), CloseArms reply ->
                            job.Cancellation.Cancel()
                            ArmClosing(job, [ reply ])
                        | ArmClosing(job, waiters), CloseArms reply -> ArmClosing(job, reply :: waiters)
                        | ArmOpening job, ArmEnded(id, reason)
                        | ArmOnline(job, _, _, _), ArmEnded(id, reason) when id = job.Id ->
                            job.Cancellation.Dispose()
                            ArmIdle reason
                        | ArmClosing(job, waiters), ArmEnded(id, reason) when id = job.Id ->
                            job.Cancellation.Dispose()

                            for reply in waiters do
                                reply.Reply()

                            ArmIdle reason
                        | _ -> state
                    // UI telemetry is sampled at 10 Hz by the caller; reads never emit.
                    let current = snapshot next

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

            loop (ArmIdle "Connect to read arm positions; wheels and arms stay disarmed"))

    member _.Changed = changed.Publish
    member _.StatusChanged = statusChanged.Publish
    member _.PolicyReceived = policyReceived.Publish
    member _.Snapshot = agent.PostAndReply ReadArmSnapshot

    member _.Connect(access, simulation) =
        agent.PostAndReply(fun reply -> OpenArms(access, simulation, reply))

    member _.Submit command = agent.Post(QueueArmCommand command)

    /// Queue acceptance is distinct from robot acknowledgement; Stop always wins.
    member _.TrySubmitAsync command =
        agent.PostAndAsyncReply(fun reply -> TryQueueArmCommand(command, reply))

    member _.CaptureAuthority authority =
        agent.Post(CaptureArmAuthority authority)

    member _.SuspendMovement() = agent.Post RevokeArmMovementAuthority

    member _.Stop() =
        agent.Post(QueueArmCommand StopArmMovement)

    member _.DisconnectAsync() =
        agent.PostAndAsyncReply CloseArms |> Async.StartAsTask :> Task
