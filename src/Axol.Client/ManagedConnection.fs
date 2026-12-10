namespace Axol.Client

open System
open System.Threading
open System.Threading.Tasks

type SessionStage =
    | Offline
    | Starting
    | Ready
    | Stopping

type SessionFeedback =
    { Message: string
      Error: string option
      HostKey: HostKeyChallenge option }

/// Each case contains only data meaningful for that connection state.
type SessionSnapshot =
    | Disconnected of SessionFeedback
    | Connecting of progress: string
    | Connected of CameraAccess option
    | Disconnecting of progress: string

    member this.Stage =
        match this with
        | Disconnected _ -> Offline
        | Connecting _ -> Starting
        | Connected _ -> Ready
        | Disconnecting _ -> Stopping

    member this.Progress =
        match this with
        | Disconnected feedback -> feedback.Message
        | Connecting text
        | Disconnecting text -> text
        | Connected _ -> "Robot session active. Disconnect restores Axol’s previous service."

    member this.Error =
        match this with
        | Disconnected feedback -> feedback.Error
        | _ -> None

    member this.HostKey =
        match this with
        | Disconnected feedback -> feedback.HostKey
        | _ -> None

module SessionSnapshot =
    let feedback message error hostKey =
        { Message = message
          Error = error
          HostKey = hostKey }

    let offline = Disconnected(feedback "Enter your Axol login in Settings." None None)

type private SessionOperation =
    { Id: Guid
      Cancellation: CancellationTokenSource
      Mode: RobotConnectionMode
      RemoteTimeout: RemoteLinkTimeout
      SimulationEndpoint: Uri option
      Remote: IRobotSession option }

type private LifecycleState =
    | Idle of SessionFeedback
    | Opening of SessionOperation * progress: string
    | Online of SessionOperation
    | Cancelling of SessionOperation * AsyncReplyChannel<unit> list
    | Closing of SessionOperation * progress: string * AsyncReplyChannel<unit> list

type private ConnectionMessage =
    | BeginConnect of ConnectionSettings * LoginSecrets * RobotConnectionMode * AsyncReplyChannel<Result<unit, string>>
    | Progress of Guid * string
    | StartupFinished of Guid * Result<unit, SessionFeedback>
    | BeginDisconnect of AsyncReplyChannel<unit>
    | ShutdownFinished of Guid * SessionFeedback
    | TransportEnded of Guid option * string option
    | ReadSnapshot of AsyncReplyChannel<SessionSnapshot>
    | ReadArmAccess of AsyncReplyChannel<(ArmAccess * RemoteLinkTimeout) option>
    | ReadMode of AsyncReplyChannel<RobotConnectionMode>

module private ConnectionLifecycle =
    let snapshot =
        function
        | Idle feedback -> Disconnected feedback
        | Opening(_, progress) -> Connecting progress
        | Online operation ->
            let access =
                operation.Remote
                |> Option.bind (function
                    | :? ICameraSession as camera -> camera.CameraAccess
                    | _ -> None)
                |> Option.orElseWith (fun () ->
                    operation.SimulationEndpoint
                    |> Option.bind (fun uri ->
                        if uri.Port = 65535 then
                            None
                        else
                            Some
                                { Endpoint = Uri $"ws://127.0.0.1:{uri.Port + 1}/video"
                                  Token = "simulation" }))

            Connected access
        | Cancelling _ -> Disconnecting "Cancelling startup and restoring the previous service…"
        | Closing(_, progress, _) -> Disconnecting progress

    let feedback mode (error: string option) =
        let message =
            if error.IsSome then
                "Disconnected. Check the reported error before reconnecting."
            elif mode = SimulatedRobot then
                "Disconnected from the local simulator."
            else
                "Disconnected. Previous service restored if it was running."

        SessionSnapshot.feedback message error None

    // Keep this guard out of the resumable task continuation: the pinned F#
    // toolchain emits invalid IL for the inline conditional/raise in Debug builds.
    let requireConnected (snapshot: RuntimeSnapshot) =
        if snapshot.Connection <> ConnectionState.Connected then
            let message = snapshot.Error |> Option.defaultValue "Robot handshake failed."
            raise (InvalidOperationException message)

    let cleanup (runtime: ControllerRuntime) operation =
        task {
            runtime.Stop()

            let! transportError =
                task {
                    try
                        do! runtime.DisconnectAsync()
                        return None
                    with error ->
                        return Some error
                }

            match operation.Remote with
            | Some remote -> do! remote.StopAsync()
            | None -> ()

            match transportError with
            | Some error -> return raise error
            | None -> ()
        }

/// Typed messages serialize an immutable DU lifecycle. Resources remain in transport boundaries.
type ManagedConnection
    (
        runtime: ControllerRuntime,
        factory: ConnectionSettings -> LoginSecrets -> (string -> unit) -> IRobotSession,
        simulation: Uri option,
        ?simulationFactory: ConnectionSettings -> IRobotSession
    ) =
    let changed = Event<SessionSnapshot>()

    let agent =
        MailboxProcessor.Start(fun inbox ->
            let effect work =
                Task.Run(Func<Task>(fun () -> work () :> Task)) |> ignore

            let start operation =
                effect (fun () ->
                    task {
                        let! result =
                            task {
                                try
                                    let! endpoint =
                                        match operation.Remote, operation.SimulationEndpoint with
                                        | Some remote, _ -> remote.StartAsync operation.Cancellation.Token
                                        | None, Some uri -> Task.FromResult uri
                                        | _ -> raise (InvalidOperationException "Missing robot transport.")

                                    operation.Cancellation.Token.ThrowIfCancellationRequested()

                                    match
                                        runtime.Connect(
                                            endpoint,
                                            expectedSimulation = operation.Mode.IsSimulation,
                                            remoteTimeoutMilliseconds =
                                                RemoteLinkTimeout.milliseconds operation.RemoteTimeout
                                        )
                                    with
                                    | Error error -> raise (InvalidOperationException error)
                                    | Ok() -> ()

                                    use budget =
                                        CancellationTokenSource.CreateLinkedTokenSource operation.Cancellation.Token

                                    budget.CancelAfter ConnectionBudgets.handshake

                                    while runtime.Snapshot.Connection = ConnectionState.Connecting do
                                        do! Task.Delay(20, budget.Token)

                                    ConnectionLifecycle.requireConnected runtime.Snapshot
                                    operation.Cancellation.Token.ThrowIfCancellationRequested()
                                    return Ok()
                                with error ->
                                    let failure =
                                        match error with
                                        | HostKeyApprovalRequired host ->
                                            SessionSnapshot.feedback
                                                "Verify the SSH host fingerprint in Settings."
                                                (Some "SSH host approval required.")
                                                (Some host)
                                        | :? OperationCanceledException ->
                                            ConnectionLifecycle.feedback
                                                operation.Mode
                                                (Some "Connection cancelled or startup timed out.")
                                        | _ -> ConnectionLifecycle.feedback operation.Mode (Some error.Message)

                                    try
                                        do! ConnectionLifecycle.cleanup runtime operation
                                        return Error failure
                                    with cleanupError ->
                                        return
                                            Error
                                                { failure with
                                                    Error = Some cleanupError.Message }
                            }

                        inbox.Post(StartupFinished(operation.Id, result))
                    })

            let close operation existingError =
                effect (fun () ->
                    task {
                        let! error =
                            task {
                                try
                                    do! ConnectionLifecycle.cleanup runtime operation
                                    return existingError
                                with failure ->
                                    return Some failure.Message
                            }

                        inbox.Post(ShutdownFinished(operation.Id, ConnectionLifecycle.feedback operation.Mode error))
                    })

            let watch operation =
                operation.Remote
                |> Option.iter (fun remote ->
                    effect (fun () ->
                        task {
                            let! error =
                                task {
                                    try
                                        do! remote.Completion
                                        return Some "Remote robot session ended."
                                    with failure ->
                                        return Some failure.Message
                                }

                            inbox.Post(TransportEnded(Some operation.Id, error))
                        }))

            let finish operation waiters feedback =
                operation.Cancellation.Dispose()

                for reply: AsyncReplyChannel<unit> in waiters do
                    reply.Reply()

                Idle feedback

            let rec loop state =
                async {
                    let! message = inbox.Receive()
                    let previous = ConnectionLifecycle.snapshot state

                    let next =
                        match state, message with
                        | _, ReadSnapshot reply ->
                            reply.Reply(ConnectionLifecycle.snapshot state)
                            state
                        | _, ReadMode reply ->
                            let mode =
                                match state with
                                | Idle _ -> if simulation.IsSome then SimulatedRobot else RealRobot
                                | Opening(operation, _)
                                | Online operation
                                | Cancelling(operation, _)
                                | Closing(operation, _, _) -> operation.Mode

                            reply.Reply mode
                            state
                        | Online operation, ReadArmAccess reply ->
                            let access =
                                operation.Remote
                                |> Option.bind (function
                                    | :? IArmSession as arms -> arms.ArmAccess
                                    | _ -> None)
                                |> Option.orElseWith (fun () ->
                                    operation.SimulationEndpoint
                                    |> Option.bind (fun uri ->
                                        if uri.Port > 65533 then
                                            None
                                        else
                                            Some
                                                { Endpoint = Uri $"ws://127.0.0.1:{uri.Port + 2}/arms"
                                                  TaskEndpoint = Uri $"ws://127.0.0.1:{uri.Port + 2}/task-plan"
                                                  Token = "simulation" }))

                            reply.Reply(access |> Option.map (fun arm -> arm, operation.RemoteTimeout))
                            state
                        | _, ReadArmAccess reply ->
                            reply.Reply None
                            state
                        | Idle _, BeginConnect(settings, secrets, mode, reply) ->
                            try
                                let remoteTimeout = RemoteLinkTimeout.require settings.RemoteTimeoutMilliseconds
                                let id = Guid.NewGuid()

                                let remote, endpoint =
                                    match mode, simulation, simulationFactory with
                                    | SimulatedRobot, Some uri, _ -> None, Some uri
                                    | SimulatedRobot, None, Some create -> Some(create settings), None
                                    | SimulatedRobot, None, None -> failwith "No local simulator configured."
                                    | RealRobot, _, _ ->
                                        Some(factory settings secrets (fun text -> inbox.Post(Progress(id, text)))),
                                        None

                                let operation =
                                    { Id = id
                                      Cancellation =
                                        new CancellationTokenSource(
                                            if mode.IsSimulation then
                                                TimeSpan.FromSeconds 60.0
                                            else
                                                ConnectionBudgets.overall
                                        )
                                      Mode = mode
                                      RemoteTimeout = remoteTimeout
                                      SimulationEndpoint = endpoint
                                      Remote = remote }

                                start operation
                                reply.Reply(Ok())
                                Opening(operation, "Connecting…")
                            with error ->
                                reply.Reply(Error error.Message)
                                state
                        | _, BeginConnect(_, _, _, reply) ->
                            reply.Reply(Error "A connection is already starting or active.")
                            state
                        | Opening(operation, _), Progress(id, text) when id = operation.Id -> Opening(operation, text)
                        | Closing(operation, _, waiters), Progress(id, text) when id = operation.Id ->
                            Closing(operation, text, waiters)
                        | Opening(operation, _), StartupFinished(id, Ok()) when id = operation.Id ->
                            watch operation
                            Online operation
                        | Opening(operation, _), StartupFinished(id, Error feedback) when id = operation.Id ->
                            finish operation [] feedback
                        | Cancelling(operation, waiters), StartupFinished(id, Error feedback) when id = operation.Id ->
                            finish operation waiters feedback
                        | Cancelling(operation, waiters), StartupFinished(id, Ok()) when id = operation.Id ->
                            close operation None
                            Closing(operation, "Stopping…", waiters)
                        | Idle _, BeginDisconnect reply ->
                            reply.Reply()
                            state
                        | Opening(operation, _), BeginDisconnect reply ->
                            runtime.Stop()
                            operation.Cancellation.Cancel()
                            Cancelling(operation, [ reply ])
                        | Online operation, BeginDisconnect reply ->
                            runtime.Stop()
                            close operation None
                            Closing(operation, "Stopping the adapter…", [ reply ])
                        | Cancelling(operation, waiters), BeginDisconnect reply ->
                            Cancelling(operation, reply :: waiters)
                        | Closing(operation, progress, waiters), BeginDisconnect reply ->
                            Closing(operation, progress, reply :: waiters)
                        | Online operation, TransportEnded(id, error) when id.IsNone || id = Some operation.Id ->
                            runtime.Stop()
                            close operation error
                            Closing(operation, "Connection lost; ending the robot session…", [])
                        | Closing(operation, _, waiters), ShutdownFinished(id, feedback) when id = operation.Id ->
                            finish operation waiters feedback
                        | _ -> state

                    let snapshot = ConnectionLifecycle.snapshot next

                    // Status reads and ignored messages must not feed new UI effects back into this mailbox.
                    if snapshot <> previous then
                        changed.Trigger snapshot

                    return! loop next
                }

            loop (Idle(SessionSnapshot.feedback "Enter your Axol login in Settings." None None)))

    do
        runtime.Changed.Add(fun snapshot ->
            if snapshot.Connection = ConnectionState.Offline then
                agent.Post(TransportEnded(None, snapshot.Error)))

    member _.Changed = changed.Publish
    member _.Snapshot = agent.PostAndReply ReadSnapshot
    member _.Mode = agent.PostAndReply ReadMode
    member this.Simulation = this.Mode.IsSimulation
    member _.ArmAccessAndTimeout = agent.PostAndReply ReadArmAccess
    member this.ArmAccess = this.ArmAccessAndTimeout |> Option.map fst

    member _.Connect(settings, secrets, ?mode) =
        let selected =
            defaultArg mode (if simulation.IsSome then SimulatedRobot else RealRobot)

        agent.PostAndReply(fun reply -> BeginConnect(settings, secrets, selected, reply))

    member _.DisconnectAsync() =
        agent.PostAndAsyncReply BeginDisconnect |> Async.StartAsTask :> Task
