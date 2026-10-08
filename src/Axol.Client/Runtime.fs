namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Net.WebSockets
open System.Threading
open System.Threading.Tasks

module private Wire =
    let receive (socket: ClientWebSocket) token =
        task {
            use stream = new MemoryStream()
            let buffer = Array.zeroCreate<byte> 8192
            let mutable finished = false

            while not finished do
                let! frame = socket.ReceiveAsync(ArraySegment buffer, token)

                if frame.MessageType <> WebSocketMessageType.Text then
                    raise (IOException "Robot closed the connection or sent a non-text reply")

                stream.Write(buffer, 0, frame.Count)

                if stream.Length > 65536L then
                    raise (IOException "Robot reply exceeded 64 KiB")

                finished <- frame.EndOfMessage

            match Protocol.decode (stream.ToArray()) with
            | Ok reply -> return reply
            | Error error -> return raise (IOException $"Invalid robot reply: {error}")
        }

type private NavigationTransport =
    | NoNavigation
    | PrepareNavigationTransport of Guid * Guid
    | QueuedNavigation of NavigationStep
    | RunningNavigation of NavigationStep * int64

/// Owns one transport worker. Only fresh UI snapshots can renew a motion lease.
type ControllerRuntime() =
    let gate = obj ()
    let changed = Event<RuntimeSnapshot>()
    let mutable snapshot = RuntimeSnapshot.offline
    let mutable input = InputSnapshot.empty
    let mutable navigation = NoNavigation
    let mutable pendingStop = false
    let mutable pendingArm = false
    let mutable locallyStopped = true
    let mutable revision = 0L
    let mutable active: (Guid * CancellationTokenSource * ClientWebSocket) option = None
    let mutable worker: Task option = None

    let publish value = changed.Trigger value
    let current () = lock gate (fun () -> snapshot)

    let stop () =
        let value =
            lock gate (fun () ->
                navigation <- NoNavigation
                pendingStop <- true
                pendingArm <- false
                locallyStopped <- true
                revision <- revision + 1L

                input <-
                    { input with
                        Keys = Set.empty
                        CanDrive = false }

                snapshot <-
                    { snapshot with
                        Robot =
                            snapshot.Robot
                            |> Option.map (fun robot ->
                                { robot with
                                    Armed = false
                                    Requested = JellyMotion.zero }) }

                snapshot)

        publish value

    let run identity (socket: ClientWebSocket) (cancellation: CancellationTokenSource) endpoint expectedSimulation =
        task {
            let mutable lastError = None

            try
                use connectBudget =
                    CancellationTokenSource.CreateLinkedTokenSource(cancellation.Token)

                connectBudget.CancelAfter(TimeSpan.FromSeconds 5.0)
                do! socket.ConnectAsync(endpoint, connectBudget.Token)
                let! hello = Wire.receive socket connectBudget.Token

                if hello.Kind <> "hello" || not hello.Accepted then
                    raise (IOException "Robot rejected controller ownership")

                if
                    expectedSimulation
                    |> Option.exists (fun expected -> expected <> hello.Status.Simulation)
                then
                    raise (
                        IOException
                            "The adapter mode does not match this app session. Real robot mode cannot connect to a simulator."
                    )

                let mutable server = hello.Status
                let mutable sequence = 0L

                let update reply capturedRevision =
                    let value =
                        lock gate (fun () ->
                            match active with
                            | Some(owner, _, _) when owner = identity ->
                                if reply.Status.Armed && capturedRevision <> revision then
                                    locallyStopped <- true

                                let robot =
                                    if locallyStopped then
                                        { reply.Status with
                                            Armed = false
                                            Requested = JellyMotion.zero }
                                    else
                                        reply.Status

                                snapshot <-
                                    { Connection = ConnectionState.Connected
                                      Robot = Some robot
                                      Error = reply.Error }

                                Some snapshot
                            | _ -> None)

                    value |> Option.iter publish

                update hello revision

                while not cancellation.IsCancellationRequested do
                    let command, capturedRevision =
                        lock gate (fun () ->
                            let fresh = InputSnapshot.isFresh (Stopwatch.GetTimestamp()) input

                            let command =
                                if pendingStop || (server.Armed && (not fresh || not input.CanDrive)) then
                                    pendingStop <- false
                                    pendingArm <- false
                                    navigation <- NoNavigation
                                    locallyStopped <- true
                                    ControlCommand.Stop
                                elif navigation <> NoNavigation then
                                    match navigation with
                                    | PrepareNavigationTransport(generation, pose) ->
                                        navigation <- NoNavigation
                                        ControlCommand.NavigationPrepare(generation, pose)
                                    | QueuedNavigation step when
                                        fresh
                                        && input.CanDrive
                                        && step.BaseGeneration = server.Generation
                                        && step.BaseEpoch = server.Epoch
                                        && Stopwatch.GetElapsedTime(step.ObservedAt).TotalSeconds <= 5.
                                        ->
                                        navigation <- RunningNavigation(step, Stopwatch.GetTimestamp())
                                        locallyStopped <- false
                                        ControlCommand.NavigationStart(step, input)
                                    | RunningNavigation(_, _) when not server.Armed ->
                                        navigation <- NoNavigation
                                        locallyStopped <- true
                                        ControlCommand.Status
                                    | RunningNavigation(step, started) when
                                        fresh
                                        && input.CanDrive
                                        && server.Armed
                                        && Stopwatch.GetElapsedTime(started).TotalMilliseconds < 500.
                                        ->
                                        ControlCommand.NavigationPulse(step.ProposalId, input)
                                    | RunningNavigation(step, _) ->
                                        navigation <- NoNavigation
                                        locallyStopped <- true
                                        ControlCommand.NavigationFinish step.ProposalId
                                    | _ ->
                                        navigation <- NoNavigation
                                        locallyStopped <- true
                                        ControlCommand.Stop
                                elif pendingArm then
                                    pendingArm <- false

                                    if fresh && input.CanDrive && InputSnapshot.isNeutral input then
                                        locallyStopped <- false
                                        ControlCommand.Arm
                                    else
                                        locallyStopped <- true
                                        ControlCommand.Stop
                                elif fresh && input.CanDrive then
                                    ControlCommand.Sample(
                                        if locallyStopped then
                                            { input with Keys = Set.empty }
                                        else
                                            input
                                    )
                                else
                                    ControlCommand.Status

                            command, revision)

                    sequence <- sequence + 1L
                    let payload = Protocol.encode server sequence command
                    use budget = CancellationTokenSource.CreateLinkedTokenSource(cancellation.Token)

                    let timeout =
                        if
                            command = ControlCommand.Arm
                            || (match command with
                                | ControlCommand.NavigationPrepare _ -> true
                                | _ -> false)
                        then
                            TimeSpan.FromSeconds 10.0
                        elif not server.Armed then
                            // A stationary reply can be delayed by SDK startup or arm enable.
                            // This transport deadline never renews the robot's 150 ms motion lease.
                            TimeSpan.FromSeconds 3.0
                        else
                            TimeSpan.FromSeconds 1.0

                    budget.CancelAfter timeout

                    let! reply =
                        task {
                            try
                                do!
                                    socket.SendAsync(
                                        ArraySegment payload,
                                        WebSocketMessageType.Text,
                                        true,
                                        budget.Token
                                    )

                                return! Wire.receive socket budget.Token
                            with :? OperationCanceledException when not cancellation.IsCancellationRequested ->
                                return
                                    raise (
                                        TimeoutException
                                            $"Base acknowledgement timed out after {timeout.TotalMilliseconds:F0} ms for {command} (armed={server.Armed})."
                                    )
                        }

                    if
                        reply.Kind <> "ack"
                        || reply.Sequence <> sequence
                        || reply.Status.Generation <> server.Generation
                    then
                        raise (IOException "Uncorrelated robot acknowledgement")

                    server <- reply.Status

                    if not reply.Accepted || not server.Armed then
                        lock gate (fun () -> locallyStopped <- true)

                    update reply capturedRevision
                    do! Task.Delay(20, cancellation.Token)
            with
            | :? OperationCanceledException when cancellation.IsCancellationRequested -> ()
            | :? OperationCanceledException ->
                lastError <- Some "Connection ended: the robot connection or reply timed out. Rearm after reconnecting."
            | error -> lastError <- Some $"Connection ended: {error.Message}. Rearm after reconnecting."

            socket.Abort()
            socket.Dispose()

            let value =
                lock gate (fun () ->
                    match active with
                    | Some(owner, _, _) when owner = identity ->
                        active <- None
                        worker <- None
                        pendingArm <- false
                        pendingStop <- false
                        locallyStopped <- true
                        input <- InputSnapshot.empty
                        navigation <- NoNavigation

                        snapshot <-
                            { RuntimeSnapshot.offline with
                                Error = lastError }

                        Some snapshot
                    | _ -> None)

            value |> Option.iter publish
        }

    member _.Changed = changed.Publish
    member _.Snapshot = current ()

    member _.SubmitInput(value: InputSnapshot) =
        let mustStop =
            lock gate (fun () ->
                let wasAllowed = input.CanDrive
                input <- value
                wasAllowed && not value.CanDrive)

        if mustStop then
            stop ()

    member _.Arm() : Result<unit, string> =
        lock gate (fun () ->
            match snapshot.Connection, snapshot.Robot with
            | ConnectionState.Connected, Some robot when
                robot.Fault.IsNone && not robot.Armed && not pendingStop && not pendingArm
                ->
                if
                    InputSnapshot.isFresh (Stopwatch.GetTimestamp()) input
                    && input.CanDrive
                    && InputSnapshot.isNeutral input
                then
                    pendingStop <- false
                    pendingArm <- true
                    revision <- revision + 1L
                    Ok()
                else
                    Error "Release all keys and focus the controller before arming."
            | _ -> Error "Connect to a fault-free, disarmed robot first.")

    member _.PrepareNavigation(armGeneration, poseId) =
        lock gate (fun () ->
            match snapshot.Connection, snapshot.Robot with
            | ConnectionState.Connected, Some robot when
                not robot.Armed
                && robot.Fault.IsNone
                && navigation = NoNavigation
                && not pendingStop
                ->
                navigation <- PrepareNavigationTransport(armGeneration, poseId)
                Ok()
            | _ -> Error "Stop the base and wait before preparing navigation wheels")

    member _.StartNavigation(step: NavigationStep) =
        lock gate (fun () ->
            match snapshot.Connection, snapshot.Robot with
            | ConnectionState.Connected, Some robot when
                not robot.Armed
                && robot.Fault.IsNone
                && not pendingStop
                && not pendingArm
                && navigation = NoNavigation
                ->
                if
                    step.BaseGeneration = robot.Generation
                    && step.BaseEpoch = robot.Epoch
                    && input.CanDrive
                    && InputSnapshot.isFresh (Stopwatch.GetTimestamp()) input
                    && InputSnapshot.isNeutral input
                    && Stopwatch.GetElapsedTime(step.ObservedAt).TotalSeconds <= 5.
                then
                    navigation <- QueuedNavigation step
                    revision <- revision + 1L
                    Ok()
                else
                    Error "Focus the app, release keys and review a fresh navigation observation"
            | _ -> Error "Navigation requires a stopped, fault-free robot and no pending command")

    member _.Stop() = stop ()

    member _.Connect(endpoint: Uri, ?expectedSimulation: bool) : Result<unit, string> =
        if endpoint.Scheme <> "ws" || not endpoint.IsLoopback then
            Error "Use a loopback ws:// endpoint through the SSH tunnel."
        else
            let result =
                lock gate (fun () ->
                    if active.IsSome then
                        Error "A connection is already active."
                    else
                        let identity = Guid.NewGuid()
                        let cancellation = new CancellationTokenSource()
                        let socket = new ClientWebSocket()
                        socket.Options.KeepAliveInterval <- TimeSpan.FromSeconds 5.0
                        active <- Some(identity, cancellation, socket)
                        input <- InputSnapshot.empty
                        locallyStopped <- true
                        pendingArm <- false
                        pendingStop <- false

                        snapshot <-
                            { RuntimeSnapshot.offline with
                                Connection = ConnectionState.Connecting }

                        let task =
                            Task.Run(fun () -> run identity socket cancellation endpoint expectedSimulation :> Task)

                        worker <- Some task
                        Ok snapshot)

            match result with
            | Ok value ->
                publish value
                Ok()
            | Error error -> Error error

    member _.DisconnectAsync() =
        task {
            stop ()
            let session = lock gate (fun () -> active, worker)
            do! Task.Delay 180

            match session with
            | Some(_, cancellation, socket), work ->
                cancellation.Cancel()
                socket.Abort()

                match work with
                | Some task -> do! task
                | None -> ()

                cancellation.Dispose()
            | _ -> ()
        }

    interface IDisposable with
        member _.Dispose() =
            lock gate (fun () ->
                active
                |> Option.iter (fun (_, cancellation, socket) ->
                    cancellation.Cancel()
                    socket.Abort()))
