namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Net.WebSockets
open System.Threading
open System.Threading.Tasks
open System.Threading.Channels

module private Wire =
    let receive (socket: Axol.LiveKit.SessionSocket) token =
        task {
            use stream = new MemoryStream()
            let buffer = Array.zeroCreate<byte> 8192
            let mutable finished = false

            while not finished do
                let! frame = socket.ReceiveAsync(ArraySegment buffer, token)

                if frame.MessageType <> WebSocketMessageType.Text then
                    raise (IOException "Robot closed the connection or sent a non-text reply")

                stream.Write(buffer, 0, frame.Count)

                if stream.Length > int64 Axol.LiveKit.ControlWindow.MaximumReplyBytes then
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

type private PendingControlRequest =
    { Command: ControlCommand
      Sequence: int64
      Revision: int64
      SentAt: int64
      Timeout: TimeSpan
      WasArmed: bool
      Completion: TaskCompletionSource<unit> }

type private RobotClockObservation = { RobotTime: float; ReceivedAt: int64 }

module private WheelInputClock =
    let observe now robotTime previous =
        { RobotTime = robotTime
          ReceivedAt = now }
        :: (previous
            |> List.filter (fun value -> Stopwatch.GetElapsedTime(value.ReceivedAt, now).TotalSeconds < 5.)
            |> List.truncate 255)

    let deadline timeout now capturedAt observations =
        // A reply's timestamp is a lower bound on robot time at local receipt.
        // Retain recent observations so a delayed reply cannot move that bound back.
        // The 5 ms reserve covers clock-rate error within the five-second window.
        observations
        |> List.filter (fun value -> Stopwatch.GetElapsedTime(value.ReceivedAt, now).TotalSeconds < 5.)
        |> List.map (fun value ->
            value.RobotTime
            + Stopwatch.GetElapsedTime(value.ReceivedAt, capturedAt).TotalSeconds
            + RemoteLinkTimeout.seconds timeout
            - 0.005)
        |> function
            | [] -> raise (IOException "Robot clock feedback expired; wheel input stopped.")
            | values -> List.max values

type private WheelTimingEvent =
    | CapturedInput of observed: int64 * captured: int64 * active: bool * neutral: bool
    | SentCommand of observed: int64 * sequence: int64 * command: ControlCommand * captured: int64
    | ReceivedReply of observed: int64 * reply: RobotReply

type private WheelStopRequest =
    | ExplicitWheelStop
    | DrivingInputSuspended

module internal LiftDiagnostics =
    let private fileGate = obj ()

    let append wheelLog (robot: RobotStatus) (attempt: LiftAttempt) =
        lock fileGate (fun () ->
            let directory = FileInfo(wheelLog).DirectoryName |> Option.ofObj |> Option.get
            Directory.CreateDirectory directory |> ignore
            let file = Path.Combine(directory, "lift-history.jsonl")
            let info = FileInfo file

            if info.Exists && info.Length >= 65536L then
                File.Move(file, file + ".1", true)

            let line =
                System.Text.Json.JsonSerializer.Serialize
                    {| at = DateTimeOffset.UtcNow
                       simulation = robot.Simulation
                       session = robot.Generation
                       token = attempt.Token
                       summary = attempt.Summary |}

            File.AppendAllText(file, line + Environment.NewLine))

/// Owns a bounded input sender and one correlated acknowledgement reader.
type ControllerRuntime(?diagnosticPath: string) =
    let gate = obj ()
    let changed = Event<RuntimeSnapshot>()
    let timing = Collections.Generic.Queue<WheelTimingEvent>(512)
    let mutable failureRecorded = false

    let recordTiming value =
        if diagnosticPath.IsSome then
            lock gate (fun () ->
                if timing.Count = 512 then
                    timing.Dequeue() |> ignore

                timing.Enqueue value)

    let recordFailure message =
        let entries =
            lock gate (fun () ->
                if diagnosticPath.IsSome && not failureRecorded then
                    failureRecorded <- true
                    Some(timing.ToArray())
                else
                    None)

        match diagnosticPath, entries with
        | Some path, Some values ->
            let format =
                function
                | CapturedInput(observed, captured, active, neutral) ->
                    $"INPUT local={observed} captured={captured} active={active} neutral={neutral}"
                | SentCommand(observed, sequence, command, captured) ->
                    $"SEND local={observed} sequence={sequence} captured={captured} command={command}"
                | ReceivedReply(observed, reply) ->
                    $"REPLY local={observed} sequence={reply.Sequence} robotTime={reply.ServerTime} epoch={reply.Status.Epoch} armed={reply.Status.Armed} reason={reply.Status.Reason} error={reply.Error}"

            try
                Path.GetDirectoryName path
                |> Option.ofObj
                |> Option.iter (fun directory -> Directory.CreateDirectory directory |> ignore)

                File.WriteAllLines(
                    path,
                    Array.append [| $"StopwatchFrequency={Stopwatch.Frequency}"; message |] (values |> Array.map format)
                )
            with _ ->
                () // Diagnostics cannot affect control or fault handling.
        | _ -> ()

    let mutable snapshot = RuntimeSnapshot.offline
    let mutable input = InputSnapshot.empty
    let mutable navigation = NoNavigation
    let mutable operatorSupported = false
    let mutable operatorHold: HeldPoseBinding option = None
    let mutable liftMode: HeldPoseBinding option = None
    let mutable pendingLift = false
    let mutable liftInput: (Guid * InputSnapshot) option = None
    let mutable liftKeySent = false
    let mutable pendingOperator: HeldPoseBinding option = None
    let mutable operatorNeutral = false
    let mutable positioning: PositioningBinding option = None
    let mutable pendingPositioning: PositioningBinding option = None
    let mutable parking: TaskCompletionSource<Result<RobotStatus, string>> option = None
    let mutable parkingEpoch: int64 option = None
    let mutable pendingStop = false
    let mutable pendingArm = false
    let mutable locallyStopped = true
    let mutable revision = 0L

    let mutable active: (Guid * CancellationTokenSource * Axol.LiveKit.SessionSocket) option =
        None

    let mutable worker: Task option = None

    let publish value = changed.Trigger value
    let current () = lock gate (fun () -> snapshot)

    let stopWith request =
        let value =
            lock gate (fun () ->
                // Focus loss must revoke pending/in-flight drive authority, but
                // an already-disarmed base has no lease to revoke. Sending a
                // redundant Stop would change the epoch of a reviewed arm plan.
                let revoke =
                    request = ExplicitWheelStop
                    || pendingArm
                    || liftMode.IsSome
                    || not locallyStopped
                    || navigation <> NoNavigation
                    || positioning.IsSome
                    || pendingPositioning.IsSome
                    || (snapshot.Robot |> Option.exists _.Armed)

                navigation <- NoNavigation
                positioning <- None
                operatorHold <- None
                pendingOperator <- None
                operatorNeutral <- false
                pendingPositioning <- None
                liftMode <- None
                liftInput <- None
                liftKeySent <- false
                pendingLift <- false
                pendingStop <- pendingStop || revoke
                pendingArm <- false
                locallyStopped <- true

                if revoke then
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

    let stop () = stopWith ExplicitWheelStop

    let run
        identity
        (socket: Axol.LiveKit.SessionSocket)
        (cancellation: CancellationTokenSource)
        endpoint
        expectedSimulation
        remoteTimeout
        =
        task {
            let mutable lastError = None
            let mutable receiving: Task option = None

            use receiveCancellation =
                CancellationTokenSource.CreateLinkedTokenSource(cancellation.Token)

            let requests =
                Channel.CreateBounded<PendingControlRequest>(RemoteLinkTimeout.outstandingCapacity remoteTimeout)

            let timedOut request =
                TimeoutException
                    $"Base acknowledgement timed out after {request.Timeout.TotalMilliseconds:F0} ms for {request.Command} (armed={request.WasArmed})."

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

                match hello.RemoteTimeout with
                | Some actual when actual = remoteTimeout -> ()
                | None when remoteTimeout = RemoteLinkTimeout.defaults -> ()
                | _ ->
                    raise (
                        IOException
                            "Adapter remote link timeout does not match Settings. Reconnect with the matching adapter."
                    )

                let robotTime =
                    hello.ServerTime
                    |> Option.defaultWith (fun () ->
                        raise (IOException "Robot adapter lacks timed wheel input. Reconnect to update it."))

                let mutable clock = WheelInputClock.observe (Stopwatch.GetTimestamp()) robotTime []
                let mutable server = hello.Status
                let mutable sequence = 0L

                let update reply capturedRevision stopped =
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

                                if stopped && parking.IsSome then
                                    parkingEpoch <- Some reply.Status.Epoch

                                match parking, parkingEpoch with
                                | Some waiter, Some epoch when reply.Status.Epoch >= epoch ->
                                    if reply.Error.IsSome || reply.Status.Fault.IsSome then
                                        waiter.TrySetResult(
                                            Error(
                                                reply.Error
                                                |> Option.orElse reply.Status.Fault
                                                |> Option.defaultValue "Parking failed"
                                            )
                                        )
                                        |> ignore

                                        parking <- None
                                    elif
                                        not reply.Status.Armed
                                        && JellyMotion.isZero reply.Status.Requested
                                        && (not reply.Status.Enabled || reply.Status.Parked)
                                    then
                                        waiter.TrySetResult(Ok reply.Status) |> ignore
                                        parking <- None
                                | _ -> ()

                                snapshot <-
                                    { Connection = ConnectionState.Connected
                                      Robot = Some robot
                                      Error = reply.Error }

                                Some snapshot
                            | _ -> None)

                    value |> Option.iter publish

                lock gate (fun () -> operatorSupported <- hello.OperatorModesVersion = Some 1)
                update hello revision false

                let receiveReplies =
                    task {
                        let mutable currentRequest = None
                        let mutable loggedLift: Guid option = None

                        try
                            while not receiveCancellation.IsCancellationRequested do
                                let! request = requests.Reader.ReadAsync(receiveCancellation.Token)
                                currentRequest <- Some request

                                use budget =
                                    CancellationTokenSource.CreateLinkedTokenSource(receiveCancellation.Token)

                                let remaining = request.Timeout - Stopwatch.GetElapsedTime request.SentAt

                                if remaining <= TimeSpan.Zero then
                                    raise (timedOut request)

                                budget.CancelAfter remaining

                                let! reply =
                                    task {
                                        try
                                            return! Wire.receive socket budget.Token
                                        with :? OperationCanceledException when
                                            not receiveCancellation.IsCancellationRequested ->
                                            return raise (timedOut request)
                                    }

                                if
                                    reply.Kind <> "ack"
                                    || reply.Sequence <> request.Sequence
                                    || reply.Status.Generation <> hello.Status.Generation
                                then
                                    raise (IOException "Uncorrelated robot acknowledgement")

                                let observedAt = Stopwatch.GetTimestamp()
                                recordTiming (ReceivedReply(observedAt, reply))

                                match diagnosticPath, reply.Status.Lift |> Option.bind _.LastAttempt with
                                | Some path, Some attempt when loggedLift <> Some attempt.Token ->
                                    loggedLift <- Some attempt.Token

                                    Task.Run(fun () ->
                                        try
                                            LiftDiagnostics.append path reply.Status attempt
                                        with _ ->
                                            ())
                                    |> ignore
                                | _ -> ()

                                let observedTime =
                                    reply.ServerTime
                                    |> Option.defaultWith (fun () ->
                                        raise (IOException "Robot clock feedback missing; wheel input stopped."))

                                lock gate (fun () ->
                                    server <- reply.Status
                                    clock <- WheelInputClock.observe observedAt observedTime clock

                                    if not reply.Accepted || not server.Armed then
                                        locallyStopped <- true)

                                if not reply.Accepted then
                                    recordFailure (defaultArg reply.Error "Command rejected")

                                update reply request.Revision (request.Command = ControlCommand.Stop)
                                request.Completion.TrySetResult() |> ignore
                                currentRequest <- None
                        with error ->
                            currentRequest
                            |> Option.iter (fun request -> request.Completion.TrySetException error |> ignore)

                            requests.Writer.TryComplete error |> ignore
                            let mutable abandoned = Unchecked.defaultof<PendingControlRequest>

                            while requests.Reader.TryRead(&abandoned) do
                                abandoned.Completion.TrySetException error |> ignore

                            return raise error
                    }

                receiving <- Some receiveReplies

                let mutable outstanding: Task<unit> list = []

                let discardCompleted () =
                    outstanding <-
                        outstanding
                        |> List.filter (fun completion ->
                            if completion.IsCompleted then
                                completion.GetAwaiter().GetResult()
                                false
                            else
                                true)

                while not cancellation.IsCancellationRequested do
                    let cycleStarted = Stopwatch.GetTimestamp()
                    discardCompleted ()

                    let mutable waitingForSlot = true

                    while waitingForSlot do
                        discardCompleted ()
                        let stopPending = lock gate (fun () -> pendingStop)
                        // Reserve the final slot for Stop, including while an
                        // acknowledgement stall keeps the input window full.
                        if outstanding.Length >= Axol.LiveKit.ControlWindow.Capacity - 1 && not stopPending then
                            let! _ = Task.WhenAny(outstanding.Head :> Task, Task.Delay(20, cancellation.Token))
                            ()
                        else
                            waitingForSlot <- false

                    let pipeline, stopPending =
                        lock gate (fun () ->
                            server.Armed
                            && not locallyStopped
                            && navigation = NoNavigation
                            && not pendingArm,
                            pendingStop)

                    // Arm/navigation transactions wait for prior acknowledgements.
                    // Stop can be sent immediately behind bounded input already in flight.
                    if not pipeline && not stopPending && not outstanding.IsEmpty then
                        let! _ = Task.WhenAll outstanding
                        discardCompleted ()

                    let command, capturedRevision, status, observations =
                        lock gate (fun () ->
                            let fresh = InputSnapshot.isFresh (Stopwatch.GetTimestamp()) input

                            let command =
                                if pendingStop || (server.Armed && (not fresh || not input.CanDrive)) then
                                    pendingStop <- false
                                    pendingArm <- false
                                    navigation <- NoNavigation
                                    positioning <- None
                                    operatorHold <- None
                                    pendingOperator <- None
                                    operatorNeutral <- false
                                    pendingPositioning <- None
                                    locallyStopped <- true
                                    ControlCommand.Stop
                                elif pendingLift && liftMode.IsSome then
                                    pendingLift <- false
                                    ControlCommand.LiftPrepare liftMode.Value
                                elif liftMode.IsSome then
                                    let binding = liftMode.Value

                                    match server.Lift with
                                    | Some lift when lift.Token = Some binding.Token ->
                                        match liftInput with
                                        | Some(token, sample) when
                                            token = binding.Token
                                            && sample.CanDrive
                                            && InputSnapshot.isFresh (Stopwatch.GetTimestamp()) sample
                                            ->
                                            liftKeySent <- sample.Keys.Contains DriveKey.Deadman
                                            ControlCommand.LiftSample(binding, sample)
                                        | _ when liftKeySent || lift.Moving ->
                                            liftMode <- None
                                            ControlCommand.Stop
                                        | _ ->
                                            // A parked, idle column can wait. Status cannot renew its remote deadline.
                                            ControlCommand.Status
                                    | _ ->
                                        liftMode <- None
                                        ControlCommand.Status
                                elif pendingOperator.IsSome then
                                    let binding = pendingOperator.Value
                                    pendingOperator <- None
                                    ControlCommand.OperatorPrepare binding
                                elif operatorNeutral then
                                    if fresh && input.CanDrive && InputSnapshot.isNeutral input then
                                        operatorNeutral <- false
                                        locallyStopped <- false
                                        ControlCommand.OperatorArm operatorHold.Value
                                    else
                                        ControlCommand.Status
                                elif pendingPositioning.IsSome then
                                    let binding = pendingPositioning.Value
                                    pendingPositioning <- None
                                    ControlCommand.PositioningPrepare binding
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

                                        match positioning with
                                        | Some binding -> ControlCommand.PositioningArm binding
                                        | None -> ControlCommand.Arm
                                    else
                                        locallyStopped <- true
                                        ControlCommand.Stop
                                elif fresh && input.CanDrive && not locallyStopped then
                                    match operatorHold, positioning with
                                    | Some binding, _ -> ControlCommand.OperatorSample(binding, input)
                                    | _, Some binding -> ControlCommand.PositioningSample(binding, input)
                                    | _ -> ControlCommand.Sample input
                                else
                                    ControlCommand.Status

                            command, revision, server, clock)

                    sequence <- sequence + 1L

                    let payload =
                        match command with
                        | ControlCommand.Sample value ->
                            let deadline =
                                WheelInputClock.deadline
                                    remoteTimeout
                                    (Stopwatch.GetTimestamp())
                                    value.CapturedAt
                                    observations

                            Protocol.encodeTimedSample deadline status sequence value
                        | ControlCommand.LiftSample(binding, value) ->
                            let deadline =
                                WheelInputClock.deadline
                                    remoteTimeout
                                    (Stopwatch.GetTimestamp())
                                    value.CapturedAt
                                    observations

                            Protocol.encodeTimedLiftSample deadline status sequence binding value
                        | ControlCommand.OperatorSample(binding, value) ->
                            let deadline =
                                WheelInputClock.deadline
                                    remoteTimeout
                                    (Stopwatch.GetTimestamp())
                                    value.CapturedAt
                                    observations

                            Protocol.encodeTimedOperatorSample deadline status sequence binding value
                        | ControlCommand.PositioningSample(binding, value) ->
                            let deadline =
                                WheelInputClock.deadline
                                    remoteTimeout
                                    (Stopwatch.GetTimestamp())
                                    value.CapturedAt
                                    observations

                            Protocol.encodeTimedPositioningSample deadline status sequence binding value
                        | _ -> Protocol.encode status sequence command

                    let timeout =
                        match command with
                        | ControlCommand.Arm
                        | ControlCommand.LiftPrepare _
                        | ControlCommand.OperatorPrepare _
                        | ControlCommand.OperatorArm _
                        | ControlCommand.NavigationPrepare _
                        | ControlCommand.PositioningPrepare _
                        | ControlCommand.PositioningArm _ -> TimeSpan.FromSeconds 10.
                        | _ when not status.Armed -> TimeSpan.FromSeconds 3.
                        | _ -> max (TimeSpan.FromSeconds 1.) (RemoteLinkTimeout.acknowledgementTimeout remoteTimeout)

                    let request =
                        { Command = command
                          Sequence = sequence
                          Revision = capturedRevision
                          SentAt = Stopwatch.GetTimestamp()
                          Timeout = timeout
                          WasArmed = status.Armed
                          Completion = TaskCompletionSource<unit>(TaskCreationOptions.RunContinuationsAsynchronously) }

                    do! requests.Writer.WriteAsync(request, cancellation.Token)
                    outstanding <- outstanding @ [ request.Completion.Task ]
                    use sendBudget = CancellationTokenSource.CreateLinkedTokenSource(cancellation.Token)
                    sendBudget.CancelAfter timeout
                    do! socket.SendAsync(ArraySegment payload, WebSocketMessageType.Text, true, sendBudget.Token)

                    recordTiming (SentCommand(Stopwatch.GetTimestamp(), sequence, command, input.CapturedAt))

                    match command with
                    | ControlCommand.Sample _
                    | ControlCommand.PositioningSample _
                    | ControlCommand.OperatorSample _ -> ()
                    | _ -> do! request.Completion.Task

                    let remaining =
                        TimeSpan.FromMilliseconds 20. - Stopwatch.GetElapsedTime cycleStarted

                    if remaining > TimeSpan.Zero then
                        do! Task.Delay(remaining, cancellation.Token)
            with
            | :? OperationCanceledException when cancellation.IsCancellationRequested -> ()
            | :? OperationCanceledException ->
                lastError <- Some "Connection ended: the robot connection or reply timed out. Rearm after reconnecting."
            | error -> lastError <- Some $"Connection ended: {error.Message}. Rearm after reconnecting."

            lastError |> Option.iter recordFailure
            receiveCancellation.Cancel()
            socket.Abort()
            requests.Writer.TryComplete() |> ignore

            match receiving with
            | Some work ->
                try
                    do! work
                with _ ->
                    ()
            | None -> ()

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
                        positioning <- None
                        operatorHold <- None
                        pendingOperator <- None
                        liftMode <- None
                        liftInput <- None
                        liftKeySent <- false
                        pendingLift <- false
                        operatorNeutral <- false
                        pendingPositioning <- None

                        parking
                        |> Option.iter (fun waiter ->
                            waiter.TrySetResult(Error "Connection lost while parking") |> ignore)

                        parking <- None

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
        recordTiming (
            CapturedInput(Stopwatch.GetTimestamp(), value.CapturedAt, value.CanDrive, InputSnapshot.isNeutral value)
        )

        let mustStop =
            lock gate (fun () ->
                let wasAllowed = input.CanDrive
                input <- value
                wasAllowed && not value.CanDrive)

        if mustStop then
            stopWith DrivingInputSuspended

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
                    failureRecorded <- false
                    revision <- revision + 1L
                    Ok()
                else
                    Error "Release all keys and focus the controller before arming."
            | _ -> Error "Connect to a fault-free, disarmed robot first.")

    member _.SubmitLiftInput(value: (Guid * InputSnapshot) option) =
        let lostContext =
            lock gate (fun () ->
                let previous = liftInput
                liftInput <- value

                match liftMode, previous, value with
                | Some binding, Some(token, _), None -> token = binding.Token
                | _ -> false)

        if lostContext then
            stopWith DrivingInputSuspended

    member _.PrepareLift(binding: HeldPoseBinding) =
        lock gate (fun () ->
            match snapshot.Connection, snapshot.Robot with
            | ConnectionState.Connected, Some robot when
                not pendingStop && not robot.Armed && robot.Fault.IsNone && robot.Lift.IsSome
                ->
                liftMode <- Some binding
                liftKeySent <- false
                pendingLift <- true
                Ok()
            | _ -> Error "Connect the matching lift adapter and park first.")

    member _.PrepareOperator(binding: HeldPoseBinding) =
        lock gate (fun () ->
            match snapshot.Connection, snapshot.Robot with
            | ConnectionState.Connected, Some robot when
                operatorSupported && not robot.Armed && robot.Fault.IsNone && not pendingStop
                ->
                operatorHold <- Some binding
                pendingOperator <- Some binding
                operatorNeutral <- true
                Ok()
            | _ -> Error "Matching wheel adapter and stopped, fault-free wheels are required.")

    member _.PreparePositioning(binding: PositioningBinding) =
        lock gate (fun () ->
            match snapshot.Connection, snapshot.Robot with
            | ConnectionState.Connected, Some robot when
                not robot.Armed
                && robot.Fault.IsNone
                && navigation = NoNavigation
                && not pendingStop
                && not pendingArm
                ->
                pendingPositioning <- Some binding
                Ok()
            | _ -> Error "Stop the base and wait before preparing positioning wheels.")

    member this.ArmPositioning(binding: PositioningBinding) =
        lock gate (fun () ->
            match this.Arm() with
            | Ok() ->
                positioning <- Some binding
                Ok()
            | Error message -> Error message)

    member _.ParkPositioningAsync() =
        task {
            let waiter =
                TaskCompletionSource<Result<RobotStatus, string>>(TaskCreationOptions.RunContinuationsAsynchronously)

            lock gate (fun () ->
                stop ()

                parking
                |> Option.iter (fun old -> old.TrySetResult(Error "Parking superseded") |> ignore)

                parking <- Some waiter
                parkingEpoch <- None)

            try
                return! waiter.Task.WaitAsync(TimeSpan.FromSeconds 10.)
            with error ->
                lock gate (fun () ->
                    if parking = Some waiter then
                        parking <- None)

                return Error("Parking was not acknowledged: " + error.Message)
        }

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

    member _.SuspendDriving() = stopWith DrivingInputSuspended

    member _.Connect(endpoint: Uri, ?expectedSimulation: bool, ?remoteTimeoutMilliseconds: int) : Result<unit, string> =
        match RemoteLinkTimeout.create (defaultArg remoteTimeoutMilliseconds 500) with
        | Error reason -> Error reason
        | Ok remoteTimeout ->
            if
                not (
                    (endpoint.Scheme = "ws" && endpoint.IsLoopback)
                    || Axol.LiveKit.SessionSocket.IsManagedEndpoint endpoint
                )
            then
                Error "Use a loopback SSH endpoint or the current authenticated LiveKit session."
            else
                let result =
                    lock gate (fun () ->
                        if active.IsSome then
                            Error "A connection is already active."
                        else
                            let identity = Guid.NewGuid()
                            let cancellation = new CancellationTokenSource()
                            let socket = new Axol.LiveKit.SessionSocket()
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
                                Task.Run(fun () ->
                                    run identity socket cancellation endpoint expectedSimulation remoteTimeout :> Task)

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
