namespace Axol.Controller

open System
open System.Diagnostics
open System.Runtime.InteropServices
open Avalonia
open Avalonia.Controls
open Avalonia.Controls.ApplicationLifetimes
open Avalonia.Controls.Notifications
open Avalonia.FuncUI.Elmish
open Avalonia.FuncUI.Hosts
open Avalonia.Input
open Avalonia.Interactivity
open Avalonia.Themes.Fluent
open Avalonia.Styling
open Avalonia.Threading
open Axol.Client
open Axol.Motion
open Elmish

module Keyboard =
    let driveKey =
        function
        | Key.W -> Some DriveKey.Forward
        | Key.S -> Some DriveKey.Backward
        | Key.A -> Some DriveKey.Left
        | Key.D -> Some DriveKey.Right
        | Key.Q -> Some DriveKey.Counterclockwise
        | Key.E -> Some DriveKey.Clockwise
        | Key.LeftShift
        | Key.RightShift -> Some DriveKey.Deadman
        | _ -> None

module private PhysicalKeyboard =
    [<DllImport("user32.dll")>]
    extern int16 GetAsyncKeyState(int virtualKey)

    let allReleased () =
        [ 0x57; 0x53; 0x41; 0x44; 0x51; 0x45; 0xA0; 0xA1; 0x20 ]
        |> List.forall (fun key -> (int (GetAsyncKeyState key) &&& 0x8000) = 0)

type MainWindow
    (
        ?settingsRepository: SettingsRepository,
        ?armWorkspace: ArmWorkspace,
        ?armChat: IArmChat,
        ?driveKeysReleased: unit -> bool,
        ?simulatedLiftKey: unit -> bool,
        ?diagnosticDirectory: string,
        ?taskWorkspacePath: string,
        ?planningService: AppPlanningHost
    ) as this =
    inherit HostWindow()

    let runtime =
        let directory =
            diagnosticDirectory
            |> Option.defaultWith (fun () ->
                IO.Path.Combine(
                    Environment.GetFolderPath Environment.SpecialFolder.LocalApplicationData,
                    "Axol.Controller"
                ))

        new ControllerRuntime(diagnosticPath = IO.Path.Combine(directory, "wheel-fault.log"))

    let repository = defaultArg settingsRepository (SettingsRepository.Default())

    let planningHost =
        planningService
        |> Option.defaultWith (fun () -> new AppPlanningHost(useRustIk = (BackendSettings.load ()).UseRustIk))

    let taskStorage = defaultArg taskWorkspacePath (TaskWorkspaceStore.path ())

    let logDirectory =
        diagnosticDirectory
        |> Option.defaultWith (fun () ->
            IO.Path.GetDirectoryName taskStorage |> Option.ofObj |> Option.defaultValue ".")

    let logs = DesktopLog(IO.Path.Combine(logDirectory, "diagnostics"))
    let recordRobotPolicy = DesktopDiagnostics.robotPolicy logs
    let video = VideoRuntime()

    let arms =
        ArmRuntime(
            acknowledged =
                fun sample ->
                    logs.Write(
                        (if sample.RoundtripMilliseconds >= 500. then LogWarning
                         elif sample.Rejected then LogDebug
                         else LogTrace),
                        "arm.transport",
                        "acknowledged",
                        box sample
                    )
        )

    let workspace = defaultArg armWorkspace (ArmWorkspace.Default())
    let http = new Net.Http.HttpClient()
    let chat = defaultArg armChat (CosmosArmChat(http) :> IArmChat)

    let cameras =
        CameraPanel(
            video,
            diagnostic = fun statistics -> logs.Write(LogInformation, "camera", "presentation", box statistics)
        )

    let motionCanvas = MotionCanvas()

    let mutable dispatch: (Msg -> unit) option = None

    let taskServices =
        new TaskServices(
            cpuTimed =
                (fun sample ->
                    Dispatcher.UIThread.Post(
                        Action(fun () -> dispatch |> Option.iter (fun send -> send (CpuPlanningMeasured sample)))
                    )),
            planningTimed =
                fun sample ->
                    logs.Write(
                        (if sample.Succeeded then LogInformation else LogWarning),
                        "task.planning",
                        "stage",
                        box
                            {| run_id = sample.RunId
                               observation_id = sample.ObservationId
                               stage = string sample.Stage
                               stage_ms = sample.Seconds * 1000.
                               elapsed_ms = sample.TotalSeconds * 1000.
                               seconds = sample.Seconds
                               total_seconds = sample.TotalSeconds
                               success = sample.Succeeded |}
                    )
        )

    let mutable taskWorkspace = TaskWorkspace.empty
    let mutable posePanel = PosePanelState.empty
    let mutable robotSection = RobotJoints
    let mutable operatorState = OperatorStateDefaults.empty
    let driveKeysReleased = defaultArg driveKeysReleased PhysicalKeyboard.allReleased

    let cameraView =
        Border(Child = cameras, Background = Avalonia.Media.SolidColorBrush(Avalonia.Media.Color.Parse "#0B111B"))

    let observationPanel = ObservationPanel(cameraView, motionCanvas)

    let simulationMode = Environment.GetEnvironmentVariable "AXOL_MODE" = "simulation"

    let simulation =
        if simulationMode then
            Environment.GetEnvironmentVariable "AXOL_ENDPOINT"
            |> Option.ofObj
            |> Option.filter (String.IsNullOrWhiteSpace >> not)
            |> Option.map Uri
        else
            None

    let connection =
        ManagedConnection(
            runtime,
            (fun settings secrets progress -> SshRobotSession(settings, secrets, progress, planningHost = planningHost)),
            simulation,
            simulationFactory =
                (fun settings ->
                    LocalSimulationSession(
                        planningHost = planningHost,
                        remoteTimeoutMilliseconds = settings.RemoteTimeoutMilliseconds,
                        tableReadyElbowRadPerSec = settings.TableReadyElbowRadPerSec,
                        liveTrackingTenths = settings.LiveTrackingTenths,
                        endpointJointToleranceDegrees = settings.EndpointJointToleranceDegrees
                    )
                    :> IRobotSession)
        )

    let timer = DispatcherTimer(Interval = TimeSpan.FromMilliseconds 20.0)
    let mutable pressed: Set<Key> = Set.empty
    let mutable closing = false
    let mutable closeApproved = false
    let mutable settingsPage: Model option = None
    let mutable connectionEdited = false
    let mutable cosmosEdited = false
    let mutable settingsPromptOpen = false

    let connectionValues (settings: ConnectionSettings) (secrets: LoginSecrets) =
        if settings.RememberPassword && settings.Username <> "" then
            settings, secrets.Password, secrets.SudoPassword
        else
            settings, "", ""

    let trackSettings (model: Model) =
        match settingsPage with
        | Some previous when model.Workspace.Page = SetupPage ->
            connectionEdited <-
                connectionEdited
                || connectionValues previous.Settings previous.Secrets
                   <> connectionValues model.Settings model.Secrets

            cosmosEdited <- cosmosEdited || previous.ArmWorkspace.Chat <> model.ArmWorkspace.Chat
        | _ ->
            connectionEdited <- false
            cosmosEdited <- false

        settingsPage <-
            if model.Workspace.Page = SetupPage then
                Some model
            else
                None

    let unsavedSettings () =
        settingsPage
        |> Option.bind (fun model ->
            let connectionDirty =
                connectionEdited
                && (let settings, secrets = repository.Load()

                    connectionValues settings secrets
                    <> connectionValues model.Settings model.Secrets)

            let cosmosDirty = cosmosEdited && (workspace.Load()).Chat <> model.ArmWorkspace.Chat

            if connectionDirty || cosmosDirty then
                Some(fun () ->
                    if connectionDirty then
                        repository.Save(model.Settings, model.Secrets)

                    if cosmosDirty then
                        workspace.Save
                            { workspace.Load() with
                                Chat = model.ArmWorkspace.Chat })
            else
                None)

    let confirmLeavingSettings save proceed =
        if not settingsPromptOpen then
            settingsPromptOpen <- true

            Dispatcher.UIThread.Post(
                Action(fun () ->
                    task {
                        try
                            try
                                let! choice = BackendSettingsWindow.confirmChanges this false

                                if choice = BackendSettingsWindow.SaveChanges then
                                    save ()
                                    proceed ()
                            with error ->
                                dispatch |> Option.iter (fun send -> send (InputRejected error.Message))
                        finally
                            settingsPromptOpen <- false
                    }
                    |> ignore)
            )

    let mutable controlUiAt = 0L
    let mutable publishedControls: (RuntimeSnapshot * ArmSnapshot) option = None

    let taskDeadlines =
        new TaskDeadlineTimer(fun id deadline due ->
            if deadline = VisualizationTimeout && Stopwatch.GetTimestamp() >= due then
                taskServices.ExpireVisualization id

            Dispatcher.UIThread.Post(
                Action(fun () ->
                    if not closing then
                        dispatch
                        |> Option.iter (fun send -> send (Work(ScheduledTaskWake(id, Stopwatch.GetTimestamp())))))
            ))

    let notifications =
        WindowNotificationManager(
            this,
            Position = NotificationPosition.BottomRight,
            MaxItems = 3,
            Margin = Thickness(12., 12., 12., WorkspaceView.StatusAreaHeight + 12.)
        )

    let notify clear items : Cmd<Msg> =
        if not clear && List.isEmpty items then
            Cmd.none
        else
            Cmd.ofEffect (fun send ->
                Dispatcher.UIThread.Post(
                    Action(fun () ->
                        if clear then
                            notifications.CloseAll()

                        for item in items do
                            let value, kind, expiration =
                                match item with
                                | ErrorNotification value -> value, NotificationType.Error, TimeSpan.Zero
                                | WarningNotification value -> value, NotificationType.Warning, TimeSpan.Zero
                                | InformationNotification value ->
                                    value, NotificationType.Information, TimeSpan.FromSeconds 7.
                                | SuccessNotification value ->
                                    value, NotificationType.Success, TimeSpan.FromSeconds 7.

                            notifications.Show(
                                Notification(
                                    value.Title,
                                    value.Message,
                                    kind,
                                    expiration,
                                    onClick =
                                        Action(fun () ->
                                            if value.PoseControls then
                                                send (OpenRobotSection RobotPoses)
                                            else
                                                value.Page |> Option.iter (SelectWorkspacePage >> Work >> send))
                                )
                                :> INotification
                            )),
                    DispatcherPriority.Loaded
                ))

    let context () =
        let editing =
            this.FocusManager
            |> Option.ofObj
            |> Option.bind (fun manager -> manager.GetFocusedElement() |> Option.ofObj)
            |> Option.exists (fun element -> element :? TextBox || element :? SelectableTextBlock)

        { Active = this.IsActive
          Minimized = this.WindowState = WindowState.Minimized
          EditingText = editing }

    let executingPose () =
        OperatorControls.backgroundDefaultPose operatorState taskWorkspace arms.Snapshot

    let mutable backgroundPose = None

    let stop cause =
        backgroundPose <- if cause = WindowDeactivated then executingPose () else None

        logs.Write(LogInformation, "operator", "control_stop", box {| cause = string cause |})
        pressed <- Set.empty

        match cause with
        | WindowDeactivated
        | TextEntryFocused -> runtime.SuspendDriving()
        | _ -> runtime.Stop()

        let background = TaskWorkspace.background taskWorkspace

        match cause with
        | WindowDeactivated
        | TextEntryFocused when background -> ()
        | WindowDeactivated when backgroundPose.IsSome ->
            logs.Write(LogInformation, "operator", "pose_continued_on_focus_loss", box {| background_pose = true |})
        | TextEntryFocused when taskWorkspace.Status = WorkspaceActive -> ()
        | _ ->
            match cause with
            | WindowDeactivated
            | TextEntryFocused -> arms.SuspendMovement()
            | _ -> arms.Stop()

            dispatch |> Option.iter (fun send -> send (ControlStopObserved cause))

    let captureArmAuthority () =
        let active = ControllerPolicy.canDrive (context ())

        arms.CaptureAuthority
            { CanMove =
                active
                || (not this.IsActive && backgroundPose.IsSome && backgroundPose = executingPose ())
                || (operatorState.Supported
                    && operatorState.Token.IsSome
                    && operatorState.Intent.IsSome
                    && active)
                || TaskWorkspace.permitsAuthority this.IsActive (this.WindowState = WindowState.Minimized) taskWorkspace
              CapturedAt = Stopwatch.GetTimestamp() }

    let nativeMove =
        new NativeMoveResizeFeed(
            (fun () ->
                pressed <- Set.empty
                runtime.SuspendDriving()),
            captureArmAuthority,
            (fun () -> stop KeyboardStop)
        )

    let nativeWindowHook =
        Win32Properties.CustomWndProcHookCallback(fun handle message parameter _ handled ->
            match message with
            | 0x0231u -> nativeMove.Begin(handle)
            | 0x0232u -> nativeMove.End()
            | 0x0113u when nativeMove.OnTimer(handle, unativeint parameter) -> handled <- true
            | _ -> ()

            0n)

    let capture () =
        let active = ControllerPolicy.canDrive (context ())
        let armState = arms.Snapshot

        let navigationHold =
            armState.Telemetry
            |> Option.exists (fun arm -> arm.Phase = NavigationHoldingArms)

        let allowed =
            (active
             && taskWorkspace.Page = ManualPage
             && robotSection = RobotBaseAndLift
             && (match operatorState.Stage with
                 | OperatorReady WheelsMode
                 | OperatorWaitingNeutral _ -> true
                 | _ -> false)
             && (armState.Telemetry |> Option.exists (fun arm -> arm.Phase = OperatorWheelHold)))
            || PositioningInput.permitted (context ()) posePanel taskWorkspace armState

        let lifting =
            match operatorState.Stage with
            | OperatorAdjustingHeight binding ->
                active
                && taskWorkspace.Page = ManualPage
                && robotSection = RobotBaseAndLift
                && posePanel.Expanded.Contains "CenterLift"
                && (armState.Telemetry
                    |> Option.exists (fun arm ->
                        arm.Phase = OperatorWheelHold
                        && arm.Epoch = binding.ArmEpoch
                        && arm.Generation = binding.ArmGeneration))
            | _ -> false

        let pageUp =
            lifting
            && (match simulationMode, simulatedLiftKey with
                | true, Some read -> read ()
                | _ -> (int (PhysicalKeyboard.GetAsyncKeyState 0x21) &&& 0x8000) <> 0)

        let captured = Stopwatch.GetTimestamp()

        runtime.SubmitInput
            { Keys = pressed |> Set.toList |> List.choose Keyboard.driveKey |> Set.ofList
              CanDrive = not lifting && (allowed || (active && navigationHold))
              CapturedAt = captured }

        runtime.SubmitLiftInput(
            match operatorState.Stage with
            | OperatorAdjustingHeight binding when lifting ->
                Some(
                    binding.Token,
                    { Keys = if pageUp then Set.singleton DriveKey.Deadman else Set.empty
                      CanDrive = true
                      CapturedAt = captured }
                )
            | _ -> None
        )

        captureArmAuthority ()

        let now = Stopwatch.GetTimestamp()

        // Sample visual telemetry together at 10 Hz. Per-reply dispatcher posts can
        // outpace a full panel render and starve input, including repeated Stop clicks.
        if Stopwatch.GetElapsedTime(controlUiAt, now).TotalMilliseconds >= 100.0 then
            controlUiAt <- now
            dispatch |> Option.iter (fun send -> send (Work(WorkspaceDisplayClock now)))
            let controls = runtime.Snapshot, armState

            if publishedControls <> Some controls then
                publishedControls <- Some controls
                dispatch |> Option.iter (fun send -> send (ControlsSampled controls))

    do
        this.Title <- "Axol · Task workspace"
        this.Icon <- AppIcon.load ()
        this.Width <- 1360.0
        this.Height <- 940.0
        this.MinWidth <- 1000.0
        this.MinHeight <- 730.0
        timer.Tick.Add(fun _ -> capture ())
        Win32Properties.AddWndProcHookCallback(this, nativeWindowHook)

        this.AddHandler(
            InputElement.KeyDownEvent,
            EventHandler<KeyEventArgs>(fun _ args ->
                if args.Key = Key.Escape then
                    pressed <- Set.empty
                    runtime.Stop()
                    arms.Stop()
                    dispatch |> Option.iter (fun send -> send (Work FreezeRobot))
                    args.Handled <- true
                elif ControllerPolicy.canDrive (context ()) then
                    match args.Key, Keyboard.driveKey args.Key with
                    | Key.PageUp, _ when
                        taskWorkspace.Page = ManualPage
                        && robotSection = RobotBaseAndLift
                        && posePanel.Expanded.Contains "CenterLift"
                        ->
                        capture ()
                        args.Handled <- true
                    | Key.Space, _ ->
                        stop KeyboardStop
                        args.Handled <- true
                    | _, Some _ ->
                        pressed <- Set.add args.Key pressed
                        capture ()
                        args.Handled <- true
                    | _ -> ()),
            RoutingStrategies.Tunnel
        )

        this.AddHandler(
            InputElement.KeyUpEvent,
            EventHandler<KeyEventArgs>(fun _ args ->
                if Keyboard.driveKey args.Key |> Option.isSome then
                    pressed <- Set.remove args.Key pressed
                    capture ()
                    args.Handled <- true
                elif args.Key = Key.Space && ControllerPolicy.canDrive (context ()) then
                    args.Handled <- true),
            RoutingStrategies.Tunnel
        )

        this.Activated.Add(fun _ -> backgroundPose <- None)
        this.Deactivated.Add(fun _ -> stop WindowDeactivated)

        this.GotFocus.Add(fun _ ->
            let focused =
                this.FocusManager
                |> Option.ofObj
                |> Option.bind (fun manager -> manager.GetFocusedElement() |> Option.ofObj)

            match focused with
            | Some(:? TextBox) -> stop TextEntryFocused
            | Some(:? SelectableTextBlock) when not (TaskWorkspace.background taskWorkspace) ->
                pressed <- Set.empty
                runtime.SuspendDriving()
                arms.CaptureAuthority ArmAuthority.empty

                if arms.Snapshot.Telemetry |> Option.exists (fun value -> value.Phase = MovingArms) then
                    stop ReadOnlyTextSelectedDuringMovement
            | _ -> ())

        this.Closing.Add(fun args ->
            if not closeApproved then
                args.Cancel <- true

                match if closing then None else unsavedSettings () with
                | Some save ->
                    stop WindowClosing
                    confirmLeavingSettings save (fun () -> this.Close())
                | None when not closing ->
                    closing <- true
                    nativeMove.End()
                    timer.Stop()
                    stop WindowClosing

                    async {
                        do! arms.DisconnectAsync() |> Async.AwaitTask
                        do! video.StopAsync() |> Async.AwaitTask
                        do! connection.DisconnectAsync() |> Async.AwaitTask
                        do! planningHost.StopAsync() |> Async.AwaitTask
                        logs.Write(LogInformation, "desktop", "closed", null)

                        do!
                            Threading.Tasks.Task.WhenAny(logs.CloseAsync(), Threading.Tasks.Task.Delay(1000))
                            |> Async.AwaitTask
                            |> Async.Ignore

                        Dispatcher.UIThread.Post(
                            Action(fun () ->
                                closeApproved <- true
                                this.Close())
                        )
                    }
                    |> Async.StartImmediate
                | None -> ())

        this.Closed.Add(fun _ ->
            PolicyPreview.close ()
            cameras.Stop()
            Win32Properties.RemoveWndProcHookCallback(this, nativeWindowHook)
            (nativeMove :> IDisposable).Dispose()
            timer.Stop()
            (runtime :> IDisposable).Dispose())

        this.Closed.Add(fun _ ->
            (taskDeadlines :> IDisposable).Dispose()
            http.Dispose()
            (taskServices :> IDisposable).Dispose())

        connection.Changed.Add(fun value ->
            let progress =
                if
                    value.Error.IsSome
                    || value.Progress.StartsWith("Camera tunnel unavailable", StringComparison.Ordinal)
                then
                    "See Axol connection status."
                else
                    value.Progress

            logs.Write(
                (if value.Error.IsSome then LogError else LogInformation),
                "session",
                "state",
                box
                    {| stage = string value.Stage
                       progress = progress
                       has_error = value.Error.IsSome
                       failure =
                        value.Error
                        |> Option.bind RobotTransportDiagnostics.sessionFailure
                        |> Option.toObj |}
            )

            Dispatcher.UIThread.Post(
                Action(fun () -> dispatch |> Option.iter (fun send -> send (SessionChanged value)))
            ))

        video.Changed.Add(fun value ->
            let state, live, failed =
                match value with
                | VideoStopped -> "stopped", 0, false
                | VideoConnecting -> "connecting", 0, false
                | VideoStreaming feeds ->
                    "streaming",
                    (feeds
                     |> Map.toSeq
                     |> Seq.filter (fun (_, feed) -> feed.Condition = LiveCamera)
                     |> Seq.length),
                    false
                | VideoFailed _ -> "failed", 0, true

            logs.Write(
                (if failed then LogWarning else LogDebug),
                "camera",
                "state",
                box {| state = state; live_views = live |}
            )

            Dispatcher.UIThread.Post(Action(fun () -> dispatch |> Option.iter (fun send -> send (VideoChanged value)))))

        planningHost.Progress.Add(fun update ->
            logs.Write(LogDebug, "planner", "progress", box update)

            Dispatcher.UIThread.Post(
                Action(fun () -> dispatch |> Option.iter (fun send -> send (AppPlanningProgressChanged update)))
            ))

        arms.PolicyReceived.Add(fun (status, raw) ->
            taskServices.ObserveTaskStart raw
            recordRobotPolicy status raw

            Dispatcher.UIThread.Post(
                Action(fun () ->
                    dispatch
                    |> Option.iter (fun send ->
                        send (ArmsChanged(ArmsConnected status))
                        send (PolicyDataReceived raw)))
            ))

        arms.StatusChanged.Add(fun value ->
            Dispatcher.UIThread.Post(
                Action(fun () -> dispatch |> Option.iter (fun send -> send (ArmStatusReported value)))
            ))

        let view (model: Model) send =
            trackSettings model

            let handle message =
                match message with
                | Work(SelectWorkspacePage page) when model.Workspace.Page = SetupPage && page <> SetupPage ->
                    match unsavedSettings () with
                    | Some save -> confirmLeavingSettings save (fun () -> send message)
                    | None -> send message
                | Work FreezeRobot ->
                    pressed <- Set.empty
                    runtime.Stop()
                    arms.Stop()
                    send message
                | Work(StartTaskFlow | StartSingleTask _ | PreviewContinuousTask _ | ResumeTask | ExecuteTaskPreview | ReturnToStart) when
                    not (driveKeysReleased ())
                    ->
                    send (InputRejected "Release all drive keys before starting task motion.")
                | Work(StartTaskFlow | StartSingleTask _ | PreviewContinuousTask _ | ResumeTask | ExecuteTaskPreview | ReturnToStart) ->
                    capture ()
                    send message
                | Work(Preparation(ArmPositioningWheels | StartPreparationPlan | EnterPositioningHold)) when
                    not (driveKeysReleased ())
                    ->
                    send (InputRejected "Release all drive keys before preparation Start or positioning Arm.")
                | Work(Preparation(ArmPositioningWheels | StartPreparationPlan | EnterPositioningHold)) ->
                    capture ()
                    send message
                | Arm when not (driveKeysReleased ()) ->
                    send (InputRejected "Release all drive keys, Shift, and Space before arming.")
                | Arm ->
                    capture ()
                    send Arm
                | PolicyInitialize when not (driveKeysReleased ()) ->
                    send (InputRejected "Release drive keys before policy initialization.")
                | PolicyRunSegment when not (driveKeysReleased ()) ->
                    send (InputRejected "Release drive keys before policy execution.")
                | NudgeJointStep _ when not (driveKeysReleased ()) ->
                    send (InputRejected "Release drive keys before nudging a joint.")
                | EnableArms when not (driveKeysReleased ()) ->
                    send (InputRejected "Release drive keys before enabling arms.")
                | StartNavigationStep when not (driveKeysReleased ()) ->
                    send (InputRejected "Release all drive keys before navigation Start.")
                | PolicyInitialize
                | PolicyRunSegment
                | StartNavigationStep
                | StartReviewedPlan
                | NudgeJointStep _ ->
                    capture ()
                    send message
                | Stop
                | Disconnect ->
                    pressed <- Set.empty
                    send message
                | _ -> send message

            dispatch <- Some handle
            taskWorkspace <- model.Workspace
            posePanel <- model.PosePanel
            robotSection <- model.RobotSection
            operatorState <- model.Operator

            motionCanvas.SetTabletop(model.Policy.TableHeight)

            motionCanvas.SetDepth(
                match model.Workspace.Visualization with
                | VisualizationReady value -> value.Depth
                | _ -> None
            )

            match model.Workspace.Preparation.Plan, model.Workspace.Visualization with
            | Some plan, VisualizationReady value when obj.ReferenceEquals(plan.Links, value.Links) ->
                motionCanvas.UpdatePreparation(plan, model.Workspace.PreviewPosition, model.Workspace.MeasuredLinks)
            | _, VisualizationReady value ->
                motionCanvas.UpdateVisualization(value, model.Workspace.PreviewPosition, model.Workspace.MeasuredLinks)
            | _ ->
                motionCanvas.Update(
                    model.Workspace.Preview,
                    model.Workspace.PreviewPosition,
                    model.Workspace.MeasuredLinks
                )

            let duration =
                match model.Workspace.Visualization with
                | VisualizationReady value -> value.Duration
                | _ -> model.Workspace.Preview |> Option.map _.Duration |> Option.defaultValue 0.

            motionCanvas.SetPlayback(
                model.Workspace.PreviewPlaying
                && model.Workspace.ShowVisualization
                && (model.Workspace.ShowSimulation || not model.Workspace.Compact),
                model.Workspace.PreviewStarted,
                model.Workspace.PreviewSpeed,
                duration,
                model.Workspace.PreviewPosition
            )

            cameras.ShowSelection None
            observationPanel.Update(model, handle)
            WorkspaceView.view model handle observationPanel

        let initialize () =
            let model, cmd = ControllerEffects.initialize repository simulationMode ()

            try
                let tasks, policy = TaskWorkspaceStore.loadFrom taskStorage
                let saved = workspace.Load()

                let tasks =
                    if IO.File.Exists taskStorage then
                        tasks
                    else
                        { tasks with
                            VerifierUrl = saved.Chat.BaseUrl
                            VerifierModel = saved.Chat.Model }

                { model with
                    ArmWorkspace = saved
                    Workspace =
                        { tasks with
                            Page = if model.SettingsOpen then SetupPage else tasks.Page }
                    Policy = policy },
                cmd
            with error ->
                { model with
                    Error = Some error.Message },
                cmd

        let copyText (text: string) : Threading.Tasks.Task =
            task {
                do!
                    Dispatcher.UIThread.InvokeAsync(fun () ->
                        match this.Clipboard |> Option.ofObj with
                        | Some clipboard -> clipboard.SetTextAsync text
                        | None ->
                            Threading.Tasks.Task.FromException(
                                InvalidOperationException
                                    "The clipboard is unavailable. Select the text and press Ctrl+C."
                            ))
            }
            :> Threading.Tasks.Task

        let update =
            TaskEffects.update
                taskStorage
                taskServices
                runtime
                arms
                video
                (ControllerEffects.update runtime connection repository video arms workspace chat copyText)

        Program.mkProgram
            (fun () ->
                let model, commands = initialize ()
                logs.Level <- model.Workspace.DiagnosticVerbosity

                logs.Write(
                    LogInformation,
                    "desktop",
                    "started",
                    box
                        {| stopwatch_frequency = Stopwatch.Frequency
                           simulation = simulationMode |}
                )

                model, Cmd.batch [ commands; notify false (ControllerNotifications.initial model) ])
            (fun message before ->
                match message with
                | Work(ScheduledTaskWake(id, _)) -> taskDeadlines.Consumed id
                | _ -> ()

                let after, commands = update message before

                if
                    before.Settings.LiveTrackingTenths <> after.Settings.LiveTrackingTenths
                    || before.Settings.EndpointJointToleranceDegrees
                       <> after.Settings.EndpointJointToleranceDegrees
                    || before.Settings.TableReadyElbowRadPerSec
                       <> after.Settings.TableReadyElbowRadPerSec
                then
                    arms.ConfigureMotionGuards after.Settings
                    planningHost.ConfigureTableReadyElbowSpeed after.Settings.TableReadyElbowRadPerSec

                if not closing then
                    taskDeadlines.Update after.Workspace

                match message with
                | Work(DiagnosticVerbosityChanged level) ->
                    logs.Level <- level

                    logs.Write(
                        LogInformation,
                        "desktop",
                        "verbosity_changed",
                        box {| level = DiagnosticVerbosity.name level |}
                    )
                | Operator(RequestOperator intent) ->
                    logs.Write(
                        LogInformation,
                        "operator",
                        "intent",
                        box
                            {| action = string intent
                               pose_scene_override = before.PosePanel.SceneChecks = OverridePoseScene
                               splay = before.PosePanel.SplayTableReady
                               tabletop_m =
                                TaskWorkspace.minimumTipHeight before.Workspace before.Policy
                                |> Result.toOption
                                |> Option.flatten
                               grippers_initialized = before.Operator.GrippersInitialized |}
                    )
                | Operator(OperatorParked(_, result)) ->
                    logs.Write(
                        (if Result.isError result then LogWarning else LogInformation),
                        "operator",
                        "parking_completed",
                        box
                            {| success = Result.isOk result
                               action = before.Operator.Intent |> Option.map string
                               initialize_grippers =
                                (match before.Operator.Intent with
                                 | Some(StartOperatorTask _) -> true
                                 | _ -> false) |}
                    )
                | Work(TaskCommandQueued(id, kind, result)) when
                    kind.StartsWith("task_operator_", StringComparison.Ordinal)
                    ->
                    logs.Write(
                        (if Result.isError result then LogWarning else LogInformation),
                        "operator",
                        "command_acknowledged",
                        box
                            {| request_id = id
                               command = kind
                               success = Result.isOk result |}
                    )
                | Work(TaskInferenceReady(run, observation, elapsed, result))
                | Work(DesktopTaskInferenceReady(run, observation, elapsed, result)) ->
                    logs.Write(
                        (if Result.isError result then LogWarning else LogInformation),
                        "task.inference",
                        "completed",
                        box
                            {| run_id = run
                               observation_id = observation
                               seconds = elapsed
                               success = Result.isOk result |}
                    )
                | Work(CartesianTaskInferenceReady(run, observation, elapsed, result)) ->
                    logs.Write(
                        (if Result.isError result then LogWarning else LogInformation),
                        "task.inference",
                        "completed",
                        box
                            {| run_id = run
                               observation_id = observation
                               seconds = elapsed
                               success = Result.isOk result
                               versioned = true |}
                    )
                | Work(DesktopTaskSubmissionFinished(run, observation, result)) ->
                    let reason =
                        match result with
                        | Error value -> DesktopDiagnostics.robotReason value
                        | Ok() -> null

                    logs.Write(
                        (if Result.isError result then LogWarning else LogDebug),
                        "task.submission",
                        "completed",
                        box
                            {| run_id = run
                               observation_id = observation
                               success = Result.isOk result
                               reason = reason |}
                    )
                | _ -> ()

                match before.Arms.Telemetry, after.Arms.Telemetry with
                | previous, Some arm when
                    previous
                    |> Option.forall (fun p ->
                        p.Generation <> arm.Generation
                        || p.Epoch <> arm.Epoch
                        || p.Phase <> arm.Phase
                        || p.Reason <> arm.Reason
                        || p.Fault.IsSome <> arm.Fault.IsSome)
                    ->
                    logs.Write(
                        (if arm.Fault.IsSome then LogError else LogInformation),
                        "arm",
                        "state",
                        box
                            {| generation = arm.Generation
                               epoch = arm.Epoch
                               phase = string arm.Phase
                               plan_id = arm.Plan |> Option.map _.Id |> Option.toNullable
                               reason = DesktopDiagnostics.robotReason arm.Reason
                               tracking_error_deg = arm.MaxErrorRadians * 180. / Math.PI
                               feedback_age_ms = Stopwatch.GetElapsedTime(arm.CapturedAt).TotalMilliseconds
                               fault = arm.Fault.IsSome |}
                    )
                | Some previous, None ->
                    let reason =
                        match after.Arms with
                        | ArmsInspected(reason, _)
                        | ArmsOffline reason -> DesktopDiagnostics.robotReason reason
                        | _ -> ""

                    logs.Write(
                        LogWarning,
                        "arm",
                        "offline",
                        box
                            {| generation = previous.Generation
                               epoch = previous.Epoch
                               reason = reason |}
                    )
                | _ -> ()

                match before.Runtime.Robot, after.Runtime.Robot with
                | previous, Some robot when
                    previous
                    |> Option.forall (fun p ->
                        p.Generation <> robot.Generation
                        || p.Epoch <> robot.Epoch
                        || p.Armed <> robot.Armed
                        || p.Parked <> robot.Parked
                        || p.Fault.IsSome <> robot.Fault.IsSome)
                    ->
                    logs.Write(
                        (if robot.Fault.IsSome then LogError else LogInformation),
                        "base",
                        "state",
                        box
                            {| generation = robot.Generation
                               epoch = robot.Epoch
                               armed = robot.Armed
                               parked = robot.Parked
                               enabled = robot.Enabled
                               fault = robot.Fault.IsSome |}
                    )
                | _ -> ()

                let clear =
                    after.Session.Stage <> before.Session.Stage
                    && (after.Session.Stage = Starting || after.Session.Stage = Ready)

                after,
                Cmd.batch
                    [ commands
                      notify clear (ControllerNotifications.transition message before after) ])
            view
        |> Program.withHost this
        |> Program.runWithDispatch
            (fun send message ->
                if Dispatcher.UIThread.CheckAccess() then
                    send message
                else
                    Dispatcher.UIThread.Post(Action(fun () -> send message)))
            ()

        this.PropertyChanged.Add(fun change ->
            if change.Property.Name = "Bounds" then
                let compact = this.Bounds.Width < 1200.

                if compact <> taskWorkspace.Compact then
                    dispatch |> Option.iter (fun send -> send (Work(WorkspaceWidthChanged compact))))

        match Application.Current |> Option.ofObj with
        | Some app when (app.ApplicationLifetime :? IClassicDesktopStyleApplicationLifetime) ->
            let tray =
                WorkspaceTray.create
                    (fun () ->
                        this.Show()
                        this.WindowState <- WindowState.Normal
                        this.Activate())
                    (fun () ->
                        runtime.Stop()
                        arms.Stop()
                        dispatch |> Option.iter (fun send -> send (Work FreezeRobot)))

            this.Closed.Add(fun _ -> tray.Dispose())
        | _ -> ()

        timer.Start()

    member _.ArmSnapshot: ArmSnapshot = arms.Snapshot

type App() =
    inherit Application()

    override this.Initialize() =
        this.RequestedThemeVariant <- ThemeVariant.Dark
        this.Styles.Add(FluentTheme())

    override this.OnFrameworkInitializationCompleted() =
        match this.ApplicationLifetime with
        | :? IClassicDesktopStyleApplicationLifetime as desktop ->
            match desktop.Args with
            | [| "--replay"; directory |] -> desktop.MainWindow <- ReplayWindow.create "replay" directory
            | [| "--replay-live"; directory |] -> desktop.MainWindow <- ReplayWindow.create "replay-live" directory
            | _ -> desktop.MainWindow <- MainWindow()
        | _ -> ()

        base.OnFrameworkInitializationCompleted()

module Program =
    [<EntryPoint; STAThread>]
    let main args =
        AppBuilder.Configure<App>().UsePlatformDetect().StartWithClassicDesktopLifetime(args)
