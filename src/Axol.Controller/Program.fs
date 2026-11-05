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
        planningService |> Option.defaultWith (fun () -> new AppPlanningHost())

    let video = VideoRuntime()
    let arms = ArmRuntime()
    let workspace = defaultArg armWorkspace (ArmWorkspace.Default())
    let http = new Net.Http.HttpClient()
    let chat = defaultArg armChat (CosmosArmChat(http) :> IArmChat)
    let cameras = CameraPanel(video)
    let motionCanvas = MotionCanvas()
    let taskServices = new TaskServices()
    let taskStorage = defaultArg taskWorkspacePath (TaskWorkspaceStore.path ())
    let mutable taskWorkspace = TaskWorkspace.empty
    let mutable posePanel = PosePanelState.empty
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
                        remoteTimeoutMilliseconds = settings.RemoteTimeoutMilliseconds
                    )
                    :> IRobotSession)
        )

    let timer = DispatcherTimer(Interval = TimeSpan.FromMilliseconds 20.0)
    let mutable pressed: Set<Key> = Set.empty
    let mutable dispatch: (Msg -> unit) option = None
    let mutable closing = false
    let mutable closeApproved = false
    let mutable controlUiAt = 0L
    let mutable publishedControls: (RuntimeSnapshot * ArmSnapshot) option = None

    let notifications =
        WindowNotificationManager(
            this,
            Position = NotificationPosition.TopRight,
            MaxItems = 3,
            Margin = Thickness(12., 88., 12., 12.)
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
                                                send (PoseControls(OpenPosePanel None))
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

    let stop cause =
        pressed <- Set.empty

        match cause with
        | WindowDeactivated
        | TextEntryFocused -> runtime.SuspendDriving()
        | _ -> runtime.Stop()

        let background = TaskWorkspace.background taskWorkspace

        match cause with
        | WindowDeactivated
        | TextEntryFocused when background -> ()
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
                && posePanel.IsOpen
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
            dispatch |> Option.iter (fun send -> send (Work(TaskClock now)))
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
                    | Key.PageUp, _ when posePanel.IsOpen && posePanel.Expanded.Contains "CenterLift" ->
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

                if not closing then
                    closing <- true
                    nativeMove.End()
                    timer.Stop()
                    stop WindowClosing

                    async {
                        do! arms.DisconnectAsync() |> Async.AwaitTask
                        do! video.StopAsync() |> Async.AwaitTask
                        do! connection.DisconnectAsync() |> Async.AwaitTask
                        do! planningHost.StopAsync() |> Async.AwaitTask

                        Dispatcher.UIThread.Post(
                            Action(fun () ->
                                closeApproved <- true
                                this.Close())
                        )
                    }
                    |> Async.StartImmediate)

        this.Closed.Add(fun _ ->
            PolicyPreview.close ()
            cameras.Stop()
            Win32Properties.RemoveWndProcHookCallback(this, nativeWindowHook)
            (nativeMove :> IDisposable).Dispose()
            timer.Stop()
            (runtime :> IDisposable).Dispose())

        this.Closed.Add(fun _ ->
            http.Dispose()
            (taskServices :> IDisposable).Dispose())

        connection.Changed.Add(fun value ->
            Dispatcher.UIThread.Post(
                Action(fun () -> dispatch |> Option.iter (fun send -> send (SessionChanged value)))
            ))

        video.Changed.Add(fun value ->
            Dispatcher.UIThread.Post(Action(fun () -> dispatch |> Option.iter (fun send -> send (VideoChanged value)))))

        planningHost.Progress.Add(fun update ->
            Dispatcher.UIThread.Post(
                Action(fun () -> dispatch |> Option.iter (fun send -> send (AppPlanningProgressChanged update)))
            ))

        arms.PolicyReceived.Add(fun (status, raw) ->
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
            let handle message =
                match message with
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
                | EnableArms when not (driveKeysReleased ()) ->
                    send (InputRejected "Release drive keys before enabling arms.")
                | StartNavigationStep when not (driveKeysReleased ()) ->
                    send (InputRejected "Release all drive keys before navigation Start.")
                | PolicyInitialize
                | PolicyRunSegment
                | StartNavigationStep
                | StartReviewedPlan ->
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
            operatorState <- model.Operator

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
                model, Cmd.batch [ commands; notify false (ControllerNotifications.initial model) ])
            (fun message before ->
                let after, commands = update message before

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
        | :? IClassicDesktopStyleApplicationLifetime as desktop -> desktop.MainWindow <- MainWindow()
        | _ -> ()

        base.OnFrameworkInitializationCompleted()

module Program =
    [<EntryPoint; STAThread>]
    let main args =
        AppBuilder.Configure<App>().UsePlatformDetect().StartWithClassicDesktopLifetime(args)
