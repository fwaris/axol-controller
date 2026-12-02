namespace Axol.Controller.Tests

open System.IO
open Avalonia
open Avalonia.Controls
open Avalonia.Controls.Notifications
open Avalonia.Headless
open Avalonia.Input
open Avalonia.Input.Platform
open Avalonia.VisualTree
open Avalonia.Threading
open Axol.Controller
open Axol.Client
open Xunit

module ViewTests =
    let private assertTaskCardsKeepTheirIdentityAfterEditing () =
        let initial = TaskFixtures.ready ReviewInference

        let current =
            { initial.Workspace.Cards.Head with
                Instruction = "Current cup task" }

        let older =
            { TaskFixtures.card ContinuousTask with
                Instruction = "Older cup task" }

        let pending = System.Collections.Generic.Queue<Msg>()
        let host = ContentControl()
        let observation = ObservationPanel(StackPanel(), MotionCanvas())
        let mutable previous = None

        let mutable model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Cards = [ current; older ] } }

        let render () =
            observation.Update(model, pending.Enqueue)
            let next = WorkspaceView.view model pending.Enqueue observation
            Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some next)
            previous <- Some next
            Dispatcher.UIThread.RunJobs()

        let controls () =
            host.GetVisualDescendants() |> Seq.toList

        let modes () =
            controls ()
            |> List.choose (function
                | :? ComboBox as combo when
                    combo.Name
                    |> Option.ofObj
                    |> Option.exists (fun name -> name.StartsWith("TaskMode-"))
                    ->
                    Some combo
                | _ -> None)

        render ()
        let window = Window(Content = host, Width = 1360., Height = 940.)

        try
            window.Show()
            Dispatcher.UIThread.RunJobs()
            Assert.Equal(2, (modes ()).Length)
            let edited, effects = TaskState.update (EditTask older.Id) model
            Assert.Single effects |> ignore
            Assert.Contains(SaveTaskWorkspace, effects)
            model <- edited
            render ()
            Assert.Equal(older.Instruction, model.Workspace.Draft)
            Assert.Single(model.Workspace.Cards) |> ignore

            for mode in [ ContinuousTask; ReviewInference; ContinuousTask; ReviewInference ] do
                model <- TaskState.update (TaskModeChanged mode) model |> fst
                render ()
                let combo = Assert.Single(modes ())
                Assert.Equal("TaskMode-" + string current.Id, combo.Name)
                Assert.Equal(0, combo.SelectedIndex)

                let buttons =
                    controls ()
                    |> List.choose (function
                        | :? Button as value -> Some value
                        | _ -> None)

                let preview =
                    Assert.Single(buttons |> List.filter (fun b -> b.Name = "PreviewDraft"))

                Assert.Equal("Preview", string preview.Content)
                Assert.True preview.IsEnabled
                Assert.DoesNotContain(buttons, fun b -> b.Name = "EditTask-" + string older.Id)

                let edit =
                    Assert.Single(buttons |> List.filter (fun b -> b.Name = "EditTask-" + string current.Id))

                pending.Clear()
                edit.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                Assert.Contains(Work(EditTask current.Id), pending)
        finally
            window.Close()

    let private assertVisualizationPlaybackDoesNotScrubItself () =
        let initial = TaskFixtures.ready ReviewInference
        let pending = System.Collections.Generic.Queue<Msg>()
        let host = ContentControl()
        let cameras = StackPanel()
        let canvas = MotionCanvas()
        let observation = ObservationPanel(cameras, canvas)
        let mutable previous = None

        let mutable model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run = None
                        Visualization =
                            VisualizationReady
                                { Generation = System.Guid.NewGuid()
                                  ModelId = TaskFixtures.preview.ModelId
                                  Duration = 4.
                                  Links = List.replicate 33 TaskFixtures.preview.Links.Head
                                  GrippersMeasured = false
                                  SurfaceAudit = None
                                  IllustratedPose = None
                                  Depth = None
                                  CorrectedLinks = [] } } }

        let render () =
            observation.Update(model, pending.Enqueue)
            let next = WorkspaceView.view model pending.Enqueue observation
            Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some next)
            previous <- Some next

        let drain () =
            Dispatcher.UIThread.RunJobs()
            let mutable count = 0

            while pending.Count > 0 && count < 100 do
                let message = pending.Dequeue()

                match message with
                | Work action -> model <- TaskState.update action model |> fst
                | _ -> ()

                render ()
                Dispatcher.UIThread.RunJobs()
                count <- count + 1

            Assert.Empty pending

        render ()
        let window = Window(Content = host, Width = 1360., Height = 940.)

        try
            window.Show()
            drain ()

            let play () =
                let button =
                    window.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? Button as button when button.Name = "PlayTaskPreview" -> Some button
                        | _ -> None)

                button.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                drain ()

            for _ in 1..2 do
                play ()

                for step in 1..40 do
                    let timestamp =
                        model.Workspace.PreviewStarted
                        + int64 (float System.Diagnostics.Stopwatch.Frequency * float step / 10.)

                    model <- TaskState.update (WorkspaceDisplayClock timestamp) model |> fst
                    render ()
                    drain ()
                    Assert.Equal(float step / 40., model.Workspace.PreviewPosition, 5)

                Assert.False model.Workspace.PreviewPlaying
                Assert.False model.Workspace.PreviewCompleted
        finally
            window.Close()

    let private assertWindowSavesCompleteRetypedCredentials () =
        let password = "test-only-password"
        let mutable saved = LoginSecrets(password.Substring(0, password.Length - 1), "")

        let vault =
            { new ICredentialStore with
                member _.Read _ = Some saved
                member _.Write(_, _, value) = saved <- value
                member _.Delete _ = () }

        let directory =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", System.Guid.NewGuid().ToString())

        let repository = SettingsRepository(Path.Combine(directory, "settings.json"), vault)

        repository.Save(
            { ConnectionSettings.defaults with
                Username = "operator" },
            saved
        )

        let window =
            MainWindow(repository, taskWorkspacePath = Path.Combine(directory, "tasks.json"))

        let button name =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? Button as button when button.Name = name || string button.Content = name -> Some button
                | _ -> None)

        try
            window.Show()
            Dispatcher.UIThread.RunJobs()
            (button "SetupTab").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
            Dispatcher.UIThread.RunJobs()

            let input =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? TextBox as box when box.PasswordChar <> System.Char.MinValue -> Some box
                    | _ -> None)

            for text in [ password; "test-only-other-password"; password ] do
                input.Focus() |> ignore
                input.SelectAll()

                // Use actual text-input events through MainWindow's Elmish loop,
                // including the first correction of an already truncated value.
                for character in text do
                    window.KeyTextInput(string character)
                    Dispatcher.UIThread.RunJobs()

                Assert.Equal(text, input.Text)
                (button "Save settings").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                let deadline = System.DateTime.UtcNow.AddSeconds 3.

                while saved.Password <> text && System.DateTime.UtcNow < deadline do
                    Dispatcher.UIThread.RunJobs()
                    System.Threading.Thread.Sleep 10

                Assert.Equal(text, saved.Password)
        finally
            window.Close()
            Dispatcher.UIThread.RunJobs()

    let private assertGripperClearanceSurvivesRestart () =
        let directory =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", System.Guid.NewGuid().ToString())

        let path = Path.Combine(directory, "tasks.json")

        let vault =
            { new ICredentialStore with
                member _.Read _ = None
                member _.Write(_, _, _) = ()
                member _.Delete _ = () }

        let repository = SettingsRepository(Path.Combine(directory, "settings.json"), vault)

        TaskWorkspaceStore.saveTo
            path
            TaskWorkspace.empty
            { PolicyTrial.empty with
                TableHeight = "0.59" }

        let find name (window: MainWindow) =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? Control as control when control.Name = name -> Some control
                | _ -> None)

        let click name window =
            (find name window :?> Button).RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
            Dispatcher.UIThread.RunJobs()

        let openSetup () =
            let window = MainWindow(repository, taskWorkspacePath = path)
            window.Show()
            Dispatcher.UIThread.RunJobs()
            click "SetupTab" window
            (find "SetupGuards" window :?> Expander).IsExpanded <- true
            Dispatcher.UIThread.RunJobs()
            window

        let close (window: MainWindow) =
            window.Close()
            let deadline = System.DateTime.UtcNow.AddSeconds 5.

            while window.IsVisible && System.DateTime.UtcNow < deadline do
                Dispatcher.UIThread.RunJobs()
                System.Threading.Thread.Sleep 10

            Assert.False window.IsVisible

        let window = openSetup ()

        try
            click "TipHeightOn" window

            for height in [ "0.625"; "0.59" ] do
                let input = find "WorkspaceTableHeight" window :?> TextBox
                input.Focus() |> ignore
                input.SelectAll()

                for character in height do
                    window.KeyTextInput(string character)
                    Dispatcher.UIThread.RunJobs()

                let workspace, policy = TaskWorkspaceStore.loadFrom path
                Assert.Equal(height, input.Text)
                Assert.Equal(height, policy.TableHeight)
                Assert.True workspace.TipHeightEnabled
        finally
            close window

        let restarted = openSetup ()

        try
            Assert.Equal("0.59", (find "WorkspaceTableHeight" restarted :?> TextBox).Text)

            let minimum = 0.59 + Axol.Motion.SurfacePolicy.Margin

            Assert.Contains(
                restarted.GetVisualDescendants(),
                fun visual ->
                    match visual with
                    | :? TextBlock as label ->
                        label.Text = $"Tabletop {0.59:F3} m + 10 mm = {minimum:F3} m minimum for elbows and grippers in the current lift frame."
                    | _ -> false
            )

            click "TipHeightOff" restarted
        finally
            close restarted

        let workspace, policy = TaskWorkspaceStore.loadFrom path
        Assert.False workspace.TipHeightEnabled
        Assert.Equal("0.59", policy.TableHeight)

    let private assertConnectionCredentialsSurviveRetyping () =
        let pending = System.Collections.Generic.Queue<Msg>()
        let host = ContentControl()
        let mutable previous = None
        let password = "test-only-password"

        let mutable model =
            ControllerState.init
                { ConnectionSettings.defaults with
                    Username = "operator" }
                (LoginSecrets(password, ""))
                false
                None

        let render () =
            let next = ControllerView.connectionSettings model pending.Enqueue
            Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some next)
            previous <- Some next

        let drain () =
            Dispatcher.UIThread.RunJobs()
            let mutable count = 0

            while pending.Count > 0 && count < 100 do
                model <- ControllerState.update (pending.Dequeue()) model |> fst
                render ()
                Dispatcher.UIThread.RunJobs()
                count <- count + 1

            Assert.Empty pending

        render ()
        let window = Window(Content = host, Width = 800., Height = 700.)

        try
            window.Show()
            drain ()

            let selectTransport index =
                let selector =
                    window.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? ComboBox as combo when combo.Name = "RealtimeTransport" -> Some combo
                        | _ -> None)

                selector.SelectedIndex <- index
                drain ()

            for index, transport in [ 2, TmoQuic; 1, LiveKit; 0, SshTunnels ] do
                selectTransport index
                Assert.Equal(transport, model.Settings.Transport)

                let quicSettings =
                    window.GetVisualDescendants()
                    |> Seq.exists (function
                        | :? Button as button -> obj.Equals(button.Content, "QUIC transport settings")
                        | _ -> false)

                Assert.Equal((transport = TmoQuic), quicSettings)

            let input =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? TextBox as box when box.PasswordChar <> System.Char.MinValue -> Some box
                    | _ -> None)

            // Retyping a saved password must deliver the final character, even
            // when the text becomes equal to the field's original rendered value.
            for count in 0 .. password.Length do
                let value = password.Substring(0, count)
                input.Text <- value
                drain ()
                Assert.Equal(value, model.Secrets.Password)

            let _, effects = ControllerState.update Connect model

            match effects with
            | [ ConnectSession(_, secrets, _) ] -> Assert.Equal(password, secrets.Password)
            | _ -> failwith "Expected Connect with the complete retyped password"
        finally
            window.Close()

    let private assertRobotModeSwitch () =
        let pending = System.Collections.Generic.Queue<Msg>()
        let host = ContentControl()
        let cameras = StackPanel()
        let mutable previous = None

        let mutable model =
            ControllerState.init ConnectionSettings.defaults (LoginSecrets("", "")) false None

        let render () =
            let next = ControllerView.view model pending.Enqueue cameras
            Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some next)
            previous <- Some next

        let drain () =
            let mutable count = 0

            while pending.Count > 0 && count < 20 do
                model <- ControllerState.update (pending.Dequeue()) model |> fst
                render ()
                count <- count + 1

            Assert.Empty pending

        render ()
        let window = Window(Content = host, Width = 1200., Height = 900.)

        try
            window.Show()
            Dispatcher.UIThread.RunJobs()

            let switch () =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? ToggleSwitch as item when item.Name = "RobotModeSwitch" -> Some item
                    | _ -> None)

            Assert.True((switch ()).IsEnabled)
            Assert.False((switch ()).IsChecked.GetValueOrDefault())
            (switch ()).IsChecked <- System.Nullable true
            drain ()
            Assert.Equal(SimulatedRobot, model.Mode)
            pending.Enqueue Connect
            drain ()
            Assert.False((switch ()).IsEnabled)
            pending.Enqueue(SessionChanged SessionSnapshot.offline)
            drain ()
            Assert.True((switch ()).IsEnabled)
            (switch ()).IsChecked <- System.Nullable false
            drain ()
            Assert.Equal(RealRobot, model.Mode)
            let directory = Path.Combine(Path.GetTempPath(), "Axol.Tests", "mode-switch")
            Directory.CreateDirectory directory |> ignore
            AvaloniaHeadlessPlatform.ForceRenderTimerTick()
            use frame = window.CaptureRenderedFrame() |> Option.ofObj |> Option.get
            frame.Save(Path.Combine(directory, "connection-mode.png"))
        finally
            window.Close()

    let private assertArmPanelSettles () =
        let pending = System.Collections.Generic.Queue<Msg>()
        let host = ContentControl()
        let cameras = StackPanel()
        let mutable previous = None

        let mutable model =
            ControllerState.init ConnectionSettings.defaults (LoginSecrets("", "")) false None

        model <-
            { model with
                SettingsOpen = false
                RobotSection = RobotPoses
                Workspace =
                    { model.Workspace with
                        Page = ManualPage }
                PosePanel =
                    { model.PosePanel with
                        Expanded = Set.ofList [ "CosmosControls"; "JointControls"; "ArmDiagnostics" ] }
                Session = Connected None }

        let render () =
            let next = WorkspaceView.view model pending.Enqueue cameras
            Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some next)
            previous <- Some next

        let drain () =
            let mutable processed = 0
            let messages = System.Collections.Generic.List<string>()

            while pending.Count > 0 && processed < 40 do
                let message = pending.Dequeue()
                messages.Add(sprintf "%A" message)
                model <- ControllerState.update message model |> fst
                render ()
                processed <- processed + 1

            Assert.True(pending.Count = 0, "View feedback did not settle: " + String.concat " / " messages)

        render ()
        let window = Window(Content = host)

        try
            window.Show()
            Dispatcher.UIThread.RunJobs()

            let textbox watermark =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? TextBox as item when string item.Watermark = watermark -> Some item
                    | _ -> None)

            let showPoseTools () =
                pending.Enqueue(OpenRobotSection RobotPoses)
                pending.Enqueue(PoseControls(ExpandPoseSection("CosmosControls", true)))
                pending.Enqueue(PoseControls(ExpandPoseSection("ArmDiagnostics", true)))
                drain ()
                Dispatcher.UIThread.RunJobs()

            let showPage page =
                model <-
                    { model with
                        Workspace = { model.Workspace with Page = page } }

                render ()
                Dispatcher.UIThread.RunJobs()
                drain ()

            Assert.DoesNotContain(
                window.GetVisualDescendants(),
                fun item ->
                    match item with
                    | :? Expander as panel ->
                        List.contains (string panel.Header) [ "Saved poses"; "SDK recovery"; "Fold arms" ]
                    | :? TextBox as field -> string field.Watermark = "OpenAI-compatible /v1 base URL"
                    | _ -> false
            )

            showPage SetupPage
            pending.Enqueue(PoseControls(ExpandPoseSection("SetupCosmos", true)))
            drain ()
            Dispatcher.UIThread.RunJobs()
            (textbox "OpenAI-compatible /v1 base URL").Text <- "http://model-server:8000/v1"
            drain ()
            (textbox "Served model name").Text <- "cosmos-edge-test"
            drain ()
            Assert.Equal("http://model-server:8000/v1", model.ArmWorkspace.Chat.BaseUrl)
            Assert.Equal("cosmos-edge-test", model.ArmWorkspace.Chat.Model)
            showPage ManualPage
            pending.Enqueue(OpenRobotSection RobotJoints)
            drain ()
            (textbox "Joint step (degrees)").Text <- "0.5"
            drain ()
            Assert.Equal("0.5", model.JointStepDegrees)

            let pose = ArmPose.ofValues (List.replicate 14 0.0)

            let telemetry =
                { Generation = System.Guid.NewGuid()
                  Epoch = 1L
                  Phase = HoldingArms
                  Enabled = true
                  ModeActive = true
                  Measured = pose
                  Target = pose
                  CapturedAt = System.Diagnostics.Stopwatch.GetTimestamp()
                  ModelId = String.replicate 64 "a"
                  Simulation = true
                  Plan = None
                  Fault = None
                  Reason = "Holding the measured pose"
                  LowestParts = None
                  MaxErrorRadians = 0.0 }

            for epoch in 1L .. 20L do
                let latest =
                    if epoch % 2L = 0L then
                        { telemetry with
                            Phase = FaultedArms
                            Fault = Some "Simulated telemetry fault" }
                    else
                        telemetry

                pending.Enqueue(
                    ControlsSampled(
                        RuntimeSnapshot.offline,
                        ArmsConnected
                            { latest with
                                Epoch = epoch
                                CapturedAt = System.Diagnostics.Stopwatch.GetTimestamp() }
                    )
                )

                pending.Enqueue Stop
                pending.Enqueue Stop
                drain ()

            pending.Enqueue Stop
            pending.Enqueue Stop
            drain ()
            Assert.Equal("http://model-server:8000/v1", model.ArmWorkspace.Chat.BaseUrl)
            Assert.Equal("cosmos-edge-test", model.ArmWorkspace.Chat.Model)
            Assert.Equal("0.5", (textbox "Joint step (degrees)").Text)

            pending.Enqueue(
                ControlsSampled(
                    RuntimeSnapshot.offline,
                    ArmsConnected
                        { telemetry with
                            Epoch = 21L
                            CapturedAt = System.Diagnostics.Stopwatch.GetTimestamp() }
                )
            )

            pending.Enqueue(WorkspaceClearChanged true)
            drain ()

            let row =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? Grid as panel when panel.Name = "joint-LeftArm-Wrist2" -> Some panel
                    | _ -> None)

            let increase =
                row.GetVisualDescendants()
                |> Seq.pick (function
                    | :? Button as button when string button.Content = "+" -> Some button
                    | _ -> None)

            Assert.True increase.IsEnabled
            increase.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
            Assert.Contains(NudgeJointStep(LeftArm, Wrist2, IncreaseAngle), pending.ToArray())
            drain ()
            Assert.True model.JointNudge.IsSome

            Assert.DoesNotContain(
                window.GetVisualDescendants(),
                fun item ->
                    match item with
                    | :? Button as button -> string button.Content = "+" && button.IsEnabled
                    | _ -> false
            )

            match model.ArmProposal with
            | ProposedArmAction(AdjustJoint(LeftArm, Wrist2, delta), _) ->
                Assert.Equal(0.5 * System.Math.PI / 180.0, delta)
            | _ -> failwith "The joint row button must plan its own joint without stale callbacks"

            showPoseTools ()
            pending.Enqueue(ArmTextChanged "raise the left hand 2 inches")

            model <-
                { model with
                    ArmHistory =
                        [ "user", "raise the left hand 2 inches"
                          "assistant", "Propose raising it 5.08 cm" ] }

            drain ()

            let chatButton title =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? Button as button when string button.Content = title -> Some button
                    | _ -> None)

            let copyChat = chatButton "Copy Cosmos chat"
            Assert.True copyChat.IsEnabled
            copyChat.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
            Assert.Contains(CopyCosmosChat, pending.ToArray())
            drain ()
            let copyDiagnostics = chatButton "Copy arm diagnostics"
            Assert.True copyDiagnostics.IsEnabled
            copyDiagnostics.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
            Assert.Contains(CopyArmDiagnostics, pending.ToArray())
            drain ()
            let clearChat = chatButton "Clear Cosmos chat"
            clearChat.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
            drain ()
            Assert.Empty model.ArmHistory
            Assert.Equal("", (textbox "e.g. raise the left hand 5 cm and hold").Text)
            Assert.False((chatButton "Copy Cosmos chat").IsEnabled)
        finally
            window.Close()

    let private assertOwnedSimulationStartup (repository: SettingsRepository) =
        let oldMode = System.Environment.GetEnvironmentVariable "AXOL_MODE"
        let oldEndpoint = System.Environment.GetEnvironmentVariable "AXOL_ENDPOINT"

        let window =
            try
                System.Environment.SetEnvironmentVariable("AXOL_MODE", "simulation")
                System.Environment.SetEnvironmentVariable("AXOL_ENDPOINT", null)

                MainWindow(
                    settingsRepository = repository,
                    taskWorkspacePath =
                        Path.Combine(Path.GetTempPath(), "Axol.Tests", System.Guid.NewGuid().ToString(), "tasks.json")
                )
            finally
                System.Environment.SetEnvironmentVariable("AXOL_MODE", oldMode)
                System.Environment.SetEnvironmentVariable("AXOL_ENDPOINT", oldEndpoint)

        let connect () =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? Button as button when button.Name = "WorkspaceConnect" -> Some button
                | _ -> None)

        let images () =
            window.GetVisualDescendants()
            |> Seq.choose (function
                | :? Image as image -> Some image
                | _ -> None)
            |> Seq.filter (fun image -> not (isNull image.Source))
            |> Seq.length

        let label text =
            window.GetVisualDescendants()
            |> Seq.exists (function
                | :? TextBlock as label -> label.Text = text
                | _ -> false)

        let waitFor description predicate =
            let deadline = System.DateTime.UtcNow.AddSeconds 10.

            while not (predicate ()) && System.DateTime.UtcNow < deadline do
                for item in window.GetVisualDescendants() do
                    match item with
                    | :? CameraPanel as panel -> panel.RefreshFrames()
                    | _ -> ()

                Dispatcher.UIThread.RunJobs()
                System.Threading.Thread.Sleep 20

            let labels =
                window.GetVisualDescendants()
                |> Seq.choose (function
                    | :? TextBlock as label -> label.Text |> Option.ofObj
                    | _ -> None)
                |> String.concat " / "

            Assert.True(predicate (), description + ": " + labels + "; live images: " + string (images ()))

        try
            window.Show()
            Dispatcher.UIThread.RunJobs()
            Assert.True(label "SIMULATION")

            for _ in 1..2 do
                let startup = System.Diagnostics.Stopwatch.StartNew()
                (connect ()).RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))

                waitFor "Simulation without an external endpoint did not start its local services" (fun () ->
                    label "● Connected   " && images () = 3)

                let directory = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../../temp"))
                Directory.CreateDirectory directory |> ignore

                File.AppendAllText(
                    Path.Combine(directory, "video-startup-times.txt"),
                    $"{startup.Elapsed.TotalSeconds:F2}s\n"
                )

                let canvas =
                    window.GetVisualDescendants()
                    |> Seq.tryPick (function
                        | :? MotionCanvas as canvas -> Some canvas
                        | _ -> None)

                let cameraPanel =
                    window.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? CameraPanel as panel -> Some panel
                        | _ -> None)

                let canvasParent =
                    canvas |> Option.bind (fun canvas -> canvas.GetVisualParent() |> Option.ofObj)

                let cameraParent = cameraPanel.GetVisualParent()
                let presentedBefore = cameraPanel.PresentedFrameCount

                let bitmap =
                    cameraPanel.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? Image as image ->
                            match image.Source with
                            | :? Avalonia.Media.Imaging.Bitmap as bitmap -> Some bitmap
                            | _ -> None
                        | _ -> None)

                let pixelHash () =
                    use bytes = new MemoryStream()
                    bitmap.Save bytes

                    System.Security.Cryptography.SHA256.HashData(bytes.ToArray())
                    |> System.Convert.ToHexString

                let initialPixels = pixelHash ()
                let mutable blankFrames = 0
                let mutable replacements = 0

                let subscriptions =
                    cameraPanel.GetVisualDescendants()
                    |> Seq.choose (function
                        | :? Image as image when not (isNull image.Source) ->
                            Some(
                                image.PropertyChanged.Subscribe(fun change ->
                                    if change.Property = Image.SourceProperty then
                                        if isNull image.Source then
                                            blankFrames <- blankFrames + 1
                                        else
                                            replacements <- replacements + 1)
                            )
                        | _ -> None)
                    |> Seq.toList

                try
                    let imageArea () =
                        cameraPanel.GetVisualDescendants()
                        |> Seq.choose (function
                            | :? Image as image ->
                                image.Source
                                |> Option.ofObj
                                |> Option.map (fun source ->
                                    let size = source.Size

                                    let scale =
                                        min (image.Bounds.Width / size.Width) (image.Bounds.Height / size.Height)

                                    size.Width * size.Height * scale * scale)
                            | _ -> None)
                        |> Seq.sum

                    let areaAt width height =
                        window.Width <- width
                        window.Height <- height
                        Dispatcher.UIThread.RunJobs()
                        AvaloniaHeadlessPlatform.ForceRenderTimerTick()
                        Assert.True(cameraPanel.IsEffectivelyVisible, "An empty preview hid the live cameras")

                        Assert.True(
                            cameraPanel.Bounds.Height > height * 0.6,
                            "The cameras did not fill the available height"
                        )

                        imageArea ()

                    let compactArea = areaAt 1000. 730.
                    let normalArea = areaAt 1360. 940.
                    let largeArea = areaAt 1920. 1080.
                    Assert.True(normalArea > compactArea * 1.5, "Images did not grow with the window")
                    Assert.True(largeArea > normalArea * 1.2, "Wide windows did not enlarge the images")

                    for step in 1..60 do
                        window.Width <- if step % 3 = 0 then 1360. else 1000.
                        Dispatcher.UIThread.RunJobs()

                        let name =
                            if step % 2 = 0 then
                                "ShowLiveCameras"
                            else
                                "ShowMotionPreview"

                        let toggle =
                            window.GetVisualDescendants()
                            |> Seq.pick (function
                                | :? Button as button when button.Name = name -> Some button
                                | _ -> None)

                        toggle.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                        cameraPanel.RefreshFrames()
                        Dispatcher.UIThread.RunJobs()
                        AvaloniaHeadlessPlatform.ForceRenderTimerTick()

                        canvas
                        |> Option.iter (fun canvas -> Assert.Same(Option.toObj canvasParent, canvas.GetVisualParent()))

                        Assert.Same(cameraParent, cameraPanel.GetVisualParent())
                        System.Threading.Thread.Sleep 50

                    // Capture/decoding must continue independently of a delayed
                    // UI thread and present the newest pixels before expiry.
                    System.Threading.Thread.Sleep 1100
                    cameraPanel.RefreshFrames()
                    Dispatcher.UIThread.RunJobs()
                    Assert.Equal(0, blankFrames)
                    Assert.Equal(0, replacements)
                    Assert.NotEqual<string>(initialPixels, pixelHash ())

                    Assert.True(
                        cameraPanel.PresentedFrameCount >= presentedBefore + 9L,
                        "Camera frames did not continue during resize and view switching"
                    )
                finally
                    subscriptions |> List.iter _.Dispose()

                (connect ()).RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))

                waitFor "Owned simulation did not disconnect and clear its camera frames" (fun () ->
                    string (connect ()).Content = "Connect" && images () = 0)
        finally
            window.Close()
            waitFor "Owned simulation window did not finish cleanup" (fun () -> not window.IsVisible)

    let private assertReconnect (repository: SettingsRepository) root videoPort =
        use planningService = new Axol.Motion.AppPlanningHost()
        let controlPort = videoPort - 1

        let start =
            System.Diagnostics.ProcessStartInfo(Path.Combine(root, ".venv/Scripts/python.exe"))

        start.UseShellExecute <- false
        start.CreateNoWindow <- true
        start.RedirectStandardOutput <- true

        let interlock =
            Path.Combine(Path.GetTempPath(), "axol-ui-" + System.Guid.NewGuid().ToString("N"))

        start.Environment["AXOL_CONTROLLER_INTERLOCK"] <- interlock
        start.ArgumentList.Add(Path.Combine(root, "robot/adapter.py"))
        start.ArgumentList.Add "--simulate"
        start.ArgumentList.Add "--port"
        start.ArgumentList.Add(string controlPort)
        use server = System.Diagnostics.Process.Start start |> Option.ofObj |> Option.get

        let armsStart =
            System.Diagnostics.ProcessStartInfo(Path.Combine(root, ".venv/Scripts/python.exe"))

        armsStart.UseShellExecute <- false
        armsStart.Environment["AXOL_APP_PLANNER_PORT"] <- string planningService.Port
        armsStart.Environment["AXOL_APP_PLANNER_TOKEN"] <- planningService.Token
        armsStart.CreateNoWindow <- true
        armsStart.RedirectStandardOutput <- true
        armsStart.Environment["AXOL_CONTROLLER_INTERLOCK"] <- interlock

        for argument in
            [ Path.Combine(root, "robot/arm_server.py")
              "--simulate"
              "--port"
              string (videoPort + 1) ] do
            armsStart.ArgumentList.Add argument

        use armsServer =
            System.Diagnostics.Process.Start armsStart |> Option.ofObj |> Option.get

        try
            server.StandardOutput.ReadLineAsync().WaitAsync(System.TimeSpan.FromSeconds 5.0).GetAwaiter().GetResult()
            |> ignore

            armsServer.StandardOutput
                .ReadLineAsync()
                .WaitAsync(System.TimeSpan.FromSeconds 5.0)
                .GetAwaiter()
                .GetResult()
            |> ignore

            let oldMode = System.Environment.GetEnvironmentVariable "AXOL_MODE"
            let oldEndpoint = System.Environment.GetEnvironmentVariable "AXOL_ENDPOINT"
            let mutable liftKey = false
            let logs = Directory.CreateTempSubdirectory("axol-lift-test-")
            let history = Path.Combine(logs.FullName, "lift-history.jsonl")
            File.WriteAllText(history, String.replicate 65536 "x")

            let window =
                try
                    System.Environment.SetEnvironmentVariable("AXOL_MODE", "simulation")
                    System.Environment.SetEnvironmentVariable("AXOL_ENDPOINT", $"ws://127.0.0.1:{controlPort}/control")

                    let workspace =
                        ArmWorkspace(
                            Path.Combine(
                                Path.GetTempPath(),
                                "Axol.Tests",
                                System.Guid.NewGuid().ToString(),
                                "poses.json"
                            )
                        )

                    let chat =
                        { new IArmChat with
                            member _.ProposeAsync(_, request, _) =
                                System.Threading.Tasks.Task.FromResult(
                                    Ok(
                                        ArmChat.explicitProposal request.Text
                                        |> Option.defaultValue (
                                            SuggestArmAction(HoldCurrent, "Hold here without moving")
                                        )
                                    )
                                ) }

                    MainWindow(
                        settingsRepository = repository,
                        planningService = planningService,
                        taskWorkspacePath =
                            Path.Combine(
                                Path.GetTempPath(),
                                "Axol.Tests",
                                System.Guid.NewGuid().ToString(),
                                "tasks.json"
                            ),
                        armWorkspace = workspace,
                        armChat = chat,
                        driveKeysReleased = (fun () -> true),
                        simulatedLiftKey = (fun () -> liftKey),
                        diagnosticDirectory = logs.FullName
                    )
                finally
                    System.Environment.SetEnvironmentVariable("AXOL_MODE", oldMode)
                    System.Environment.SetEnvironmentVariable("AXOL_ENDPOINT", oldEndpoint)

            let button name =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? Button as item when item.Content :? string && string item.Content = name -> Some item
                    | _ -> None)

            let label text =
                window.GetVisualDescendants()
                |> Seq.exists (function
                    | :? TextBlock as item -> item.Text = text
                    | _ -> false)

            let images () =
                window.GetVisualDescendants()
                |> Seq.choose (function
                    | :? Image as item -> Some item
                    | _ -> None)
                |> Seq.toList

            let waitFor description predicate =
                let deadline = System.DateTime.UtcNow.AddSeconds 8.0

                while not (predicate ()) && System.DateTime.UtcNow < deadline do
                    for item in window.GetVisualDescendants() do
                        match item with
                        | :? CameraPanel as panel -> panel.RefreshFrames()
                        | _ -> ()

                    // Run a real dispatcher turn so the input and telemetry timers fire.
                    use slice =
                        new System.Threading.CancellationTokenSource(System.TimeSpan.FromMilliseconds 20.)

                    Dispatcher.UIThread.MainLoop slice.Token

                let labels =
                    window.GetVisualDescendants()
                    |> Seq.choose (function
                        | :? TextBlock as item -> item.Text |> Option.ofObj
                        | :? TextBox as item when item.Name = "ErrorDetails" -> item.Text |> Option.ofObj
                        | _ -> None)
                    |> String.concat " / "

                Assert.True(predicate (), description + ": " + labels)

            try
                window.Show()
                Dispatcher.UIThread.RunJobs()

                let manualTab =
                    window.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? Button as button when button.Name = "WheelsTab" -> Some button
                        | _ -> None)

                manualTab.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                Dispatcher.UIThread.RunJobs()

                for cycle in 1..3 do
                    Assert.True((button "Connect").IsEnabled)
                    (button "Connect").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                    waitFor "Simulated session did not connect disarmed" (fun () -> label "● Connected   ")
                    Assert.True((button "Disconnect").IsEnabled)

                    if cycle = 1 then
                        window.Activate()

                        waitFor "Read-only arm connection did not deliver telemetry" (fun () ->
                            window.ArmSnapshot.Telemetry
                            |> Option.exists (fun arm -> arm.Phase = ReadOnlyArms))

                        (button "Robot").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                        Dispatcher.UIThread.RunJobs()

                        waitFor "Joint control activation did not become available" (fun () ->
                            (button "Enable both-arm hold").IsEnabled)

                        Assert.True(
                            window.GetVisualDescendants()
                            |> Seq.exists (function
                                | :? SelectableTextBlock as item -> item.Text = "Left arm · step per click (degrees)"
                                | _ -> false)
                        )

                        (button "Enable both-arm hold")
                            .RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))

                        waitFor "Arms mode did not prepare current-pose hold" (fun () ->
                            window.ArmSnapshot.Telemetry
                            |> Option.exists (fun arm -> arm.Enabled && arm.Phase = HoldingArms))

                        // Exercise the real one-click path through the app, planning
                        // host, adapter validation, Start and execution receipts.
                        let beforeNudge = window.ArmSnapshot.Telemetry.Value.Measured.Left[4]
                        (button "Robot").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                        Dispatcher.UIThread.RunJobs()

                        let jointRow =
                            window.GetVisualDescendants()
                            |> Seq.pick (function
                                | :? Grid as panel when panel.Name = "joint-LeftArm-Wrist1" -> Some panel
                                | _ -> None)

                        let nudge =
                            jointRow.GetVisualDescendants()
                            |> Seq.pick (function
                                | :? Button as item when string item.Content = "+" -> Some item
                                | _ -> None)

                        Assert.True nudge.IsEnabled
                        nudge.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                        Dispatcher.UIThread.RunJobs()

                        Assert.DoesNotContain(
                            window.GetVisualDescendants(),
                            fun item ->
                                match item with
                                | :? Button as button -> string button.Content = "+" && button.IsEnabled
                                | _ -> false
                        )

                        waitFor "One-click joint nudge never started" (fun () ->
                            window.ArmSnapshot.Telemetry
                            |> Option.exists (fun arm -> arm.Phase = MovingArms))

                        waitFor "One-click joint nudge did not move and hold" (fun () ->
                            window.ArmSnapshot.Telemetry
                            |> Option.exists (fun arm ->
                                arm.Phase = HoldingArms
                                && arm.Plan.IsNone
                                && abs (arm.Measured.Left[4] - beforeNudge - System.Math.PI / 180.) < 0.001))

                        waitFor "Joint buttons stayed disabled after holding" (fun () ->
                            window.GetVisualDescendants()
                            |> Seq.exists (function
                                | :? Button as item -> string item.Content = "+" && item.IsEnabled
                                | _ -> false))

                        (button "Base & lift").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                        Dispatcher.UIThread.RunJobs()
                        (button "Enable Wheels").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))

                        waitFor "Wheels mode did not establish current-pose hold" (fun () ->
                            window.ArmSnapshot.Telemetry
                            |> Option.exists (fun arm -> arm.Phase = OperatorWheelHold))

                        (button "Stop & park").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))

                        waitFor "Arms mode did not return without reconnecting" (fun () ->
                            window.ArmSnapshot.Telemetry
                            |> Option.exists (fun arm -> arm.Phase = HoldingArms))

                        (button "Base & lift").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                        Dispatcher.UIThread.RunJobs()

                        let expander =
                            window.GetVisualDescendants()
                            |> Seq.pick (function
                                | :? Expander as e when e.Name = "CenterLift" -> Some e
                                | _ -> None)

                        expander.IsExpanded <- true
                        Dispatcher.UIThread.RunJobs()

                        waitFor "Lift preparation did not become available" (fun () ->
                            (button "Park & hold for lift").IsEnabled)

                        (button "Park & hold for lift")
                            .RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))

                        waitFor "Column did not accept neutral input" (fun () ->
                            label "Hold Page Up to raise. Release to stop and check depth.")

                        liftKey <- true

                        waitFor "Held key did not raise simulated column" (fun () ->
                            label "Raising center column · release Page Up to stop")

                        liftKey <- false

                        waitFor "Released column did not request a fresh inspection" (fun () ->
                            label "Simulated lift stopped. No physical tabletop depth is available.")

                        waitFor "Lift history did not rotate" (fun () ->
                            File.Exists(history + ".1") && File.Exists(history))

                        let entry = File.ReadAllLines(history) |> Assert.Single
                        use receipt = System.Text.Json.JsonDocument.Parse entry
                        Assert.True(receipt.RootElement.GetProperty("simulation").GetBoolean())

                        Assert.Contains(
                            "board jog",
                            receipt.RootElement.GetProperty("summary").GetString()
                            |> Option.ofObj
                            |> Option.get
                        )

                        (button "Joints").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))

                        Assert.DoesNotContain(
                            window.GetVisualDescendants(),
                            fun c -> c.Name = "PreparationWorkspaceClear" || c.Name = "ManualTab"
                        )

                    if cycle < 3 then
                        waitFor "Reconnected cameras did not display all three feeds" (fun () ->
                            (images () |> List.filter (fun image -> not (isNull image.Source))).Length = 3)

                    (button "Disconnect").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))

                    waitFor "Connect remained disabled after disconnect" (fun () ->
                        window.GetVisualDescendants()
                        |> Seq.exists (function
                            | :? Button as b -> string b.Content = "Connect" && b.IsEnabled
                            | _ -> false))

                    Assert.True(label "OFFLINE")

                    Assert.True(
                        window.ArmSnapshot.Telemetry
                        |> Option.forall (fun arm -> not arm.Enabled || arm.Phase <> MovingArms)
                    )

                    Assert.True(images () |> List.forall (fun image -> isNull image.Source))
            finally
                window.Close()
                waitFor "Reconnected controller did not close" (fun () -> not window.IsVisible)

                for file in logs.EnumerateFiles() do
                    file.Delete()

                let desktopLogs = DirectoryInfo(Path.Combine(logs.FullName, "diagnostics"))

                if desktopLogs.Exists then
                    for file in desktopLogs.EnumerateFiles() do
                        file.Delete()

                    desktopLogs.Delete()

                logs.Delete()
        finally
            if not armsServer.HasExited then
                armsServer.Kill true

            armsServer.WaitForExit()

            if not server.HasExited then
                server.Kill true

            server.WaitForExit()

            for suffix in [ ".arms"; ".base"; ".base.new" ] do
                if File.Exists(interlock + suffix) then
                    File.Delete(interlock + suffix)

    let private assertNavigationApprovalSurvivesRender () =
        let pose = ArmPose.ofValues (List.replicate 14 0.0)

        let saved =
            { Id = System.Guid.NewGuid()
              Name = "Navigation camera pose"
              RobotHost = "axol"
              ModelId = String.replicate 64 "a"
              Pose = pose }

        let arm: ArmTelemetry =
            { Generation = System.Guid.NewGuid()
              Epoch = 1L
              Phase = NavigationHoldingArms
              Enabled = true
              ModeActive = true
              Measured = pose
              Target = pose
              CapturedAt = System.Diagnostics.Stopwatch.GetTimestamp()
              ModelId = saved.ModelId
              Simulation = true
              Plan = None
              Fault = None
              Reason = "Navigation hold"
              LowestParts = None
              MaxErrorRadians = 0.0 }

        let robot: RobotStatus =
            { Generation = System.Guid.NewGuid()
              Epoch = 1L
              Armed = false
              Enabled = true
              Requested = JellyMotion.zero
              Lift = None
              Parked = true
              Fault = None
              Simulation = true
              Reason = "Stopped" }

        let frame =
            { Session = System.Guid.NewGuid()
              SourceId = System.Guid.NewGuid()
              Slot = LeftWrist
              Sequence = 1L
              Width = 320
              Height = 240
              ReceivedAt = System.Diagnostics.Stopwatch.GetTimestamp()
              Jpeg = [||]
              Bgra = None }

        let target = { Frame = frame; X = 0.5; Y = 0.5 }

        let step =
            { ProposalId = System.Guid.NewGuid()
              BaseGeneration = robot.Generation
              BaseEpoch = robot.Epoch
              ArmGeneration = arm.Generation
              PoseId = saved.Id
              CameraSource = frame.SourceId
              CameraSequence = 1L
              ObservedAt = frame.ReceivedAt
              Direction = ForwardStep }

        let pending = System.Collections.Generic.Queue<Msg>()
        let effects = ResizeArray<ControllerEffect>()

        let mutable model =
            { ControllerState.init ConnectionSettings.defaults (LoginSecrets("", "")) false None with
                Session = Connected None
                Arms = ArmsConnected arm
                Runtime =
                    { Connection = ConnectionState.Connected
                      Robot = Some robot
                      Error = None }
                ClearWorkspace = true
                Navigation =
                    { Navigation.empty with
                        Stage =
                            ReviewingNavigation
                                { Step = step
                                  Evidence = "Doorway visible"
                                  Target = target }
                        HeldPose = Some saved } }

        let host = ContentControl()
        let mutable previous = None

        let render () =
            let next = NavigationView.view model pending.Enqueue
            Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some next)
            previous <- Some next

        let drain () =
            let mutable count = 0

            while pending.Count > 0 && count < 20 do
                let updated, emitted = ControllerState.update (pending.Dequeue()) model
                model <- updated
                effects.AddRange emitted
                render ()
                count <- count + 1

            Assert.Empty pending

        let window = Window(Content = host, Width = 700., Height = 900.)

        try
            render ()
            window.Show()
            Dispatcher.UIThread.RunJobs()
            drain ()

            let check =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? CheckBox as item -> Some item
                    | _ -> None)

            check.IsChecked <- System.Nullable true
            drain ()

            let start =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? Button as b when string b.Content = "Start reviewed navigation step" -> Some b
                    | _ -> None)

            Assert.True start.IsEnabled
            effects.Clear()
            start.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
            drain ()

            Assert.True(
                match model.Navigation.Stage with
                | StartingNavigation _ -> true
                | _ -> false
            )

            Assert.False check.IsEnabled

            Assert.Contains(
                effects,
                fun e ->
                    match e with
                    | ExecuteNavigationStep _ -> true
                    | _ -> false
            )

            Assert.DoesNotContain(StopWheels, effects)
            let directory = Path.Combine(Path.GetTempPath(), "Axol.Tests", "navigation")
            Directory.CreateDirectory directory |> ignore
            AvaloniaHeadlessPlatform.ForceRenderTimerTick()
            use image = window.CaptureRenderedFrame() |> Option.ofObj |> Option.get
            image.Save(Path.Combine(directory, "navigation.png"))
        finally
            window.Close()

    let private assertTimeoutRestoresControlsWithoutResizing () =
        for width, height in [ 1000., 730.; 1360., 940.; 1600., 760. ] do
            let initial = TaskFixtures.started ContinuousTask
            let run = initial.Workspace.Run.Value
            let token = System.Guid.NewGuid()

            let initial =
                { initial with
                    Operator =
                        { initial.Operator with
                            Token = Some token
                            Supported = true
                            Stage = OperatorReady ArmsMode } }

            let host = ContentControl()
            let observation = ObservationPanel(StackPanel(), MotionCanvas())
            let mutable previous = None

            let render model =
                observation.Update(model, ignore)
                let next = WorkspaceView.view model ignore observation
                Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some next)
                previous <- Some next
                Dispatcher.UIThread.RunJobs()
                AvaloniaHeadlessPlatform.ForceRenderTimerTick()

            let button name =
                host.GetVisualDescendants()
                |> Seq.choose (function
                    | :? Button as b when b.Name = name -> Some b
                    | _ -> None)
                |> Seq.exactlyOne

            let window = Window(Content = host, Width = width, Height = height)

            try
                window.Show()
                render initial
                Assert.False((button "OneChunkMode").IsEnabled)

                let expired, _ =
                    TaskState.update
                        (TaskClock(run.Started + int64 (float System.Diagnostics.Stopwatch.Frequency * 121.)))
                        initial

                render expired
                Assert.True((button "OneChunkMode").IsEnabled)
                Assert.True((button "OpenPosePanel").IsEnabled)
                Assert.True((button "FreezeRobot").IsEffectivelyVisible)
                Assert.True(expired.Operator.Token.IsNone)
            finally
                window.Close()

    let private findLayoutControl<'a when 'a :> Control> (root: Control) name : 'a =
        root.GetVisualDescendants()
        |> Seq.pick (function
            | :? Control as item when item.Name = name -> Some(item :?> 'a)
            | _ -> None)

    let private assertJointControlsDoNotJump () =
        for width, height in [ 1000., 730.; 1360., 940.; 1600., 760. ] do
            let initial = TaskFixtures.ready ReviewInference
            let arm = initial.Arms.Telemetry.Value

            let ready =
                { initial with
                    Policy =
                        { initial.Policy with
                            Stage = PolicyDisconnected }
                    Workspace =
                        { initial.Workspace with
                            Page = ManualPage
                            Compact = width < 1200. }
                    PosePanel =
                        { initial.PosePanel with
                            Expanded = Set.ofList [ "SetupAdvanced"; "JointControls" ] }
                    Operator =
                        { initial.Operator with
                            Supported = true
                            Stage = OperatorReady ArmsMode } }

            let pending, _ =
                ControllerState.update (NudgeJointStep(LeftArm, Wrist1, IncreaseAngle)) ready

            let request = pending.JointNudge.Value.Request

            let progress: Axol.Motion.PlanningUpdate =
                { Generation = arm.Generation
                  Epoch = arm.Epoch
                  Progress =
                    { RequestId = "layout-test"
                      Stage = "Checking the complete swept trajectory"
                      Completed = 10
                      Total = 100 } }

            let planning =
                { pending with
                    Arms = ArmsConnected { arm with Phase = PlanningArms }
                    AppPlanningProgress = Some progress }

            let before =
                { ready with
                    ClearWorkspace = false
                    Operator =
                        { ready.Operator with
                            Stage = OperatorInactive }
                    Arms =
                        ArmsConnected
                            { arm with
                                Enabled = false
                                Phase = ReadOnlyArms } }

            let states =
                [ ready
                  planning
                  { pending with
                      JointNudge = Some(StartingJointNudge(request, System.Guid.NewGuid())) }
                  { pending with
                      JointNudge = Some(MovingJointNudge(request, System.Guid.NewGuid()))
                      Arms = ArmsConnected { arm with Phase = MovingArms } }
                  { ready with
                      Error = Some(String.replicate 40 "Detailed failure with enough text to require scrolling. ") }
                  { ready with
                      Arms =
                          ArmsConnected
                              { arm with
                                  Measured =
                                      { arm.Measured with
                                          Left = [ -1.745; -1.; 0.; 1.; -1.745; 0.; 0. ] } } }
                  before
                  ready ]

            let host = ContentControl()
            let observation = ObservationPanel(StackPanel(), MotionCanvas())
            let mutable previous = None

            let render model =
                observation.Update(model, ignore)
                let view = WorkspaceView.view model ignore observation
                Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some view)
                previous <- Some view
                Dispatcher.UIThread.RunJobs()

            let window = Window(Content = host, Width = width, Height = height)

            let position (item: Control) =
                item.TranslatePoint(Point(0., 0.), window) |> Option.ofNullable |> Option.get

            try
                window.Show()
                render ready
                let focused = findLayoutControl<Button> host "nudge-LeftArm-Wrist1-IncreaseAngle"

                let scroll =
                    host.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? ScrollViewer as item when
                            item.GetVisualDescendants()
                            |> Seq.exists (function
                                | :? Grid as grid -> grid.Name = "joint-LeftArm-Wrist1"
                                | _ -> false)
                            ->
                            Some item
                        | _ -> None)

                let desired =
                    scroll.Offset.Y + (position focused).Y
                    - (position scroll).Y
                    - scroll.Viewport.Height * 0.5

                scroll.Offset <- Vector(0., max 0. desired)
                Dispatcher.UIThread.RunJobs()
                focused.Focus() |> ignore
                Dispatcher.UIThread.RunJobs()
                let joint = position focused
                Assert.InRange(joint.Y, 0., height - WorkspaceView.StatusAreaHeight)
                let freeze = position (findLayoutControl<Button> host "FreezeRobot")
                let enabled = position (findLayoutControl<Button> host "EnableJointControls")
                let step = position (findLayoutControl<TextBox> host "JointStepDegrees")

                let offset = scroll.Offset

                for index, state in List.indexed states do
                    render state

                    let unchanged (expected: Point) (actual: Point) =
                        let footerBounds = (findLayoutControl<Border> host "WorkspaceFooter").Bounds

                        Assert.True(
                            abs (expected.X - actual.X) <= 0.01 && abs (expected.Y - actual.Y) <= 0.01,
                            $"{width}x{height} state {index}: {expected} -> {actual}; offset {offset} -> {scroll.Offset}; footer {footerBounds}"
                        )

                    unchanged joint (position (findLayoutControl<Button> host "nudge-LeftArm-Wrist1-IncreaseAngle"))
                    unchanged enabled (position (findLayoutControl<Button> host "EnableJointControls"))
                    unchanged step (position (findLayoutControl<TextBox> host "JointStepDegrees"))
                    unchanged freeze (position (findLayoutControl<Button> host "FreezeRobot"))
                    Assert.Equal(offset, scroll.Offset)

                    Assert.Equal(
                        WorkspaceView.StatusAreaHeight,
                        (findLayoutControl<Border> host "WorkspaceFooter").Bounds.Height
                    )

                    if state.Error.IsSome then
                        let status = findLayoutControl<ScrollViewer> host "WorkspaceStatus"
                        Assert.True(status.Extent.Height > status.Viewport.Height)
            finally
                window.Close()

    [<Fact>]
    let ``desktop renders and reconnects with cameras without enabling hardware`` () =
        AppBuilder
            .Configure<App>()
            .UseSkia()
            .UseHeadless(AvaloniaHeadlessPlatformOptions(UseHeadlessDrawing = false))
            .SetupWithoutStarting()
        |> ignore

        assertJointControlsDoNotJump ()
        EndpointToleranceViewTests.``endpoint setting renders consistently and cannot edit an online session`` ()
        assertGripperClearanceSurvivesRestart ()
        assertTaskCardsKeepTheirIdentityAfterEditing ()
        assertTimeoutRestoresControlsWithoutResizing ()
        PreparationUiTests.verifyFixedSizes ()
        ReadyPoseUiTests.captureComparison ()
        TaskUiTests.renderStates ()
        TaskUiTests.assertCartesianPreviewOnlyControls ()
        TaskUiTests.assertStableVisualParents ()
        ObservationUiTests.verifyRetainedPanel ()
        TaskUiTests.assertPreviewViewStaysFixed ()
        assertVisualizationPlaybackDoesNotScrubItself ()
        assertArmPanelSettles ()
        assertRobotModeSwitch ()
        assertConnectionCredentialsSurviveRetyping ()
        assertWindowSavesCompleteRetypedCredentials ()
        assertNavigationApprovalSurvivesRender ()

        let vault =
            { new ICredentialStore with
                member _.Read _ = None
                member _.Write(_, _, _) = ()
                member _.Delete _ = () }

        let settingsPath =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", System.Guid.NewGuid().ToString(), "settings.json")

        let repository = SettingsRepository(settingsPath, vault)

        repository.Save(
            { ConnectionSettings.defaults with
                Username = "user" },
            LoginSecrets("", "")
        )

        let window =
            MainWindow(
                repository,
                taskWorkspacePath =
                    Path.Combine(
                        Path.GetDirectoryName(settingsPath) |> Option.ofObj |> Option.defaultValue "",
                        "tasks.json"
                    )
            )

        window.Show()
        Dispatcher.UIThread.RunJobs()

        let connect =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? Button as button when button.Content :? string && string button.Content = "Connect" -> Some button
                | _ -> None)

        connect.Focus() |> ignore
        window.KeyPressQwerty(PhysicalKey.Space, RawInputModifiers.None)
        window.KeyReleaseQwerty(PhysicalKey.Space, RawInputModifiers.None)
        Dispatcher.UIThread.RunJobs()

        Assert.True(
            window.GetVisualDescendants()
            |> Seq.exists (function
                | :? TextBlock as label -> label.Text = "OFFLINE"
                | _ -> false)
        )

        for name in [ "Head / downward stereo"; "Left wrist"; "Right wrist" ] do
            Assert.True(
                window.GetVisualDescendants()
                |> Seq.exists (function
                    | :? TextBlock as label -> label.Text = name
                    | _ -> false)
            )

        Assert.True(
            window.GetVisualDescendants()
            |> Seq.exists (function
                | :? TextBox as box -> box.PasswordChar <> System.Char.MinValue
                | _ -> false),
            "Startup with missing login details must open Setup"
        )

        let tasks =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? Button as button when button.Name = "ArmsTab" -> Some button
                | _ -> None)

        tasks.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
        Dispatcher.UIThread.RunJobs()

        connect.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
        Dispatcher.UIThread.RunJobs()

        let errorDetails =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? TextBox as box when box.Name = "ErrorDetails" -> Some box
                | _ -> None)

        Assert.True errorDetails.IsReadOnly
        Assert.Contains("SSH password", errorDetails.Text)
        Assert.True(errorDetails.IsEffectivelyVisible, "Failed Connect must show the setup error on screen")

        let errorToast =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? NotificationCard as card when not card.IsClosing && card.NotificationType = NotificationType.Error ->
                    Some card
                | _ -> None)

        let notification = Assert.IsAssignableFrom<INotification>(errorToast.Content)
        Assert.Contains("SSH password", notification.Message)
        Assert.Equal(System.TimeSpan.Zero, notification.Expiration)
        Assert.True(errorToast.IsEffectivelyVisible)

        let freezeButton =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? Button as button when button.Name = "FreezeRobot" -> Some button
                | _ -> None)

        let toastOrigin = errorToast.TranslatePoint(Point(0., 0.), window).Value
        let freezeOrigin = freezeButton.TranslatePoint(Point(0., 0.), window).Value

        Assert.True(
            toastOrigin.Y + errorToast.Bounds.Height <= freezeOrigin.Y,
            "Bottom notifications must not cover Freeze / Hold"
        )

        errorDetails.Focus() |> ignore
        errorDetails.SelectAll()
        Assert.Equal(errorDetails.Text, errorDetails.SelectedText)

        Dispatcher.UIThread.RunJobs()

        let copyErrors =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? Button as button when button.Name = "CopyConnectionErrors" -> Some button
                | _ -> None)

        copyErrors.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
        let copyDeadline = System.DateTime.UtcNow.AddSeconds 3.0

        let clipboard =
            window.Clipboard
            |> Option.ofObj
            |> Option.defaultWith (fun () -> failwith "Headless clipboard is unavailable")

        let mutable copied = false

        while not copied && System.DateTime.UtcNow < copyDeadline do
            Dispatcher.UIThread.RunJobs()
            copied <- clipboard.TryGetTextAsync().GetAwaiter().GetResult() = errorDetails.Text

            if not copied then
                System.Threading.Thread.Sleep 10

        Assert.True(copied, "Copy errors must put the complete error text on the clipboard")
        Assert.Equal(errorDetails.Text, errorDetails.SelectedText)

        tasks.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
        Dispatcher.UIThread.RunJobs()
        Assert.True(errorToast.IsEffectivelyVisible, "Error notifications must remain visible when switching pages")
        notification.OnClick.Invoke()
        Dispatcher.UIThread.RunJobs()

        Assert.True(
            window.GetVisualDescendants()
            |> Seq.exists (function
                | :? TextBox as box -> box.Name = "ErrorDetails" && box.IsEffectivelyVisible
                | _ -> false),
            "Clicking the notification must return to its error details"
        )

        window.KeyPressQwerty(PhysicalKey.Escape, RawInputModifiers.None)
        window.KeyReleaseQwerty(PhysicalKey.Escape, RawInputModifiers.None)
        Dispatcher.UIThread.RunJobs()

        Assert.True(
            window.GetVisualDescendants()
            |> Seq.exists (function
                | :? TextBlock as text -> text.Text = "Hold unconfirmed"
                | _ -> false)
        )

        AvaloniaHeadlessPlatform.ForceRenderTimerTick()

        use bitmap =
            window.CaptureRenderedFrame()
            |> Option.ofObj
            |> Option.defaultWith (fun () -> failwith "No rendered desktop frame")

        Assert.True(bitmap.PixelSize.Width >= 760)
        Assert.True(bitmap.PixelSize.Height >= 790)
        let directory = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../../temp"))
        Directory.CreateDirectory directory |> ignore
        bitmap.Save(Path.Combine(directory, "controller-preview.png"))
        window.Close()
        let deadline = System.DateTime.UtcNow.AddSeconds 2.0

        while window.IsVisible && System.DateTime.UtcNow < deadline do
            Dispatcher.UIThread.RunJobs()
            System.Threading.Thread.Sleep 10

        Assert.False(window.IsVisible)

        // Decode and present all three simulated feeds through the actual high-rate UI boundary.
        let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../.."))
        assertOwnedSimulationStartup repository

        let port =
            // Keep the three simulator listeners outside the Windows dynamic
            // client-port range so parallel loopback tests cannot claim a
            // neighbouring listener port as an outgoing connection.
            [ 22001..3..25001 ]
            |> List.tryFind (fun cameraPort ->
                let listeners =
                    [ for port in cameraPort - 1 .. cameraPort + 1 ->
                          new System.Net.Sockets.TcpListener(System.Net.IPAddress.Loopback, port) ]

                try
                    try
                        listeners |> List.iter _.Start()
                        true
                    with :? System.Net.Sockets.SocketException ->
                        false
                finally
                    listeners |> List.iter _.Stop())
            |> Option.defaultWith (fun () -> failwith "No free three-port simulator range for the UI test")

        let start =
            System.Diagnostics.ProcessStartInfo(Path.Combine(root, ".venv/Scripts/python.exe"))

        start.UseShellExecute <- false
        start.CreateNoWindow <- true
        start.RedirectStandardOutput <- true
        start.ArgumentList.Add(Path.Combine(root, "robot/video_server.py"))
        start.ArgumentList.Add "--simulate"
        start.ArgumentList.Add "--port"
        start.ArgumentList.Add(string port)
        start.Environment.Remove "AXOL_CONTROLLER_VIDEO_TOKEN" |> ignore
        use server = System.Diagnostics.Process.Start start |> Option.ofObj |> Option.get

        server.StandardOutput.ReadLineAsync().WaitAsync(System.TimeSpan.FromSeconds 5.0).GetAwaiter().GetResult()
        |> ignore

        let video = VideoRuntime()
        let panel = CameraPanel(video)
        let cameraWindow = Window(Content = panel, Width = 620.0, Height = 850.0)
        video.Changed.Add(fun state -> Dispatcher.UIThread.Post(fun () -> panel.Update state))

        try
            assertReconnect repository root port
            cameraWindow.Show()

            video.Start(
                { Endpoint = System.Uri $"ws://127.0.0.1:{port}/video"
                  Token = "simulation" }
            )

            let images () =
                cameraWindow.GetVisualDescendants()
                |> Seq.choose (function
                    | :? Image as image -> Some image
                    | _ -> None)
                |> Seq.toList

            let deadline = System.DateTime.UtcNow.AddSeconds 8.0

            while (images () |> List.filter (fun image -> not (isNull image.Source))).Length < 3
                  && System.DateTime.UtcNow < deadline do
                panel.RefreshFrames()
                AvaloniaHeadlessPlatform.ForceRenderTimerTick()
                Dispatcher.UIThread.RunJobs()
                System.Threading.Thread.Sleep 50

            AvaloniaHeadlessPlatform.ForceRenderTimerTick()
            use preview = cameraWindow.CaptureRenderedFrame() |> Option.ofObj |> Option.get
            preview.Save(Path.Combine(directory, "camera-preview.png"))

            let labels =
                cameraWindow.GetVisualDescendants()
                |> Seq.choose (function
                    | :? TextBlock as label -> label.Text |> Option.ofObj
                    | _ -> None)
                |> String.concat " / "

            Assert.True(
                (images () |> List.filter (fun image -> not (isNull image.Source))).Length = 3,
                sprintf "Video %A; %d images; labels: %s" video.Snapshot (images().Length) labels
            )

            // A short, wide viewport fits three full feeds across one row.
            cameraWindow.Width <- 1280.
            cameraWindow.Height <- 400.
            Dispatcher.UIThread.RunJobs()
            AvaloniaHeadlessPlatform.ForceRenderTimerTick()

            Assert.True(
                images ()
                |> List.filter (fun image -> not (isNull image.Source))
                |> List.forall (fun image -> image.Bounds.Width > 350. && image.Bounds.Height > 200.),
                "The wide camera layout did not use a full-height row"
            )

            use widePreview = cameraWindow.CaptureRenderedFrame() |> Option.ofObj |> Option.get
            widePreview.Save(Path.Combine(directory, "camera-preview-wide.png"))

            server.Kill true
            server.WaitForExit()
            // Preserve the last picture as stale during bounded link recovery;
            // the terminal failure clears it when recovery is exhausted.
            let deadline = System.DateTime.UtcNow.AddSeconds 12.0

            while (images () |> List.exists (fun image -> not (isNull image.Source)))
                  && System.DateTime.UtcNow < deadline do
                panel.RefreshFrames()
                AvaloniaHeadlessPlatform.ForceRenderTimerTick()
                Dispatcher.UIThread.RunJobs()
                System.Threading.Thread.Sleep 50

            Assert.True(images () |> List.forall (fun image -> isNull image.Source))
        finally
            video.StopAsync().GetAwaiter().GetResult()
            panel.Stop()
            cameraWindow.Close()

            if not server.HasExited then
                server.Kill true

            server.WaitForExit()
