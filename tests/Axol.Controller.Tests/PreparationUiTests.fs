namespace Axol.Controller.Tests

open System
open System.IO
open Avalonia
open Avalonia.Controls
open Avalonia.Headless
open Avalonia.Threading
open Avalonia.VisualTree
open Axol.Client
open Axol.Controller
open Xunit

module PreparationUiTests =
    let verifyFixedSizes () =
        let initial, plan = PreparationFixtures.review ()
        let host = ContentControl()
        let canvas = MotionCanvas()
        let camera = StackPanel()
        let observation = ObservationPanel(camera, canvas)
        let mutable previous = None
        let mutable model = initial
        let mutable messages: Msg list = []
        let dispatch message = messages <- message :: messages

        let render () =
            match model.Workspace.Preparation.Plan with
            | Some route -> canvas.UpdatePreparation(route, model.Workspace.PreviewPosition, [])
            | None -> ()

            observation.Update(model, dispatch)
            let next = WorkspaceView.view model dispatch observation
            Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some next)
            previous <- Some next
            Dispatcher.UIThread.RunJobs()
            AvaloniaHeadlessPlatform.ForceRenderTimerTick()
            Dispatcher.UIThread.RunJobs()

        let window = Window(Content = host, Width = 1360., Height = 940.)
        let binding = PreparationFixtures.binding initial
        let robot = initial.Runtime.Robot.Value

        let stages =
            [ ReviewingPreparation, "StartPreparationPlan"
              PositioningHold binding, "StopAndParkPositioning"
              ConfirmPreparationGeometry(robot.Generation, robot.Epoch), "PlanTrainingUnfold"
              PreparationInterrupted, "PlanCompactRaise" ]

        try
            window.Show()

            model <-
                { initial with
                    Workspace =
                        { initial.Workspace with
                            Preparation = Preparation.empty } }

            render ()

            let supportText () =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? TextBlock as text when text.Name = "PreparationSupportStatus" -> Some text.Text
                    | _ -> None)

            Assert.Equal("Preparation support has not been checked.", supportText ())

            for _ in 1..2 do
                model <- PreparationState.update CheckPreparationSupport model |> fst
                render ()
                Assert.Equal("Checking preparation support…", supportText ())

                let checkingButton =
                    window.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? Button as button when button.Name = "PreparationCheckSupport" -> Some button
                        | _ -> None)

                Assert.False checkingButton.IsEnabled

                let reply =
                    PreparationFixtures.feedback "idle" PreparationFixtures.absent PreparationFixtures.absent

                model <- PreparationState.feedback reply model |> fst
                render ()
                Assert.Equal(PreparationIdle, model.Workspace.Preparation.Stage)
                Assert.Equal("Supported · compact raise and positioning hold", supportText ())
                Assert.True checkingButton.IsEnabled
                model <- PreparationState.synchronize model |> fst
                render ()
                Assert.Equal("Supported · compact raise and positioning hold", supportText ())

            let readonlyArms =
                ArmsConnected
                    { initial.Arms.Telemetry.Value with
                        Phase = ReadOnlyArms
                        Enabled = false
                        Plan = None }

            model <-
                { model with
                    Arms = readonlyArms
                    ClearWorkspace = false }

            render ()

            let button name =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? Button as control when control.Name = name -> Some control
                    | _ -> None)

            let nextStepText () =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? TextBlock as text when text.Name = "PreparationNextStep" -> Some text.Text
                    | _ -> None)

            let clearance =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? CheckBox as control when control.Name = "PreparationWorkspaceClear" -> Some control
                    | _ -> None)

            Assert.True clearance.IsVisible
            Assert.False(clearance.IsChecked.GetValueOrDefault())
            Assert.False((button "PreparationEnableArms").IsEnabled)
            Assert.False((button "PlanCompactRaise").IsEnabled)
            Assert.Equal("Recheck support", string (button "PreparationCheckSupport").Content)
            Assert.Contains("Confirm the clear workspace", nextStepText ())
            messages <- []
            clearance.IsChecked <- true
            Dispatcher.UIThread.RunJobs()
            Assert.Contains(WorkspaceClearChanged true, messages)

            let confirmed, confirmationEffects =
                ControllerState.update (WorkspaceClearChanged true) model

            Assert.Empty confirmationEffects
            model <- confirmed
            render ()
            Assert.True((button "PreparationEnableArms").IsEnabled)
            Assert.False((button "PlanCompactRaise").IsEnabled)
            Assert.Contains("Enable arms", nextStepText ())
            model <- { model with Arms = initial.Arms }
            render ()
            Assert.True((button "PlanCompactRaise").IsEnabled)
            Assert.Contains("Plan compact raise", nextStepText ())

            for width, height in [ 1360., 940.; 1000., 730.; 1600., 760. ] do
                window.Width <- width
                window.Height <- height

                for stage, buttonName in stages do
                    let visual: VisualizationPreview =
                        { Generation = initial.Arms.Telemetry.Value.Generation
                          ModelId = plan.ModelId
                          Duration = plan.Duration
                          Links = plan.Links
                          GrippersMeasured = false }

                    let work =
                        { initial.Workspace with
                            Visualization = VisualizationReady visual
                            Compact = width < 1100.
                            Preparation =
                                { initial.Workspace.Preparation with
                                    Stage = stage } }

                    model <- { initial with Workspace = work }
                    render ()
                    let cameraParent = camera.Parent
                    let canvasParent = canvas.Parent

                    for step in 1..12 do
                        model <-
                            { model with
                                Workspace =
                                    { model.Workspace with
                                        PreviewPosition = float step / 20.
                                        MeasuredLinks = plan.Links.Head } }

                        render ()
                        Assert.Same(cameraParent, camera.Parent)
                        Assert.Same(canvasParent, canvas.Parent)

                    let button =
                        window.GetVisualDescendants()
                        |> Seq.pick (function
                            | :? Button as control when control.Name = buttonName -> Some control
                            | _ -> None)

                    button.BringIntoView()
                    Dispatcher.UIThread.RunJobs()
                    AvaloniaHeadlessPlatform.ForceRenderTimerTick()
                    let position = button.TranslatePoint(Point(), window).Value
                    Assert.True(button.Bounds.Width > 20. && button.Bounds.Height > 15.)
                    Assert.InRange(position.Y, 0., window.Bounds.Height - 10.)

                    for page in [ ManualPage; SetupPage; TasksPage ] do
                        model <-
                            { model with
                                Workspace = { model.Workspace with Page = page } }

                        render ()
                        Assert.Same(cameraParent, camera.Parent)
                        Assert.Same(canvasParent, canvas.Parent)

                    for visualization, raw in [ true, false; false, true; true, true; false, false; true, false ] do
                        model <- TaskState.update (ShowVisualizationChanged visualization) model |> fst
                        model <- TaskState.update (ShowRawActionsChanged raw) model |> fst
                        render ()
                        Assert.Same(cameraParent, camera.Parent)
                        Assert.Same(canvasParent, canvas.Parent)

                match Environment.GetEnvironmentVariable "AXOL_PREPARATION_UI_OUTPUT" |> Option.ofObj with
                | Some directory ->
                    Directory.CreateDirectory directory |> ignore

                    model <-
                        { initial with
                            Workspace =
                                { initial.Workspace with
                                    Visualization =
                                        VisualizationReady
                                            { Generation = initial.Arms.Telemetry.Value.Generation
                                              ModelId = plan.ModelId
                                              Duration = plan.Duration
                                              Links = plan.Links
                                              GrippersMeasured = false } } }

                    render ()
                    use screenshot = window.CaptureRenderedFrame() |> Option.ofObj |> Option.get
                    screenshot.Save(Path.Combine(directory, sprintf "preparation-%dx%d.png" (int width) (int height)))
                | None -> ()
        finally
            window.Close()

        let native = MotionCanvas()
        native.UpdatePreparation(plan, 0., [])
        let clockWindow = Window(Content = native, Width = 700., Height = 500.)

        try
            clockWindow.Show()
            native.SetPlayback(true, System.Diagnostics.Stopwatch.GetTimestamp(), 1., 2., 0.)
            System.Threading.Thread.Sleep 80
            Dispatcher.UIThread.RunJobs()
            Assert.True(native.PlaybackPosition > 0.)
            let held = native.PlaybackPosition
            native.SetPlayback(false, 0L, 1., 2., held)
            System.Threading.Thread.Sleep 30
            Dispatcher.UIThread.RunJobs()
            Assert.Equal(held, native.PlaybackPosition)
            Assert.False native.IsPlaying
        finally
            clockWindow.Close()
