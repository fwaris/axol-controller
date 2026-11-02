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
            match model.Workspace.Preview with
            | Some preview -> canvas.Update(Some preview, model.Workspace.PreviewPosition, [])
            | None -> canvas.UpdatePreparation(plan, model.Workspace.PreviewPosition, [])

            observation.Update(model, dispatch)
            let next = WorkspaceView.view model dispatch observation
            Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some next)
            previous <- Some next
            Dispatcher.UIThread.RunJobs()
            AvaloniaHeadlessPlatform.ForceRenderTimerTick()
            Dispatcher.UIThread.RunJobs()

        let window = Window(Content = host, Width = 1360., Height = 940.)

        let button name =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? Button as b when b.Name = name -> Some b
                | _ -> None)

        let click name =
            (button name).RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))

        let assertReachable name =
            let control = button name
            control.BringIntoView()
            Dispatcher.UIThread.RunJobs()
            let origin = control.TranslatePoint(Point(), window).Value
            Assert.True(control.IsEffectivelyVisible, name)
            Assert.True(control.Bounds.Width > 20. && control.Bounds.Height > 15., name)
            Assert.InRange(origin.Y, 0., window.Bounds.Height - control.Bounds.Height)

        let visual: VisualizationPreview =
            { Generation = initial.Arms.Telemetry.Value.Generation
              ModelId = plan.ModelId
              Duration = plan.Duration
              Links = plan.Links
              GrippersMeasured = false }

        let openAt tab stage =
            { initial with
                PosePanel =
                    { PosePanelState.empty with
                        IsOpen = true
                        Tab = tab }
                Workspace =
                    { initial.Workspace with
                        Visualization = VisualizationReady visual
                        Preparation =
                            { initial.Workspace.Preparation with
                                Stage = stage
                                Support = SupportAvailable } } }


        let save name =
            match Environment.GetEnvironmentVariable "AXOL_PREPARATION_UI_OUTPUT" |> Option.ofObj with
            | Some directory ->
                Directory.CreateDirectory directory |> ignore
                AvaloniaHeadlessPlatform.ForceRenderTimerTick()
                use screenshot = window.CaptureRenderedFrame() |> Option.ofObj |> Option.get
                screenshot.Save(Path.Combine(directory, name + ".png"))
            | None -> ()

        try
            window.Show()

            for width, height in [ 1000., 730.; 1099., 730.; 1100., 730.; 1360., 940.; 1600., 760. ] do
                window.Width <- width
                window.Height <- height

                model <-
                    { initial with
                        Arms =
                            ArmsConnected
                                { initial.Arms.Telemetry.Value with
                                    Phase = HoldingArms
                                    Plan = None }
                        Workspace =
                            { initial.Workspace with
                                Preparation = Preparation.empty } }

                render ()
                assertReachable "OpenPosePanel"
                Assert.DoesNotContain(window.GetVisualDescendants(), fun control -> control.Name = "SelectVrReady")
                model <- ControllerState.update (PoseControls(OpenPosePanel None)) model |> fst
                render ()
                assertReachable "SelectVrReady"
                assertReachable "SelectTableReady"
                messages <- []
                click "SelectVrReady"
                Assert.Equal<Msg list>([ PoseControls(SelectDefaultPose Axol.Motion.VrReady) ], messages)
                save (sprintf "poses-%dx%d" (int width) (int height))

                let binding = PreparationFixtures.binding initial
                let baseStatus = initial.Runtime.Robot.Value

                for stage, tab, action in
                    [ ReviewingPreparation, PositionRobotTab, "StartPreparationPlan"
                      PositioningHold binding, PositionRobotTab, "StopAndParkPositioning"
                      ConfirmPreparationGeometry(baseStatus.Generation, baseStatus.Epoch),
                      PositionRobotTab,
                      "PlanTrainingUnfold"
                      PlanningPreparation RaiseToCarry, PositionRobotTab, "CancelPoseOperation"
                      ExecutingPreparation RaiseToCarry, PositionRobotTab, "CancelPoseOperation"
                      CarryReady, PositionRobotTab, "EnterPositioningHold"
                      ParkingPositioning binding, PositionRobotTab, "RetryStopAndParkPositioning"
                      DefaultPoseReached Axol.Motion.VrReady, PosesTab, "SelectTableReady"
                      PreparationComplete, PositionRobotTab, "BackFromPoses" ] do
                    model <- openAt tab stage
                    render ()
                    assertReachable action

                    if tab = PositionRobotTab then
                        assertReachable "PreparePositioningWheels"
                        assertReachable "ArmPositioningWheels"
                        assertReachable "StopAndParkPositioning"

                        if stage = ReviewingPreparation then
                            Assert.False((button "PreparePositioningWheels").IsEnabled)
                            Assert.False((button "ArmPositioningWheels").IsEnabled)

                    let cameraParent, canvasParent = camera.Parent, canvas.Parent

                    for position in [ 0.1; 0.5; 0.9 ] do
                        model <-
                            { model with
                                Workspace =
                                    { model.Workspace with
                                        PreviewPosition = position
                                        MeasuredLinks = plan.Links.Head } }

                        render ()
                        Assert.Same(cameraParent, camera.Parent)
                        Assert.Same(canvasParent, canvas.Parent)

                    for message in
                        [ SelectPosePanelTab AdvancedPosesTab
                          SelectPosePanelTab PosesTab
                          ClosePosePanel
                          OpenPosePanel None
                          EditPoseTable
                          ReturnToPosePanel ] do
                        let next, effects = ControllerState.update (PoseControls message) model
                        Assert.Empty effects
                        model <- next
                        render ()
                        Assert.Same(cameraParent, camera.Parent)
                        Assert.Same(canvasParent, canvas.Parent)

                // A rejected task opens the actual workspace fields, without reconnecting.
                model <- TaskFixtures.ready ReviewInference

                model <-
                    { model with
                        Mode = RealRobot
                        Policy =
                            { model.Policy with
                                TableHeight = "0.762"
                                TableFootprint = "" } }

                model <- TaskState.update StartTaskFlow model |> fst
                render ()

                let heightField =
                    window.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? TextBox as t when t.Name = "WorkspaceTableHeight" -> Some t
                        | _ -> None)

                let footprintField =
                    window.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? TextBox as t when t.Name = "WorkspaceTableFootprint" -> Some t
                        | _ -> None)

                Assert.Equal("0.762", heightField.Text)
                footprintField.BringIntoView()
                Dispatcher.UIThread.RunJobs()
                let location = footprintField.TranslatePoint(Point(), window).Value
                Assert.InRange(location.Y, 0., window.Bounds.Height - footprintField.Bounds.Height)

                Assert.DoesNotContain(
                    window.GetVisualDescendants(),
                    fun c ->
                        match c with
                        | :? TextBox as t -> string t.Watermark = "Tailscale host"
                        | _ -> false
                )

                save (sprintf "missing-footprint-%dx%d" (int width) (int height))

                let taskModel = TaskFixtures.ready ReviewInference

                model <-
                    { taskModel with
                        Policy =
                            { taskModel.Policy with
                                TableHeight = ""
                                TableFootprint = "" }
                        Workspace =
                            { taskModel.Workspace with
                                TableMode = ModelLed
                                ModelLedSupported = true } }

                render ()

                let choice () =
                    window.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? CheckBox as c when c.Name = "TaskMeasuredTableCheck" -> Some c
                        | _ -> None)

                Assert.False((choice ()).IsChecked.GetValueOrDefault())
                Assert.True((choice ()).IsEnabled)
                (choice ()).BringIntoView()
                Dispatcher.UIThread.RunJobs()
                let location = (choice ()).TranslatePoint(Point(), window).Value
                Assert.InRange(location.Y, 0., window.Bounds.Height - (choice ()).Bounds.Height)
                let cameraParent, canvasParent = camera.Parent, canvas.Parent
                model <- TaskState.update StartTaskFlow model |> fst

                model <-
                    { model with
                        Workspace =
                            { model.Workspace with
                                Preview =
                                    Some
                                        { TaskFixtures.preview with
                                            TableMode = ModelLed
                                            Workspace = None }
                                ShowSimulation = true } }

                render ()
                Assert.False((choice ()).IsEnabled)
                Assert.Same(cameraParent, camera.Parent)
                Assert.Same(canvasParent, canvas.Parent)

                Assert.Contains(
                    window.GetVisualDescendants(),
                    function
                    | :? TextBlock as text ->
                        text.IsEffectivelyVisible
                        && text.Text = "Model-led task · no independent table collision check"
                    | _ -> false
                )

                save (sprintf "model-led-%dx%d" (int width) (int height))

                model <- openAt PositionRobotTab PreparationIdle

                model <-
                    { model with
                        Arms =
                            ArmsConnected
                                { model.Arms.Telemetry.Value with
                                    Phase = HoldingArms
                                    Plan = None }
                        Workspace =
                            { model.Workspace with
                                Preparation =
                                    { model.Workspace.Preparation with
                                        Plan = None } } }

                render ()
                Assert.Equal("Preview arm fold", string (button "PlanCompactRaise").Content)
                Assert.False((button "PreparePositioningWheels").IsEnabled)
                Assert.False((button "ArmPositioningWheels").IsEnabled)
                save (sprintf "prepare-arms-%dx%d" (int width) (int height))

                model <- openAt PositionRobotTab (PositioningHold binding)

                model <-
                    { model with
                        Arms =
                            ArmsConnected
                                { model.Arms.Telemetry.Value with
                                    Phase = PositioningHoldingArms
                                    Plan = None } }

                render ()
                Assert.True((button "ArmPositioningWheels").IsEnabled)
                Assert.True((button "StopAndParkPositioning").IsEnabled)
                messages <- []
                click "ArmPositioningWheels"
                Assert.Equal<Msg list>([ Work(Preparation ArmPositioningWheels) ], messages)
                save (sprintf "manual-driving-%dx%d" (int width) (int height))

                model <- openAt PosesTab ReviewingPreparation
                render ()
                Assert.False((button "StartPreparationPlan").IsEnabled)

                Assert.DoesNotContain(
                    window.GetVisualDescendants(),
                    fun control -> control.Name = "StartManualPosePlan"
                )

                model <-
                    { model with
                        Workspace =
                            { model.Workspace with
                                Preparation =
                                    { model.Workspace.Preparation with
                                        EnvelopeClear = true } } }

                render ()
                messages <- []
                click "StartPreparationPlan"
                Assert.Contains(Work(Preparation StartPreparationPlan), messages)
                save (sprintf "review-%dx%d" (int width) (int height))

                model <-
                    { openAt AdvancedPosesTab PreparationIdle with
                        Policy =
                            { initial.Policy with
                                Stage = PolicyDisconnected }
                        Workspace =
                            { initial.Workspace with
                                Preparation = Preparation.empty } }

                render ()
                Assert.True((button "StartManualPosePlan").IsEnabled)
                messages <- []
                click "StartManualPosePlan"
                Assert.Contains(StartReviewedPlan, messages)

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
        finally
            window.Close()
