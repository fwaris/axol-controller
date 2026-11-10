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
        let initial = TaskFixtures.ready ReviewInference
        let host = ContentControl()
        let canvas = MotionCanvas()
        let cameras = Border(Background = Avalonia.Media.Brushes.DarkSlateBlue)
        let panel = ObservationPanel(cameras, canvas)
        let window = Window(Content = host)

        let mutable model =
            { initial with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true
                        RecoverySupported = true
                        ElbowSplaySupported = true
                        SplayedTableReadySupported = true
                        SceneOverrideSupported = true
                        RetractionSupported = true
                        Stage = OperatorReady ArmsMode }
                Workspace =
                    { initial.Workspace with
                        TipHeightEnabled = true
                        TipHeightSupported = true }
                Policy =
                    { initial.Policy with
                        TableHeight = "0.451" } }

        let mutable previous = None
        let mutable messages = []
        let dispatch message = messages <- message :: messages

        let render () =
            panel.Update(model, dispatch)
            let next = WorkspaceView.view model dispatch panel
            Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some next)
            previous <- Some next
            Dispatcher.UIThread.RunJobs()
            AvaloniaHeadlessPlatform.ForceRenderTimerTick()
            Dispatcher.UIThread.RunJobs()

        let button name =
            window.GetVisualDescendants()
            |> Seq.pick (function
                | :? Button as b when b.Name = name -> Some b
                | _ -> None)

        let reachable name =
            let b = button name
            b.BringIntoView()
            Dispatcher.UIThread.RunJobs()
            let point = b.TranslatePoint(Point(), window).Value
            Assert.True(b.IsEffectivelyVisible, name)
            Assert.InRange(point.Y, 0., window.Bounds.Height - b.Bounds.Height)

        let save name =
            match Environment.GetEnvironmentVariable "AXOL_PREPARATION_UI_OUTPUT" |> Option.ofObj with
            | None -> ()
            | Some directory ->
                Directory.CreateDirectory directory |> ignore
                use bitmap = window.CaptureRenderedFrame() |> Option.ofObj |> Option.get
                bitmap.Save(Path.Combine(directory, name + ".png"))

        try
            window.Show()

            for width, height in [ 1000., 730.; 1099., 730.; 1100., 730.; 1360., 940.; 1600., 760. ] do
                window.Width <- width
                window.Height <- height

                model <-
                    { model with
                        Workspace =
                            { model.Workspace with
                                Page = TasksPage }
                        PosePanel = { model.PosePanel with IsOpen = false } }

                render ()
                reachable "ArmsTab"
                reachable "WheelsTab"
                reachable "StartDraft"
                reachable "OpenPosePanel"
                Assert.DoesNotContain(window.GetVisualDescendants(), fun c -> c.Name = "ManualTab")

                Assert.DoesNotContain(
                    window.GetVisualDescendants(),
                    fun c -> c.Name = "PreparationWorkspaceClear" || c.Name = "PreparationEnvelopeClear"
                )

                let cameraParent, canvasParent = cameras.Parent, canvas.Parent
                save (sprintf "arms-%dx%d" (int width) (int height))

                model <-
                    { model with
                        PosePanel =
                            { model.PosePanel with
                                IsOpen = true
                                SplayTableReady = false
                                Expanded = Set.add "ElbowSplay" model.PosePanel.Expanded } }

                render ()
                reachable "PreviewOperatorPose"
                reachable "MoveOperatorPose"
                reachable "PreviewVrReady"
                reachable "MoveVrReady"

                let splay =
                    window.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? CheckBox as control when control.Name = "SplayTableReady" -> Some control
                        | _ -> None)

                splay.BringIntoView()
                Dispatcher.UIThread.RunJobs()
                Assert.True(splay.IsEffectivelyVisible)
                Assert.False(splay.IsChecked.GetValueOrDefault())
                Assert.Equal("Move to Table ready", string (button "MoveOperatorPose").Content)
                Assert.DoesNotContain(window.GetVisualDescendants(), fun c -> c.Name = "SelectTableReadySplayed")

                Assert.DoesNotContain(
                    window.GetVisualDescendants(),
                    fun c ->
                        c.Name = "PreviewElbowSplay"
                        || c.Name = "ElbowSplay"
                        || c.Name = "ReviewStereoRoute"
                )

                reachable "EditPoseTable"
                reachable "BackFromPoses"
                reachable "FreezeRobot"

                Assert.DoesNotContain(
                    window.GetVisualDescendants(),
                    fun c -> c.Name = "PreviewClearanceLift" || c.Name = "MoveClearanceLift"
                )

                messages <- []
                (button "PreviewOperatorPose").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                Assert.Contains(Operator(RequestOperator(PreviewOperatorPose Axol.Motion.TableReady)), messages)
                Assert.DoesNotContain(Operator(RequestOperator(MoveOperatorPose Axol.Motion.TableReady)), messages)
                messages <- []

                let sceneOverride =
                    window.GetVisualDescendants()
                    |> Seq.pick (function
                        | :? CheckBox as c when c.Name = "OverridePoseScene" -> Some c
                        | _ -> None)

                sceneOverride.BringIntoView()
                Dispatcher.UIThread.RunJobs()
                Assert.True(sceneOverride.IsEffectivelyVisible)
                sceneOverride.IsChecked <- Nullable true
                sceneOverride.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                Assert.Equal<Msg list>([ PoseControls(SetPoseSceneChecks OverridePoseScene) ], messages)
                messages <- []
                splay.IsChecked <- Nullable true
                splay.RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))

                Assert.Equal<PosePanelMessage list>(
                    [ SetTableReadySplay true ],
                    messages
                    |> List.choose (function
                        | PoseControls msg -> Some msg
                        | _ -> None)
                )

                let updated, effects =
                    ControllerState.updateCore (PoseControls(SetTableReadySplay true)) model

                Assert.Empty effects
                Assert.True(updated.PosePanel.SplayTableReady)
                model <- updated

                render ()
                reachable "PreviewOperatorPose"
                reachable "MoveOperatorPose"
                messages <- []
                (button "PreviewOperatorPose").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                Assert.Contains(Operator(RequestOperator(PreviewOperatorPose Axol.Motion.TableReadySplayed)), messages)
                messages <- []
                Assert.Equal("Move to Table ready", string (button "MoveOperatorPose").Content)
                (button "MoveOperatorPose").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                Assert.Contains(Operator(RequestOperator(MoveOperatorPose Axol.Motion.TableReadySplayed)), messages)
                // Follow the message emitted by the rendered Move button through
                // parking and preparation. It must never initialize task grippers
                // or become a task Start after task-page navigation/VDOM updates.
                let poseModel, _ =
                    ControllerState.updateCore (PoseControls(SetPoseSceneChecks OverridePoseScene)) model

                let intent =
                    match Assert.Single messages with
                    | Operator action -> action
                    | other -> failwithf "Unexpected Move event %A" other

                let parking, effects = OperatorControls.update intent poseModel
                let token = parking.Operator.Token.Value
                Assert.Contains(ParkForOperator token, effects)
                Assert.Equal(Some(MoveOperatorPose Axol.Motion.TableReadySplayed), parking.Operator.Intent)

                let preparing, effects =
                    OperatorControls.update (OperatorParked(token, Ok model.Runtime.Robot.Value)) parking

                match Assert.Single effects with
                | SendTaskCommand(_, "task_operator_prepare", raw) ->
                    use doc = System.Text.Json.JsonDocument.Parse raw
                    Assert.False(doc.RootElement.GetProperty("initialize_grippers").GetBoolean())

                    Assert.Equal(
                        System.Text.Json.JsonValueKind.Null,
                        doc.RootElement.GetProperty("minimum_tip_height").ValueKind
                    )
                | other -> failwithf "Move must prepare pose-only hold: %A" other

                let ready =
                    System.Text.Json.JsonSerializer.Serialize
                        {| stage = "ready"
                           mode = "arms"
                           token = token
                           grippers_initialized = false |}

                let _, effects = OperatorControls.update (OperatorWire ready) preparing

                match Assert.Single effects with
                | SendTaskCommand(_, "task_operator_pose", raw) ->
                    use doc = System.Text.Json.JsonDocument.Parse raw
                    let root = doc.RootElement
                    Assert.Equal("table_ready_splayed", root.GetProperty("destination").GetString())

                    Assert.Equal(
                        Axol.Motion.PoseSceneOverride.policy,
                        root.GetProperty("pose_scene_override_policy").GetString()
                    )

                    Assert.Equal(0.451, root.GetProperty("minimum_tip_height").GetDouble())
                | other -> failwithf "Move must dispatch the selected pose: %A" other

                save (sprintf "poses-%dx%d" (int width) (int height))

                let online = model

                let reason =
                    "Arm acknowledgement timed out after 750 ms for ArmStatus during MovingArms"

                let lost = ControlsSampled(model.Runtime, ArmsOffline reason)
                let observed, _ = ControllerState.updateCore lost model
                let offline, _ = OperatorControls.synchronize lost observed
                model <- offline
                render ()
                Assert.False((button "PreviewOperatorPose").IsEnabled)
                Assert.False((button "MoveOperatorPose").IsEnabled)
                reachable "PoseFailureDetails"
                reachable "BackFromPoses"
                reachable "FreezeRobot"
                Assert.Same(cameraParent, cameras.Parent)
                Assert.Same(canvasParent, canvas.Parent)
                messages <- []
                (button "PoseFailureDetails").RaiseEvent(Avalonia.Interactivity.RoutedEventArgs(Button.ClickEvent))
                Assert.Equal<Msg list>([ Operator OpenOperatorDetails ], messages)
                save (sprintf "poses-offline-%dx%d" (int width) (int height))
                model <- online

                model <-
                    { model with
                        PosePanel = { model.PosePanel with IsOpen = false }
                        Workspace =
                            { model.Workspace with
                                Page = ManualPage } }

                render ()
                reachable "StopAndParkOperator"
                Assert.Same(cameraParent, cameras.Parent)
                Assert.Same(canvasParent, canvas.Parent)
                save (sprintf "wheels-%dx%d" (int width) (int height))

                model <-
                    { model with
                        Workspace =
                            { model.Workspace with
                                Page = SetupPage }
                        PosePanel =
                            { model.PosePanel with
                                Expanded = set [ "SetupAdvanced" ] } }

                render ()
                reachable "TipHeightOff"
                reachable "TipHeightOn"

                Assert.DoesNotContain(
                    window.GetVisualDescendants(),
                    function
                    | :? TextBox as box -> box.Name = "WorkspaceTableFootprint"
                    | _ -> false
                )

                model <-
                    { model with
                        PosePanel =
                            { model.PosePanel with
                                Expanded = Set.add "SetupMeasuredTable" model.PosePanel.Expanded } }

                render ()
                reachable "TableModelOff"
                reachable "TableModelMeasured"

                Assert.Contains(
                    window.GetVisualDescendants(),
                    function
                    | :? TextBox as box -> box.Name = "WorkspaceTableHeight"
                    | _ -> false
                )

                Assert.Same(cameraParent, cameras.Parent)
                Assert.Same(canvasParent, canvas.Parent)
                save (sprintf "setup-%dx%d" (int width) (int height))
        finally
            window.Close()
