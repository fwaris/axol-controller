namespace Axol.Controller.Tests

open System
open System.IO
open Avalonia
open Avalonia.Controls
open Avalonia.Headless
open Avalonia.Threading
open Axol.Client
open Axol.Controller
open Xunit

module ReadyPoseTests =
    let private compatible () =
        let model = TaskFixtures.ready ReviewInference
        let arms = model.Arms.Telemetry.Value

        { model with
            Arms =
                ArmsConnected
                    { arms with
                        ModelId = TrainingReadyPose.reference.ModelId }
            Policy = PolicyTrial.empty }

    [<Fact>]
    let ``recorded target preserves arm channels and excludes both grippers`` () =
        let reference = TrainingReadyPose.reference

        let real =
            TrainingReadyPose.forRobot "axol" reference.ModelId
            |> Result.toOption
            |> Option.get

        let simulated =
            TrainingReadyPose.forRobot "simulation:axol" reference.ModelId
            |> Result.toOption
            |> Option.get

        Assert.Equal(0, reference.Episode)
        Assert.Equal(352, reference.Frame)
        Assert.Equal(7, real.Pose.Left.Length)
        Assert.Equal(7, real.Pose.Right.Length)
        Assert.Equal(reference.NativeState[0], real.Pose.Left[0])
        Assert.Equal(reference.NativeState[8], real.Pose.Right[0])
        Assert.Equal(reference.NativeState[14], real.Pose.Right[6])
        Assert.NotEqual<string>(real.RobotHost, simulated.RobotHost)
        Assert.True(TrainingReadyPose.forRobot "axol" (String.replicate 64 "b") |> Result.isError)

        Assert.True(
            ArmAction.validate "axol" reference.ModelId (MoveToSavedPose simulated)
            |> Result.isError
        )

        for hand in [ 8; 17 ] do
            Assert.True(reference.Links[hand][2] > reference.BaselineLinks[hand][2] + 0.5)

        for elbow in [ 3; 12 ] do
            Assert.True(reference.Links[elbow][2] > reference.BaselineLinks[elbow][2] + 0.07)

    [<Fact>]
    let ``preview works disconnected without creating an execution plan`` () =
        let model =
            ControllerState.init ConnectionSettings.defaults (LoginSecrets("", "")) false None

        let previewed, effects = TaskState.update PreviewTrainingReadyPose model
        Assert.True previewed.Workspace.Run.IsNone
        Assert.True previewed.Workspace.Preview.IsNone
        Assert.False previewed.Workspace.PreviewCompleted

        Assert.DoesNotContain(
            effects,
            fun effect ->
                match effect with
                | SendTaskCommand _ -> true
                | _ -> false
        )

        match previewed.Workspace.Visualization with
        | VisualizationReady value ->
            Assert.Equal(TrainingReadyPose.reference.ModelId, value.ModelId)
            Assert.Equal(33, value.Links.Length)
        | _ -> failwith "Expected a display-only ready target"

        let unchanged, effects = TaskState.update ExecuteTaskPreview previewed
        Assert.Equal(previewed, unchanged)
        Assert.Empty effects
        let _, effects = ControllerState.update PlanTrainingReadyPose model
        Assert.Empty effects

    [<Fact>]
    let ``ready planning uses existing validation and requires operator Start`` () =
        let model = compatible ()
        let planned, effects = ControllerState.update PlanTrainingReadyPose model
        Assert.True planned.Error.IsNone

        match effects with
        | [ SendArmCommand(PlanArmAction(MoveToSavedPose pose)) ] ->
            Assert.Equal(TrainingReadyPose.reference.Id, pose.Id)
            Assert.Equal(ControllerState.robotIdentity model, pose.RobotHost)

            Assert.True(
                ArmAction.validate pose.RobotHost pose.ModelId (MoveToSavedPose pose)
                |> Result.isOk
            )
        | _ -> failwithf "Expected only a pose planning request, got %A" effects

        for denied in
            [ { model with ClearWorkspace = false }
              { model with
                  Arms =
                      ArmsConnected
                          { model.Arms.Telemetry.Value with
                              Enabled = false
                              Phase = ReadOnlyArms } }
              { model with
                  Arms =
                      ArmsConnected
                          { model.Arms.Telemetry.Value with
                              ModelId = String.replicate 64 "b" } }
              { model with
                  Policy = { model.Policy with Stage = PolicyIdle } } ] do
            let rejected, effects = ControllerState.update PlanTrainingReadyPose denied
            Assert.True rejected.Error.IsSome
            Assert.Empty effects

    [<Fact>]
    let ``ready target is available as a persistent start selection only for matching models`` () =
        let model = compatible ()

        let pose =
            ControllerState.availableStartPoses model
            |> List.find (fun p -> p.Id = TrainingReadyPose.reference.Id)

        let selected, effects =
            TaskState.update (ChooseStartPose(Some pose.Id, model.Simulation)) model

        Assert.Equal(Some pose, TaskState.selectedStart selected)
        Assert.Equal<WorkspaceEffect list>([ SaveTaskWorkspace ], effects)

        let mismatch =
            { selected with
                Arms =
                    ArmsConnected
                        { selected.Arms.Telemetry.Value with
                            ModelId = String.replicate 64 "b" } }

        Assert.True((TaskState.selectedStart mismatch).IsNone)

module ReadyPoseUiTests =
    let captureComparison () =
        let directory = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../../temp"))
        let reference = TrainingReadyPose.reference

        let root =
            Grid(ColumnDefinitions = ColumnDefinitions("*,*"), Margin = Thickness 16.)

        let makePanel column title links =
            let grid = Grid(RowDefinitions = RowDefinitions("Auto,*,Auto"))
            let heading = TextBlock(Text = title, FontSize = 20., Margin = Thickness 8.)
            let canvas = MotionCanvas()

            canvas.UpdateVisualization(
                { TrainingReadyPose.visualization Guid.Empty with
                    Links = List.replicate 33 links },
                0.,
                []
            )

            let note =
                TextBlock(
                    Text = "Teal: robot left · gold: robot right · static model illustration",
                    Margin = Thickness 8.
                )

            grid.Children.Add heading
            Grid.SetRow(canvas, 1)
            grid.Children.Add canvas
            Grid.SetRow(note, 2)
            grid.Children.Add note
            Grid.SetColumn(grid, column)
            root.Children.Add grid

        makePanel 0 "Recorded initial / low base pose" reference.BaselineLinks
        makePanel 1 "Training ready · episode 0, frame 352" reference.Links

        let window =
            Window(Content = root, Width = 1200., Height = 560., Background = Avalonia.Media.Brushes.Black)

        try
            window.Show()
            Dispatcher.UIThread.RunJobs()
            AvaloniaHeadlessPlatform.ForceRenderTimerTick()
            use frame = window.CaptureRenderedFrame() |> Option.ofObj |> Option.get
            frame.Save(Path.Combine(directory, "training-ready-pose-comparison.png"))
        finally
            window.Close()
