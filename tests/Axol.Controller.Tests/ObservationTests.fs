namespace Axol.Controller.Tests

open System
open System.Diagnostics
open System.Globalization
open System.IO
open System.Text.Json.Nodes
open Avalonia
open Avalonia.Controls
open Avalonia.FuncUI.Types
open Avalonia.Headless
open Avalonia.Threading
open Avalonia.VisualTree
open Axol.Client
open Axol.Controller
open Xunit

module ObservationFixtures =
    let chunk task generation : TaskActionChunk =
        { RequestId = Guid.NewGuid()
          ObservationId = Guid.NewGuid()
          TaskId = task
          Generation = generation
          InputState = [ for c in 0..15 -> -float c - 0.12345678901234566 ]
          Actions = [ for r in 0..31 -> [ for c in 0..15 -> float (r * 16 + c) + 0.12345678901234566 ] ]
          GrippersMeasured = Some false }

module ObservationTests =
    [<Fact>]
    let ``preferences round trip without model output and old files use defaults`` () =
        let directory =
            Path.Combine(Path.GetTempPath(), "axol-observation-" + Guid.NewGuid().ToString("N"))

        let path = Path.Combine(directory, "tasks.json")

        try
            for visualization, raw in [ false, false; false, true; true, false; true, true ] do
                let original = TaskFixtures.ready ReviewInference

                let work =
                    { original.Workspace with
                        ShowVisualization = visualization
                        ShowRawActions = raw
                        ActionChunk =
                            Some(
                                ObservationFixtures.chunk
                                    original.Workspace.Cards.Head.Id
                                    original.Arms.Telemetry.Value.Generation
                            ) }

                TaskWorkspaceStore.saveTo path work original.Policy
                let loaded, _ = TaskWorkspaceStore.loadFrom path
                Assert.Equal(visualization, loaded.ShowVisualization)
                Assert.Equal(raw, loaded.ShowRawActions)
                Assert.Equal<TaskCard list>(work.Cards, loaded.Cards)
                Assert.True loaded.ActionChunk.IsNone

            let old =
                (JsonNode.Parse(File.ReadAllText path) |> Option.ofObj |> Option.get).AsObject()

            old.Remove("show_visualization") |> ignore
            old.Remove("show_raw_actions") |> ignore
            File.WriteAllText(path, old.ToJsonString())
            let loaded, _ = TaskWorkspaceStore.loadFrom path
            Assert.True loaded.ShowVisualization
            Assert.False loaded.ShowRawActions
        finally
            if Directory.Exists directory then
                Directory.Delete(directory, true)

    [<Fact>]
    let ``hiding pauses preview without approving or issuing robot commands`` () =
        let original = TaskFixtures.started ReviewInference
        let run = original.Workspace.Run.Value

        let playing =
            { original with
                Workspace =
                    { original.Workspace with
                        Preview = Some TaskFixtures.preview
                        PreviewPosition = 0.4
                        PreviewPlaying = true
                        PreviewStarted = Stopwatch.GetTimestamp()
                        Run =
                            Some
                                { run with
                                    Motion = ReviewingMotion(TaskFixtures.preview, false) } } }

        let hidden, effects = TaskState.update (ShowVisualizationChanged false) playing
        Assert.Equal<WorkspaceEffect list>([ SaveTaskWorkspace ], effects)
        Assert.False hidden.Workspace.PreviewPlaying
        Assert.Equal(0.4, hidden.Workspace.PreviewPosition)

        let elapsed, effects =
            TaskState.update (WorkspaceDisplayClock(Stopwatch.GetTimestamp() + 20L * Stopwatch.Frequency)) hidden

        Assert.False elapsed.Workspace.PreviewCompleted
        Assert.Equal(0.4, elapsed.Workspace.PreviewPosition)

        Assert.DoesNotContain(
            effects,
            fun effect ->
                match effect with
                | SendTaskCommand(_, "task_preview_complete", _) -> true
                | _ -> false
        )

        let shown, _ = TaskState.update (ShowVisualizationChanged true) elapsed
        Assert.False shown.Workspace.PreviewPlaying
        Assert.False shown.Workspace.PreviewCompleted
        let _, effects = TaskState.update ExecuteTaskPreview shown
        Assert.Empty effects
        let unchanged, effects = TaskState.update (ShowRawActionsChanged true) playing
        Assert.True unchanged.Workspace.PreviewPlaying
        Assert.Equal<WorkspaceEffect list>([ SaveTaskWorkspace ], effects)

        let compact =
            { playing with
                Workspace =
                    { playing.Workspace with
                        Compact = true } }

        let cameras, _ = TaskState.update (ShowSimulationChanged false) compact
        Assert.False cameras.Workspace.PreviewPlaying

    [<Fact>]
    let ``chunk survives geometry failure and ignores obsolete callbacks`` () =
        let initial = TaskFixtures.ready ReviewInference
        let arms = initial.Arms.Telemetry.Value

        let request =
            { Id = Guid.NewGuid()
              TaskId = initial.Workspace.Cards.Head.Id
              Generation = arms.Generation
              Epoch = arms.Epoch
              ModelId = arms.ModelId
              Instruction = TaskWorkspace.motionPrompt initial.Workspace.Cards.Head
              Endpoint = initial.Policy.Endpoint
              MinimumTipHeight = None
              Strategy = initial.Workspace.CartesianStrategy
              TableMode = initial.Workspace.TableMode
              Table =
                TaskTableMode.workspace initial.Workspace.TableMode initial.Policy
                |> Result.defaultValue None
              Started = Stopwatch.GetTimestamp() }

        let observation = Guid.NewGuid()
        let chunk = ObservationFixtures.chunk request.TaskId request.Generation

        let predicting =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Visualization = PredictingVisualization(request, observation) } }

        let accepted, _ =
            TaskState.update (VisualizationPredicted(request.Id, Ok(chunk.InputState, chunk.Actions))) predicting

        Assert.Equal<float list>(chunk.InputState, accepted.Workspace.ActionChunk.Value.InputState)
        Assert.Equal<float list list>(chunk.Actions, accepted.Workspace.ActionChunk.Value.Actions)
        Assert.Equal(observation, accepted.Workspace.ActionChunk.Value.ObservationId)

        let unchanged, effects =
            TaskState.update (VisualizationPredicted(Guid.NewGuid(), Ok(chunk.InputState, chunk.Actions))) accepted

        Assert.Equal(accepted, unchanged)
        Assert.Empty effects

        let raw =
            System.Text.Json.JsonSerializer.Serialize
                {| kind = "task_visualization_failed"
                   request_id = string request.Id
                   reason = "Geometry failed" |}

        let failed, _ = TaskState.update (TaskWireReceived raw) accepted
        Assert.True failed.Workspace.ActionChunk.IsSome
        Assert.Equal(VisualizationError "Geometry failed", failed.Workspace.Visualization)
        let controller, _ = ControllerState.update Disconnect failed
        let disconnected, _ = TaskState.observeLegacy Disconnect failed controller
        Assert.True disconnected.Workspace.ActionChunk.IsNone

    [<Fact>]
    let ``task chunk is bound to accepted observation and replaced on inference`` () =
        let initial = TaskFixtures.started ReviewInference
        let run = initial.Workspace.Run.Value
        let id = Guid.NewGuid()
        let first = ObservationFixtures.chunk run.TaskId run.Generation

        let predicting =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Run =
                            Some
                                { run with
                                    Pipeline = PredictingTask(id, "", Stopwatch.GetTimestamp()) } } }

        let unchanged, effects =
            TaskState.update
                (TaskInferenceReady(run.Id, Guid.NewGuid(), 1., Ok(first.InputState, first.Actions)))
                predicting

        Assert.True unchanged.Workspace.ActionChunk.IsNone
        Assert.Empty effects

        let accepted, _ =
            TaskState.update (TaskInferenceReady(run.Id, id, 1., Ok(first.InputState, first.Actions))) predicting

        Assert.Equal<float list list>(first.Actions, accepted.Workspace.ActionChunk.Value.Actions)
        Assert.Equal(id, accepted.Workspace.ActionChunk.Value.ObservationId)
        Assert.Equal(run.TaskId, accepted.Workspace.ActionChunk.Value.TaskId)

        let second =
            { first with
                Actions = List.replicate 32 (List.replicate 16 -0.25) }

        let nextId = Guid.NewGuid()

        let next =
            { accepted with
                Workspace =
                    { accepted.Workspace with
                        Run =
                            Some
                                { accepted.Workspace.Run.Value with
                                    Pipeline = PredictingTask(nextId, "", Stopwatch.GetTimestamp()) } } }

        let replaced, _ =
            TaskState.update (TaskInferenceReady(run.Id, nextId, 1., Ok(second.InputState, second.Actions))) next

        Assert.Equal<float list list>(second.Actions, replaced.Workspace.ActionChunk.Value.Actions)
        Assert.Equal(nextId, replaced.Workspace.ActionChunk.Value.ObservationId)

    [<Fact>]
    let ``layout uses exact split boundary and native channel order`` () =
        let work =
            { TaskWorkspace.empty with
                ShowRawActions = true }

        Assert.Equal(StackedSections, (ObservationLayout.select work 799.).Sections)
        Assert.Equal(SideBySideSections, (ObservationLayout.select work 800.).Sections)
        Assert.Equal(SideBySideSections, (ObservationLayout.select work 801.).Sections)
        Assert.Equal("left_shoulder_1", ActionTable.columns[0])
        Assert.Equal("left_gripper", ActionTable.columns[7])
        Assert.Equal("right_shoulder_1", ActionTable.columns[8])
        Assert.Equal("right_gripper", ActionTable.columns[15])
        let original = CultureInfo.CurrentCulture

        try
            CultureInfo.CurrentCulture <- CultureInfo("fr-FR")
            let value = 0.12345678901234566
            Assert.Equal(value, Double.Parse(ActionTable.number value, CultureInfo.InvariantCulture))
        finally
            CultureInfo.CurrentCulture <- original

module ObservationUiTests =
    let verifyRetainedPanel () =
        let directory =
            Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../../temp/observation-panel-ui"))

        Directory.CreateDirectory directory |> ignore

        for width, height in
            [ 1000., 730.
              1199., 730.
              1200., 940.
              1201., 940.
              1360., 940.
              1600., 760.
              1880., 1050. ] do
            let initial = TaskFixtures.ready ReviewInference
            let canvas = MotionCanvas()
            let cameras = Border(Background = Avalonia.Media.Brushes.DarkSlateBlue)
            let panel = ObservationPanel(cameras, canvas)
            let host = ContentControl()
            let window = Window(Content = host, Width = width, Height = height)
            let pending = System.Collections.Generic.Queue<Msg>()
            let mutable previous = None

            let mutable chunk =
                ObservationFixtures.chunk initial.Workspace.Cards.Head.Id initial.Arms.Telemetry.Value.Generation

            let guarded =
                { TrainingReadyPose.visualization Guid.Empty with
                    Links = List.replicate 33 TaskFixtures.preview.Links.Head
                    SurfaceAudit =
                        Some
                            { FirstStep = Some 18
                              Part = "left_finger_1"
                              Height = 0.4373
                              Minimum = 0.461
                              Status = "Height-checked route shown in blue; Start plans again." }
                    CorrectedLinks = List.replicate 13 TaskFixtures.preview.Links.Head }

            let render scene visualization raw page =
                let model =
                    { initial with
                        Workspace =
                            { initial.Workspace with
                                Preview =
                                    if scene && page <> SetupPage then
                                        Some TaskFixtures.preview
                                    else
                                        None
                                Visualization =
                                    if scene && page = SetupPage then
                                        VisualizationReady guarded
                                    else
                                        NoVisualization
                                ActionChunk = if scene then Some chunk else None
                                Compact = width < 1200.
                                ShowVisualization = visualization
                                ShowRawActions = raw
                                Page = page } }

                if scene && page = SetupPage then
                    canvas.UpdateVisualization(guarded, 0.4, [])
                else
                    canvas.Update(model.Workspace.Preview, 0.4, [])

                panel.Update(model, pending.Enqueue)
                let next = WorkspaceView.view model pending.Enqueue panel
                Avalonia.FuncUI.VirtualDom.VirtualDom.updateRoot (host, previous, Some(next :> IView))
                previous <- Some next
                Dispatcher.UIThread.RunJobs()
                AvaloniaHeadlessPlatform.ForceRenderTimerTick()
                Dispatcher.UIThread.RunJobs()

            let control name =
                window.GetVisualDescendants()
                |> Seq.pick (function
                    | :? Control as value when value.Name = name -> Some value
                    | _ -> None)

            let assertVisible (value: Control) =
                Assert.True(
                    value.IsEffectivelyVisible,
                    (value.Name |> Option.ofObj |> Option.defaultValue "Control") + " is hidden"
                )

                Assert.True(
                    value.Bounds.Width > 0. && value.Bounds.Height > 0.,
                    (value.Name |> Option.ofObj |> Option.defaultValue "Control")
                    + " has empty bounds"
                )

                Assert.Contains(window :> Avalonia.Visual, value.GetVisualAncestors())

            try
                render false true false TasksPage
                window.Show()
                render true true true TasksPage
                let canvasParents = canvas.GetVisualAncestors() |> Seq.toList
                let cameraParents = cameras.GetVisualAncestors() |> Seq.toList
                let table = control "RawActionTable"
                let mutable firstCell: Control option = None

                for _ in 1..3 do
                    for visualization, raw in [ true, false; true, true; false, true; false, false ] do
                        for page in [ TasksPage; ManualPage; SetupPage ] do
                            render true visualization raw page
                            assertVisible (control "ActionPanelToolbar")
                            Assert.Equal<Avalonia.Visual list>(canvasParents, canvas.GetVisualAncestors() |> Seq.toList)

                            Assert.Equal<Avalonia.Visual list>(
                                cameraParents,
                                cameras.GetVisualAncestors() |> Seq.toList
                            )

                            Assert.Same(table, control "RawActionTable")

                            if visualization then
                                assertVisible canvas
                                assertVisible (control "MotionPreviewHeading")

                                if page = SetupPage then
                                    let warning = control "VisualizationWarning" :?> TextBlock
                                    Assert.Contains("left_finger_1", warning.Text)
                                    Assert.Contains("0.461", warning.Text)

                                let scroll = control "MotionPreviewScroll" :?> ScrollViewer
                                scroll.Offset <- Vector(0., scroll.Extent.Height)
                                Dispatcher.UIThread.RunJobs()
                                let play = control "PlayTaskPreview"
                                assertVisible play
                                let origin = play.TranslatePoint(Point(), scroll)
                                Assert.True(origin.HasValue)

                                Assert.True(
                                    origin.Value.Y >= -0.5
                                    && origin.Value.Y + play.Bounds.Height <= scroll.Bounds.Height + 0.5,
                                    "Playback controls cannot be reached inside the preview viewport"
                                )

                                scroll.Offset <- Vector()

                            if raw then
                                assertVisible (control "RawActionScroll")
                                let value = control "RawActionValue-32-15" :?> SelectableTextBlock
                                Assert.Equal(ActionTable.number (chunk.Actions[31][15]), value.Text)
                                Assert.Equal("Input state", (control "RawActionStep-0" :?> SelectableTextBlock).Text)

                                match firstCell with
                                | None -> firstCell <- Some value
                                | Some first -> Assert.Same(first, value)

                            if not visualization && not raw then
                                assertVisible cameras

                            Assert.Empty pending

                render true true true TasksPage
                let originalCell = control "RawActionValue-1-0"

                chunk <-
                    { chunk with
                        GrippersMeasured = Some true }

                render true true true TasksPage
                Assert.Same(originalCell, control "RawActionValue-1-0")
                let rawToggle = control "ShowRawActions" :?> CheckBox
                rawToggle.IsChecked <- false
                Assert.Equal(Work(ShowRawActionsChanged false), pending.Dequeue())
                render true true true TasksPage
                let visualizationToggle = control "ShowVisualization" :?> CheckBox
                visualizationToggle.IsChecked <- false
                Assert.Equal(Work(ShowVisualizationChanged false), pending.Dequeue())
                render true true true TasksPage
                use frame = window.CaptureRenderedFrame() |> Option.ofObj |> Option.get
                frame.Save(Path.Combine(directory, $"actions-{int width}.png"))
                render false true true TasksPage
                render true true true TasksPage
                assertVisible canvas

                let cells =
                    table.GetVisualDescendants()
                    |> Seq.choose (function
                        | :? SelectableTextBlock as value when
                            (value.Name
                             |> Option.ofObj
                             |> Option.exists (fun name -> name.StartsWith("RawActionValue-")))
                            ->
                            Some value
                        | _ -> None)
                    |> Seq.toList

                Assert.Equal(33 * 16, cells.Length)

                chunk <-
                    { chunk with
                        InputState = List.init 20 float
                        Actions = List.init 32 (fun step -> List.init 20 (fun channel -> float (100 * step + channel))) }

                render true true true TasksPage
                Assert.Equal(21, (table :?> Grid).ColumnDefinitions.Count)
                Assert.Contains("32 × 20", (control "RawActionHeading" :?> TextBlock).Text)
                Assert.Contains("Preview only", (control "RawActionHeading" :?> TextBlock).Text)
                Assert.Equal("Input (root)", (control "RawActionStep-0" :?> SelectableTextBlock).Text)
                Assert.Equal("31 (anchor)", (control "RawActionStep-32" :?> SelectableTextBlock).Text)
                Assert.Equal("3119", (control "RawActionValue-32-19" :?> SelectableTextBlock).Text)
                Assert.Contains("right_gripper", (control "RawActionColumn-19" :?> SelectableTextBlock).Text)
                assertVisible (control "RawActionScroll")
                Assert.Equal<Avalonia.Visual list>(canvasParents, canvas.GetVisualAncestors() |> Seq.toList)
                Assert.Equal<Avalonia.Visual list>(cameraParents, cameras.GetVisualAncestors() |> Seq.toList)
                use cartesianFrame = window.CaptureRenderedFrame() |> Option.ofObj |> Option.get
                cartesianFrame.Save(Path.Combine(directory, $"cartesian-actions-{int width}.png"))
            finally
                window.Close()
