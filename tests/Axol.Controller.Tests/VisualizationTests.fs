namespace Axol.Controller.Tests

open System
open System.Diagnostics
open System.Text.Json
open Axol.Client
open Axol.Controller
open Xunit

module VisualizationTests =
    let private readonlyModel () =
        let model = TaskFixtures.ready ReviewInference
        let arms = model.Arms.Telemetry.Value

        { model with
            ClearWorkspace = false
            Runtime =
                { model.Runtime with
                    Robot =
                        model.Runtime.Robot
                        |> Option.map (fun robot ->
                            { robot with
                                Enabled = false
                                Parked = false }) }
            Arms =
                ArmsConnected
                    { arms with
                        Phase = ReadOnlyArms
                        Enabled = false
                        ModeActive = false }
            Policy = PolicyTrial.empty
            Workspace =
                { model.Workspace with
                    RobotReady = false
                    TableMode = ModelLed
                    MotionReady = NotChecked
                    VerifierReady = NotChecked } }

    let private start () =
        let model = readonlyModel ()

        let model =
            { model with
                Workspace =
                    { model.Workspace with
                        Status = WorkspaceAttention "Table not measured" } }

        let changed, effects =
            TaskState.update (VisualizeTask model.Workspace.Cards.Head.Id) model

        match changed.Workspace.Visualization with
        | CapturingVisualization request ->
            Assert.Contains(CaptureVisualization request.Id, effects)
            Assert.Equal(PolicyDisconnected, changed.Policy.Stage)
            Assert.False changed.Arms.Telemetry.Value.Enabled
            Assert.True changed.Workspace.Run.IsNone
            Assert.Equal(WorkspaceIdle, changed.Workspace.Status)
            request, changed
        | _ -> failwith "Expected a read-only visualization capture"

    let private ready () =
        let request, model = start ()

        let cameras =
            """{"cameras":[{"slot":"overhead","source_id":"head","sequence":1},{"slot":"left_arm","source_id":"left","sequence":1},{"slot":"right_arm","source_id":"right","sequence":1}]}"""

        let observed, captureEffects =
            TaskState.update (VisualizationCaptured(request.Id, Ok cameras)) model

        let capture =
            captureEffects
            |> List.pick (function
                | SendTaskCommand(_, "task_visualize_observe", payload) -> Some payload
                | _ -> None)

        use captured = JsonDocument.Parse capture
        Assert.Equal("observe_move_hold_v1", captured.RootElement.GetProperty("preview_strategy").GetString())

        use metadata = JsonDocument.Parse(PolicyClient.cameraMetadata cameras)
        let observationId = Guid.NewGuid()

        let raw =
            JsonSerializer.Serialize
                {| kind = "task_visualization_observation"
                   request_id = string request.Id
                   observation =
                    {| id = string observationId
                       generation = string request.Generation
                       model_id = request.ModelId
                       cameras = metadata.RootElement.Clone()
                       state = List.replicate 16 0. |} |}

        let predicting, effects = TaskState.update (TaskWireReceived raw) observed

        Assert.True(
            effects
            |> List.exists (function
                | InferVisualization _ -> true
                | _ -> false)
        )

        let rendering, effects =
            TaskState.update
                (VisualizationPredicted(request.Id, Ok(List.replicate 16 0., List.replicate 32 (List.replicate 16 0.))))
                predicting

        Assert.True(
            effects
            |> List.forall (function
                | SendTaskCommand(_, "task_visualize_predict", _) -> true
                | _ -> false)
        )

        let raw =
            JsonSerializer.Serialize
                {| kind = "task_visualization_ready"
                   request_id = string request.Id
                   generation = string request.Generation
                   epoch = request.Epoch
                   grippers_measured = false
                   preview =
                    {| visualization_only = true
                       model_id = request.ModelId
                       duration = 4.
                       links = List.replicate 33 TaskFixtures.preview.Links.Head |} |}

        let result, effects = TaskState.update (TaskWireReceived raw) rendering
        Assert.Empty effects
        request, result

    [<Fact>]
    let ``table-free visualization has no task authority or execution route`` () =
        let _, model = ready ()
        Assert.True(TaskWorkspace.hasPreview model.Workspace)
        Assert.True model.Workspace.Preview.IsNone
        Assert.True model.Workspace.Run.IsNone
        Assert.False model.Arms.Telemetry.Value.Enabled
        Assert.False model.ClearWorkspace
        Assert.Equal(PendingTask, model.Workspace.Cards.Head.Status)
        let playing, effects = TaskState.update PlayTaskPreview model
        Assert.Empty effects

        let completed, effects =
            TaskState.update (WorkspaceDisplayClock(Stopwatch.GetTimestamp() + 5L * Stopwatch.Frequency)) playing

        Assert.Empty effects
        Assert.Equal(1., completed.Workspace.PreviewPosition)
        Assert.False completed.Workspace.PreviewCompleted
        let _, effects = TaskState.update ExecuteTaskPreview completed
        Assert.Empty effects
        let _, effects = TaskState.update StartTaskFlow completed

        Assert.DoesNotContain(
            effects,
            fun effect ->
                match effect with
                | SendTaskCommand(_, "task_begin", _) -> true
                | _ -> false
        )

    [<Fact>]
    let ``Freeze and disconnect discard visualization callbacks`` () =
        let request, model = start ()
        let frozen, _ = TaskState.update FreezeRobot model
        Assert.Equal(NoVisualization, frozen.Workspace.Visualization)

        let unchanged, effects =
            TaskState.update (VisualizationCaptured(request.Id, Error "late failure")) frozen

        Assert.Equal(frozen, unchanged)
        Assert.Empty effects
        let disconnected, _ = ControllerState.update Disconnect model
        let disconnected, _ = TaskState.observeLegacy Disconnect model disconnected
        Assert.Equal(NoVisualization, disconnected.Workspace.Visualization)

    [<Fact>]
    let ``service deadline expires only the matching visualization without a display tick`` () =
        let request, model = start ()
        let due = TaskDeadlines.visualizationExpiry request
        let _, early = TaskState.update (ScheduledTaskWake(request.Id, due - 1L)) model
        let _, stale = TaskState.update (ScheduledTaskWake(Guid.NewGuid(), due)) model
        Assert.Empty early
        Assert.Empty stale
        let _, expired = TaskState.update (ScheduledTaskWake(request.Id, due)) model
        Assert.Contains(CancelTaskRequests, expired)

    [<Fact>]
    let ``changed robot state expires a pending visualization`` () =
        let request, model = start ()

        let changed =
            { model with
                Arms =
                    ArmsConnected
                        { model.Arms.Telemetry.Value with
                            Epoch = request.Epoch + 1L } }

        let expired, effects =
            TaskState.update (WorkspaceDisplayClock(Stopwatch.GetTimestamp())) changed

        Assert.True(
            match expired.Workspace.Visualization with
            | VisualizationError _ -> true
            | _ -> false
        )

        Assert.Contains(CancelTaskRequests, effects)

    [<Fact>]
    let ``changing table mode rejects a late versioned prediction without motion`` () =
        let request, model = start ()

        let changed =
            { model with
                Workspace =
                    { model.Workspace with
                        TableMode = MeasuredTable
                        Visualization = PredictingVisualization(request, Guid.NewGuid()) } }

        let prediction =
            { InputState = List.replicate 20 0.
              Actions = List.replicate 32 (List.replicate 20 0.)
              Cartesian = None }

        let unchanged, effects =
            TaskState.update (VersionedVisualizationPredicted(request.Id, Ok prediction)) changed

        Assert.Equal(changed, unchanged)
        Assert.Empty effects
        Assert.True unchanged.Workspace.ActionChunk.IsNone

    [<Fact>]
    let ``display parser rejects executable or malformed geometry`` () =
        let _, model = ready ()
        let sample = model.Workspace.Visualization

        Assert.True(
            match sample with
            | VisualizationReady value -> not value.GrippersMeasured
            | _ -> false
        )

        use invalid = JsonDocument.Parse("""{"visualization_only":false}""")

        Assert.ThrowsAny<Exception>(fun () ->
            TaskWorkspace.visualizationPreview Guid.Empty invalid.RootElement false
            |> ignore)
        |> ignore
