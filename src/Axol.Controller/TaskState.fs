namespace Axol.Controller

open System
open System.Diagnostics
open System.Text.Json
open Axol.Client
open Elmish

module TaskState =
    let private now () = Stopwatch.GetTimestamp()

    let private later seconds =
        now () + int64 (seconds * float Stopwatch.Frequency)

    let private json value = JsonSerializer.Serialize value

    let private visualization state notice (model: Model) =
        { model with
            Workspace =
                { model.Workspace with
                    Visualization = state
                    Notice = notice } }

    let private visualizationFailure error (model: Model) =
        visualization (VisualizationError error) error model,
        [ CancelTaskRequests
          SendTaskCommand(Guid.Empty, "task_visualize_cancel", "{}") ]

    let private visualizationCurrent (request: VisualizationRequest) (model: Model) =
        model.Session.Stage = Ready
        && model.Workspace.Run.IsNone
        && (TaskWorkspace.minimumTipHeight model.Workspace model.Policy = Ok request.MinimumTipHeight)
        && model.Workspace.TableMode = request.TableMode
        && TaskTableMode.workspace model.Workspace.TableMode model.Policy = Ok request.Table
        && not (Preparation.blocksTasks model.Workspace.Preparation)
        && (model.Workspace.Cards
            |> List.exists (fun card ->
                card.Id = request.TaskId
                && TaskWorkspace.motionPrompt card = request.Instruction))
        && (model.Arms.Telemetry
            |> Option.exists (fun arms ->
                arms.Generation = request.Generation
                && arms.ModelId = request.ModelId
                && arms.Epoch = request.Epoch))

    let private visualizationUnavailable (model: Model) =
        match model.Arms with
        | ArmsInspected(reason, _)
        | ArmsOffline reason -> "Arm connection unavailable: " + reason
        | ArmsConnecting -> "Wait for the read-only arm connection to finish."
        | ArmsConnected arms when arms.Fault.IsSome -> "Arm feedback fault: " + arms.Fault.Value
        | ArmsConnected arms when Stopwatch.GetElapsedTime(arms.CapturedAt).TotalMilliseconds >= 500. ->
            "Wait for fresh measured arm feedback before visualization."
        | ArmsConnected arms when
            arms.Phase <> ReadOnlyArms
            && arms.Phase <> HoldingArms
            && arms.Phase <> ReadyArmPlan
            ->
            "Wait for stationary arms before visualization. Current state: "
            + string arms.Phase
        | _ -> "Disarm and stop the base before visualization; enabled wheels must have parking hold."

    let private text name (value: JsonElement) =
        value.GetProperty(name: string).GetString()
        |> Option.ofObj
        |> Option.defaultValue ""

    let private command id kind payload = SendTaskCommand(id, kind, json payload)

    let private updateRun run (model: Model) =
        { model with
            Workspace = { model.Workspace with Run = Some run } }

    let private setCard id status evidence workspace =
        { workspace with
            Cards =
                workspace.Cards
                |> List.map (fun card ->
                    if card.Id = id then
                        { card with
                            Status = status
                            Evidence = evidence }
                    else
                        card) }

    let private stopCard status reason workspace =
        match workspace.Run with
        | Some run -> setCard run.TaskId status reason workspace
        | None -> workspace

    let private fail reason (model: Model) =
        let work = stopCard AttentionTask reason model.Workspace

        { model with
            Operator =
                { model.Operator with
                    Stage = OperatorInactive
                    Token = None
                    Intent = None
                    Request = None
                    PreviewDestination = None
                    DepthRequest = None
                    Notice = "Holding · select a mode to reactivate" }
            Workspace =
                { work with
                    Run = None
                    Status = WorkspaceAttention reason
                    Notice = reason
                    PreviewPlaying = false } },
        [ CancelTaskRequests; FreezeTaskTransports; SaveTaskWorkspace ]

    let private save (work: TaskWorkspace) (model: Model) =
        { model with Workspace = work }, [ SaveTaskWorkspace ]

    let private active (model: Model) =
        model.Workspace.Status = WorkspaceActive

    let private currentCard (run: TaskRun) (model: Model) =
        model.Workspace.Cards |> List.find (fun c -> c.Id = run.TaskId)

    let private table (model: Model) = PolicyTrial.workspace model.Policy

    let private tableJson (value: PolicyWorkspace) =
        {| height = value.Height
           near = value.Near
           far = value.Far
           right = value.Right
           left = value.Left |}

    let selectedStart (model: Model) =
        model.Workspace.StartPose
        |> Option.bind (fun id -> ControllerState.availableStartPoses model |> List.tryFind (fun p -> p.Id = id))

    let canReturn (model: Model) =
        match selectedStart model, model.Arms.Telemetry, table model with
        | Some pose, Some arms, Ok _ ->
            model.Session.Stage = Ready
            && model.Workspace.RobotReady
            && arms.Enabled
            && arms.Fault.IsNone
            && Stopwatch.GetElapsedTime(arms.CapturedAt).TotalMilliseconds < 500.
            && model.Workspace.StartPoseSimulation = Some model.Simulation
            && ArmAction.validate (ControllerState.robotIdentity model) arms.ModelId (MoveToSavedPose pose) = Ok()
        | _ -> false

    let private freshRun id generation taskId remaining mode completion tableMode returning name =
        { Id = id
          Generation = generation
          TaskId = taskId
          Remaining = remaining
          Mode = mode
          CompletionMode = completion
          TableMode = tableMode
          MinimumTipHeight = None
          Started = now ()
          Pipeline = PipelineIdle
          Stitching = false
          Strategy = ExperimentalStreaming
          Cycle = CycleHolding
          Successor = NoSuccessor
          ObservationMetadata = None
          Motion = NoTaskMotion
          Verification = NotChecking
          NextCheck = later 5.
          Latency = []
          Returning = returning
          ReturnName = name
          Accepted = false
          PlanningRejections = 0 }

    let private rejectionLimit (work: TaskWorkspace) =
        match work.Run with
        | Some run when run.Strategy = ObserveMoveHold -> work.CycleGuards["rejection_count"]
        | _ -> 3

    let private solvedJointLimits (model: Model) =
        let settings = BackendSettings.load ()

        let limit taskLimit jetsonLimit =
            if model.Operator.JetsonNamedPoses then
                min taskLimit jetsonLimit
            else
                taskLimit

        {| velocity = limit settings.JointVelocity settings.PoseVelocity
           acceleration = limit settings.JointAcceleration settings.PoseAcceleration
           tip = limit settings.TipSpeed settings.PoseTipSpeed
           elbow = model.Settings.TableReadyElbowRadPerSec |}

    let private beginTask previewFirst ids (model: Model) =
        let jetson = model.Operator.JetsonNamedPoses

        match ids, model.Arms.Telemetry, TaskTableMode.workspace model.Workspace.TableMode model.Policy with
        | _ :: _, _, _ when jetson && (previewFirst || not (OperatorPolicy.armsReady model)) ->
            fail "Use the operator Start action to authorize a continuous Axol task." model
        | id :: _, _, _ when
            jetson
            && (model.Workspace.MotionReady <> ServiceCartesianContinuous
                || not model.Workspace.CartesianContinuitySupported
                || not model.Workspace.TipHeightEnabled
                || not (
                    model.Workspace.Cards
                    |> List.exists (fun c -> c.Id = id && c.Mode = ContinuousTask)
                ))
            ->
            fail
                "Axol Cosmos execution requires Continuous task mode, a streaming Cartesian policy and an enabled tabletop height."
                model
        | _ :: _, _, _ when
            model.Workspace.CycleGuards <> CycleGuardSettings.defaults
            && not model.Workspace.TaskGuardLimitsSupported
            ->
            fail "Update the Jetson adapter and reconnect before using custom task guard thresholds." model
        | _ :: _, _, _ when
            model.Workspace.ProgressGuards <> TaskProgressGuards.defaults
            && not model.Workspace.ProgressGuardsSupported
            ->
            fail
                "This adapter cannot acknowledge custom task progress guards. Update the adapter or restore the defaults."
                model
        | _ :: _, _, _ when
            (model.Workspace.MotionReady = ServiceCartesianContinuous
             || model.Workspace.MotionReady = ServiceSingleChunk)
            && model.Workspace.CartesianStrategy = ObserveMoveHold
            && not model.Workspace.SequentialSupported
            ->
            fail "Reconnect the matching adapter for Observe → Move → Hold." model
        | id :: _, _, _ when
            model.Workspace.MotionReady = ServiceCartesianContinuous
            && (not model.Workspace.CartesianSupported
                || (model.Workspace.CartesianStrategy = ExperimentalStreaming
                    && not model.Workspace.CartesianContinuitySupported
                    && model.Workspace.Cards
                       |> List.exists (fun c -> c.Id = id && c.Mode = ContinuousTask)))
            ->
            fail "Reconnect the matching adapter for continuous Cartesian execution." model
        | id :: _, _, _ when
            model.Workspace.MotionReady = ServiceSingleChunk
            && (not model.Workspace.CartesianSupported
                || model.Workspace.Cards
                   |> List.exists (fun c -> c.Id = id && c.Mode <> ReviewInference))
            ->
            fail "Cartesian execution requires One chunk and the matching adapter. Reconnect before Start." model
        | _ :: _, _, _ when model.Workspace.TipHeightEnabled && not model.Workspace.TipHeightSupported ->
            fail "Reconnect the matching adapter for scene height clearance support." model
        | _ :: _, _, _ when TaskWorkspace.minimumTipHeight model.Workspace model.Policy |> Result.isError ->
            fail "Enter a valid tabletop estimate in Setup." model
        | _ :: _, _, _ when model.Workspace.TableMode = ModelLed && not model.Workspace.ModelLedSupported ->
            fail "Model-led tasks require the matching updated robot adapter. Reconnect before starting." model
        | id :: _, _, _ when
            OperatorPolicy.armsReady model
            && not model.Workspace.ContinuitySupported
            && (model.Workspace.Cards
                |> List.exists (fun card -> card.Id = id && card.Mode = ContinuousTask))
            ->
            fail "Continuous motion requires the matching updated adapter. Reconnect before Start." model
        | id :: remaining, Some arms, Ok measured when
            model.Session.Stage = Ready
            && JointControl.canPlan arms
            && (model.ClearWorkspace || OperatorPolicy.armsReady model)
            && model.Workspace.RobotReady
            && (model.Workspace.MotionReady = ServiceReady
                || model.Workspace.MotionReady = ServiceCartesianContinuous
                || model.Workspace.MotionReady = ServiceSingleChunk)
            && (model.Workspace.VerifierReady = ServiceReady
                || (model.Workspace.Cards
                    |> List.exists (fun c ->
                        c.Id = id
                        && not (TaskWorkspace.requiresVerifier c.Mode model.Workspace.CompletionMode))))
            ->
            let card = model.Workspace.Cards |> List.find (fun c -> c.Id = id)

            let run =
                freshRun
                    (Guid.NewGuid())
                    arms.Generation
                    id
                    remaining
                    card.Mode
                    model.Workspace.CompletionMode
                    model.Workspace.TableMode
                    false
                    ""

            let run =
                { run with
                    MinimumTipHeight =
                        TaskWorkspace.minimumTipHeight model.Workspace model.Policy
                        |> Result.defaultWith invalidOp
                    Strategy =
                        if
                            model.Workspace.MotionReady = ServiceCartesianContinuous
                            || model.Workspace.MotionReady = ServiceSingleChunk
                        then
                            if jetson then
                                ExperimentalStreaming
                            else
                                model.Workspace.CartesianStrategy
                        else
                            ExperimentalStreaming
                    Stitching =
                        card.Mode = ContinuousTask
                        && OperatorPolicy.armsReady model
                        && (jetson
                            || model.Workspace.MotionReady = ServiceReady
                            || model.Workspace.CartesianStrategy = ExperimentalStreaming) }

            let work = setCard id ActiveTask "" model.Workspace

            { model with
                Workspace =
                    { work with
                        Visualization = NoVisualization
                        Run = Some run
                        Status = WorkspaceActive
                        Preview = None
                        ActionChunk = None
                        PreviewPlaying = false
                        PreviewCompleted = false
                        Notice = "Starting the authorized task." } },
            [ CancelTaskRequests
              command
                  run.Id
                  "task_begin"
                  {| run_id = string run.Id
                     source_epoch = arms.Epoch
                     mode =
                      (if card.Mode = ContinuousTask then
                           "continuous"
                       else
                           "reviewed")
                     preview_first = previewFirst
                     observation_retry_version = 1
                     progress_guards =
                      (if work.ProgressGuardsSupported then
                           Some(TaskProgressGuards.wire work.ProgressGuards)
                       else
                           None)
                     task_constraints_version = (if OperatorPolicy.armsReady model then Some 1 else None)
                     task = TaskWorkspace.motionPrompt card
                     max_seconds = card.LimitSeconds
                     minimum_tip_height = run.MinimumTipHeight
                     tip_height_version = Axol.Motion.SurfacePolicy.Version
                     gripper_surface_margin = Axol.Motion.SurfacePolicy.Margin
                     gripper_surface_geometry = Axol.Motion.SurfacePolicy.GeometryId
                     table_mode = TaskTableMode.wire run.TableMode
                     execution_intent =
                      (if OperatorPolicy.armsReady model then
                           (if card.Mode = ContinuousTask then
                                "continuous"
                            else
                                "one_chunk")
                       else
                           "")
                     execution_strategy =
                      (if run.Strategy = ObserveMoveHold then
                           Some "observe_move_hold_v1"
                       else
                           None)
                     sequential_cycle_version =
                      (if run.Strategy = ObserveMoveHold then
                           Some Axol.Motion.TaskTrajectory.SequentialCycleVersion
                       else
                           None)
                     endpoint_hold_version = (if run.Strategy = ObserveMoveHold then Some 2 else None)
                     endpoint_tolerance_version =
                      (if run.Strategy = ObserveMoveHold then
                           Some(
                               if work.CycleGuards <> CycleGuardSettings.defaults then 4
                               elif work.EndpointPositionMm = 3 then 2
                               else 3
                           )
                       else
                           None)
                     task_guard_limits = work.CycleGuards
                     endpoint_position_tolerance_mm =
                      (if run.Strategy = ObserveMoveHold then
                           Some work.EndpointPositionMm
                       else
                           None)
                     endpoint_joint_tolerance_degrees =
                      (if run.Strategy = ObserveMoveHold then
                           Some model.Settings.EndpointJointToleranceDegrees
                       else
                           None)
                     continuity_version = (if run.Stitching then Some 1 else None)
                     solved_joint_version =
                      (if
                           (work.MotionReady = ServiceCartesianContinuous
                            || work.MotionReady = ServiceSingleChunk)
                       then
                           Some 1
                       else
                           None)
                     solved_joint_limits =
                      (if
                           (work.MotionReady = ServiceCartesianContinuous
                            || work.MotionReady = ServiceSingleChunk)
                       then
                           Some(solvedJointLimits model)
                       else
                           None)
                     desktop_plan_version = (if OperatorPolicy.armsReady model then Some 1 else None)
                     cartesian_execution_version =
                      (if
                           work.MotionReady = ServiceSingleChunk
                           || work.MotionReady = ServiceCartesianContinuous
                       then
                           Some 1
                       else
                           None)
                     cartesian_continuity_version =
                      (if work.MotionReady = ServiceCartesianContinuous && run.Stitching then
                           Some 1
                       else
                           None)
                     task_execution_policy = "bounded_prefix_v1"
                     joint_target_policy = TaskWorkspace.JointTargetPolicy
                     operator_token = model.Operator.Token |> Option.map string |> Option.defaultValue ""
                     supervised = model.ClearWorkspace
                     workspace =
                      match measured with
                      | Some table -> JsonSerializer.SerializeToElement(tableJson table)
                      | None -> JsonSerializer.SerializeToElement(null: obj | null) |}
              SaveTaskWorkspace ]
        | [], _, _ -> model, []
        | _, _, Error error ->
            let stopped, effects = fail error model

            { stopped with
                Workspace =
                    { stopped.Workspace with
                        Page = SetupPage }
                PosePanel =
                    { stopped.PosePanel with
                        IsOpen = false } },
            effects
        | _ ->
            fail
                "Connect, prepare the robot, confirm the workspace and check both local model services before Start."
                model

    let private observe (run: TaskRun) (model: Model) =
        let model =
            match run.Pipeline with
            | RetryPredictionAt _ -> model
            | _ ->
                { model with
                    Workspace =
                        { model.Workspace with
                            Notice = "Capturing fresh views for the next inference." } }

        let id = Guid.NewGuid()

        updateRun
            { run with
                Pipeline = CapturingTask id
                Cycle = CycleObserving }
            model,
        [ CaptureTaskObservation(run.Id, id) ]

    let private captureReady runId request (result: Result<string * string, string>) (model: Model) =
        match model.Workspace.Run with
        | Some run when active model && run.Id = runId && run.Pipeline = CapturingTask request ->
            match result with
            | Error error when run.Stitching ->
                let updated =
                    updateRun
                        { run with
                            Pipeline = RetryPredictionAt(later 1.) }
                        model

                { updated with
                    Workspace =
                        { updated.Workspace with
                            Notice = "Holding valid motion; retrying capture: " + error } },
                []
            | Error error -> fail error model
            | Ok(cameras, metadata) ->
                use document = JsonDocument.Parse metadata

                updateRun
                    { run with
                        Pipeline = AwaitingTaskObservation cameras
                        ObservationMetadata = Some metadata }
                    model,
                [ command
                      run.Id
                      "task_observe"
                      {| run_id = string run.Id
                         cameras = document.RootElement.Clone() |} ]
        | _ -> model, []

    let private beginReturn (pose: SavedArmPose) (model: Model) =
        match model.Arms.Telemetry, table model with
        | _ when
            model.Workspace.TipHeightEnabled
            && (not model.Workspace.TipHeightSupported
                || TaskWorkspace.minimumTipHeight model.Workspace model.Policy |> Result.isError)
            ->
            fail "Reconnect the matching adapter and set a valid tabletop estimate before returning." model
        | Some arms, Ok measured when canReturn model && JointControl.canPlan arms ->
            let run =
                freshRun
                    (Guid.NewGuid())
                    arms.Generation
                    Guid.Empty
                    []
                    ContinuousTask
                    StopOrTimeLimit
                    MeasuredTable
                    true
                    pose.Name

            let run =
                { run with
                    MinimumTipHeight =
                        TaskWorkspace.minimumTipHeight model.Workspace model.Policy
                        |> Result.defaultWith invalidOp }

            { model with
                Workspace =
                    { model.Workspace with
                        Run = Some run
                        Status = WorkspaceActive
                        Visualization = NoVisualization
                        Preview = None
                        ActionChunk = None
                        PreviewPlaying = false
                        Notice = "Returning to “" + pose.Name + "”; grippers remain unchanged." } },
            [ command
                  run.Id
                  "task_return"
                  {| run_id = string run.Id
                     source_epoch = arms.Epoch
                     max_seconds = 120
                     mode = "continuous"
                     minimum_tip_height = run.MinimumTipHeight
                     tip_height_version = Axol.Motion.SurfacePolicy.Version
                     gripper_surface_margin = Axol.Motion.SurfacePolicy.Margin
                     gripper_surface_geometry = Axol.Motion.SurfacePolicy.GeometryId
                     target = ArmPose.values pose.Pose
                     model_id = pose.ModelId
                     simulation = model.Simulation
                     workspace = tableJson measured |} ]
        | _ -> fail "Saved start pose is unavailable or no longer compatible with the current robot." model

    let private freeze returning (model: Model) =
        let generation = model.Arms.Telemetry |> Option.map _.Generation
        let epoch = model.Arms.Telemetry |> Option.map _.Epoch |> Option.defaultValue -1L

        let status =
            match returning, generation with
            | Some pose, Some generation -> FreezeForReturn(pose, generation, epoch)
            | _, None -> HoldUnconfirmed
            | _ -> FreezeRequested(generation, epoch)

        let work = stopCard StoppedTask "Stopped by operator." model.Workspace

        { model with
            Workspace =
                { work with
                    Run = None
                    Status = status
                    Visualization = NoVisualization
                    PreviewPlaying = false
                    PreviewCompleted = false
                    Notice =
                        if generation.IsNone then
                            "Hold unconfirmed; robot connection unavailable."
                        else
                            "Freeze requested; waiting for robot confirmation." } },
        [ CancelTaskRequests; FreezeTaskTransports; SaveTaskWorkspace ]

    let private verify stationary run (model: Model) =
        let id = Guid.NewGuid()
        let card = currentCard run model
        let verification = if stationary then CheckingStationary id else Checking id

        updateRun
            { run with
                Verification = verification
                Accepted = (run.Accepted && not stationary) }
            model,
        [ VerifyTask(
              run.Id,
              id,
              stationary,
              model.Workspace.VerifierUrl,
              model.Workspace.VerifierModel,
              TaskWorkspace.completionCondition card.Instruction card.DoneWhen
          ) ]

    let private visualizationWire (value: JsonElement) (model: Model) =
        match TaskWorkspace.visualizationRequest model.Workspace.Visualization with
        | Some request when
            text "request_id" value = string request.Id
            && visualizationCurrent request model
            ->
            match text "kind" value, model.Workspace.Visualization with
            | "task_visualization_observation", ObservingVisualization(_, cameras) ->
                let observation = value.GetProperty("observation")
                use expected = JsonDocument.Parse(PolicyClient.cameraMetadata cameras)

                if
                    text "generation" observation <> string request.Generation
                    || text "model_id" observation <> request.ModelId
                    || not (JsonElement.DeepEquals(expected.RootElement, observation.GetProperty("cameras")))
                then
                    visualizationFailure
                        "Visualization observation does not match the captured robot and cameras."
                        model
                else
                    let id = Guid.Parse(text "id" observation)

                    visualization (PredictingVisualization(request, id)) "Predicting display-only motion…" model,
                    [ InferVisualization(
                          request.Id,
                          request.Endpoint,
                          request.Instruction,
                          observation.GetRawText(),
                          cameras
                      ) ]
            | "task_visualization_ready", RenderingVisualization _ ->
                if
                    text "generation" value <> string request.Generation
                    || value.GetProperty("epoch").GetInt64() <> request.Epoch
                then
                    visualizationFailure "Visualization belongs to an expired robot state." model
                else
                    let preview =
                        TaskWorkspace.visualizationPreview
                            request.Generation
                            (value.GetProperty("preview"))
                            (value.GetProperty("grippers_measured").GetBoolean())

                    if preview.ModelId <> request.ModelId then
                        visualizationFailure "Visualization belongs to another robot model." model
                    else
                        let notice =
                            match (value.GetProperty "preview").TryGetProperty "cartesian_validation" with
                            | true, audit -> "Cartesian Preview · " + text "reason" audit
                            | _ -> TaskWorkspace.visualizationWarning

                        let updated = visualization (VisualizationReady preview) notice model

                        { updated with
                            Workspace =
                                { updated.Workspace with
                                    PreviewPosition = 0.
                                    PreviewPlaying = false
                                    PreviewCompleted = false
                                    ActionChunk =
                                        updated.Workspace.ActionChunk
                                        |> Option.map (fun chunk ->
                                            { chunk with
                                                GrippersMeasured = Some preview.GrippersMeasured }) } },
                        []
            | "task_visualization_failed", _ -> visualizationFailure (text "reason" value) model
            | _ -> model, []
        | _ -> model, []

    let private segmentMatches (value: JsonElement) (run: TaskRun) =
        match run.Motion with
        | RunningMotion plan when plan.Continuation = ObserveAfterHold ->
            match value.TryGetProperty "plan_id" with
            | true, id when id.ValueKind = JsonValueKind.String -> id.GetString() = string plan.Id
            | _ -> false
        | RunningMotion _ -> true
        | _ -> false

    let private wire raw (model: Model) =
        try
            use doc = JsonDocument.Parse(raw: string)
            let value = doc.RootElement

            let model =
                match value.TryGetProperty "diagnostics" with
                | true, entries when entries.ValueKind = JsonValueKind.Array && entries.GetArrayLength() <= 32 ->
                    let details =
                        entries.EnumerateArray()
                        |> Seq.map (fun entry -> entry.GetRawText())
                        |> Seq.toList

                    { model with
                        Workspace =
                            { model.Workspace with
                                TaskDiagnostics = details } }
                | _ -> model

            match model.Workspace.Run with
            | _ when text "kind" value = "task_motion_diagnostics" ->
                match
                    value.TryGetProperty "request_id", value.TryGetProperty "generation", value.TryGetProperty "reason"
                with
                | (true, request), (true, generation), (true, reason) when
                    request.ValueKind = JsonValueKind.String
                    && generation.ValueKind = JsonValueKind.String
                    && reason.ValueKind = JsonValueKind.String
                    ->
                    OperatorControls.update
                        (OperatorMotionStopped(
                            request.GetGuid(),
                            generation.GetGuid(),
                            reason.GetString() |> Option.ofObj |> Option.defaultValue "Pose stopped"
                        ))
                        model
                | _ -> model, []
            | _ when (text "kind" value).StartsWith("task_visualization_", StringComparison.Ordinal) ->
                visualizationWire value model
            | _ when text "kind" value = "task_capabilities" ->
                let supported =
                    value.GetProperty("version").GetInt32() = 1
                    && value.GetProperty("continuous").GetBoolean()
                    && value.GetProperty("return_to_start").GetBoolean()

                let next =
                    { model with
                        Operator =
                            { model.Operator with
                                StereoReviewSupported =
                                    supported
                                    && (match value.TryGetProperty "stereo_review_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                DepthSupported =
                                    supported
                                    && (match value.TryGetProperty "pose_depth_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                RetractionSupported =
                                    supported
                                    && (match value.TryGetProperty "pose_retraction_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                JetsonNamedPoses =
                                    match value.TryGetProperty "named_pose_backend" with
                                    | true, flag -> flag.ValueKind = JsonValueKind.True
                                    | _ -> false
                                NamedPosePreviewOnly =
                                    match value.TryGetProperty "named_pose_preview_only" with
                                    | true, flag -> flag.ValueKind = JsonValueKind.True
                                    | _ -> false
                                SplayedTableReadySupported =
                                    supported
                                    && (match value.TryGetProperty "splayed_table_ready_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                SceneOverrideSupported =
                                    supported
                                    && (match value.TryGetProperty "pose_scene_override_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 2
                                        | _ -> false)
                                ElbowSplaySupported =
                                    supported
                                    && (match value.TryGetProperty "elbow_splay_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                RecoverySupported =
                                    supported
                                    && (match value.TryGetProperty "surface_recovery_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                Supported =
                                    supported
                                    && (match value.TryGetProperty "operator_modes_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                    && (match value.TryGetProperty "bounded_task_prefix_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                    && (match value.TryGetProperty "observation_budget_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                    && (match value.TryGetProperty "joint_target_policy" with
                                        | true, v ->
                                            v.ValueKind = JsonValueKind.String
                                            && v.GetString() = TaskWorkspace.JointTargetPolicy
                                        | _ -> false) }
                        Workspace =
                            { model.Workspace with
                                TaskGuardLimitsSupported =
                                    supported
                                    && (match value.TryGetProperty "task_guard_limits_version" with
                                        | true, n when n.ValueKind = JsonValueKind.Number -> n.TryGetInt32() = (true, 1)
                                        | _ -> false)
                                ProgressGuardsSupported =
                                    supported
                                    && (match value.TryGetProperty "progress_guards_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 2
                                        | _ -> false)
                                RobotReady = supported
                                CartesianSupported =
                                    supported
                                    && (match value.TryGetProperty "solved_joint_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.TryGetInt32() = (true, 1)
                                        | _ -> false)
                                    && (match value.TryGetProperty "named_pose_backend" with
                                        | true, v when v.ValueKind = JsonValueKind.True ->
                                            match value.TryGetProperty "jetson_workstation_clearance_version" with
                                            | true, version ->
                                                version.ValueKind = JsonValueKind.Number
                                                && version.TryGetInt32() = (true, 1)
                                            | _ -> false
                                        | _ -> true)
                                    && (match value.TryGetProperty "cartesian_execution_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                SequentialSupported =
                                    supported
                                    && (match value.TryGetProperty "sequential_cycle_version" with
                                        | true, v ->
                                            v.ValueKind = JsonValueKind.Number
                                            && v.GetInt32() = Axol.Motion.TaskTrajectory.SequentialCycleVersion
                                        | _ -> false)
                                    && (match value.TryGetProperty "endpoint_hold_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 2
                                        | _ -> false)
                                    && (match
                                            value.TryGetProperty "endpoint_tolerance_version",
                                            value.TryGetProperty "endpoint_joint_tolerance_degrees"
                                        with
                                        | (true, version), (true, tolerance) when
                                            version.ValueKind = JsonValueKind.Number
                                            && tolerance.ValueKind = JsonValueKind.Number
                                            ->
                                            version.GetInt32() = 2
                                            && (match value.TryGetProperty "task_constraints_version" with
                                                | true, v when
                                                    v.ValueKind = JsonValueKind.Number && v.TryGetInt32() = (true, 1)
                                                    ->
                                                    EndpointJointTolerance.create (tolerance.GetDouble()) |> Result.isOk
                                                | _ ->
                                                    abs (
                                                        tolerance.GetDouble()
                                                        - model.Settings.EndpointJointToleranceDegrees
                                                    ) < 1e-9)
                                        | _ -> false)
                                CartesianContinuitySupported =
                                    supported
                                    && (match value.TryGetProperty "cartesian_continuity_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                TipHeightSupported =
                                    supported
                                    && (match value.TryGetProperty "tip_height_version" with
                                        | true, v ->
                                            v.ValueKind = JsonValueKind.Number
                                            && v.GetInt32() = Axol.Motion.SurfacePolicy.Version
                                        | _ -> false)
                                    && (match
                                            value.TryGetProperty "gripper_surface_margin",
                                            value.TryGetProperty "gripper_surface_geometry"
                                        with
                                        | (true, margin), (true, geometry) ->
                                            margin.GetDouble() = Axol.Motion.SurfacePolicy.Margin
                                            && geometry.GetString() = Axol.Motion.SurfacePolicy.GeometryId
                                        | _ -> false)
                                ContinuitySupported =
                                    supported
                                    && (match value.TryGetProperty "continuity_version" with
                                        | true, v -> v.ValueKind = JsonValueKind.Number && v.GetInt32() = 1
                                        | _ -> false)
                                ModelLedSupported =
                                    supported
                                    && (match value.TryGetProperty "model_led_workspace" with
                                        | true, flag -> flag.ValueKind = JsonValueKind.True
                                        | _ -> false) } }
                // The arm transport has one pending-command slot. Probe preparation only
                // after this initial capability exchange has been acknowledged.
                match next.Workspace.Preparation.Support, next.Arms.Telemetry with
                | _ when next.Operator.Supported -> next, []
                | SupportUnchecked, Some arm when Stopwatch.GetElapsedTime(arm.CapturedAt).TotalMilliseconds < 500. ->
                    PreparationState.update CheckPreparationSupport next
                | _ -> next, []
            | Some current when text "run_id" value = string current.Id ->
                let run =
                    if text "kind" value = "task_planned" then
                        { current with PlanningRejections = 0 }
                    else
                        current

                match text "kind" value with
                | "task_begun" when
                    not run.Returning
                    && OperatorPolicy.armsReady model
                    && (match value.TryGetProperty "task_constraints" with
                        | true, policy when policy.ValueKind = JsonValueKind.Object ->
                            not (
                                match policy.TryGetProperty "version", policy.TryGetProperty "run_id" with
                                | (true, version), (true, id) ->
                                    version.ValueKind = JsonValueKind.Number
                                    && version.TryGetInt32() = (true, 1)
                                    && id.ValueKind = JsonValueKind.String
                                    && id.GetString() = string run.Id
                                | _ -> false
                            )
                        | _ -> true)
                    ->
                    fail
                        "Robot did not acknowledge this run's task constraints. Update the adapter and reconnect."
                        model
                | "task_begun" when run.Returning -> updateRun { run with Accepted = true } model, []
                | "task_begun" when
                    model.Workspace.ProgressGuards <> TaskProgressGuards.defaults
                    && (match value.TryGetProperty "progress_guards" with
                        | true, p when p.ValueKind = JsonValueKind.Object ->
                            let matches name enabled =
                                match p.TryGetProperty(name: string) with
                                | true, v -> v.ValueKind = (if enabled then JsonValueKind.True else JsonValueKind.False)
                                | _ -> false

                            let guards = model.Workspace.ProgressGuards

                            not (
                                (match p.TryGetProperty "version" with
                                 | true, v -> v.ValueKind = JsonValueKind.Number && v.TryGetInt32() = (true, 2)
                                 | _ -> false)
                                && matches "measured_response" guards.MeasuredResponse
                                && matches "negligible" guards.Negligible
                                && matches "reversing" guards.Reversing
                                && matches "rejections" guards.Rejections
                            )
                        | _ -> true)
                    ->
                    fail "Robot did not acknowledge the selected task progress guards." model
                | "task_begun" -> observe { run with Accepted = true } model
                | "task_observation_retry" ->
                    match run.Pipeline with
                    | AwaitingTaskObservation _ when value.GetProperty("version").GetInt32() = 1 ->
                        let reason = text "reason" value

                        let notice =
                            match value.TryGetProperty "code" with
                            | true, code when code.GetString() = "planner_warming" -> "Preparing trajectory validation…"
                            | _ -> "Waiting for synchronized camera and joint feedback…"

                        let updated =
                            updateRun
                                { run with
                                    Pipeline = RetryTaskObservationAt(later 0.2, reason) }
                                model

                        { updated with
                            Workspace =
                                { updated.Workspace with
                                    Notice = notice } },
                        []
                    | _ -> model, []
                | "task_observation" ->
                    match run.Pipeline with
                    | AwaitingTaskObservation cameras ->
                        let obs = value.GetProperty("observation")
                        let id = Guid.Parse(text "id" obs)

                        use expected =
                            JsonDocument.Parse(
                                run.ObservationMetadata
                                |> Option.defaultWith (fun () -> PolicyClient.cameraMetadata cameras)
                            )

                        if not (JsonElement.DeepEquals(expected.RootElement, obs.GetProperty("cameras"))) then
                            fail "Observation does not match the captured cameras." model
                        else
                            updateRun
                                { run with
                                    Pipeline = PredictingTask(id, cameras, now ())
                                    Cycle = CyclePredicting id }
                                model,
                            [ InferTask(
                                  run.Id,
                                  id,
                                  model.Policy.Endpoint,
                                  TaskWorkspace.motionPrompt (currentCard run model),
                                  obs.GetRawText(),
                                  cameras
                              ) ]
                    | _ -> model, []
                | "task_feedback" ->
                    let links =
                        value.GetProperty("links").EnumerateArray()
                        |> Seq.map (fun point -> point.EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList)
                        |> Seq.toList

                    if
                        links.Length <> 18
                        || links
                           |> List.exists (fun p ->
                               p.Length <> 3
                               || p |> List.exists (fun x -> not (Double.IsFinite x) || abs x > 3.))
                    then
                        fail "Invalid measured robot visualization." model
                    else
                        { model with
                            Workspace =
                                { model.Workspace with
                                    MeasuredLinks = links
                                    MeasuredAt = now () } },
                        []
                | "task_cycle_receipt" when run.Strategy = ObserveMoveHold ->
                    let cycleId = Guid.Parse(text "cycle_id" value)

                    let matches =
                        match run.Cycle with
                        | CyclePlanning id
                        | CycleAwaitingAcceptance id
                        | CycleMoving id
                        | CycleVerifying id -> id = cycleId
                        | _ ->
                            match run.Pipeline with
                            | ValidatingTask id
                            | SubmittingPrediction id -> id = cycleId
                            | _ -> false

                    if not matches then
                        model, []
                    else
                        let stage = text "stage" value

                        let state =
                            match stage, run.Cycle with
                            | ("awaiting_acceptance" | "accepted"), (CyclePlanning _ | CycleAwaitingAcceptance _) ->
                                CycleAwaitingAcceptance cycleId
                            | "moving", (CyclePlanning _ | CycleAwaitingAcceptance _) -> CycleMoving cycleId
                            | "verifying", CycleMoving _ -> CycleVerifying cycleId
                            | "completed", (CycleMoving _ | CycleVerifying _) -> CycleHolding
                            | "rejected", (CyclePlanning _ | CycleAwaitingAcceptance _) ->
                                CycleBlocked(text "reason" value)
                            | _ -> run.Cycle

                        let updated = updateRun { run with Cycle = state } model

                        let report =
                            if stage = "completed" then
                                value.GetProperty("outcome").GetRawText()
                            else
                                updated.Workspace.CycleReport

                        let notice =
                            let distances (metrics: JsonElement) =
                                match metrics.TryGetProperty "displacement_mm" with
                                | true, values when
                                    values.ValueKind = JsonValueKind.Array && values.GetArrayLength() = 2
                                    ->
                                    let left, right = values[0].GetDouble(), values[1].GetDouble()

                                    if Double.IsFinite left && Double.IsFinite right && left >= 0. && right >= 0. then
                                        Some(left, right)
                                    else
                                        None
                                | _ -> None

                            let metric =
                                if stage = "moving" && state = CycleMoving cycleId then
                                    match value.TryGetProperty "planned_motion" with
                                    | true, metrics ->
                                        distances metrics |> Option.map (fun pair -> "Moving · planned hands", pair)
                                    | _ -> None
                                elif stage = "completed" then
                                    match value.GetProperty("outcome").TryGetProperty "achieved" with
                                    | true, metrics ->
                                        distances metrics |> Option.map (fun pair -> "Holding · hands moved", pair)
                                    | _ -> None
                                else
                                    None

                            match metric with
                            | Some(label, (left, right)) -> $"{label}: L {left:F1} mm / R {right:F1} mm"
                            | None -> TaskWorkspace.status updated.Workspace

                        { updated with
                            Workspace =
                                { updated.Workspace with
                                    CycleReport = report
                                    Notice = notice } },
                        [ RecordCycleReceipt(value.GetRawText()) ]
                | "task_cycle_retry" when run.Strategy = ObserveMoveHold ->
                    let matches =
                        match run.Pipeline with
                        | ValidatingTask id
                        | SubmittingPrediction id -> text "cycle_id" value = string id
                        | _ -> false

                    if not matches then
                        model, []
                    else
                        let count = run.PlanningRejections + 1

                        if
                            count >= rejectionLimit model.Workspace
                            && model.Workspace.ProgressGuards.Rejections
                        then
                            fail ($"No feasible movement: {count} rejected cycles. " + text "reason" value) model
                        else
                            updateRun
                                { run with
                                    Motion = NoTaskMotion
                                    PlanningRejections = count
                                    Pipeline = RetryPredictionAt(later 1.)
                                    Cycle = CycleBlocked(text "reason" value) }
                                model,
                            []
                | "task_observation_required" ->
                    match run.Pipeline, run.Motion with
                    | (ValidatingTask id | SubmittingPrediction id), NoTaskMotion when
                        model.Workspace.Status = WorkspaceActive
                        && text "observation_id" value = string id
                        && not run.Returning
                        ->
                        observe { run with Pipeline = PipelineIdle } model
                    | _ -> model, []
                | "task_prediction_received" when run.Stitching ->
                    match run.Pipeline with
                    | SubmittingPrediction id when text "observation_id" value = string id ->
                        observe { run with Pipeline = PipelineIdle } model
                    | _ -> model, []
                | "task_validating" when run.Stitching ->
                    updateRun
                        { run with
                            Successor = ValidatingSuccessor(Guid.Parse(text "observation_id" value)) }
                        model,
                    []
                | "task_candidate_rejected" when run.Stitching ->
                    let reason = text "reason" value
                    let stationary = run.Motion = NoTaskMotion

                    let next =
                        match run.Successor with
                        | ValidatingSuccessor id when text "observation_id" value = string id ->
                            { run with
                                Successor = NoSuccessor
                                PlanningRejections =
                                    if stationary then
                                        run.PlanningRejections + 1
                                    else
                                        run.PlanningRejections }
                        | _ -> run

                    if
                        stationary
                        && next.PlanningRejections >= rejectionLimit model.Workspace
                        && model.Workspace.ProgressGuards.Rejections
                    then
                        fail
                            ($"No motion started. {next.PlanningRejections} consecutive plans were rejected. "
                             + reason)
                            model
                    else
                        let updated = updateRun next model

                        let notice =
                            if stationary then
                                $"Holding · plan rejected ({next.PlanningRejections}). {reason}"
                            else
                                "Waiting for a valid continuation: " + reason

                        { updated with
                            Workspace =
                                { updated.Workspace with
                                    Notice = notice } },
                        []
                | "task_planned" when run.Stitching ->
                    let raw = value.GetProperty "plan"
                    let plan = TaskWorkspace.preview raw

                    if
                        plan.MinimumTipHeight <> run.MinimumTipHeight
                        || plan.TableMode <> run.TableMode
                        || model.Arms.Telemetry |> Option.forall (fun arm -> arm.ModelId <> plan.ModelId)
                    then
                        fail "Continuous trajectory environment or model changed." model
                    else
                        let pending =
                            match raw.TryGetProperty "start_at" with
                            | true, value -> value.ValueKind = JsonValueKind.Number
                            | _ -> false

                        let next =
                            if pending then
                                { run with
                                    Successor = ScheduledSuccessor plan }
                            else
                                { run with
                                    Motion = RunningMotion plan
                                    Successor = NoSuccessor }

                        let updated = updateRun next model

                        { updated with
                            Workspace =
                                { updated.Workspace with
                                    Preview = Some plan
                                    PreviewPlaying = false
                                    PreviewPosition = 0.
                                    Notice = "Moving · generating the next continuation" } },
                        []
                | "task_replaced" when run.Stitching ->
                    match run.Successor with
                    | ScheduledSuccessor plan when text "plan_id" value = string plan.Id ->
                        updateRun
                            { run with
                                Motion = RunningMotion plan
                                Successor = NoSuccessor }
                            model,
                        []
                    | _ -> model, []
                | "task_segment_complete" when run.Stitching && run.Verification <> WaitingForCompletionHold ->
                    let updated =
                        updateRun
                            { run with
                                Motion = NoTaskMotion
                                Successor = NoSuccessor }
                            model

                    { updated with
                        Workspace =
                            { updated.Workspace with
                                Notice = "Holding · waiting for a valid continuation" } },
                    []
                | "task_planned" ->
                    let plan = TaskWorkspace.preview (value.GetProperty("plan"))

                    if plan.MinimumTipHeight <> run.MinimumTipHeight || plan.TableMode <> run.TableMode then
                        fail "Preview table mode differs from the authorized task. Start a new task." model
                    elif model.Arms.Telemetry |> Option.forall (fun arm -> arm.ModelId <> plan.ModelId) then
                        fail "Preview belongs to a different robot model." model
                    else
                        let automatic = value.GetProperty("automatic").GetBoolean()

                        let wasMoving =
                            match run.Motion with
                            | RunningMotion _ -> true
                            | _ -> false

                        let next =
                            { run with
                                Accepted = true
                                Pipeline =
                                    (if automatic && wasMoving then
                                         AwaitingReplacement
                                     else
                                         PipelineIdle)
                                Cycle =
                                    (if run.Strategy = ObserveMoveHold then
                                         CycleAwaitingAcceptance(
                                             Guid.Parse(text "observation_id" (value.GetProperty "plan"))
                                         )
                                     else
                                         run.Cycle)
                                Motion =
                                    (if automatic then
                                         RunningMotion plan
                                     else
                                         ReviewingMotion(plan, false)) }

                        let updated = updateRun next model

                        let updated =
                            { updated with
                                Workspace =
                                    { updated.Workspace with
                                        Notice =
                                            (if run.Returning then
                                                 "Returning to saved start; Freeze remains available."
                                             elif run.Strategy = ObserveMoveHold then
                                                 "Robot accepted the short move; awaiting execution receipt."
                                             elif automatic && plan.PredictionExtent <> FullPrediction then
                                                 "Moving a short validated prefix; unused actions are discarded."
                                             elif automatic then
                                                 "Executing validated task motion."
                                             else
                                                 "Play the complete motion preview, then execute this inference.") } }

                        let updated =
                            { updated with
                                Workspace =
                                    { updated.Workspace with
                                        Preview = Some plan
                                        PreviewPosition = 0.
                                        PreviewPlaying = false
                                        PreviewCompleted = false } }

                        if
                            automatic
                            && not run.Returning
                            && not wasMoving
                            && plan.Continuation = ReplaceInMotion
                        then
                            observe next updated
                        else
                            updated, []
                | "task_replaced" -> observe { run with Pipeline = PipelineIdle } model
                | "task_reviewed" ->
                    match run.Motion with
                    | ReviewingMotion(plan, _) when text "plan_id" value = string plan.Id ->
                        updateRun
                            { run with
                                Motion = ReviewingMotion(plan, true) }
                            model,
                        []
                    | _ -> model, []
                | "task_started" when run.Mode = ContinuousTask && run.Strategy <> ObserveMoveHold -> observe run model
                | "task_chunk_complete" ->
                    let notice =
                        match run.Motion with
                        | RunningMotion { PredictionExtent = PredictionPrefix _ } ->
                            "Short move complete · holding; Start uses fresh views."
                        | _ -> "Chunk complete · holding"

                    let work = setCard run.TaskId PausedTask notice model.Workspace

                    { model with
                        Operator = { model.Operator with Notice = notice }
                        Workspace =
                            { work with
                                Run = None
                                Status = WorkspaceIdle
                                Notice = notice } },
                    [ CancelTaskRequests; SaveTaskWorkspace ]
                | "task_segment_complete" when not (segmentMatches value run) -> model, []
                | "task_segment_complete" when run.Verification = WaitingForCompletionHold ->
                    verify
                        true
                        { run with
                            Motion = NoTaskMotion
                            Pipeline = PipelineIdle }
                        model
                | "task_segment_complete" ->
                    observe
                        { run with
                            Motion = NoTaskMotion
                            Pipeline = PipelineIdle }
                        model
                | "task_paused" when run.Verification = WaitingForCompletionHold ->
                    verify
                        true
                        { run with
                            Motion = NoTaskMotion
                            Pipeline = PipelineIdle }
                        model
                | "task_paused" ->
                    let work =
                        setCard run.TaskId PausedTask "Paused; Resume uses a fresh observation." model.Workspace

                    { model with
                        Workspace =
                            { work with
                                Status = WorkspacePaused
                                Run =
                                    Some
                                        { run with
                                            Accepted = false
                                            Pipeline = PipelineIdle
                                            Motion = NoTaskMotion }
                                Notice = "Paused; holding confirmed." } },
                    [ CancelTaskRequests; SaveTaskWorkspace ]
                | "task_returned" ->
                    { model with
                        Workspace =
                            { model.Workspace with
                                Run = None
                                Status = WorkspaceAtStart
                                Notice = "At start · stopped" } },
                    [ CancelTaskRequests; SaveTaskWorkspace ]
                | "task_failed" -> fail (text "reason" value) model
                | _ -> model, []
            | _ -> model, []
        with error ->
            if (TaskWorkspace.visualizationRequest model.Workspace.Visualization).IsSome then
                visualizationFailure ("Invalid visualization response: " + error.Message) model
            else
                fail ("Invalid task response: " + error.Message) model

    let cardFromForm (work: TaskWorkspace) =
        match Int32.TryParse work.LimitText with
        | true, seconds when
            seconds >= 1
            && seconds <= 600
            && not (String.IsNullOrWhiteSpace work.Draft)
            && work.Draft.Length <= 1000
            && work.DoneWhen.Length <= 1000
            ->
            Ok
                { Id = Guid.NewGuid()
                  Instruction = work.Draft.Trim()
                  DoneWhen = TaskWorkspace.completionCondition work.Draft work.DoneWhen
                  LimitSeconds = seconds
                  Mode = work.DraftMode
                  Status = PendingTask
                  Evidence = "" }
        | _ -> Error "Enter a task (up to 1,000 characters) and a 1–600 second limit."

    let private updateBackends action (model: Model) =
        let p = model.Policy

        let catalog entries selected =
            let policy =
                { p with
                    Backends = entries
                    Endpoint = selected
                    BackendError = None
                    BackendDraft = None }

            if p.Endpoint = selected then
                { model with Policy = policy }, [ SaveTaskWorkspace ]
            else
                let stage =
                    if p.Stage = PolicyDisconnected then
                        PolicyDisconnected
                    else
                        PolicyIdle

                { model with
                    Policy =
                        { policy with
                            Stage = stage
                            SceneClear = false
                            Message = "Policy backend changed." }
                    Workspace =
                        { model.Workspace with
                            MotionReady = CheckingService
                            Preview = None
                            PreviewPlaying = false
                            PreviewCompleted = false
                            Visualization = NoVisualization } },
                [ CancelTaskRequests; SaveTaskWorkspace; ProbeTaskMotion selected ]

        let draft value =
            { model with
                Policy =
                    { p with
                        BackendDraft = value
                        BackendError = None } },
            []

        if not (PolicyBackendSelection.canChange model) then
            model, []
        else
            match action with
            | SelectBackend url when p.Backends |> List.exists (fun item -> item.Url = url) -> catalog p.Backends url
            | BeginBackendEdit existing ->
                if existing then
                    p.Backends
                    |> List.tryFind (fun e -> e.Url = p.Endpoint)
                    |> Option.map (fun e -> { Original = Some e.Url; Entry = e })
                    |> draft
                else
                    draft (
                        Some
                            { Original = None
                              Entry = { Name = ""; Url = "" } }
                    )
            | ChangeBackendName name ->
                draft (
                    p.BackendDraft
                    |> Option.map (fun d ->
                        { d with
                            Entry = { d.Entry with Name = name } })
                )
            | ChangeBackendUrl url ->
                draft (
                    p.BackendDraft
                    |> Option.map (fun d ->
                        { d with
                            Entry = { d.Entry with Url = url } })
                )
            | CancelBackendEdit -> draft None
            | SaveBackend ->
                match p.BackendDraft with
                | None -> model, []
                | Some d ->
                    match PolicyEndpoint.validate p.Backends d.Original d.Entry with
                    | Error why ->
                        { model with
                            Policy = { p with BackendError = Some why } },
                        []
                    | Ok entry ->
                        let entries =
                            match d.Original with
                            | None -> p.Backends @ [ entry ]
                            | Some old ->
                                p.Backends
                                |> List.map (fun existing -> if existing.Url = old then entry else existing)

                        catalog entries entry.Url
            | RemoveBackend ->
                match p.Backends |> List.filter (fun entry -> entry.Url <> p.Endpoint) with
                | first :: _ as rest -> catalog rest first.Url
                | [] -> model, []
            | SelectBackend _ -> model, []

    let rec update message (model: Model) =
        let work = model.Workspace

        match message with
        | PolicyBackends action -> updateBackends action model
        | Preparation action -> PreparationState.update action model
        | (StartTaskFlow | StartSingleTask _ | PreviewContinuousTask _ | VisualizeTask _ | PreviewTrainingReadyPose | ResumeTask | ExecuteTaskPreview | ReturnToStart) when
            Preparation.blocksTasks work.Preparation
            ->
            { model with
                Workspace =
                    { work with
                        Notice = "Complete or cancel arm preparation before task inference or execution." } },
            []
        | SelectWorkspacePage page ->
            { model with
                Workspace = { work with Page = page }
                PosePanel = { model.PosePanel with IsOpen = false } },
            []
        | PreviewTrainingReadyPose when not (active model) && work.Run.IsNone ->
            let generation =
                model.Arms.Telemetry
                |> Option.map _.Generation
                |> Option.defaultValue Guid.Empty

            { model with
                Workspace =
                    { work with
                        Visualization = VisualizationReady(TrainingReadyPose.visualization generation)
                        Preview = None
                        ActionChunk = None
                        PreviewPosition = 0.
                        PreviewPlaying = false
                        PreviewCompleted = false
                        ShowVisualization = true
                        ShowSimulation = true
                        Notice =
                            "Training ready target · recorded episode 0, frame 352. Static illustration; use Plan training ready pose for a checked motion plan. Table clearance and camera visibility need checking on this setup." } },
            [ CancelTaskRequests
              SaveTaskWorkspace
              if TaskWorkspace.visualizationRequest work.Visualization |> Option.isSome then
                  SendTaskCommand(Guid.Empty, "task_visualize_cancel", "{}") ]
        | WorkspaceWidthChanged compact ->
            { model with
                Workspace =
                    { work with
                        Compact = compact
                        PreviewPlaying = work.PreviewPlaying && (not compact || work.ShowSimulation) } },
            []
        | ShowSimulationChanged show ->
            { model with
                Workspace =
                    { work with
                        ShowSimulation = show
                        PreviewPlaying = work.PreviewPlaying && (not work.Compact || show) } },
            []
        | ShowVisualizationChanged show ->
            save
                { work with
                    ShowVisualization = show
                    PreviewPlaying = work.PreviewPlaying && show }
                model
        | ShowRawActionsChanged show -> save { work with ShowRawActions = show } model
        | TaskDraftChanged value -> save { work with Draft = value } model
        | TaskConditionChanged value -> save { work with DoneWhen = value } model
        | TaskLimitChanged value -> save { work with LimitText = value } model
        | TipHeightEnabledChanged enabled when work.Run.IsNone ->
            { model with
                Workspace =
                    { work with
                        TipHeightEnabled = enabled
                        Visualization = NoVisualization
                        Preview = None
                        PreviewPlaying = false
                        PreviewCompleted = false } },
            [ SaveTaskWorkspace ]
        | TipHeightEnabledChanged _ -> model, []
        | TaskTableModeChanged mode when work.Run.IsNone && mode <> work.TableMode ->
            { model with
                ClearWorkspace = false
                Workspace =
                    { work with
                        TableMode = mode
                        Preview = None
                        PreviewPlaying = false
                        PreviewCompleted = false
                        Notice =
                            if mode = ModelLed then
                                "Model-led tasks: no manual table collision check. Confirm supervision in Setup before preparing or starting."
                            else
                                "Tasks will check the measured table geometry." } },
            [ SaveTaskWorkspace ]
        | TaskTableModeChanged _ -> model, []
        | TaskMotionChecked(endpoint, result) when endpoint = model.Policy.Endpoint ->
            { model with
                Workspace = { work with MotionReady = result } },
            []
        | TaskMotionChecked _ -> model, []
        | TaskCardModeChanged(id, mode) when work.Run.IsNone ->
            save
                { work with
                    DraftMode = mode
                    Cards =
                        work.Cards
                        |> List.map (fun card -> if card.Id = id then { card with Mode = mode } else card) }
                model
        | TaskCardModeChanged _ -> model, []
        | TaskModeChanged value -> save { work with DraftMode = value } model
        | AddTask ->
            match cardFromForm work with
            | Ok card when work.Cards.Length < 200 ->
                save
                    { work with
                        Cards = work.Cards @ [ card ]
                        Draft = ""
                        DoneWhen = ""
                        Notice = "Task queued. Sending a prompt does not start motion." }
                    model
            | _ ->
                { model with
                    Workspace =
                        { work with
                            Notice = "Enter a task (up to 1,000 characters) and a 1–600 second limit." } },
                []
        | RemoveTask id when
            not (
                work.Run
                |> Option.exists (fun r -> r.TaskId = id || List.contains id r.Remaining)
            )
            ->
            save
                { work with
                    Cards = work.Cards |> List.filter (fun c -> c.Id <> id)
                    ActionChunk = work.ActionChunk |> Option.filter (fun chunk -> chunk.TaskId <> id) }
                model
        | MoveTask(id, direction) when not (active model) ->
            let cards = work.Cards |> List.toArray

            match cards |> Array.tryFindIndex (fun c -> c.Id = id) with
            | Some index when index + direction >= 0 && index + direction < cards.Length && abs direction = 1 ->
                let other = cards[index + direction]
                cards[index + direction] <- cards[index]
                cards[index] <- other
                save { work with Cards = Array.toList cards } model
            | _ -> model, []
        | EditTask id when not (active model) ->
            match work.Cards |> List.tryFind (fun c -> c.Id = id) with
            | Some card ->
                save
                    { work with
                        Draft = card.Instruction
                        DoneWhen =
                            (if card.DoneWhen = card.Instruction then
                                 ""
                             else
                                 card.DoneWhen)
                        LimitText = string card.LimitSeconds
                        DraftMode = card.Mode
                        Visualization = NoVisualization
                        Preview = None
                        ActionChunk = None
                        Cards = work.Cards |> List.filter (fun c -> c.Id <> id)
                        Run = None
                        Status = WorkspaceIdle }
                    model
            | None -> model, []
        | StartTaskFlow when not (active model) ->
            beginTask false (work.Cards |> List.filter (fun c -> c.Status = PendingTask) |> List.map _.Id) model
        | VisualizeTask _ when work.TipHeightEnabled && not work.TipHeightSupported ->
            visualizationFailure "Reconnect the matching adapter for scene height clearance support." model
        | VisualizeTask _ when (TaskWorkspace.minimumTipHeight work model.Policy |> Result.isError) ->
            visualizationFailure "Enter a valid tabletop estimate in Setup before Preview." model
        | VisualizeTask _ when TaskTableMode.workspace work.TableMode model.Policy |> Result.isError ->
            visualizationFailure "Enter valid measured table geometry in Setup before Preview." model
        | VisualizeTask id when not (active model) && work.Run.IsNone ->
            match work.Cards |> List.tryFind (fun card -> card.Id = id), model.Arms.Telemetry, model.Runtime.Robot with
            | Some card, Some arms, Some robot when
                model.Session.Stage = Ready
                && arms.Fault.IsNone
                && (arms.Phase = ReadOnlyArms
                    || arms.Phase = HoldingArms
                    || arms.Phase = ReadyArmPlan)
                && Stopwatch.GetElapsedTime(arms.CapturedAt).TotalMilliseconds < 500.
                && (not robot.Enabled || robot.Parked)
                && not robot.Armed
                && robot.Fault.IsNone
                && JellyMotion.isZero robot.Requested
                ->
                let request =
                    { Id = Guid.NewGuid()
                      TaskId = id
                      Generation = arms.Generation
                      Epoch = arms.Epoch
                      ModelId = arms.ModelId
                      Instruction = TaskWorkspace.motionPrompt card
                      Endpoint = model.Policy.Endpoint
                      MinimumTipHeight = TaskWorkspace.minimumTipHeight work model.Policy |> Result.defaultValue None
                      TableMode = work.TableMode
                      Table = TaskTableMode.workspace work.TableMode model.Policy |> Result.defaultValue None
                      Strategy = work.CartesianStrategy
                      Started = now () }

                let updated =
                    visualization (CapturingVisualization request) "Capturing views for visualization only…" model

                { updated with
                    Workspace =
                        { updated.Workspace with
                            Status = WorkspaceIdle
                            Preview = None
                            ActionChunk = None
                            PreviewPlaying = false
                            PreviewCompleted = false } },
                [ CancelTaskRequests; CaptureVisualization request.Id ]
            | _ -> visualizationFailure (visualizationUnavailable model) model
        | VisualizationCaptured(id, result) ->
            match work.Visualization with
            | CapturingVisualization request when request.Id = id && visualizationCurrent request model ->
                match result with
                | Error error -> visualizationFailure error model
                | Ok cameras ->
                    use metadata = JsonDocument.Parse(PolicyClient.cameraMetadata cameras)

                    visualization (ObservingVisualization(request, cameras)) "Reading the captured arm pose…" model,
                    [ command
                          request.Id
                          "task_visualize_observe"
                          {| request_id = string id
                             cameras = metadata.RootElement.Clone()
                             solved_joint_version = 1
                             solved_joint_limits = solvedJointLimits model
                             task_guard_limits = model.Workspace.CycleGuards
                             endpoint_position_tolerance_mm = model.Workspace.EndpointPositionMm
                             preview_strategy =
                              (if request.Strategy = ObserveMoveHold then
                                   "observe_move_hold_v1"
                               else
                                   "streaming")
                             minimum_tip_height = request.MinimumTipHeight
                             table_mode = TaskTableMode.wire request.TableMode
                             workspace = request.Table |> Option.map tableJson
                             tip_height_version = Axol.Motion.SurfacePolicy.Version
                             gripper_surface_margin = Axol.Motion.SurfacePolicy.Margin
                             gripper_surface_geometry = Axol.Motion.SurfacePolicy.GeometryId |} ]
            | _ -> model, []
        | SolvedVisualizationPredicted(id, prediction, chunk) ->
            let updated, effects =
                update (VersionedVisualizationPredicted(id, Ok prediction)) model

            match updated.Workspace.Visualization with
            | RenderingVisualization request when request.Id = id && not effects.IsEmpty ->
                updated,
                [ command
                      id
                      "task_visualize_predict"
                      {| request_id = id
                         observation_id = chunk.GetProperty("observation_id").GetGuid()
                         solved_chunk = chunk |} ]
            | _ -> updated, effects
        | VersionedVisualizationPredicted(id, result) ->
            match work.Visualization with
            | PredictingVisualization(request, observation) when request.Id = id && visualizationCurrent request model ->
                match result with
                | Error error -> visualizationFailure ("Motion inference failed. " + error) model
                | Ok prediction ->
                    let changed =
                        { model with
                            Workspace =
                                { work with
                                    MotionReady =
                                        if
                                            prediction.Cartesian.IsSome
                                            && work.MotionReady <> ServiceSingleChunk
                                            && work.MotionReady <> ServiceCartesianContinuous
                                        then
                                            ServicePreviewOnly
                                                "Cartesian model · Preview only. Task execution is not yet integrated. Use Preview and Play / replay; Start is unavailable."
                                        else
                                            work.MotionReady
                                    ActionChunk =
                                        Some
                                            { RequestId = request.Id
                                              ObservationId = observation
                                              TaskId = request.TaskId
                                              Generation = request.Generation
                                              InputState = prediction.InputState
                                              Actions = prediction.Actions
                                              GrippersMeasured = None } } }

                    visualization (RenderingVisualization request) "Building read-only motion preview…" changed,
                    [ command
                          request.Id
                          "task_visualize_predict"
                          {| request_id = string id
                             observation_id = string observation
                             actions = prediction.Actions
                             cartesian = prediction.Cartesian |} ]
            | _ -> model, []
        | VisualizationPredicted(id, result) ->
            match work.Visualization with
            | PredictingVisualization(request, observation) when request.Id = id && visualizationCurrent request model ->
                match result with
                | Error error ->
                    visualizationFailure
                        ("Motion inference failed. Check the fine-tuned model in Setup. " + error)
                        model
                | Ok(state, actions) ->
                    let changed =
                        { model with
                            Workspace =
                                { work with
                                    ActionChunk =
                                        Some
                                            { RequestId = request.Id
                                              ObservationId = observation
                                              TaskId = request.TaskId
                                              Generation = request.Generation
                                              InputState = state
                                              Actions = actions
                                              GrippersMeasured = None } } }

                    visualization (RenderingVisualization request) "Building display-only geometry…" changed,
                    [ command
                          request.Id
                          "task_visualize_predict"
                          {| request_id = string id
                             observation_id = string observation
                             actions = actions |} ]
            | _ -> model, []
        | StartPreparedTask id -> beginTask false [ id ] model
        | StartSingleTask id when not (active model) && work.Cards |> List.exists (fun c -> c.Id = id) ->
            beginTask false [ id ] model
        | PreviewContinuousTask id when
            not (active model)
            && work.Cards |> List.exists (fun c -> c.Id = id && c.Mode = ContinuousTask)
            ->
            beginTask true [ id ] model
        | ResumeTask when work.Status = WorkspacePaused ->
            match work.Run with
            | Some run -> beginTask false (run.TaskId :: run.Remaining) model
            | None -> model, []
        | FreezeRobot -> freeze None model
        | ReturnToStart when canReturn model -> freeze (selectedStart model) model
        | ReturnToStart ->
            { model with
                Workspace =
                    { work with
                        Notice = "Choose a compatible saved start pose, enable arms and enter measured table geometry." } },
            []
        | ChooseStartPose(id, simulation) when not (active model) ->
            save
                { work with
                    StartPose = id
                    StartPoseSimulation = Some simulation }
                model
        | TaskCompletionModeChanged mode when work.Run.IsNone -> save { work with CompletionMode = mode } model
        | TaskCompletionModeChanged _ -> model, []
        | CycleGuardChanged(key, value) when
            work.Run.IsNone
            && (CycleGuardSettings.controls
                |> List.exists (fun (name, _, choices, _) -> name = key && List.contains value choices))
            ->
            save
                { work with
                    CycleGuards = Map.add key value work.CycleGuards }
                model
        | CycleGuardChanged _ -> model, []
        | EndpointPositionChanged mm when work.Run.IsNone && (mm = 3 || mm = 4) ->
            save { work with EndpointPositionMm = mm } model
        | EndpointPositionChanged _ -> model, []
        | TaskProgressGuardsChanged guards when work.Run.IsNone -> save { work with ProgressGuards = guards } model
        | TaskProgressGuardsChanged _ -> model, []
        | TaskStrategyChanged strategy when work.Run.IsNone ->
            save
                { work with
                    CartesianStrategy = strategy }
                model
        | TaskStrategyChanged _
        | CycleEvidenceWritten(Ok()) -> model, []
        | CycleEvidenceWritten(Error error) ->
            { model with
                Workspace =
                    { work with
                        CycleReport = "Cycle recording failed: " + error } },
            []
        | DiagnosticVerbosityChanged level when level <> work.DiagnosticVerbosity ->
            save
                { work with
                    DiagnosticVerbosity = level }
                model
        | DiagnosticVerbosityChanged _ -> model, []
        | VerifierUrlChanged value when not (active model) ->
            save
                { work with
                    VerifierUrl = value
                    VerifierReady = NotChecked }
                model
        | VerifierModelChanged value when not (active model) ->
            save
                { work with
                    VerifierModel = value
                    VerifierReady = NotChecked }
                model
        | CheckTaskServices when not (active model) && work.CompletionMode = StopOrTimeLimit ->
            { model with
                Workspace =
                    { work with
                        MotionReady = CheckingService } },
            [ ProbeTaskMotion model.Policy.Endpoint
              command Guid.Empty "task_capabilities" {| probe = true |} ]
        | CheckTaskServices when not (active model) ->
            { model with
                Workspace =
                    { work with
                        MotionReady = CheckingService
                        VerifierReady = CheckingService } },
            [ ProbeTaskServices(model.Policy.Endpoint, work.VerifierUrl, work.VerifierModel)
              command Guid.Empty "task_capabilities" {| probe = true |} ]
        | TaskServicesChecked(motionUrl, visionUrl, visionModel, motion, vision) when
            motionUrl = model.Policy.Endpoint
            && visionUrl = work.VerifierUrl
            && visionModel = work.VerifierModel
            ->
            let readiness =
                function
                | Ok() -> ServiceReady
                | Error e -> ServiceUnavailable e

            { model with
                Workspace =
                    { work with
                        MotionReady = motion
                        VerifierReady =
                            if motion <> ServiceReady && motion <> ServiceCartesianContinuous then
                                NotChecked
                            else
                                readiness (
                                    vision
                                    |> Result.mapError (fun reason ->
                                        "Completion model unavailable at " + visionUrl + ". " + reason)
                                ) } },
            []
        | PauseTask ->
            match work.Run with
            | Some run when active model ->
                updateRun
                    { run with
                        Pipeline = PipelineIdle
                        Verification = NotChecking }
                    model,
                [ CancelTaskRequests; command run.Id "task_pause" {| run_id = string run.Id |} ]
            | _ -> model, []
        | TaskCameraPrepared(runId, request, result) -> captureReady runId request result model
        | TaskCameraCaptured(runId, request, result) ->
            captureReady
                runId
                request
                (result
                 |> Result.map (fun cameras -> cameras, PolicyClient.cameraMetadata cameras))
                model
        | DesktopTaskSubmissionFinished(runId, observationId, Error error) ->
            match work.Run with
            | Some run when active model && run.Id = runId ->
                let model =
                    match run.Pipeline with
                    | SubmittingPrediction id
                    | ValidatingTask id when id = observationId ->
                        ControllerState.recordArmEvent
                            $"Workstation planning for observation {observationId}: {error}"
                            model
                    | _ -> model

                match run.Pipeline with
                | (SubmittingPrediction id | ValidatingTask id) when
                    id = observationId
                    && (run.Stitching
                        || run.Strategy = ObserveMoveHold
                        || error.Contains("Cosmos row 0:"))
                    ->
                    let count =
                        if
                            run.Motion = NoTaskMotion
                            && error.StartsWith("Desktop task ", StringComparison.Ordinal)
                        then
                            run.PlanningRejections + 1
                        else
                            0

                    if count >= rejectionLimit work && work.ProgressGuards.Rejections then
                        fail ($"No movement route accepted after {count} planning attempts. " + error) model
                    else
                        let next =
                            updateRun
                                { run with
                                    PlanningRejections = count
                                    Cycle = CycleBlocked error
                                    Pipeline = RetryPredictionAt(later 1.) }
                                model

                        { next with
                            Workspace =
                                { next.Workspace with
                                    Notice = "Holding · " + error } },
                        []
                | (SubmittingPrediction id | ValidatingTask id) when id = observationId -> fail error model
                | _ -> model, []
            | _ -> model, []
        | DesktopTaskSubmissionFinished(_, _, Ok()) -> model, []
        | CartesianTaskInferenceReady(runId, observationId, seconds, result) ->
            match result with
            | Ok prediction when prediction.Cartesian.IsSome ->
                match work.Run with
                | Some run when
                    run.Id = runId
                    && (run.Strategy = ObserveMoveHold
                        || (run.Mode = ReviewInference && not run.Stitching)
                        || (run.Mode = ContinuousTask
                            && run.Stitching
                            && work.CartesianContinuitySupported
                            && work.MotionReady = ServiceCartesianContinuous))
                    ->
                    let next, effects =
                        update
                            (DesktopTaskInferenceReady(
                                runId,
                                observationId,
                                seconds,
                                Ok(prediction.InputState, prediction.Actions)
                            ))
                            model

                    next,
                    effects
                    |> List.map (function
                        | SubmitDesktopTask(r, o, g, _, latency, elapsed) ->
                            SubmitCartesianTask(r, o, g, prediction, latency, elapsed)
                        | effect -> effect)
                | Some run when run.Id = runId ->
                    fail "Cartesian execution mode was not negotiated with the adapter." model
                | _ -> model, []
            | Ok _ when model.Operator.JetsonNamedPoses ->
                update
                    (DesktopTaskInferenceReady(
                        runId,
                        observationId,
                        seconds,
                        Error "Axol requires a Cartesian tool prediction."
                    ))
                    model
            | _ ->
                update
                    (DesktopTaskInferenceReady(
                        runId,
                        observationId,
                        seconds,
                        result |> Result.map (fun p -> p.InputState, p.Actions)
                    ))
                    model
        | TaskInferenceReady(runId, observationId, seconds, result)
        | DesktopTaskInferenceReady(runId, observationId, seconds, result) ->
            match work.Run with
            | Some run when active model && run.Id = runId ->
                match run.Pipeline with
                | PredictingTask(id, _, _) when id = observationId ->
                    match result with
                    | Error error when run.Stitching ->
                        let updated =
                            updateRun
                                { run with
                                    Pipeline = RetryPredictionAt(later 1.) }
                                model

                        { updated with
                            Workspace =
                                { updated.Workspace with
                                    Notice = "Waiting for fresh prediction: " + error } },
                        []
                    | Error error -> fail error model
                    | Ok(state, actions) ->
                        let model =
                            { model with
                                Workspace =
                                    { work with
                                        Preview = (if run.Stitching then work.Preview else None)
                                        PreviewPlaying = (run.Stitching && work.PreviewPlaying)
                                        PreviewCompleted = (run.Stitching && work.PreviewCompleted)
                                        ActionChunk =
                                            Some
                                                { RequestId = run.Id
                                                  ObservationId = observationId
                                                  TaskId = run.TaskId
                                                  Generation = run.Generation
                                                  InputState = state
                                                  Actions = actions
                                                  GrippersMeasured = Some true } } }

                        let samples = seconds :: run.Latency |> List.truncate 20
                        let budget = max 1. (List.max samples * 1.25 + 1.)

                        updateRun
                            { run with
                                Pipeline =
                                    (if run.Stitching then
                                         SubmittingPrediction id
                                     else
                                         ValidatingTask id)
                                Latency = samples
                                Cycle = CyclePlanning id }
                            model,
                        [ SubmitDesktopTask(run.Id, id, run.Generation, actions, budget, seconds) ]
                | _ -> model, []
            | _ -> model, []
        | TaskVerificationReady(runId, request, stationary, seconds, result) ->
            match work.Run with
            | Some run when
                active model
                && run.Id = runId
                && TaskWorkspace.requiresVerifier run.Mode run.CompletionMode
                && run.Verification = (if stationary then
                                           CheckingStationary request
                                       else
                                           Checking request)
                ->
                match result with
                | Error error -> fail ("Completion check failed: " + error) model
                | Ok evidence ->
                    let changed =
                        { model with
                            Workspace =
                                setCard run.TaskId ActiveTask evidence.Evidence { work with VerifierSeconds = seconds } }

                    match stationary, evidence.Verdict with
                    | true, CompletionCandidate ->
                        let completed =
                            { changed with
                                Workspace = setCard run.TaskId CompleteTask evidence.Evidence changed.Workspace }

                        if run.Remaining.IsEmpty then
                            { completed with
                                Workspace =
                                    { completed.Workspace with
                                        Run = None
                                        Status = WorkspaceIdle
                                        Notice = "Flow complete; holding." } },
                            [ CancelTaskRequests; SaveTaskWorkspace ]
                        else
                            beginTask false run.Remaining completed
                    | false, CompletionCandidate ->
                        updateRun
                            { run with
                                Verification = WaitingForCompletionHold
                                Pipeline = PipelineIdle }
                            changed,
                        [ CancelTaskRequests; command run.Id "task_pause" {| run_id = string run.Id |} ]
                    | false, StillWorking ->
                        updateRun
                            { run with
                                Verification = NotChecking
                                NextCheck = later 5. }
                            changed,
                        []
                    | _ -> fail ("Completion needs attention: " + evidence.Evidence) changed
            | _ -> model, []
        | TaskWireReceived raw -> wire raw model
        | TaskCommandQueued(_, "task_preparation_capabilities", Error error) ->
            let preparation =
                { work.Preparation with
                    Support = SupportUnavailable error }

            { model with
                Workspace = { work with Preparation = preparation } },
            []
        | TaskCommandQueued(runId, operation, Error error) ->
            match TaskWorkspace.visualizationRequest work.Visualization, work.Run with
            | Some request, _ when request.Id = runId -> visualizationFailure error model
            | _, Some run when run.Id = runId && operation <> "task_pulse" -> fail error model
            | _ -> model, []
        | TaskStorageFailed error ->
            { model with
                Workspace =
                    { work with
                        Notice = "History could not be saved: " + error } },
            []
        | PlayTaskPreview when not work.ShowVisualization || (work.Compact && not work.ShowSimulation) -> model, []
        | PlayTaskPreview ->
            match work.Visualization, work.Run, work.Preview with
            | VisualizationReady _, _, _ when not work.PreviewPlaying ->
                { model with
                    Workspace =
                        { work with
                            PreviewPlaying = true
                            PreviewStarted = now ()
                            PreviewPosition = 0.
                            PreviewCompleted = false } },
                []
            | _, Some run, Some plan when not work.PreviewPlaying ->
                let changed =
                    { model with
                        Workspace =
                            { work with
                                PreviewPlaying = true
                                PreviewStarted = now ()
                                PreviewPosition = 0.
                                PreviewCompleted = false } }

                match run.Motion with
                | ReviewingMotion(current, _) when current.Id = plan.Id ->
                    changed,
                    [ command
                          run.Id
                          "task_preview_begin"
                          {| run_id = string run.Id
                             plan_id = string plan.Id
                             digest = plan.Digest |} ]
                | _ -> changed, []
            | _ -> model, []
        | PauseTaskPreviewAt position when Double.IsFinite position ->
            { model with
                Workspace =
                    { work with
                        PreviewPosition = Math.Clamp(position, 0., 1.)
                        PreviewPlaying = false } },
            []
        | ScrubTaskPreview position when
            Double.IsFinite position
            && abs (Math.Clamp(position, 0., 1.) - work.PreviewPosition) > 0.000001
            ->
            { model with
                Workspace =
                    { work with
                        PreviewPosition = Math.Clamp(position, 0., 1.)
                        PreviewPlaying = false
                        PreviewCompleted = false } },
            []
        | SetTaskPreviewSpeed speed when speed = 1. || speed = 0.25 ->
            { model with
                Workspace =
                    { work with
                        PreviewSpeed = speed
                        PreviewPlaying = false
                        PreviewCompleted = false } },
            []
        | ExecuteTaskPreview ->
            match work.Visualization, work.Run with
            | VisualizationReady _, _ -> model, []
            | _, Some run ->
                match run.Motion with
                | ReviewingMotion(plan, true) when work.PreviewCompleted ->
                    updateRun { run with Motion = RunningMotion plan } model,
                    [ command
                          run.Id
                          "task_execute"
                          {| run_id = string run.Id
                             plan_id = string plan.Id
                             digest = plan.Digest |} ]
                | _ -> model, []
            | _ -> model, []
        | WorkspaceDisplayClock timestamp ->
            let model, visualizationEffects =
                match TaskWorkspace.visualizationRequest work.Visualization with
                | Some request when not (visualizationCurrent request model) ->
                    visualizationFailure
                        "Visualization expired or the robot state changed. Request a new preview."
                        model
                | _ -> model, []

            let model =
                if
                    work.MeasuredAt > 0L
                    && Stopwatch.GetElapsedTime(work.MeasuredAt, timestamp).TotalMilliseconds > 500.
                then
                    { model with
                        Workspace =
                            { model.Workspace with
                                MeasuredLinks = [] } }
                else
                    model

            let model, previewEffects =
                match model.Workspace.Visualization, work.Preview, work.Run with
                | VisualizationReady preview, _, _ when
                    work.PreviewPlaying
                    && work.ShowVisualization
                    && (not work.Compact || work.ShowSimulation)
                    ->
                    let position =
                        min
                            1.
                            (Stopwatch.GetElapsedTime(work.PreviewStarted, timestamp).TotalSeconds
                             * work.PreviewSpeed
                             / preview.Duration)

                    { model with
                        Workspace =
                            { model.Workspace with
                                PreviewPosition = position
                                PreviewPlaying = position < 1.
                                PreviewCompleted = false } },
                    []
                | _, Some plan, Some run when
                    work.PreviewPlaying
                    && work.ShowVisualization
                    && (not work.Compact || work.ShowSimulation)
                    ->
                    let position =
                        min
                            1.
                            (Stopwatch.GetElapsedTime(work.PreviewStarted, timestamp).TotalSeconds
                             * work.PreviewSpeed
                             / plan.Duration)

                    let updated =
                        { model with
                            Workspace =
                                { work with
                                    PreviewPosition = position
                                    PreviewPlaying = position < 1.
                                    PreviewCompleted = position >= 1. } }

                    let effects =
                        match run.Motion with
                        | ReviewingMotion(current, _) when position >= 1. && current.Id = plan.Id ->
                            [ command
                                  run.Id
                                  "task_preview_complete"
                                  {| run_id = string run.Id
                                     plan_id = string plan.Id
                                     digest = plan.Digest |} ]
                        | _ -> []

                    updated, effects
                | _ -> model, []

            model, visualizationEffects @ previewEffects
        | ScheduledTaskWake(id, timestamp) when work.Run |> Option.exists (fun run -> run.Id = id) ->
            update (TaskClock timestamp) model
        | ScheduledTaskWake(id, timestamp) ->
            match TaskWorkspace.visualizationRequest work.Visualization with
            | Some request when request.Id = id && timestamp >= TaskDeadlines.visualizationExpiry request ->
                visualizationFailure "Visualization expired. Request a new preview." model
            | _ -> model, []
        | TaskClock timestamp ->
            match work.Run, TaskDeadlines.pending work |> List.tryFind (fun (at, _) -> timestamp >= at) with
            | Some run, Some(_, TaskLimit) ->
                let reason =
                    match run.Pipeline with
                    | RetryTaskObservationAt(_, reason) ->
                        "Task time limit reached while waiting for fresh observations: " + reason
                    | _ -> "Task time limit reached; inspect the result."

                fail reason model
            | Some run, Some(_, ObservationRetry) -> observe run model
            | Some run, Some(_, CompletionCheck) -> verify false run model
            | _ -> model, []
        | _ -> model, []

    let observeLegacy message (before: Model) (model: Model) =
        let model =
            { model with
                Workspace =
                    { model.Workspace with
                        ActionChunk =
                            model.Workspace.ActionChunk
                            |> Option.filter (fun chunk ->
                                model.Workspace.Cards |> List.exists (fun card -> card.Id = chunk.TaskId)
                                && (model.Arms.Telemetry
                                    |> Option.exists (fun arms -> arms.Generation = chunk.Generation))) } }

        let model =
            match message with
            | Disconnect
            | SelectRobotMode _
            | ControlStopObserved WindowClosing
            | SessionChanged(Disconnected _) ->
                { model with
                    Workspace =
                        { model.Workspace with
                            Visualization = NoVisualization
                            ActionChunk = None
                            PreviewPlaying = false } }
            | _ -> model

        let needsConnectionSetup =
            match message with
            | Connect -> model.Session.Stage = Offline && model.Error.IsSome
            | ConnectRequestFinished(mode, Error _) ->
                mode = model.Mode
                && before.Session.Stage = Starting
                && model.Session.Stage = Offline
            | SessionChanged(Disconnected feedback) -> feedback.Error.IsSome || feedback.HostKey.IsSome
            | _ -> false

        let model =
            if needsConnectionSetup then
                { model with
                    SettingsOpen = true
                    Workspace =
                        { model.Workspace with
                            Page = SetupPage } }
            else
                model

        match message with
        | PolicyDataReceived raw ->
            use doc = JsonDocument.Parse raw
            let kind = text "kind" doc.RootElement

            if kind = "task_preparation" then
                PreparationState.feedback raw model
            elif kind.StartsWith("task_", StringComparison.Ordinal) then
                update (TaskWireReceived raw) model
            else
                model, []
        | Stop
        | ControlStopObserved KeyboardStop -> freeze None model
        | Disconnect
        | SelectRobotMode _
        | ControlStopObserved WindowClosing ->
            if model.Workspace.Run.IsSome then
                fail "Run interrupted; reconnect never resumes motion." model
            else
                { model with
                    Workspace =
                        { model.Workspace with
                            Preview = None
                            Status =
                                if model.Workspace.Status = WorkspaceIdle then
                                    WorkspaceIdle
                                else
                                    HoldUnconfirmed
                            RobotReady = false
                            TipHeightSupported = false
                            ModelLedSupported = false
                            MeasuredLinks = [] } },
                [ CancelTaskRequests ]
        | PolicyTableHeightChanged _
        | PolicyTableFootprintChanged _ when model.Workspace.Run.IsSome ->
            let stopped, effects =
                fail "Workspace height or geometry changed; Start a new task." model

            stopped, effects @ [ SaveTaskWorkspace ]
        | PolicyTableHeightChanged _
        | PolicyTableFootprintChanged _ ->
            { model with
                Workspace =
                    { model.Workspace with
                        Preview = None
                        Visualization = NoVisualization
                        PreviewPlaying = false
                        PreviewCompleted = false } },
            [ CancelTaskRequests; SaveTaskWorkspace ]
        | VideoChanged(VideoFailed _)
        | VideoChanged VideoStopped when model.Workspace.Run.IsSome -> fail "Camera connection lost." model
        | SessionChanged session when session.Stage = Ready && model.Workspace.Status = WorkspaceIdle ->
            { model with
                Workspace =
                    { model.Workspace with
                        Notice = "Connected. Prepare the robot and check the local models before starting a task." } },
            []
        | SessionChanged session when session.Stage <> Ready ->
            if model.Workspace.Run.IsSome then
                fail "Robot connection lost; hold unconfirmed." model
            else
                { model with
                    Workspace =
                        { model.Workspace with
                            Status =
                                if model.Workspace.Status = WorkspaceIdle then
                                    WorkspaceIdle
                                else
                                    HoldUnconfirmed
                            RobotReady = false
                            TipHeightSupported = false
                            ModelLedSupported = false
                            MeasuredLinks = []
                            Notice =
                                if model.Workspace.Status = WorkspaceIdle then
                                    session.Progress
                                else
                                    "Hold unconfirmed; robot connection unavailable." } },
                []
        | ArmsChanged _
        | ControlsSampled _
        | ArmStatusReported _ ->
            match model.Workspace.Status, model.Arms.Telemetry with
            | _, Some arms when
                (before.Arms.Telemetry
                 |> Option.forall (fun previous -> previous.Generation <> arms.Generation))
                ->
                { model with
                    Operator = OperatorStateDefaults.empty
                    Workspace =
                        { model.Workspace with
                            RobotReady = false
                            TipHeightSupported = false } },
                [ command Guid.Empty "task_capabilities" {| probe = true |} ]
            | FreezeRequested(generation, epoch), Some arms when
                generation = Some arms.Generation
                && arms.Epoch > epoch
                && arms.Phase = HoldingArms
                && (model.Runtime.Robot
                    |> Option.exists (fun telemetry -> telemetry.Parked && JellyMotion.isZero telemetry.Requested))
                ->
                { model with
                    Workspace =
                        { model.Workspace with
                            Status = WorkspaceFrozen
                            Notice = "Holding confirmed." } },
                []
            | FreezeForReturn(pose, generation, epoch), Some arms when
                generation = arms.Generation && arms.Epoch > epoch && JointControl.canPlan arms
                ->
                beginReturn pose model
            | (FreezeRequested _ | FreezeForReturn _ | WorkspaceFrozen), None ->
                { model with
                    Workspace =
                        { model.Workspace with
                            Status = HoldUnconfirmed
                            Notice = "Hold unconfirmed; robot connection unavailable." } },
                []
            | _, Some arms when
                model.Workspace.Run
                |> Option.exists (fun run -> run.Generation <> arms.Generation || arms.Fault.IsSome)
                ->
                fail "Task interrupted by changed robot identity or an arm fault." model
            | _, None when model.Workspace.Run.IsSome -> fail "Arm connection lost; hold unconfirmed." model
            | _ -> model, []
        | _ -> model, []

module TaskEffects =
    let update
        (storage: string)
        (services: TaskServices)
        (runtime: ControllerRuntime)
        (arms: ArmRuntime)
        (video: VideoRuntime)
        (legacy: Msg -> Model -> Model * Cmd<Msg>)
        message
        model
        =
        let updated, legacyCommands =
            match message with
            | Work _
            | Operator _ -> model, Cmd.none
            | _ -> legacy message model

        let next, effects =
            match message with
            | Operator(StartOperatorDraft | PreviewOperatorDraft) when updated.Workspace.Run.IsSome -> updated, []
            | Operator StartOperatorDraft
            | Operator PreviewOperatorDraft ->
                let work = updated.Workspace

                match TaskState.cardFromForm work with
                | Error reason ->
                    { updated with
                        Workspace = { work with Notice = reason } },
                    []
                | Ok requested ->
                    let current =
                        work.Cards
                        |> List.tryFind (fun card ->
                            Some card.Id = work.FormTaskId
                            && card.Instruction = requested.Instruction
                            && card.DoneWhen = requested.DoneWhen
                            && card.Mode = requested.Mode
                            && card.LimitSeconds = requested.LimitSeconds
                            && card.Status <> CompleteTask)
                        |> Option.defaultValue requested

                    let history =
                        work.Cards |> List.filter (fun card -> Some card.Id <> work.FormTaskId)

                    let prepared =
                        { updated with
                            Workspace =
                                { work with
                                    FormTaskId = Some current.Id
                                    Cards = history @ [ current ] } }

                    if message = Operator PreviewOperatorDraft then
                        TaskState.update (VisualizeTask current.Id) prepared
                    else
                        OperatorControls.update (RequestOperator(StartOperatorTask current.Id)) prepared
            | Operator action -> OperatorControls.update action updated
            | Work(TaskCommandQueued(id, kind, Error reason)) when
                kind.StartsWith("task_operator_", StringComparison.Ordinal)
                ->
                OperatorControls.update (OperatorTransportFailed(id, reason)) updated
            | Work StartTaskFlow ->
                match
                    updated.Workspace.Cards
                    |> List.tryFind (fun c -> c.Status = PendingTask || c.Status = PausedTask)
                with
                | Some card -> OperatorControls.update (RequestOperator(StartOperatorTask card.Id)) updated
                | None -> updated, []
            | Work(StartSingleTask id) -> OperatorControls.update (RequestOperator(StartOperatorTask id)) updated
            | PolicyDataReceived raw when raw.Contains("\"task_operator\"", StringComparison.Ordinal) ->
                OperatorControls.update (OperatorWire raw) updated
            | Work action -> TaskState.update action updated
            | _ -> TaskState.observeLegacy message model updated

        let operatorMessage =
            match message with
            | Work(PolicyBackends _) when next.Policy.Endpoint <> model.Policy.Endpoint ->
                PolicyEndpointChanged next.Policy.Endpoint
            | _ -> message

        let next, operatorEffects = OperatorControls.synchronize operatorMessage next
        let next, preparationEffects = PreparationState.synchronize next
        // Recheck joint-step bindings after operator/workspace transitions too.
        let nudgeMessage =
            match message with
            | Work FreezeRobot
            | Operator PrepareJointControls
            | Operator(PrepareSingleArmJoints _)
            | Operator(RequestOperator _) -> CancelJointNudge
            | _ -> SynchronizeJointNudge

        let next, nudgeCommands = legacy nudgeMessage next

        let next, supportEffects =
            if next.Operator.Supported then
                next, []
            else
                PreparationState.synchronizeSupport next

        let effects = effects @ operatorEffects @ preparationEffects @ supportEffects

        let perform =
            function
            | DispatchWorkspace action -> Cmd.ofMsg (Work action)
            | ParkForOperator token ->
                Cmd.OfTask.perform arms.ParkForOperatorAsync runtime (fun result ->
                    Operator(OperatorParked(token, result)))
            | PrepareLiftBase binding ->
                Cmd.ofMsg (Operator(OperatorBasePrepared(binding.Token, runtime.PrepareLift binding)))
            | PrepareOperatorBase binding ->
                Cmd.ofMsg (Operator(OperatorBasePrepared(binding.Token, runtime.PrepareOperator binding)))
            | PreparePositioningBase binding ->
                Cmd.ofMsg (Work(Preparation(PreparationTransportFinished(runtime.PreparePositioning binding))))
            | ArmPositioningBase binding ->
                Cmd.ofMsg (Work(Preparation(PreparationTransportFinished(runtime.ArmPositioning binding))))
            | ParkPositioningBase ->
                Cmd.OfTask.perform runtime.ParkPositioningAsync () (fun result ->
                    Work(Preparation(PositioningParked result)))
            | StopPositioningBase ->
                runtime.Stop()
                Cmd.none
            | FreezeTaskTransports ->
                runtime.Stop()
                arms.Stop()
                Cmd.none
            | CancelTaskRequests ->
                services.Cancel()
                Cmd.none
            | SaveTaskWorkspace ->
                try
                    TaskWorkspaceStore.saveTo storage next.Workspace next.Policy
                    Cmd.none
                with error ->
                    Cmd.ofMsg (Work(TaskStorageFailed error.Message))
            | SendTaskCommand(id, kind, payload) ->
                Cmd.OfAsync.perform arms.TrySubmitAsync (TaskCommand(kind, payload)) (fun result ->
                    Work(TaskCommandQueued(id, kind, result)))
            | CaptureTaskObservation(run, request) ->
                Cmd.OfTask.perform
                    (fun () ->
                        task {
                            let! captured = services.Capture(run, video.PolicyAccess, next.Simulation)

                            return!
                                System.Threading.Tasks.Task.Run(fun () ->
                                    captured
                                    |> Result.map (fun cameras -> cameras, PolicyClient.cameraMetadata cameras))
                        })
                    ()
                    (fun result -> Work(TaskCameraPrepared(run, request, result)))
            | CaptureVisualization id ->
                Cmd.OfTask.perform
                    (fun () -> services.Capture(id, video.PolicyAccess, next.Simulation))
                    ()
                    (fun result -> Work(VisualizationCaptured(id, result)))
            | InferVisualization(id, endpoint, instruction, observation, cameras) ->
                Cmd.OfTask.perform
                    (fun () ->
                        task {
                            let observedAt = System.Diagnostics.Stopwatch.GetTimestamp()
                            let! result = services.PredictPreview(id, endpoint, instruction, observation, cameras)

                            match result with
                            | Ok p when p.Cartesian.IsSome ->
                                try
                                    let! chunk =
                                        System.Threading.Tasks.Task.Run(fun () ->
                                            services.SolvedPreview(id, observation, p.Cartesian.Value, observedAt))

                                    return SolvedVisualizationPredicted(id, p, chunk)
                                with e ->
                                    return VersionedVisualizationPredicted(id, Error e.Message)
                            | _ -> return VersionedVisualizationPredicted(id, result)
                        })
                    ()
                    Work
            | InferTask(run, observation, endpoint, instruction, state, cameras) ->
                use observed = JsonDocument.Parse state

                let desktop =
                    match observed.RootElement.TryGetProperty("desktop_plan_version") with
                    | true, value -> value.GetInt32() = 1
                    | _ -> false

                Cmd.OfTask.perform
                    (fun () -> services.Predict(run, endpoint, instruction, state, cameras))
                    ()
                    (fun (seconds, result) ->
                        if desktop then
                            Work(CartesianTaskInferenceReady(run, observation, seconds, result))
                        else
                            Work(
                                TaskInferenceReady(
                                    run,
                                    observation,
                                    seconds,
                                    Error "Reconnect for workstation trajectory clearance."
                                )
                            ))
            | RecordCycleReceipt raw ->
                Cmd.OfTask.either CycleRecording.receipt raw (fun () -> Work(CycleEvidenceWritten(Ok()))) (fun error ->
                    Work(CycleEvidenceWritten(Error error.Message)))
            | SubmitDesktopTask(run, observation, generation, actions, latency, inferenceSeconds) ->
                Cmd.OfTask.perform
                    (fun () ->
                        services.PlanTask(
                            run,
                            observation,
                            generation,
                            next.Simulation,
                            arms.TaskAccessAsync,
                            actions,
                            None,
                            latency,
                            inferenceSeconds
                        ))
                    ()
                    (fun result -> Work(DesktopTaskSubmissionFinished(run, observation, result)))
            | SubmitCartesianTask(run, observation, generation, prediction, latency, inferenceSeconds) ->
                Cmd.OfTask.perform
                    (fun () ->
                        services.PlanTask(
                            run,
                            observation,
                            generation,
                            next.Simulation,
                            arms.TaskAccessAsync,
                            prediction.Actions,
                            prediction.Cartesian,
                            latency,
                            inferenceSeconds
                        ))
                    ()
                    (fun result -> Work(DesktopTaskSubmissionFinished(run, observation, result)))
            | VerifyTask(run, request, stationary, endpoint, name, condition) ->
                Cmd.OfTask.perform
                    (fun () -> services.Verify(run, video.PolicyAccess, next.Simulation, endpoint, name, condition))
                    ()
                    (fun (seconds, result) -> Work(TaskVerificationReady(run, request, stationary, seconds, result)))
            | ProbeTaskMotion endpoint ->
                Cmd.OfTask.perform services.ProbeMotion endpoint (fun result ->
                    Work(TaskMotionChecked(endpoint, result)))
            | ProbeOperatorModels(request, motion, vision, name, needsVerifier) ->
                Cmd.OfTask.perform
                    (fun () ->
                        task {
                            if needsVerifier then
                                return! services.Probe(motion, vision, name)
                            else
                                let! result = services.ProbeMotion motion
                                return result, Ok()
                        })
                    ()
                    (fun (motionResult, visionResult) ->
                        Operator(OperatorModelsChecked(request, motion, vision, name, motionResult, visionResult)))
            | ProbeTaskServices(motion, vision, name) ->
                Cmd.OfTask.perform (fun () -> services.Probe(motion, vision, name)) () (fun (a, b) ->
                    Work(TaskServicesChecked(motion, vision, name, a, b)))

        next, Cmd.batch (legacyCommands :: nudgeCommands :: (effects |> List.map perform))
