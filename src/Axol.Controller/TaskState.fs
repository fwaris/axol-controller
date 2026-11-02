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
        && not (Preparation.blocksTasks model.Workspace.Preparation)
        && (model.Workspace.Cards
            |> List.exists (fun card -> card.Id = request.TaskId && card.Instruction = request.Instruction))
        && (model.Arms.Telemetry
            |> Option.exists (fun arms ->
                arms.Generation = request.Generation
                && arms.ModelId = request.ModelId
                && arms.Epoch = request.Epoch))

    let private visualizationUnavailable (model: Model) =
        match model.Arms with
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

    let private freshRun id generation taskId remaining mode tableMode returning name =
        { Id = id
          Generation = generation
          TaskId = taskId
          Remaining = remaining
          Mode = mode
          TableMode = tableMode
          Started = now ()
          Pipeline = PipelineIdle
          Motion = NoTaskMotion
          Verification = NotChecking
          NextCheck = later 5.
          Latency = []
          Returning = returning
          ReturnName = name
          Accepted = false }

    let private beginTask previewFirst ids (model: Model) =
        match ids, model.Arms.Telemetry, TaskTableMode.workspace model.Workspace.TableMode model.Policy with
        | _ :: _, _, _ when model.Workspace.TableMode = ModelLed && not model.Workspace.ModelLedSupported ->
            fail "Model-led tasks require the matching updated robot adapter. Reconnect before starting." model
        | id :: remaining, Some arms, Ok measured when
            model.Session.Stage = Ready
            && JointControl.canPlan arms
            && model.ClearWorkspace
            && model.Workspace.RobotReady
            && model.Workspace.MotionReady = ServiceReady
            && model.Workspace.VerifierReady = ServiceReady
            ->
            let card = model.Workspace.Cards |> List.find (fun c -> c.Id = id)

            let run =
                freshRun (Guid.NewGuid()) arms.Generation id remaining card.Mode model.Workspace.TableMode false ""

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
                     task = card.Instruction
                     max_seconds = card.LimitSeconds
                     table_mode = TaskTableMode.wire run.TableMode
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
            { model with
                Workspace =
                    { model.Workspace with
                        Notice = "Capturing fresh views for the next inference." } }

        let id = Guid.NewGuid()
        updateRun { run with Pipeline = CapturingTask id } model, [ CaptureTaskObservation(run.Id, id) ]

    let private beginReturn (pose: SavedArmPose) (model: Model) =
        match model.Arms.Telemetry, table model with
        | Some arms, Ok measured when canReturn model && JointControl.canPlan arms ->
            let run =
                freshRun (Guid.NewGuid()) arms.Generation Guid.Empty [] ContinuousTask MeasuredTable true pose.Name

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
        [ VerifyTask(run.Id, id, stationary, model.Workspace.VerifierUrl, model.Workspace.VerifierModel, card.DoneWhen) ]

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
                        let updated =
                            visualization (VisualizationReady preview) TaskWorkspace.visualizationWarning model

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

    let private wire raw (model: Model) =
        try
            use doc = JsonDocument.Parse(raw: string)
            let value = doc.RootElement

            match model.Workspace.Run with
            | _ when (text "kind" value).StartsWith("task_visualization_", StringComparison.Ordinal) ->
                visualizationWire value model
            | _ when text "kind" value = "task_capabilities" ->
                let supported =
                    value.GetProperty("version").GetInt32() = 1
                    && value.GetProperty("continuous").GetBoolean()
                    && value.GetProperty("return_to_start").GetBoolean()

                let next =
                    { model with
                        Workspace =
                            { model.Workspace with
                                RobotReady = supported
                                ModelLedSupported =
                                    supported
                                    && (match value.TryGetProperty "model_led_workspace" with
                                        | true, flag -> flag.ValueKind = JsonValueKind.True
                                        | _ -> false) } }
                // The arm transport has one pending-command slot. Probe preparation only
                // after this initial capability exchange has been acknowledged.
                match next.Workspace.Preparation.Support, next.Arms.Telemetry with
                | SupportUnchecked, Some arm when Stopwatch.GetElapsedTime(arm.CapturedAt).TotalMilliseconds < 500. ->
                    PreparationState.update CheckPreparationSupport next
                | _ -> next, []
            | Some run when text "run_id" value = string run.Id ->
                match text "kind" value with
                | "task_begun" when run.Returning -> updateRun { run with Accepted = true } model, []
                | "task_begun" -> observe { run with Accepted = true } model
                | "task_observation" ->
                    match run.Pipeline with
                    | AwaitingTaskObservation cameras ->
                        let obs = value.GetProperty("observation")
                        let id = Guid.Parse(text "id" obs)
                        use expected = JsonDocument.Parse(PolicyClient.cameraMetadata cameras)

                        if not (JsonElement.DeepEquals(expected.RootElement, obs.GetProperty("cameras"))) then
                            fail "Observation does not match the captured cameras." model
                        else
                            updateRun
                                { run with
                                    Pipeline = PredictingTask(id, cameras, now ()) }
                                model,
                            [ InferTask(
                                  run.Id,
                                  id,
                                  model.Policy.Endpoint,
                                  (currentCard run model).Instruction,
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
                | "task_planned" ->
                    let plan = TaskWorkspace.preview (value.GetProperty("plan"))

                    if plan.TableMode <> run.TableMode then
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
                                             elif automatic then
                                                 "Continuous task running at a validated slow pace."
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

                        if automatic && not run.Returning && not wasMoving then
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
                | "task_started" when run.Mode = ContinuousTask -> observe run model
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

    let update message (model: Model) =
        let work = model.Workspace

        match message with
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
        | TaskDraftChanged value ->
            { model with
                Workspace = { work with Draft = value } },
            []
        | TaskConditionChanged value ->
            { model with
                Workspace = { work with DoneWhen = value } },
            []
        | TaskLimitChanged value ->
            { model with
                Workspace = { work with LimitText = value } },
            []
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
        | TaskModeChanged value ->
            { model with
                Workspace = { work with DraftMode = value } },
            []
        | AddTask ->
            match Int32.TryParse work.LimitText with
            | true, seconds when
                seconds >= 1
                && seconds <= 600
                && not (String.IsNullOrWhiteSpace work.Draft)
                && work.Draft.Length <= 1000
                && work.DoneWhen.Length <= 1000
                && work.Cards.Length < 200
                ->
                let condition =
                    if String.IsNullOrWhiteSpace work.DoneWhen then
                        work.Draft.Trim()
                    else
                        work.DoneWhen.Trim()

                let card =
                    { Id = Guid.NewGuid()
                      Instruction = work.Draft.Trim()
                      DoneWhen = condition
                      LimitSeconds = seconds
                      Mode = work.DraftMode
                      Status = PendingTask
                      Evidence = "" }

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
                        DoneWhen = card.DoneWhen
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
                      Instruction = card.Instruction
                      Endpoint = model.Policy.Endpoint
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
                             cameras = metadata.RootElement.Clone() |} ]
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
                        MotionReady = readiness motion
                        VerifierReady = readiness vision } },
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
        | TaskCameraCaptured(runId, request, result) ->
            match work.Run with
            | Some run when active model && run.Id = runId && run.Pipeline = CapturingTask request ->
                match result with
                | Error error -> fail error model
                | Ok cameras ->
                    use metadata = JsonDocument.Parse(PolicyClient.cameraMetadata cameras)

                    updateRun
                        { run with
                            Pipeline = AwaitingTaskObservation cameras }
                        model,
                    [ command
                          run.Id
                          "task_observe"
                          {| run_id = string run.Id
                             cameras = metadata.RootElement.Clone() |} ]
            | _ -> model, []
        | TaskInferenceReady(runId, observationId, seconds, result) ->
            match work.Run with
            | Some run when active model && run.Id = runId ->
                match run.Pipeline with
                | PredictingTask(id, _, _) when id = observationId ->
                    match result with
                    | Error error -> fail error model
                    | Ok(state, actions) ->
                        let model =
                            { model with
                                Workspace =
                                    { work with
                                        Preview = None
                                        PreviewPlaying = false
                                        PreviewCompleted = false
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
                                Pipeline = ValidatingTask
                                Latency = samples }
                            model,
                        [ command
                              run.Id
                              "task_predict"
                              {| run_id = string run.Id
                                 observation_id = string id
                                 actions = actions
                                 latency_budget = budget |} ]
                | _ -> model, []
            | _ -> model, []
        | TaskVerificationReady(runId, request, stationary, seconds, result) ->
            match work.Run with
            | Some run when
                active model
                && run.Id = runId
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
        | TaskClock timestamp ->
            let model, visualizationEffects =
                match TaskWorkspace.visualizationRequest work.Visualization with
                | Some request when
                    not (visualizationCurrent request model)
                    || Stopwatch.GetElapsedTime(request.Started, timestamp).TotalSeconds > 70.
                    ->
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

            match model.Workspace.Run with
            | Some run when active model ->
                let pulses =
                    if run.Accepted then
                        [ command run.Id "task_pulse" {| run_id = string run.Id |} ]
                    else
                        []

                let timeExpired =
                    not run.Returning
                    && Stopwatch.GetElapsedTime(run.Started, timestamp).TotalSeconds
                       >= float (currentCard run model).LimitSeconds

                if timeExpired then
                    fail "Task time limit reached; inspect the result." model
                elif
                    not run.Returning
                    && run.Accepted
                    && timestamp >= run.NextCheck
                    && run.Verification = NotChecking
                then
                    let changed, effects = verify false run model
                    changed, previewEffects @ pulses @ effects
                else
                    model, previewEffects @ pulses
            | _ -> model, visualizationEffects @ previewEffects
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
                            ModelLedSupported = false
                            MeasuredLinks = [] } },
                [ CancelTaskRequests ]
        | PolicyEndpointChanged _ ->
            { model with
                Workspace =
                    { model.Workspace with
                        MotionReady = NotChecked } },
            [ SaveTaskWorkspace ]
        | PolicyTableHeightChanged _
        | PolicyTableFootprintChanged _ -> model, [ SaveTaskWorkspace ]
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
                not model.Workspace.RobotReady
                && (before.Arms.Telemetry
                    |> Option.forall (fun previous -> previous.Generation <> arms.Generation))
                ->
                model, [ command Guid.Empty "task_capabilities" {| probe = true |} ]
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
            | Work _ -> model, Cmd.none
            | _ -> legacy message model

        let next, effects =
            match message with
            | Work action -> TaskState.update action updated
            | _ -> TaskState.observeLegacy message model updated

        let next, preparationEffects = PreparationState.synchronize next
        let next, supportEffects = PreparationState.synchronizeSupport next
        let effects = effects @ preparationEffects @ supportEffects

        let perform =
            function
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
                    (fun () -> services.Capture(run, video.PolicyAccess, next.Simulation))
                    ()
                    (fun result -> Work(TaskCameraCaptured(run, request, result)))
            | CaptureVisualization id ->
                Cmd.OfTask.perform
                    (fun () -> services.Capture(id, video.PolicyAccess, next.Simulation))
                    ()
                    (fun result -> Work(VisualizationCaptured(id, result)))
            | InferVisualization(id, endpoint, instruction, observation, cameras) ->
                Cmd.OfTask.perform
                    (fun () -> services.Predict(id, endpoint, instruction, observation, cameras))
                    ()
                    (fun (_, result) -> Work(VisualizationPredicted(id, result)))
            | InferTask(run, observation, endpoint, instruction, state, cameras) ->
                Cmd.OfTask.perform
                    (fun () -> services.Predict(run, endpoint, instruction, state, cameras))
                    ()
                    (fun (seconds, result) -> Work(TaskInferenceReady(run, observation, seconds, result)))
            | VerifyTask(run, request, stationary, endpoint, name, condition) ->
                Cmd.OfTask.perform
                    (fun () -> services.Verify(run, video.PolicyAccess, next.Simulation, endpoint, name, condition))
                    ()
                    (fun (seconds, result) -> Work(TaskVerificationReady(run, request, stationary, seconds, result)))
            | ProbeTaskServices(motion, vision, name) ->
                Cmd.OfTask.perform (fun () -> services.Probe(motion, vision, name)) () (fun (a, b) ->
                    Work(TaskServicesChecked(motion, vision, name, a, b)))

        next, Cmd.batch (legacyCommands :: (effects |> List.map perform))
