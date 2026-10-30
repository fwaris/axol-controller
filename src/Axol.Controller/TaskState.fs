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
        |> Option.bind (fun id -> model.ArmWorkspace.Poses |> List.tryFind (fun p -> p.Id = id))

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

    let private freshRun id generation taskId remaining mode returning name =
        { Id = id
          Generation = generation
          TaskId = taskId
          Remaining = remaining
          Mode = mode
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
        match ids, model.Arms.Telemetry, table model with
        | id :: remaining, Some arms, Ok measured when
            model.Session.Stage = Ready
            && JointControl.canPlan arms
            && model.ClearWorkspace
            && model.Workspace.RobotReady
            && model.Workspace.MotionReady = ServiceReady
            && model.Workspace.VerifierReady = ServiceReady
            ->
            let card = model.Workspace.Cards |> List.find (fun c -> c.Id = id)
            let run = freshRun (Guid.NewGuid()) arms.Generation id remaining card.Mode false ""
            let work = setCard id ActiveTask "" model.Workspace

            { model with
                Workspace =
                    { work with
                        Run = Some run
                        Status = WorkspaceActive
                        Preview = None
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
                     workspace = tableJson measured |}
              SaveTaskWorkspace ]
        | [], _, _ -> model, []
        | _, _, Error error -> fail error model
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
                freshRun (Guid.NewGuid()) arms.Generation Guid.Empty [] ContinuousTask true pose.Name

            { model with
                Workspace =
                    { model.Workspace with
                        Run = Some run
                        Status = WorkspaceActive
                        Preview = None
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

    let private wire raw (model: Model) =
        try
            use doc = JsonDocument.Parse(raw: string)
            let value = doc.RootElement

            match model.Workspace.Run with
            | _ when text "kind" value = "task_capabilities" ->
                let supported =
                    value.GetProperty("version").GetInt32() = 1
                    && value.GetProperty("continuous").GetBoolean()
                    && value.GetProperty("return_to_start").GetBoolean()

                { model with
                    Workspace =
                        { model.Workspace with
                            RobotReady = supported } },
                []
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

                    if model.Arms.Telemetry |> Option.forall (fun arm -> arm.ModelId <> plan.ModelId) then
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
            fail ("Invalid task response: " + error.Message) model

    let update message (model: Model) =
        let work = model.Workspace

        match message with
        | SelectWorkspacePage page ->
            { model with
                Workspace = { work with Page = page } },
            []
        | WorkspaceWidthChanged compact ->
            { model with
                Workspace = { work with Compact = compact } },
            []
        | ShowSimulationChanged show ->
            { model with
                Workspace = { work with ShowSimulation = show } },
            []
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
                    Cards = work.Cards |> List.filter (fun c -> c.Id <> id) }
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
                        Cards = work.Cards |> List.filter (fun c -> c.Id <> id)
                        Run = None
                        Status = WorkspaceIdle }
                    model
            | None -> model, []
        | StartTaskFlow when not (active model) ->
            beginTask false (work.Cards |> List.filter (fun c -> c.Status = PendingTask) |> List.map _.Id) model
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
                    | Ok(_, actions) ->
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
        | TaskCommandQueued(runId, operation, Error error) ->
            match work.Run with
            | Some run when run.Id = runId && operation <> "task_pulse" -> fail error model
            | _ -> model, []
        | TaskStorageFailed error ->
            { model with
                Workspace =
                    { work with
                        Notice = "History could not be saved: " + error } },
            []
        | PlayTaskPreview ->
            match work.Run, work.Preview with
            | Some run, Some plan when not work.PreviewPlaying ->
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
        | ScrubTaskPreview position ->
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
            match work.Run with
            | Some run ->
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
            let model =
                if
                    work.MeasuredAt > 0L
                    && Stopwatch.GetElapsedTime(work.MeasuredAt, timestamp).TotalMilliseconds > 500.
                then
                    { model with
                        Workspace = { work with MeasuredLinks = [] } }
                else
                    model

            let model, previewEffects =
                match work.Preview, work.Run with
                | Some plan, Some run when work.PreviewPlaying ->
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
            | _ -> model, previewEffects
        | _ -> model, []

    let observeLegacy message (before: Model) (model: Model) =
        match message with
        | PolicyDataReceived raw ->
            use doc = JsonDocument.Parse raw
            let kind = text "kind" doc.RootElement

            if kind.StartsWith("task_", StringComparison.Ordinal) then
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

        let perform =
            function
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
