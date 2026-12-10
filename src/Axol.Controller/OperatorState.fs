namespace Axol.Controller

open System
open System.Diagnostics
open System.Text.Json
open Axol.Client

module OperatorControls =
    /// Identity of a default-pose trajectory that the robot is already executing.
    let executingDefaultPose (workspace: TaskWorkspace) (snapshot: ArmSnapshot) =
        match workspace.Preparation.Plan, snapshot.Telemetry with
        | Some plan, Some arm when arm.Phase = MovingArms && arm.Enabled && arm.ModeActive && arm.Fault.IsNone ->
            match plan.Kind, arm.Plan with
            | MoveToDefault _, Some active when
                active.Id = plan.Id && arm.Epoch = plan.Epoch && arm.ModelId = plan.ModelId
                ->
                Some(arm.Generation, arm.Epoch, active.Id)
            | _ -> None
        | _ -> None

    /// A Move click gets its own operator token before parking. Keep that same
    /// operation identifiable across parking, planning and the execution receipt.
    let backgroundDefaultPose (operator: OperatorState) (workspace: TaskWorkspace) (snapshot: ArmSnapshot) =
        match operator.Intent, operator.Stage, operator.Token, snapshot.Telemetry with
        | Some(MoveOperatorPose _),
          (OperatorParking ArmsMode | OperatorPreparing ArmsMode | OperatorReady ArmsMode),
          Some token,
          Some arm when arm.Fault.IsNone -> Some(Choice1Of2(arm.Generation, token))
        | None, OperatorReady ArmsMode, Some token, Some arm when arm.Fault.IsNone && arm.Enabled ->
            match workspace.Preparation.Plan with
            | Some plan when
                operator.ExecutingPoseId = Some plan.Id
                && arm.Epoch = plan.Epoch
                && arm.ModelId = plan.ModelId
                && (executingDefaultPose workspace snapshot |> Option.isSome
                    || (arm.Phase = PlanningArms && arm.Plan.IsNone))
                ->
                Some(Choice1Of2(arm.Generation, token))
            | _ -> executingDefaultPose workspace snapshot |> Option.map Choice2Of2
        | _ -> executingDefaultPose workspace snapshot |> Option.map Choice2Of2

    let private command kind payload =
        let raw = JsonSerializer.Serialize payload
        use doc = JsonDocument.Parse raw

        let identifier =
            [ "request_id"; "token"; "operator_token" ]
            |> List.tryPick (fun name ->
                match doc.RootElement.TryGetProperty name with
                | true, value when value.ValueKind = JsonValueKind.String ->
                    match Guid.TryParse(value.GetString()) with
                    | true, id -> Some id
                    | _ -> None
                | _ -> None)
            |> Option.defaultValue Guid.Empty

        SendTaskCommand(identifier, "task_operator_" + kind, raw)

    let private modeOf =
        function
        | SelectOperatorMode mode -> mode
        | _ -> ArmsMode

    let private fail reason (model: Model) =
        { model with
            Error = Some reason
            Operator =
                { model.Operator with
                    Stage = OperatorProblem reason
                    Intent = None
                    Request = None
                    Notice = reason } },
        []

    let private point (value: JsonElement) =
        let xyz = value.EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList

        if xyz.Length <> 3 || not (List.forall Double.IsFinite xyz) then
            invalidOp "Invalid depth preview coordinates"

        xyz

    let private depthOverlay request postureOnly (root: JsonElement) =
        match root.TryGetProperty "depth_grid" with
        | true, value ->
            let grid = Axol.Motion.PoseDepthGrid.Read(request, value)

            let flag (name: string) (value: JsonElement) =
                match value.TryGetProperty name with
                | true, field -> field.ValueKind = JsonValueKind.True
                | _ -> false

            let review =
                match root.TryGetProperty "stereo_review" with
                | true, data ->
                    let plan = root.GetProperty "preview"
                    let cells = data.GetProperty "cells"
                    let remaining = data.GetProperty("remaining_ms").GetInt32()
                    let reducedMargin = flag "reduced_margin" data

                    if
                        (cells.GetArrayLength() = 0 && not reducedMargin)
                        || cells.GetArrayLength() > 2048
                        || remaining < 0
                        || remaining > 30000
                    then
                        invalidOp "Invalid stereo review"

                    Some
                        { PlanId = plan.GetProperty("id").GetGuid()
                          Digest = plan.GetProperty("digest").GetString() |> Option.ofObj |> Option.defaultValue ""
                          Capture = request
                          Generation = data.GetProperty("generation").GetGuid()
                          Epoch = data.GetProperty("epoch").GetInt64()
                          Held = data.GetProperty("held").GetBoolean()
                          ReducedMargin = reducedMargin
                          RaisedReady = flag "raised_ready" data
                          ExpiresAt = Stopwatch.GetTimestamp() + int64 remaining * Stopwatch.Frequency / 1000L
                          Conflicts =
                            cells.EnumerateArray()
                            |> Seq.map (fun cell -> grid.ObservedCell(cell.GetInt32()))
                            |> Seq.toList }
                | _ -> None

            Some
                { Grid = grid
                  PostureOnly = postureOnly
                  HeightOverrideAvailable = flag "height_override_available" root
                  Review = review
                  Blocked =
                    match root.TryGetProperty "depth_blocked" with
                    | true, cell when cell.ValueKind = JsonValueKind.Array -> Some(point cell)
                    | _ -> None }
        | _ -> None

    let private linkFrame (value: JsonElement) =
        if value.GetArrayLength() <> 18 then
            invalidOp "Invalid pose preview link count"

        value.EnumerateArray() |> Seq.map point |> Seq.toList

    let private rejectedVisualization request (root: JsonElement) (model: Model) =
        match model.Arms.Telemetry with
        | None -> NoVisualization
        | Some arm ->
            let create pose duration links depth =
                VisualizationReady
                    { Generation = arm.Generation
                      ModelId = arm.ModelId
                      Duration = duration
                      Links = links
                      GrippersMeasured = true
                      SurfaceAudit = None
                      IllustratedPose = pose
                      Depth = depth
                      CorrectedLinks = [] }

            match model.Operator.PreviewDestination, root.TryGetProperty "illustration" with
            | Some destination, (true, illustration) when
                illustration.GetProperty("generation").GetGuid() = arm.Generation
                && illustration.GetProperty("epoch").GetInt64() = arm.Epoch
                && illustration.GetProperty("model_id").GetString() = arm.ModelId
                && illustration.GetProperty("destination").GetString() = Axol.Motion.DefaultPose.destination destination
                && (model.Operator.DepthRequest <> Some request
                    || (root.TryGetProperty "depth_grid" |> fst))
                ->
                let frames = illustration.GetProperty "links"

                if frames.GetArrayLength() <> 33 then
                    invalidOp "Invalid direct pose illustration length"

                create
                    (Some destination)
                    4.
                    (frames.EnumerateArray() |> Seq.map linkFrame |> Seq.toList)
                    (depthOverlay request false root)
            | _ ->
                match depthOverlay request true root with
                | Some depth -> create None 0. [ linkFrame (root.GetProperty "depth_pose") ] (Some depth)
                | None -> NoVisualization

    let private lostArmConnection reason (model: Model) =
        { model with
            Error = Some reason
            Operator =
                { OperatorStateDefaults.empty with
                    Stage = OperatorProblem reason
                    Notice = "Arm connection lost · disconnect and reconnect" }
            Workspace =
                { model.Workspace with
                    RobotReady = false } },
        [ FreezeTaskTransports ]

    let poseActionsAvailable (model: Model) : bool =
        model.Session.Stage = Ready
        && model.Workspace.Run.IsNone
        && model.Operator.Request.IsNone
        && (match model.Operator.Stage with
            | OperatorParking _
            | OperatorPreparing _
            | OperatorAwaitSupport _
            | OperatorCheckingModels _
            | OperatorWaitingNeutral _ -> false
            | _ -> true)
        && (model.Arms.Telemetry
            |> Option.exists (fun arm ->
                arm.Fault.IsNone
                && arm.Phase <> FaultedArms
                && arm.Phase <> MovingArms
                && arm.Phase <> PlanningArms
                && arm.Phase <> EnablingArms))

    let jointEnableAction (model: Model) : Msg option =
        if
            model.Session.Stage <> Ready
            || model.TorqueReleasePending
            || not model.ArmScopeVerified
            || model.Workspace.Run.IsSome
            || model.Policy.Stage <> PolicyDisconnected
            || model.JointNudge.IsSome
            || Preparation.blocksTasks model.Workspace.Preparation
        then
            None
        else
            match model.Arms with
            | ArmsInspected _
            | ArmsOffline _ -> Some ReconnectArmTelemetry
            | ArmsConnected arm when
                poseActionsAvailable model
                && (not arm.Enabled || not (model.ClearWorkspace || OperatorPolicy.armsReady model))
                ->
                Some(Operator PrepareJointControls)
            | _ -> None

    let private environment (model: Model) =
        match TaskTableMode.workspace model.Workspace.TableMode model.Policy with
        | Ok(Some table) ->
            JsonSerializer.SerializeToElement
                {| height = table.Height
                   near = table.Near
                   far = table.Far
                   right = table.Right
                   left = table.Left |}
        | _ -> JsonSerializer.SerializeToElement(null: obj | null)

    let liftPanelVisible (model: Model) =
        model.Workspace.Page = ManualPage
        && model.RobotSection = RobotBaseAndLift
        && model.PosePanel.Expanded.Contains "CenterLift"

    let liftControlsAvailable (model: Model) =
        liftPanelVisible model
        && model.ReleasedArm.IsNone
        && model.ArmScopeVerified
        && poseActionsAvailable model
        && (model.Runtime.Robot
            |> Option.bind _.Lift
            |> Option.exists (fun l -> l.Issue.IsNone && not l.Moving && l.Token.IsNone))

    let private park intent (model: Model) =
        let token = Guid.NewGuid()

        let retryFailure =
            function
            | ServiceUnavailable _ -> NotChecked
            | readiness -> readiness

        let taskStart =
            match intent with
            | StartOperatorTask _ -> true
            | _ -> false

        { model with
            PosePanel =
                { model.PosePanel with
                    IsOpen =
                        (match intent with
                         | SelectOperatorMode _ -> false
                         | _ -> model.PosePanel.IsOpen) }
            Operator =
                { model.Operator with
                    Stage = OperatorParking(modeOf intent)
                    Token = Some token
                    Intent = Some intent
                    ExecutingPoseId = None
                    Request = None
                    Notice = "Preparing…" }
            Workspace =
                { model.Workspace with
                    Run = None
                    MotionReady =
                        if taskStart then
                            retryFailure model.Workspace.MotionReady
                        else
                            model.Workspace.MotionReady
                    VerifierReady =
                        if taskStart then
                            retryFailure model.Workspace.VerifierReady
                        else
                            model.Workspace.VerifierReady
                    Status = WorkspaceIdle
                    Page =
                        match intent with
                        | AdjustTableHeight
                        | SelectOperatorMode WheelsMode -> ManualPage
                        | _ when model.Workspace.Page = ManualPage && not taskStart -> ManualPage
                        | _ -> TasksPage
                    Preparation = Preparation.empty }
            Error = None },
        [ CancelTaskRequests; ParkForOperator token ]

    let private checkTaskModels id (model: Model) =
        match model.Workspace.Cards |> List.tryFind (fun card -> card.Id = id) with
        | None -> fail "Task changed before Start. Start the current task again." model
        | Some card ->
            let request = Guid.NewGuid()

            let needsVerifier =
                TaskWorkspace.requiresVerifier card.Mode model.Workspace.CompletionMode

            { model with
                Error = None
                Operator =
                    { model.Operator with
                        Stage = OperatorCheckingModels card
                        Token = None
                        Request = Some request
                        Intent = Some(StartOperatorTask id)
                        Notice = "Checking models before preparing…" }
                Workspace =
                    { model.Workspace with
                        MotionReady = CheckingService
                        VerifierReady =
                            if needsVerifier then
                                CheckingService
                            else
                                model.Workspace.VerifierReady } },
            [ ProbeOperatorModels(
                  request,
                  model.Policy.Endpoint,
                  model.Workspace.VerifierUrl,
                  model.Workspace.VerifierModel,
                  needsVerifier
              ) ]

    let stereoDepth (model: Model) =
        match model.Workspace.Visualization with
        | VisualizationReady preview when
            model.Operator.StereoReviewSupported
            && (model.PosePanel.IsOpen
                || (model.Workspace.Page = ManualPage && model.RobotSection = RobotPoses))
            && model.Operator.PreviewDestination = Some(PosePanelState.tableReady model.PosePanel)
            ->
            preview.Depth
            |> Option.filter (fun depth -> model.Operator.DepthRequest = Some depth.Grid.Request)
        | _ -> None

    let private sendPose kind (review: StereoRouteReview option) reducedMargin execute destination (model: Model) =
        let request = Guid.NewGuid()
        let preset = Axol.Motion.DefaultPose.fromDestination destination
        let tablePreset = preset |> Option.exists Axol.Motion.DefaultPose.isTable

        let overrideScene =
            preset.IsSome
            && model.PosePanel.SceneChecks = OverridePoseScene
            && (kind = "pose" || kind = "preview")

        let needsDepth = tablePreset && not model.Simulation && not overrideScene

        { model with
            PosePanel =
                { model.PosePanel with
                    Selected = preset |> Option.orElse model.PosePanel.Selected }
            Workspace =
                if preset.IsSome || destination = "splay" then
                    { model.Workspace with
                        Preparation =
                            { model.Workspace.Preparation with
                                Plan = None }
                        Preview = None
                        Visualization = NoVisualization
                        PreviewPlaying = false }
                else
                    model.Workspace
            Error = None
            Operator =
                { model.Operator with
                    Stage =
                        (match model.Operator.Stage with
                         | OperatorProblem _ -> OperatorInactive
                         | stage -> stage)
                    Request = Some request
                    PreviewDestination = preset
                    DepthRequest = if needsDepth then Some request else None
                    Notice = if execute then "Planning…" else "Preparing preview…" } },
        [ command
              kind
              {| operator_token = model.Operator.Token |> Option.map string |> Option.defaultValue ""
                 request_id = string request
                 destination = destination
                 pose_scene_override_policy =
                  if overrideScene then
                      Some Axol.Motion.PoseSceneOverride.policy
                  else
                      None
                 stereo_review_version = 1
                 reduced_margin = reducedMargin
                 review_id = review |> Option.map _.PlanId
                 review_digest = review |> Option.map _.Digest
                 capture_id = review |> Option.map _.Capture
                 pose_depth_version = if needsDepth then 1 else 0
                 pose_depth_observation = not execute && preset.IsSome && not overrideScene
                 pose_retraction_policy =
                  if tablePreset && model.Operator.RetractionSupported && not overrideScene then
                      Some Axol.Motion.SurfaceRecovery.retractionPolicy
                  else
                      None
                 surface_recovery_policy =
                  if destination = "splay" then
                      Axol.Motion.ElbowSplay.policy
                  elif destination = "lift_clear" then
                      Axol.Motion.SurfaceRecovery.policy
                  else
                      ""
                 minimum_tip_height =
                  if overrideScene then
                      TaskWorkspace.minimumTipHeight model.Workspace model.Policy
                      |> Result.toOption
                      |> Option.flatten
                  else
                      TaskWorkspace.minimumTipHeight model.Workspace model.Policy
                      |> Result.defaultWith invalidOp
                 tip_height_version = Axol.Motion.SurfacePolicy.Version
                 gripper_surface_margin = Axol.Motion.SurfacePolicy.Margin
                 gripper_surface_geometry = Axol.Motion.SurfacePolicy.GeometryId
                 table_mode = TaskTableMode.wire model.Workspace.TableMode
                 workspace = environment model |} ]

    let private pose execute destination model =
        sendPose (if execute then "pose" else "preview") None false execute destination model

    let private tableDestination (model: Model) =
        PosePanelState.tableReady model.PosePanel |> Axol.Motion.DefaultPose.destination

    let private reviewStereo reducedMargin model =
        sendPose "stereo_review" None reducedMargin false (tableDestination model) model

    let private performIntent (model: Model) =
        match model.Operator.Intent with
        | Some(HoldForStereoReview reducedMargin) -> reviewStereo reducedMargin model
        | Some(MoveOperatorPose target) -> pose true (Axol.Motion.DefaultPose.destination target) model
        | Some(StartOperatorTask id) when not (model.Workspace.Cards |> List.exists (fun card -> card.Id = id)) ->
            fail "Task changed before Start. Start the current task again." model
        | Some(StartOperatorTask id) ->
            let needsVerifier =
                model.Workspace.Cards
                |> List.exists (fun card ->
                    card.Id = id
                    && TaskWorkspace.requiresVerifier card.Mode model.Workspace.CompletionMode)

            match model.Workspace.MotionReady, model.Workspace.VerifierReady with
            | NotChecked, _ when not needsVerifier ->
                { model with
                    Workspace =
                        { model.Workspace with
                            MotionReady = CheckingService }
                    Operator =
                        { model.Operator with
                            Notice = "Checking motion model…" } },
                [ ProbeTaskMotion model.Policy.Endpoint ]
            | ServiceReady, vision when not needsVerifier || vision = ServiceReady ->
                { model with
                    Operator = { model.Operator with Intent = None } },
                [ DispatchWorkspace(StartPreparedTask id) ]
            | ServiceSingleChunk, _ ->
                { model with
                    Operator = { model.Operator with Intent = None } },
                [ DispatchWorkspace(StartPreparedTask id) ]
            | ServiceCartesianContinuous, vision when not needsVerifier || vision = ServiceReady ->
                { model with
                    Operator = { model.Operator with Intent = None } },
                [ DispatchWorkspace(StartPreparedTask id) ]
            | ServiceUnavailable reason, _ -> fail reason model
            | ServicePreviewOnly reason, _ -> fail reason model
            | _, ServiceUnavailable reason when needsVerifier -> fail reason model
            | NotChecked, _
            | _, NotChecked when needsVerifier -> model, [ DispatchWorkspace CheckTaskServices ]
            | NotChecked, _ -> model, [ DispatchWorkspace CheckTaskServices ]
            | _ -> model, []
        | Some(LiftForClearance true) -> pose true "lift_clear" model
        | _ ->
            { model with
                Operator = { model.Operator with Intent = None } },
            []

    let rec update message (model: Model) : Model * WorkspaceEffect list =
        match message with
        | PrepareSingleArmJoints side ->
            match model.ReleasedArm, jointEnableAction model with
            | Some released, Some(Operator PrepareJointControls) when released <> side ->
                update PrepareJointControls model
            | _ -> fail "The selected arm is unavailable for single-arm joint control." model
        | RequestOperator _
        | PrepareJointControls when not model.ArmScopeVerified ->
            fail "Confirm the arm torque configuration before enabling controls." model
        | RequestOperator intent when model.ReleasedArm.IsSome && intent <> SelectOperatorMode ArmsMode ->
            fail "Single-arm mode supports joint nudges only. Restore both-arm controls for this operation." model
        | PrepareJointControls ->
            // Use the existing acknowledged Arms transition without navigating
            // away from the controls that explicitly requested it.
            let prepared, effects = update (RequestOperator(SelectOperatorMode ArmsMode)) model

            { prepared with
                PosePanel = model.PosePanel
                Workspace =
                    { prepared.Workspace with
                        Page = model.Workspace.Page } },
            effects
        | OperatorModelsChecked(request, endpoint, visionUrl, visionModel, motion, vision) when
            model.Session.Stage = Ready
            && model.Operator.Request = Some request
            && endpoint = model.Policy.Endpoint
            && visionUrl = model.Workspace.VerifierUrl
            && visionModel = model.Workspace.VerifierModel
            ->
            match model.Operator.Stage, model.Operator.Intent with
            | OperatorCheckingModels card, Some(StartOperatorTask id) when
                card.Id = id && model.Workspace.Cards |> List.contains card
                ->
                let needsVerifier =
                    TaskWorkspace.requiresVerifier card.Mode model.Workspace.CompletionMode

                let checkedModel =
                    { model with
                        Operator = { model.Operator with Request = None }
                        Workspace =
                            { model.Workspace with
                                MotionReady = motion
                                VerifierReady =
                                    if
                                        needsVerifier && (motion = ServiceReady || motion = ServiceCartesianContinuous)
                                    then
                                        match vision with
                                        | Ok() -> ServiceReady
                                        | Error reason -> ServiceUnavailable reason
                                    elif needsVerifier then
                                        NotChecked
                                    else
                                        model.Workspace.VerifierReady } }

                match motion, vision with
                | _ when
                    model.Operator.JetsonNamedPoses
                    && (model.Operator.NamedPosePreviewOnly
                        || motion <> ServiceCartesianContinuous
                        || card.Mode <> ContinuousTask
                        || not model.Workspace.TipHeightEnabled)
                    ->
                    fail
                        "Axol Cosmos tasks require an execution session, Continuous mode, a Cartesian streaming policy and a table height."
                        checkedModel
                | ServiceSingleChunk, _ when card.Mode <> ReviewInference ->
                    fail
                        "Select One chunk for the Cartesian model. Continuous execution is not enabled yet."
                        checkedModel
                | ServiceSingleChunk, _ when not model.Workspace.CartesianSupported ->
                    fail "Reconnect the matching robot adapter for Cartesian execution." checkedModel
                | ServiceCartesianContinuous, _ when
                    not model.Workspace.CartesianSupported
                    || (model.Workspace.CartesianStrategy = ObserveMoveHold
                        && not model.Workspace.SequentialSupported)
                    || (model.Workspace.CartesianStrategy = ExperimentalStreaming
                        && card.Mode = ContinuousTask
                        && not model.Workspace.CartesianContinuitySupported)
                    ->
                    fail "Reconnect the matching robot adapter for continuous Cartesian execution." checkedModel
                | ServiceCartesianContinuous, Ok()
                | ServiceSingleChunk, Ok()
                | ServiceReady, Ok() ->
                    if model.Operator.Supported then
                        park (StartOperatorTask id) checkedModel
                    else
                        { checkedModel with
                            Operator =
                                { checkedModel.Operator with
                                    Stage = OperatorAwaitSupport ArmsMode
                                    Notice = "Checking adapter support…" } },
                        []
                | ServicePreviewOnly reason, _
                | ServiceUnavailable reason, _ -> fail reason checkedModel
                | _, Error reason -> fail reason checkedModel
                | _ -> fail "Model check did not complete. Retry Start." checkedModel
            | OperatorCheckingModels _, _ -> fail "Task changed while checking models. Start again." model
            | _ -> model, []
        | OperatorModelsChecked _ -> model, []
        | RequestOperator(StartOperatorTask _) when
            (match model.Workspace.MotionReady with
             | ServicePreviewOnly _ -> true
             | _ -> false)
            ->
            match model.Workspace.MotionReady with
            | ServicePreviewOnly reason -> fail reason model
            | _ -> model, []
        | OperatorTransportFailed(id, reason) when
            id = Guid.Empty
            || model.Operator.Request = Some id
            || model.Operator.Token = Some id
            ->
            fail reason model
        | OperatorMotionStopped(request, generation, reason) ->
            if
                model.Operator.Request = Some request
                && (model.Arms.Telemetry |> Option.exists (fun arm -> arm.Generation = generation))
            then
                fail
                    reason
                    { model with
                        Operator = { model.Operator with Token = None } }
            else
                model, []
        | OpenOperatorDetails ->
            { model with
                Workspace =
                    { model.Workspace with
                        Page = SetupPage }
                PosePanel =
                    { model.PosePanel with
                        IsOpen = false
                        Expanded =
                            model.PosePanel.Expanded
                            |> Set.add "SetupAdvanced"
                            |> Set.add "OperatorDiagnostics" } },
            []
        | RequestOperator(MoveOperatorPose _) when model.Operator.NamedPosePreviewOnly ->
            fail "Jetson can preview this pose. For physical motion, reconnect with Workstation planner." model
        | RequestOperator(MoveOperatorPose _ | PreviewOperatorPose _) when
            model.Arms.Telemetry
            |> Option.exists (fun arm -> arm.Phase = FaultedArms || arm.Fault.IsSome)
            ->
            fail "Arm fault requires a fresh connection before planning or moving." model
        | RequestOperator intent when
            model.Workspace.TipHeightEnabled
            && (match intent with
                | SelectOperatorMode _ -> false
                | MoveOperatorPose _
                | PreviewOperatorPose _ when model.PosePanel.SceneChecks = OverridePoseScene -> false
                | _ -> true)
            && not model.Workspace.TipHeightSupported
            ->
            fail
                "Scene height clearance support requires the matching updated adapter. Reconnect before planning or starting."
                model
        | RequestOperator intent when
            (TaskWorkspace.minimumTipHeight model.Workspace model.Policy |> Result.isError)
            && (match intent with
                | MoveOperatorPose _
                | PreviewOperatorPose _ when model.PosePanel.SceneChecks = OverridePoseScene -> false
                | _ -> true)
            ->
            fail "Enter a valid tabletop estimate in Setup." model
        | RequestOperator _ when model.Session.Stage = Ready && model.Arms.Telemetry.IsNone ->
            let reason =
                match model.Arms with
                | ArmsInspected(reason, _)
                | ArmsOffline reason -> reason
                | _ -> "Waiting for the arm connection. Reconnect if arm feedback does not return."

            lostArmConnection reason model
        | RequestOperator(MoveOperatorPose _ | PreviewOperatorPose _) when
            model.PosePanel.SceneChecks = OverridePoseScene
            && not model.Operator.SceneOverrideSupported
            ->
            fail "Reconnect the matching adapter for the Set pose scene override." model
        | RequestOperator(MoveOperatorPose Axol.Motion.TableReadySplayed | PreviewOperatorPose Axol.Motion.TableReadySplayed) when
            not model.Operator.SplayedTableReadySupported
            ->
            fail "Reconnect the matching adapter for Table ready (splayed elbows)." model
        | RequestOperator(MoveOperatorPose target | PreviewOperatorPose target) when
            Axol.Motion.DefaultPose.isTable target
            && not model.Simulation
            && not model.Operator.DepthSupported
            && model.PosePanel.SceneChecks <> OverridePoseScene
            ->
            fail "Reconnect the matching adapter for depth-aware Table ready." model
        | RequestOperator(MoveOperatorPose target | PreviewOperatorPose target) when
            Axol.Motion.DefaultPose.isTable target
            && model.Workspace.TipHeightEnabled
            && not model.Operator.RetractionSupported
            && model.PosePanel.SceneChecks <> OverridePoseScene
            ->
            fail "Reconnect the matching adapter for lift-first Table ready movement." model
        | RequestOperator(PreviewElbowSplay | MoveReviewedElbowSplay _) when
            not model.Workspace.TipHeightEnabled || not model.Operator.ElbowSplaySupported
            ->
            fail "Enable scene height clearance and connect the matching elbow-splay adapter." model
        | RequestOperator(PreviewElbowSplay | MoveReviewedElbowSplay _) when
            not (poseActionsAvailable model) || not (OperatorPolicy.armsReady model)
            ->
            fail "Park and enable arm hold before previewing or moving the elbows." model
        | RequestOperator PreviewElbowSplay -> pose false "splay" model
        | RequestOperator(MoveReviewedElbowSplay id) ->
            match model.Workspace.Preparation.Plan, model.Arms.Telemetry, model.Operator.Token with
            | Some plan, Some arm, Some operatorToken when
                plan.Kind = SplayClearance
                && plan.Id = id
                && arm.Epoch = plan.Epoch
                && arm.Phase = HoldingArms
                && model.Workspace.ShowVisualization
                ->
                let request = Guid.NewGuid()

                { model with
                    Operator =
                        { model.Operator with
                            Request = Some request
                            Notice = "Checking elbow splay review…" } },
                [ command
                      "splay_move"
                      {| operator_token = string operatorToken
                         request_id = string request
                         destination = "splay"
                         sweep_clear = true
                         review_id = string plan.Id
                         review_digest = plan.Digest
                         surface_recovery_policy = Axol.Motion.ElbowSplay.policy
                         minimum_tip_height =
                          TaskWorkspace.minimumTipHeight model.Workspace model.Policy
                          |> Result.defaultWith invalidOp
                         tip_height_version = Axol.Motion.SurfacePolicy.Version
                         gripper_surface_margin = Axol.Motion.SurfacePolicy.Margin
                         gripper_surface_geometry = Axol.Motion.SurfacePolicy.GeometryId
                         table_mode = TaskTableMode.wire model.Workspace.TableMode
                         workspace = environment model |} ]
            | _ -> fail "Preview the elbow route again before Move." model
        | RequestOperator(LiftForClearance _) when
            not model.Workspace.TipHeightEnabled || not model.Operator.RecoverySupported
            ->
            fail
                "Upward recovery requires enabled surface clearance and a matching adapter. Reconnect or use Details."
                model
        | RequestOperator(LiftForClearance _) when not (poseActionsAvailable model) ->
            fail "Wait for stationary, connected arms before recovery." model
        | RequestOperator(LiftForClearance false) -> pose false "lift_clear" model
        | RequestOperator(PreviewOperatorPose _) when model.Session.Stage <> Ready ->
            fail "Connect to preview a pose." model
        | RequestOperator(PreviewOperatorPose target) -> pose false (Axol.Motion.DefaultPose.destination target) model
        | RequestOperator AdjustTableHeight when not (liftControlsAvailable model) ->
            fail "Fresh homed lift feedback and stationary arms are required." model
        | RequestOperator(ReviewStereoRoute _ | HoldForStereoReview _ | MoveReviewedStereo _) when
            not (poseActionsAvailable model)
            || model.Simulation
            || (stereoDepth model
                |> Option.forall (fun d -> d.Blocked.IsNone && d.Review.IsNone && not d.HeightOverrideAvailable))
            ->
            fail "Preview the Table ready clearance block first." model
        | RequestOperator(ReviewStereoRoute true | HoldForStereoReview true) when
            stereoDepth model
            |> Option.forall (fun d -> not d.HeightOverrideAvailable && not (d.Review |> Option.exists _.ReducedMargin))
            ->
            fail "A fresh Table ready height block is required before reviewing a reduced margin." model
        | RequestOperator(ReviewStereoRoute reducedMargin) -> reviewStereo reducedMargin model
        | RequestOperator(HoldForStereoReview _ as intent) -> park intent model
        | RequestOperator(MoveReviewedStereo id) ->
            match stereoDepth model |> Option.bind _.Review, model.Arms.Telemetry, model.Workspace.Preparation.Plan with
            | Some review, Some arm, Some plan when
                review.Held
                && review.PlanId = id
                && plan.Id = id
                && plan.Kind = MoveToDefault(PosePanelState.tableReady model.PosePanel)
                && review.Digest = plan.Digest
                && arm.Generation = review.Generation
                && arm.Epoch = review.Epoch
                && arm.Phase = HoldingArms
                && model.Operator.Token.IsSome
                && model.Workspace.ShowVisualization
                && (not model.Workspace.Compact || model.Workspace.ShowSimulation)
                && Stopwatch.GetTimestamp() < review.ExpiresAt
                ->
                sendPose "stereo_move" (Some review) review.ReducedMargin true (tableDestination model) model
            | _ -> fail "Stereo review expired or the robot state changed. Review the route again." model
        | RequestOperator(SelectOperatorMode mode) when model.Session.Stage <> Ready ->
            { model with
                Workspace =
                    { model.Workspace with
                        Page = (if mode = WheelsMode then ManualPage else TasksPage) } },
            []
        | RequestOperator intent when model.Session.Stage = Ready ->
            match intent with
            | StartOperatorTask id -> checkTaskModels id model
            | _ when model.Operator.Supported -> park intent model
            | _ ->
                { model with
                    Operator =
                        { model.Operator with
                            Stage = OperatorAwaitSupport(modeOf intent)
                            Intent = Some intent
                            Notice = "Checking adapter support…" } },
                []
        | RequestOperator _ -> fail "Connect to Axol first." model
        | OperatorRetry when not model.Operator.Supported -> fail "Reconnect the matching app and adapter." model
        | OperatorRetry ->
            match model.Operator.Intent with
            | Some(StartOperatorTask id) -> checkTaskModels id model
            | Some intent -> park intent model
            | _ -> model, []
        | OperatorParked(token, result) when model.Operator.Token = Some token ->
            match result, model.Operator.Intent with
            | Error reason, _ -> fail reason model
            | Ok _, Some intent ->
                let mode = modeOf intent

                { model with
                    Operator =
                        { model.Operator with
                            Stage = OperatorPreparing mode
                            Notice = "Preparing…" } },
                [ command
                      "prepare"
                      {| token = string token
                         mode =
                          (if intent = AdjustTableHeight then "lift"
                           elif mode = ArmsMode then "arms"
                           else "wheels")
                         minimum_tip_height =
                          match intent with
                          | MoveOperatorPose _ when model.PosePanel.SceneChecks = OverridePoseScene -> None
                          | _ ->
                              TaskWorkspace.minimumTipHeight model.Workspace model.Policy
                              |> Result.defaultWith invalidOp
                         tip_height_version = Axol.Motion.SurfacePolicy.Version
                         gripper_surface_margin = Axol.Motion.SurfacePolicy.Margin
                         gripper_surface_geometry = Axol.Motion.SurfacePolicy.GeometryId
                         solved_joint_version =
                          (match intent with
                           | StartOperatorTask _ when model.Operator.JetsonNamedPoses -> Some 1
                           | _ -> None)
                         initialize_grippers =
                          (match intent with
                           | StartOperatorTask _ -> true
                           | _ -> false) |} ]
            | _ -> model, []
        | OperatorBasePrepared(token, Error reason) when model.Operator.Token = Some token -> fail reason model
        | SaveOperatorTable when model.Session.Stage <> Ready -> fail "Connect before saving the measured table." model
        | SaveOperatorTable when model.Workspace.TableMode <> MeasuredTable ->
            fail "Select Measured to save a table footprint." model
        | SaveOperatorTable ->
            match PolicyTrial.workspace model.Policy with
            | Error reason -> fail reason model
            | Ok _ -> model, [ command "table" {| workspace = environment model |} ]
        | OperatorWire raw ->
            try
                use document = JsonDocument.Parse raw
                let root = document.RootElement

                let text name =
                    (root.GetProperty(name: string).GetString()
                     |> Option.ofObj
                     |> Option.defaultValue "")

                let token =
                    match root.TryGetProperty "token" with
                    | true, value ->
                        value.GetString()
                        |> Option.ofObj
                        |> Option.bind (fun v ->
                            match Guid.TryParse v with
                            | true, id -> Some id
                            | _ -> None)
                    | _ -> None

                let stage = text "stage"

                if
                    stage = "lift_checked"
                    && token.IsSome
                    && token = model.Operator.Token
                    && model.Operator.Request = Some(root.GetProperty("request_id").GetGuid())
                then
                    { model with
                        Operator =
                            { model.Operator with
                                Request = None
                                Intent = None
                                Stage = OperatorInactive
                                Notice =
                                    if
                                        (model.Runtime.Robot
                                         |> Option.bind _.Lift
                                         |> Option.exists (fun l ->
                                             l.Frame = root.GetProperty("frame").GetInt64()
                                             && l.LastRaise = token
                                             && not l.Moving))
                                    then
                                        text "message"
                                    else
                                        "Depth result expired because the robot frame changed." } },
                    []
                elif stage = "pose_preview" then
                    let request = Guid.Parse(text "request_id")

                    if model.Operator.Request <> Some request then
                        model, []
                    elif
                        model.Operator.DepthRequest = Some request
                        && not (root.TryGetProperty "depth_grid" |> fst)
                    then
                        fail "The adapter returned a Table ready preview without its depth capture." model
                    else
                        let wire =
                            JsonSerializer.Serialize
                                {| kind = "task_preparation"
                                   supported = true
                                   stage = "review_default"
                                   carry_available = false
                                   message = "Preview ready"
                                   carry_policy = "forward_fold_v1"
                                   default_pose_policy = Axol.Motion.DefaultPose.policy
                                   plan = root.GetProperty "preview" |}

                        match Preparation.decode wire with
                        | Error reason -> fail reason model
                        | Ok reply ->
                            match reply.Plan with
                            | None -> fail "No pose preview returned." model
                            | Some plan ->
                                let moving = root.GetProperty("execute").GetBoolean()
                                let depth = depthOverlay request false root
                                let review = depth |> Option.bind _.Review

                                let showTarget =
                                    not moving
                                    && review.IsNone
                                    && (match plan.Kind with
                                        | MoveToDefault _ -> true
                                        | _ -> false)

                                let adjustment =
                                    match root.GetProperty("preview").TryGetProperty "surface_adjustment" with
                                    | true, value ->
                                        let lift = value.GetProperty("maximum_lift_m").GetDouble() * 1000.
                                        $" · upward detour ≤ {lift:F1} mm"
                                    | _ ->
                                        match root.GetProperty("preview").TryGetProperty "table_ready_surface" with
                                        | true, value -> $" · lowest target surface {value.GetDouble():F3} m"
                                        | _ -> ""

                                let adjustment =
                                    if (root.GetProperty("preview").TryGetProperty "pose_retraction" |> fst) then
                                        " · lifts clear first"
                                    else
                                        adjustment

                                { model with
                                    Operator =
                                        { model.Operator with
                                            Request = None
                                            Intent = None
                                            ExecutingPoseId = if moving then Some plan.Id else None
                                            Notice =
                                                if review |> Option.exists _.RaisedReady then
                                                    $"Review upward route to normal clearance · {plan.Duration:F0} s"
                                                elif review |> Option.exists _.ReducedMargin then
                                                    $"Review the 2 mm tabletop margin · planned move {plan.Duration:F0} s · preview 4 s"
                                                elif review.IsSome then
                                                    $"Review the marked cells · planned move {plan.Duration:F0} s · preview 4 s"
                                                elif
                                                    moving
                                                    && (root.GetProperty("preview").TryGetProperty "pose_retraction"
                                                        |> fst)
                                                then
                                                    $"Moving to Table ready · ~{plan.Duration:F0} s · lifts clear first"
                                                else
                                                    (if moving then "Moving…" else "Preview ready") + adjustment }
                                    Workspace =
                                        { model.Workspace with
                                            Preparation =
                                                { model.Workspace.Preparation with
                                                    Plan = Some plan
                                                    Stage = PreparationIdle }
                                            Visualization =
                                                VisualizationReady
                                                    { Generation =
                                                        model.Arms.Telemetry
                                                        |> Option.map _.Generation
                                                        |> Option.defaultValue Guid.Empty
                                                      ModelId = plan.ModelId
                                                      Duration = if review.IsSome then 4. else plan.Duration
                                                      Links = plan.Links
                                                      GrippersMeasured = true
                                                      SurfaceAudit = None
                                                      IllustratedPose = None
                                                      Depth = depth
                                                      CorrectedLinks = [] }
                                            PreviewPosition = if showTarget then 1. else 0.
                                            PreviewPlaying = review.IsSome
                                            PreviewStarted = Stopwatch.GetTimestamp()
                                            PreviewCompleted = false
                                            ShowVisualization =
                                                showTarget
                                                || plan.Kind = SplayClearance
                                                || review.IsSome
                                                || model.Workspace.ShowVisualization
                                            ShowSimulation = true } },
                                []
                elif
                    stage = "splay_started"
                    && token = model.Operator.Token
                    && model.Operator.Request = Some(root.GetProperty("request_id").GetGuid())
                then
                    { model with
                        Operator =
                            { model.Operator with
                                Request = None
                                Notice = "Splaying elbows…" }
                        Workspace =
                            { model.Workspace with
                                Preparation =
                                    { model.Workspace.Preparation with
                                        Plan = None } } },
                    []
                elif
                    stage = "stereo_started"
                    && token = model.Operator.Token
                    && model.Operator.Request = Some(root.GetProperty("request_id").GetGuid())
                then
                    { model with
                        Operator =
                            { model.Operator with
                                Intent = None
                                Notice =
                                    match root.TryGetProperty "raised_ready", root.TryGetProperty "reduced_margin" with
                                    | (true, value), _ when value.ValueKind = JsonValueKind.True ->
                                        "Raising to Table ready · normal clearance at destination"
                                    | _, (true, value) when value.ValueKind = JsonValueKind.True ->
                                        "Moving to Table ready · one-time clearance override"
                                    | _ -> "Moving to Table ready · one-time stereo override" } },
                    []
                elif stage = "pose_complete" && token = model.Operator.Token then
                    { model with
                        Operator =
                            { model.Operator with
                                Request = None
                                Intent = None
                                Notice = "Holding" } },
                    []
                elif stage = "table_saved" then
                    { model with
                        Operator =
                            { model.Operator with
                                Notice = "Table saved for the current parked frame." } },
                    []
                elif stage = "failed" then
                    let request =
                        match root.TryGetProperty "request_id" with
                        | true, value when value.ValueKind <> JsonValueKind.Null -> Some(value.GetGuid())
                        | _ -> None

                    // A rejection may arrive after operator authority changed. The pending
                    // request ID identifies its failure without granting movement authority.
                    if
                        request <> model.Operator.Request
                        || (request.IsNone && token <> model.Operator.Token)
                    then
                        model, []
                    else
                        let model =
                            match root.TryGetProperty "diagnostics" with
                            | true, entries when
                                entries.ValueKind = JsonValueKind.Array && entries.GetArrayLength() <= 32
                                ->
                                { model with
                                    Workspace =
                                        { model.Workspace with
                                            TaskDiagnostics =
                                                entries.EnumerateArray() |> Seq.map _.GetRawText() |> Seq.toList } }
                            | _ -> model

                        let model =
                            match request with
                            | Some id ->
                                let visualization = rejectedVisualization id root model

                                let illustrate =
                                    match visualization with
                                    | VisualizationReady view -> view.IllustratedPose.IsSome
                                    | _ -> false

                                { model with
                                    Workspace =
                                        { model.Workspace with
                                            Visualization = visualization
                                            Preparation =
                                                { model.Workspace.Preparation with
                                                    Plan = None }
                                            Preview = None
                                            PreviewPosition = 0.
                                            PreviewPlaying = illustrate
                                            PreviewCompleted = false
                                            PreviewStarted = Stopwatch.GetTimestamp()
                                            ShowVisualization = illustrate || model.Workspace.ShowVisualization
                                            ShowSimulation = true } }
                            | None -> model

                        fail (text "reason") model
                elif token <> model.Operator.Token then
                    model, []
                elif
                    stage = "ready"
                    && model.Operator.Stage
                       <> OperatorPreparing(if text "mode" = "wheels" then WheelsMode else ArmsMode)
                then
                    // Only the outstanding prepare may consume this receipt. A
                    // duplicate must not replace an already-dispatched pose.
                    model, []
                elif stage = "ready" then
                    let mode = if text "mode" = "wheels" then WheelsMode else ArmsMode
                    let initialized = root.GetProperty("grippers_initialized").GetBoolean()

                    if
                        mode = WheelsMode
                        || (text "mode" = "lift" && model.Operator.Intent = Some AdjustTableHeight)
                    then
                        let lift = text "mode" = "lift"
                        let b = root.GetProperty "binding"

                        let str name =
                            b.GetProperty(name: string).GetString()
                            |> Option.ofObj
                            |> Option.defaultValue ""

                        let binding =
                            { Token = Guid.Parse(str "token")
                              ArmGeneration = Guid.Parse(str "arm_generation")
                              ArmEpoch = b.GetProperty("arm_epoch").GetInt64()
                              ModelId = str "model_id"
                              PoseDigest = str "pose_digest" }

                        { model with
                            Operator =
                                { model.Operator with
                                    Stage =
                                        (if lift then
                                             OperatorAdjustingHeight binding
                                         else
                                             OperatorWaitingNeutral binding)
                                    Intent = None
                                    GrippersInitialized = initialized
                                    Notice =
                                        (if lift then
                                             "Parking for height adjustment…"
                                         else
                                             "Release keys to enable driving.") } },
                        [ (if lift then
                               PrepareLiftBase binding
                           else
                               PrepareOperatorBase binding) ]
                    else
                        performIntent
                            { model with
                                Operator =
                                    { model.Operator with
                                        Stage = OperatorReady ArmsMode
                                        GrippersInitialized = initialized
                                        Notice = "Holding" } }
                else
                    model, []
            with error ->
                fail ("Operator response: " + error.Message) model
        | _ -> model, []

    let synchronize message (model: Model) : Model * WorkspaceEffect list =
        match message, model.Operator.Stage with
        | Work(TaskCompletionModeChanged _), _ when model.Workspace.Run.IsSome -> model, []
        | (PolicyEndpointChanged _ | Work(VerifierUrlChanged _ | VerifierModelChanged _ | TaskCompletionModeChanged _)),
          _ when
            model.Workspace.Run.IsSome
            || (match model.Operator.Intent with
                | Some(StartOperatorTask _) -> true
                | _ -> false)
            ->
            { model with
                Operator =
                    { model.Operator with
                        Stage = OperatorInactive
                        Token = None
                        Intent = None
                        Request = None
                        Notice = "Model settings changed · Start again" } },
            [ CancelTaskRequests; FreezeTaskTransports ]
        | ArmsChanged(ArmsInspected(reason, _)), _
        | ControlsSampled(_, ArmsInspected(reason, _)), _
        | ArmsChanged(ArmsOffline reason), _
        | ControlsSampled(_, ArmsOffline reason), _ when
            model.Session.Stage = Ready
            && (model.Operator.Supported
                || model.Operator.Token.IsSome
                || model.Operator.Request.IsSome)
            ->
            lostArmConnection reason model
        | Work(TaskCardModeChanged(id, _)), _ when model.Operator.Intent = Some(StartOperatorTask id) ->
            { model with
                Operator =
                    { model.Operator with
                        Stage = OperatorInactive
                        Token = None
                        Intent = None
                        Request = None
                        Notice = "Task mode changed · Start again" } },
            [ FreezeTaskTransports ]
        | (Work(TaskTableModeChanged _ | TipHeightEnabledChanged _) | PolicyTableHeightChanged _ | PolicyTableFootprintChanged _),
          _ when
            model.Operator.Supported
            && (model.Operator.Token.IsSome
                || model.Operator.Request.IsSome
                || model.Workspace.Run.IsSome)
            ->
            { model with
                Operator =
                    { model.Operator with
                        Stage = OperatorInactive
                        Token = None
                        Intent = None
                        Request = None
                        Notice = "Settings changed · holding" } },
            [ FreezeTaskTransports ]

        | SessionChanged session, _ when session.Stage <> Ready ->
            { model with
                Operator = OperatorStateDefaults.empty
                PosePanel =
                    { model.PosePanel with
                        SceneChecks = CheckPoseScene } },
            []
        | (Disconnect | SelectRobotMode _ | ControlStopObserved WindowClosing), _ ->
            { model with
                Operator = OperatorStateDefaults.empty
                PosePanel =
                    { model.PosePanel with
                        SceneChecks = CheckPoseScene } },
            []
        | (Stop | Work FreezeRobot | ControlStopObserved KeyboardStop), _ ->
            { model with
                Operator =
                    { model.Operator with
                        Stage = OperatorInactive
                        Token = None
                        Intent = None
                        Request = None
                        Notice = "Holding · select a mode to reactivate" } },
            []
        | ControlStopObserved(WindowDeactivated | TextEntryFocused), OperatorCheckingModels _ ->
            { model with
                Operator =
                    { model.Operator with
                        Stage = OperatorInactive
                        Token = None
                        Request = None
                        Intent = None
                        Notice = "Start cancelled while checking models · Start again when ready" } },
            []
        | ControlStopObserved(WindowDeactivated | TextEntryFocused),
          (OperatorReady WheelsMode | OperatorWaitingNeutral _ | OperatorAdjustingHeight _) ->
            { model with
                Operator =
                    { model.Operator with
                        Stage = OperatorInactive
                        Token = None
                        Intent = None
                        Notice = "Wheels stopped · select Wheels to reactivate" } },
            [ FreezeTaskTransports ]
        | _, OperatorAwaitSupport _ when model.Operator.Supported ->
            match model.Operator.Intent with
            | Some intent -> park intent model
            | _ -> model, []
        | _, OperatorAwaitSupport _ when model.Workspace.RobotReady ->
            fail "Reconnect the updated app and adapter for Arms / Wheels support." model
        | _, OperatorAdjustingHeight _ when not (liftPanelVisible model) ->
            { model with
                Operator =
                    { model.Operator with
                        Stage = OperatorInactive
                        Token = None
                        Request = None
                        Notice = "Height adjustment stopped." } },
            [ FreezeTaskTransports ]
        | _, OperatorAdjustingHeight binding when model.Operator.Request.IsNone ->
            match model.Runtime.Robot |> Option.bind _.Lift with
            | Some lift when
                lift.LastRaise = Some binding.Token
                && lift.Token.IsNone
                && not lift.Moving
                && lift.Percent.IsSome
                ->
                let id = Guid.NewGuid()

                { model with
                    Operator =
                        { model.Operator with
                            Request = Some id
                            Notice = "Lift stopped · checking fresh depth…" }
                    Workspace =
                        { model.Workspace with
                            Visualization = NoVisualization
                            Preparation = Preparation.empty
                            Preview = None
                            PreviewPlaying = false } },
                [ command
                      "lift_check"
                      {| operator_token = binding.Token
                         request_id = id
                         frame = lift.Frame |} ]
            | Some lift when lift.IdleEnd = Some binding.Token ->
                fail
                    (model.Runtime.Robot
                     |> Option.map _.Reason
                     |> Option.defaultValue "Lift hold ended. Prepare again.")
                    model
            | _ when model.Runtime.Error.IsSome -> fail model.Runtime.Error.Value model
            | _ -> model, []
        | _, OperatorWaitingNeutral binding ->
            match model.Runtime.Robot, model.Arms.Telemetry with
            | Some robot, Some arm when robot.Armed && arm.Phase = OperatorWheelHold && binding.ArmEpoch = arm.Epoch ->
                { model with
                    Operator =
                        { model.Operator with
                            Stage = OperatorReady WheelsMode
                            Notice = "Wheels ready · Shift + direction to drive" } },
                []
            | _ -> model, []
        | _, OperatorReady ArmsMode when
            model.Operator.Notice.StartsWith("Moving", StringComparison.Ordinal)
            && (model.Arms.Telemetry
                |> Option.exists (fun arm -> arm.Phase = HoldingArms && arm.Plan.IsNone))
            ->
            let reason = model.Arms.Telemetry.Value.Reason
            let reached = reason.StartsWith("Target reached", StringComparison.Ordinal)

            { model with
                Error = (if reached then None else Some reason)
                Operator =
                    { model.Operator with
                        Stage = (if reached then OperatorReady ArmsMode else OperatorInactive)
                        Token = (if reached then model.Operator.Token else None)
                        Intent = None
                        Request = None
                        Notice = (if reached then "Holding" else "Stopped: " + reason) } },
            []
        | _, OperatorReady ArmsMode when model.Operator.Intent.IsSome && model.Operator.Request.IsNone ->
            performIntent model
        | _, OperatorReady WheelsMode when model.Runtime.Robot |> Option.exists (fun r -> not r.Armed) ->
            { model with
                Operator =
                    { model.Operator with
                        Stage = OperatorInactive
                        Token = None
                        Notice = "Wheels stopped · select Wheels to reactivate" } },
            []
        | _, _ when
            model.Session.Stage = Ready
            && model.Workspace.Run.IsNone
            && model.Workspace.MotionReady = NotChecked
            ->
            { model with
                Workspace =
                    { model.Workspace with
                        MotionReady = CheckingService } },
            [ ProbeTaskMotion model.Policy.Endpoint ]
        | _, _ -> model, []
