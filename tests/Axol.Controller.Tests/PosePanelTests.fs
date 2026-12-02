namespace Axol.Controller.Tests

open System
open System.Diagnostics
open Axol.Client
open Axol.Controller
open Xunit

module PosePanelTests =
    [<Fact>]
    let ``An immediate pose stop clears planning without a sampled moving state`` () =
        let initial = TaskFixtures.ready ReviewInference
        let arm = initial.Arms.Telemetry.Value
        let request = Guid.NewGuid()
        let reason = "Motion paused: Control-loop gap 98.1 ms exceeds 50 ms"

        let pending =
            { initial with
                Operator =
                    { initial.Operator with
                        Supported = true
                        Stage = OperatorReady ArmsMode
                        Request = Some request
                        Notice = "Planning…" } }

        let wire =
            System.Text.Json.JsonSerializer.Serialize
                {| kind = "task_motion_diagnostics"
                   request_id = request
                   generation = arm.Generation
                   reason = reason
                   diagnostics = [| {| kind = "stop"; reason = reason |} |] |}

        let stopped, effects = TaskState.update (TaskWireReceived wire) pending
        Assert.Equal(OperatorProblem reason, stopped.Operator.Stage)
        Assert.Equal(None, stopped.Operator.Request)
        Assert.Equal(reason, stopped.Operator.Notice)
        Assert.Equal(Some reason, stopped.Error)
        Assert.Empty effects

        Assert.Contains(
            ControllerNotifications.transition (PolicyDataReceived wire) pending stopped,
            function
            | ErrorNotification item -> item.Message = reason && item.PoseControls
            | _ -> false
        )

        let stale, effects =
            OperatorControls.update (OperatorMotionStopped(Guid.NewGuid(), arm.Generation, reason)) pending

        Assert.Equal(pending, stale)
        Assert.Empty effects

        let stale, effects =
            OperatorControls.update (OperatorMotionStopped(request, Guid.NewGuid(), reason)) pending

        Assert.Equal(pending, stale)
        Assert.Empty effects

    [<Fact>]
    let ``column preparation never arms wheels and a finished raise requests exactly one depth inspection`` () =
        let initial = TaskFixtures.ready ReviewInference
        let arm = initial.Arms.Telemetry.Value

        let height =
            { MaximumHoldSeconds = 3.
              Percent = Some 75.
              Neutral = false
              Issue = None
              Moving = false
              Commanded = false
              Token = None
              IdleEnd = None
              LastRaise = None
              LastAttempt = None
              Frame = 1L }

        let robot =
            { initial.Runtime.Robot.Value with
                Lift = Some height }

        let visible =
            { initial with
                RobotSection = RobotBaseAndLift
                Workspace =
                    { initial.Workspace with
                        Page = ManualPage }
                Runtime =
                    { initial.Runtime with
                        Robot = Some robot }
                Operator =
                    { initial.Operator with
                        Supported = true }
                PosePanel =
                    { initial.PosePanel with
                        IsOpen = false
                        Expanded = Set.singleton "CenterLift" } }

        let start model =
            OperatorControls.update (RequestOperator AdjustTableHeight) model

        Assert.Empty(start initial |> snd)
        let parking, effects = start visible
        let token = parking.Operator.Token.Value
        Assert.Contains(ParkForOperator token, effects)

        let preparing, eff =
            OperatorControls.update (OperatorParked(token, Ok robot)) parking

        match Assert.Single eff with
        | SendTaskCommand(_, "task_operator_prepare", raw) ->
            use d = System.Text.Json.JsonDocument.Parse raw
            Assert.Equal("lift", d.RootElement.GetProperty("mode").GetString())
            Assert.False(d.RootElement.GetProperty("initialize_grippers").GetBoolean())
        | other -> failwithf "Unexpected %A" other

        let bind =
            {| token = token
               arm_generation = arm.Generation
               arm_epoch = arm.Epoch
               model_id = arm.ModelId
               pose_digest = String.replicate 64 "b" |}

        let wire =
            System.Text.Json.JsonSerializer.Serialize
                {| stage = "ready"
                   mode = "lift"
                   token = token
                   binding = bind
                   grippers_initialized = false |}

        let held, eff = OperatorControls.update (OperatorWire wire) preparing

        match Assert.Single eff with
        | PrepareLiftBase b -> Assert.Equal(token, b.Token)
        | other -> failwithf "Unexpected wheel authority %A" other

        let board =
            { robot with
                Lift =
                    Some
                        { height with
                            LastRaise = Some token
                            Frame = 2L } }

        let stopped =
            { held with
                Runtime = { held.Runtime with Robot = Some board } }

        let refresh model =
            OperatorControls.synchronize (Work(TaskClock 0L)) model

        let expired =
            { robot with
                Lift = Some { height with IdleEnd = Some token }
                Reason = "Lift input expired; prepare again" }

        let ended, commands =
            refresh
                { held with
                    Runtime =
                        { held.Runtime with
                            Robot = Some expired } }

        Assert.Equal(OperatorProblem expired.Reason, ended.Operator.Stage)
        Assert.Empty commands

        let checking, eff = refresh stopped

        match Assert.Single eff with
        | SendTaskCommand(_, "task_operator_lift_check", _) -> ()
        | other -> failwithf "Unexpected %A" other

        Assert.Empty(refresh checking |> snd)

        let _, closed = refresh { held with RobotSection = RobotJoints }

        Assert.Contains(FreezeTaskTransports, closed)

    [<Fact>]
    let ``pose navigation preserves draft and authority and sends no effects`` () =
        let initial = TaskFixtures.ready ReviewInference

        let initial =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Page = ManualPage
                        Draft = "Keep this task" } }

        let apply message model =
            let next, effects = ControllerState.update (PoseControls message) model
            Assert.Empty effects
            Assert.Equal(initial.Arms, next.Arms)
            Assert.Equal(initial.Workspace.Draft, next.Workspace.Draft)
            next

        let opened = apply (OpenPosePanel None) initial
        Assert.Equal(PosesTab, opened.PosePanel.Tab)
        Assert.True opened.PosePanel.Selected.IsNone
        let selected = apply (SelectDefaultPose Axol.Motion.VrReady) opened
        Assert.Equal(Some Axol.Motion.VrReady, selected.PosePanel.Selected)
        let advanced = apply (SelectPosePanelTab AdvancedPosesTab) selected
        let setup = apply EditPoseTable advanced
        Assert.Equal(SetupPage, setup.Workspace.Page)
        Assert.Contains("SetupAdvanced", setup.PosePanel.Expanded)
        let returned = apply ReturnToPosePanel setup
        Assert.True returned.PosePanel.IsOpen
        Assert.Equal(ManualPage, returned.Workspace.Page)
        let closed = apply ClosePosePanel returned
        Assert.False closed.PosePanel.IsOpen
        Assert.Equal(ManualPage, closed.Workspace.Page)

    [<Fact>]
    let ``invalid measured footprint never sends a save command`` () =
        let m = TaskFixtures.ready ReviewInference

        let model =
            { m with
                Workspace =
                    { m.Workspace with
                        TableMode = MeasuredTable }
                Policy = { m.Policy with TableFootprint = "" } }

        let failed, effects = OperatorControls.update SaveOperatorTable model
        Assert.Empty effects
        Assert.Contains("footprint", failed.Operator.Notice)

    [<Fact>]
    let ``review locks destination selection and reopening finds the active workflow`` () =
        let model, plan = PreparationFixtures.review ()

        let defaults =
            { plan with
                Kind = MoveToDefault Axol.Motion.TableReady }

        let model =
            { model with
                Workspace =
                    { model.Workspace with
                        Preparation =
                            { model.Workspace.Preparation with
                                Plan = Some defaults } } }

        let next, effects =
            ControllerState.update (PoseControls(SelectDefaultPose Axol.Motion.VrReady)) model

        Assert.Empty effects
        Assert.Equal(model.PosePanel.Selected, next.PosePanel.Selected)
        let opened = ControllerState.update (PoseControls(OpenPosePanel None)) next |> fst
        Assert.Equal(PosesTab, opened.PosePanel.Tab)
        Assert.Equal(ReviewPoseRoute, (PosePresentation.derive opened).Step)
        let cancelled, _ = PreparationState.update CancelPreparation opened
        Assert.False cancelled.Workspace.Preparation.EnvelopeClear
        Assert.True cancelled.Workspace.Preparation.Plan.IsNone

    [<Fact>]
    let ``capability recheck preserves the reviewed route and clearance`` () =
        let model, plan = PreparationFixtures.review ()

        let model =
            { model with
                Workspace =
                    { model.Workspace with
                        Preparation =
                            { model.Workspace.Preparation with
                                EnvelopeClear = true } } }

        let checking, effects = PreparationState.update CheckPreparationSupport model
        Assert.Single effects |> ignore
        Assert.Equal(ReviewingPreparation, checking.Workspace.Preparation.Stage)

        let raw =
            PreparationFixtures.feedback "idle" PreparationFixtures.absent PreparationFixtures.absent

        let next, _ = PreparationState.feedback raw checking
        Assert.Equal(ReviewingPreparation, next.Workspace.Preparation.Stage)
        Assert.Equal(Some plan, next.Workspace.Preparation.Plan)
        Assert.True next.Workspace.Preparation.EnvelopeClear
        Assert.Equal(SupportAvailable, next.Workspace.Preparation.Support)

    [<Fact>]
    let ``automatic support probe is once per session and timeout does not change workflow`` () =
        let model = TaskFixtures.ready ReviewInference

        let arm =
            { model.Arms.Telemetry.Value with
                CapturedAt = Stopwatch.GetTimestamp() }

        let model = { model with Arms = ArmsConnected arm }
        let next, effects = PreparationState.synchronizeSupport model
        Assert.Single effects |> ignore
        Assert.Empty(PreparationState.synchronizeSupport next |> snd)

        let expired =
            { next with
                Workspace =
                    { next.Workspace with
                        Preparation =
                            { next.Workspace.Preparation with
                                Support =
                                    SupportChecking(arm.Generation, Stopwatch.GetTimestamp() - 9L * Stopwatch.Frequency) } } }

        let timedOut, _ = PreparationState.synchronizeSupport expired
        Assert.Equal(model.Workspace.Preparation.Stage, timedOut.Workspace.Preparation.Stage)

        Assert.True(
            match timedOut.Workspace.Preparation.Support with
            | SupportUnavailable _ -> true
            | _ -> false
        )

        Assert.Empty(PreparationState.synchronizeSupport timedOut |> snd)

    [<Fact>]
    let ``pose setup progresses through confirmation enabling and planning separately`` () =
        let model = TaskFixtures.ready ReviewInference

        let arm =
            { model.Arms.Telemetry.Value with
                Phase = ReadOnlyArms
                Enabled = false
                Plan = None }

        let model =
            { model with
                Arms = ArmsConnected arm
                ClearWorkspace = false
                PosePanel =
                    { PosePanelState.empty with
                        IsOpen = true
                        Selected = Some Axol.Motion.VrReady }
                Workspace =
                    { model.Workspace with
                        Preparation =
                            { Preparation.empty with
                                Supported = Some true
                                DefaultsSupported = true
                                Support = SupportAvailable } } }

        Assert.Equal(ConfirmPoseWorkspace, (PosePresentation.derive model).Step)

        let located =
            PreparationState.update (ConfirmDefaultLocation DefaultAwayFromTable) model
            |> fst

        Assert.Equal(ConfirmSupervision, (PosePresentation.derive located).Step)
        let confirmed = { located with ClearWorkspace = true }
        Assert.Equal(EnablePoseHold, (PosePresentation.derive confirmed).Step)

        let held =
            { confirmed with
                Arms =
                    ArmsConnected
                        { arm with
                            Phase = HoldingArms
                            Enabled = true } }

        Assert.Equal(PlanPoseRoute, (PosePresentation.derive held).Step)

    [<Fact>]
    let ``discarded preparation cannot briefly appear as an ordinary manual Start`` () =
        let model, _ = PreparationFixtures.review ()
        let cancelled, _ = PreparationState.update CancelPreparation model
        Assert.True cancelled.PosePanel.PreparationPlanId.IsSome
        Assert.NotEqual(ReviewPoseRoute, (PosePresentation.derive cancelled).Step)
        Assert.Empty(ControllerState.update StartReviewedPlan cancelled |> snd)

    [<Fact>]
    let ``startup capability probes are serialized after the task reply`` () =
        let model = TaskFixtures.ready ReviewInference

        let model =
            { model with
                Workspace =
                    { model.Workspace with
                        RobotReady = false }
                Arms =
                    ArmsConnected
                        { model.Arms.Telemetry.Value with
                            CapturedAt = Stopwatch.GetTimestamp() } }

        Assert.Empty(PreparationState.synchronizeSupport model |> snd)

        let reply =
            "{\"kind\":\"task_capabilities\",\"version\":1,\"continuous\":true,\"return_to_start\":true}"

        let next, effects = TaskState.update (TaskWireReceived reply) model
        Assert.Single effects |> ignore

        Assert.True(
            match next.Workspace.Preparation.Support with
            | SupportChecking _ -> true
            | _ -> false
        )

        Assert.Empty(PreparationState.synchronizeSupport next |> snd)

        let failure =
            TaskCommandQueued(Guid.Empty, "task_preparation_capabilities", Error "Busy; retry")

        let failed, _ = TaskState.update failure next
        Assert.Equal(SupportUnavailable "Busy; retry", failed.Workspace.Preparation.Support)

    [<Fact>]
    let ``manual positioning input follows the visible tab from either entry page`` () =
        let model, _ = PreparationFixtures.review ()
        let binding = PreparationFixtures.binding model

        let arms =
            ArmsConnected
                { model.Arms.Telemetry.Value with
                    Phase = PositioningHoldingArms
                    Plan = None }

        let panel =
            { PosePanelState.empty with
                IsOpen = true
                Tab = PositionRobotTab }

        let context =
            { Active = true
              Minimized = false
              EditingText = false }

        let workspace =
            { model.Workspace with
                Preparation =
                    { model.Workspace.Preparation with
                        Stage = PositioningHold binding } }

        for page in [ TasksPage; ManualPage ] do
            Assert.True(PositioningInput.permitted context panel { workspace with Page = page } arms)

        for other in [ PosesTab; AdvancedPosesTab ] do
            Assert.False(PositioningInput.permitted context { panel with Tab = other } workspace arms)

        Assert.False(PositioningInput.permitted context { panel with IsOpen = false } workspace arms)

        for blocked in
            [ { context with Active = false }
              { context with Minimized = true }
              { context with EditingText = true } ] do
            Assert.False(PositioningInput.permitted blocked panel workspace arms)

        Assert.False(
            PositioningInput.permitted
                context
                panel
                { workspace with
                    Preparation = Preparation.empty }
                arms
        )

        for invalid in
            [ { arms.Telemetry.Value with
                  Epoch = binding.ArmEpoch + 1L }
              { arms.Telemetry.Value with
                  Phase = HoldingArms }
              { arms.Telemetry.Value with
                  Fault = Some "Tracking fault" } ] do
            Assert.False(PositioningInput.permitted context panel workspace (ArmsConnected invalid))

    [<Fact>]
    let ``stereo exception requires the identical visible current held review and is single use`` () =
        let initial, original = PreparationFixtures.review ()

        let plan =
            { original with
                Kind = MoveToDefault Axol.Motion.TableReadySplayed }

        let arm =
            { initial.Arms.Telemetry.Value with
                Phase = HoldingArms
                Plan = None }

        let capture = Guid.NewGuid()
        let bits = Array.zeroCreate<byte> 8400

        for i in 0..3 do
            bits[i * 6] <- 1uy

        let grid =
            Axol.Motion.PoseDepthGrid.Read(
                capture,
                System.Text.Json.JsonSerializer.SerializeToElement
                    {| version = 1
                       request = capture
                       occupied = bits |}
            )

        let review =
            { PlanId = plan.Id
              Digest = plan.Digest
              Capture = capture
              Generation = arm.Generation
              Epoch = arm.Epoch
              Held = true
              ReducedMargin = true
              RaisedReady = false
              ExpiresAt = Stopwatch.GetTimestamp() + 30L * Stopwatch.Frequency
              Conflicts = [] }

        let withReview value =
            { TrainingReadyPose.visualization arm.Generation with
                Depth =
                    Some
                        { Grid = grid
                          Blocked = None
                          PostureOnly = false
                          HeightOverrideAvailable = false
                          Review = Some value } }
            |> VisualizationReady

        let model =
            { initial with
                Mode = RealRobot
                Arms = ArmsConnected arm
                Operator =
                    { initial.Operator with
                        Supported = true
                        DepthSupported = true
                        StereoReviewSupported = true
                        SplayedTableReadySupported = true
                        PreviewDestination = Some Axol.Motion.TableReadySplayed
                        DepthRequest = Some capture
                        Token = Some(Guid.NewGuid()) }
                PosePanel =
                    { initial.PosePanel with
                        IsOpen = true
                        Selected = Some Axol.Motion.TableReadySplayed
                        SplayTableReady = true }
                Workspace =
                    { initial.Workspace with
                        Preparation =
                            { initial.Workspace.Preparation with
                                Plan = Some plan
                                Stage = PreparationIdle }
                        ShowVisualization = true
                        ShowSimulation = true
                        Visualization = withReview review } }

        let heightBlock =
            System.Text.Json.JsonSerializer.Serialize
                {| stage = "failed"
                   token = model.Operator.Token.Value
                   request_id = capture
                   reason = "Scene height clearance: left elbow is within the tabletop margin"
                   height_override_available = true
                   depth_grid =
                    {| version = 1
                       request = capture
                       occupied = bits |}
                   depth_pose = List.replicate 18 [ 0.; 0.; 0. ] |}

        let blocked, _ =
            OperatorControls.update
                (OperatorWire heightBlock)
                { model with
                    Operator =
                        { model.Operator with
                            Request = Some capture } }

        Assert.True((OperatorControls.stereoDepth blocked).Value.HeightOverrideAvailable)

        let _, previewEffects =
            OperatorControls.update (RequestOperator(ReviewStereoRoute true)) blocked

        match Assert.Single previewEffects with
        | SendTaskCommand(_, "task_operator_stereo_review", raw) ->
            use doc = System.Text.Json.JsonDocument.Parse raw
            Assert.True(doc.RootElement.GetProperty("reduced_margin").GetBoolean())
        | other -> failwithf "Unexpected effect %A" other

        let move id =
            OperatorControls.update (RequestOperator(MoveReviewedStereo id))

        let pending, effects = move plan.Id model

        match Assert.Single effects with
        | SendTaskCommand(_, "task_operator_stereo_move", raw) ->
            use doc = System.Text.Json.JsonDocument.Parse raw
            Assert.Equal(plan.Id, doc.RootElement.GetProperty("review_id").GetGuid())
            Assert.Equal(capture, doc.RootElement.GetProperty("capture_id").GetGuid())
            Assert.Equal(plan.Digest, doc.RootElement.GetProperty("review_digest").GetString())
            Assert.Equal("table_ready_splayed", doc.RootElement.GetProperty("destination").GetString())
            Assert.True(doc.RootElement.GetProperty("reduced_margin").GetBoolean())
        | other -> failwithf "Unexpected effect %A" other

        let request = pending.Operator.Request.Value

        let started =
            System.Text.Json.JsonSerializer.Serialize
                {| stage = "stereo_started"
                   token = pending.Operator.Token.Value
                   request_id = request |}

        let raisedStarted =
            System.Text.Json.JsonSerializer.Serialize
                {| stage = "stereo_started"
                   token = pending.Operator.Token.Value
                   request_id = request
                   raised_ready = true
                   reduced_margin = true |}

        let raising, raisingEffects =
            OperatorControls.update (OperatorWire raisedStarted) pending

        Assert.Contains("Raising to Table ready", raising.Operator.Notice)
        Assert.Contains("normal clearance", raising.Operator.Notice)
        Assert.Equal(Some request, raising.Operator.Request)
        Assert.Empty raisingEffects

        let moving, effects = OperatorControls.update (OperatorWire started) pending
        Assert.Equal(Some request, moving.Operator.Request)
        Assert.False(OperatorControls.poseActionsAvailable moving)
        Assert.Empty effects

        let reason = "Motion paused: Remote movement authority expired; 500 ms budget"

        let stale, _ =
            OperatorControls.update (OperatorMotionStopped(capture, arm.Generation, reason)) moving

        Assert.Equal(moving, stale)

        let stopped, effects =
            OperatorControls.update (OperatorMotionStopped(request, arm.Generation, reason)) moving

        Assert.Equal(OperatorProblem reason, stopped.Operator.Stage)
        Assert.Equal(reason, stopped.Operator.Notice)
        Assert.Equal(None, stopped.Operator.Request)
        Assert.Equal(None, stopped.Operator.Token)
        Assert.True(OperatorControls.poseActionsAvailable stopped)
        Assert.Empty effects

        let rejected id state = move id state |> snd |> Assert.Empty
        rejected plan.Id pending
        rejected (Guid.NewGuid()) model

        let changed, changeEffects =
            ControllerState.updateCore (PoseControls(SetTableReadySplay false)) model

        Assert.Empty changeEffects
        Assert.False(changed.PosePanel.SplayTableReady)
        Assert.Equal(NoVisualization, changed.Workspace.Visualization)
        rejected plan.Id changed

        rejected
            plan.Id
            { model with
                PosePanel = { model.PosePanel with IsOpen = false } }

        rejected
            plan.Id
            { model with
                Workspace =
                    { model.Workspace with
                        ShowVisualization = false } }

        for invalid in
            [ { review with ExpiresAt = 0L }
              { review with Held = false }
              { review with Epoch = arm.Epoch + 1L } ] do
            rejected
                plan.Id
                { model with
                    Workspace =
                        { model.Workspace with
                            Visualization = withReview invalid } }

    [<Fact>]
    let ``fold preview is explicitly arm preparation and never a base route`` () =
        Assert.Equal("Folded arms for driving", PosePresentation.destination RaiseToCarry)
        Assert.Equal("Start folding arms", PosePresentation.startLabel RaiseToCarry)
        let model, _ = PreparationFixtures.review ()

        let folding =
            { model with
                Workspace =
                    { model.Workspace with
                        Preparation =
                            { model.Workspace.Preparation with
                                Stage = ExecutingPreparation RaiseToCarry } } }

        Assert.Contains("base stays parked", (PosePresentation.derive folding).Status)


module TablePlaneTests =
    [<Fact>]
    let ``Preview height reference follows the configured tabletop without fabricating a footprint`` () =
        Assert.Equal(Some 0.57, TablePlane.height "0.570")

        for invalid in [ "NaN"; "Infinity"; ""; "2"; "-1" ] do
            Assert.Equal(None, TablePlane.height invalid)

        let corners = TablePlane.corners (Some 0.57) None
        Assert.Equal(5, corners.Length)
        Assert.All(corners, fun point -> Assert.Equal(0.57, point[2]))
        Assert.Equal<float list>(corners.Head, List.last corners)
        Assert.Empty(TablePlane.corners None None)

        let table: Axol.Client.PolicyWorkspace =
            { Height = 0.62
              Near = 0.12
              Far = 0.9
              Right = -0.4
              Left = 0.5 }

        let measured = TablePlane.corners (Some 0.57) (Some table)
        Assert.Equal<float list>([ 0.12; -0.4; 0.62 ], measured.Head)

    [<Fact>]
    let ``scene checkbox grants no authority clears previews and resets on disconnect`` () =
        let initial = TaskFixtures.ready ReviewInference

        let model =
            { initial with
                Operator =
                    { initial.Operator with
                        PreviewDestination = Some Axol.Motion.TableReady } }

        let changed, effects =
            ControllerState.update (PoseControls(SetPoseSceneChecks OverridePoseScene)) model

        Assert.Empty effects
        Assert.Equal(OverridePoseScene, changed.PosePanel.SceneChecks)
        Assert.Equal(model.Arms, changed.Arms)
        Assert.Equal(model.Workspace.TipHeightEnabled, changed.Workspace.TipHeightEnabled)
        Assert.True changed.Operator.PreviewDestination.IsNone

        let busy =
            { model with
                Operator =
                    { model.Operator with
                        Request = Some(Guid.NewGuid()) } }

        let locked, effects =
            ControllerState.update (PoseControls(SetPoseSceneChecks OverridePoseScene)) busy

        Assert.Empty effects
        Assert.Equal(CheckPoseScene, locked.PosePanel.SceneChecks)
        let disconnected, _ = OperatorControls.synchronize Disconnect changed
        Assert.Equal(CheckPoseScene, disconnected.PosePanel.SceneChecks)

    [<Fact>]
    let ``scene override previews both poses without preparing motors or requiring scene support`` () =
        let initial = TaskFixtures.ready ReviewInference

        let model =
            { initial with
                Operator =
                    { initial.Operator with
                        Supported = true
                        SceneOverrideSupported = true
                        SplayedTableReadySupported = true
                        DepthSupported = false
                        RetractionSupported = false }
                PosePanel =
                    { initial.PosePanel with
                        SceneChecks = OverridePoseScene }
                Workspace =
                    { initial.Workspace with
                        TipHeightEnabled = true
                        TipHeightSupported = false
                        TableMode = MeasuredTable }
                Policy =
                    { initial.Policy with
                        TableHeight = ""
                        TableFootprint = "" } }

        for target in [ Axol.Motion.VrReady; Axol.Motion.TableReady; Axol.Motion.TableReadySplayed ] do
            let preview, effects =
                OperatorControls.update (RequestOperator(PreviewOperatorPose target)) model

            Assert.Equal(model.Arms, preview.Arms)

            match Assert.Single effects with
            | SendTaskCommand(_, "task_operator_preview", raw) ->
                use doc = System.Text.Json.JsonDocument.Parse raw
                let root = doc.RootElement

                Assert.Equal(
                    Axol.Motion.PoseSceneOverride.policy,
                    root.GetProperty("pose_scene_override_policy").GetString()
                )

                Assert.Equal(0, root.GetProperty("pose_depth_version").GetInt32())
                Assert.False(root.GetProperty("pose_depth_observation").GetBoolean())
            | other -> failwithf "Unexpected motor command %A" other

        let _, blocked =
            OperatorControls.update
                (RequestOperator(PreviewOperatorPose Axol.Motion.TableReady))
                { model with
                    Operator =
                        { model.Operator with
                            SceneOverrideSupported = false } }

        Assert.Empty blocked

    [<Fact>]
    let ``override Move still parks and holds without initializing grippers`` () =
        let initial = TaskFixtures.ready ReviewInference

        let model =
            { initial with
                Operator =
                    { initial.Operator with
                        Supported = true
                        SceneOverrideSupported = true }
                PosePanel =
                    { initial.PosePanel with
                        SceneChecks = OverridePoseScene }
                Policy = { initial.Policy with TableHeight = "" }
                Workspace =
                    { initial.Workspace with
                        TipHeightEnabled = true } }

        let parking, effects =
            OperatorControls.update (RequestOperator(MoveOperatorPose Axol.Motion.TableReady)) model

        let token = parking.Operator.Token.Value
        Assert.Contains(ParkForOperator token, effects)

        let preparing, effects =
            OperatorControls.update (OperatorParked(token, Ok initial.Runtime.Robot.Value)) parking

        match Assert.Single effects with
        | SendTaskCommand(_, "task_operator_prepare", raw) ->
            use doc = System.Text.Json.JsonDocument.Parse raw
            Assert.False(doc.RootElement.GetProperty("initialize_grippers").GetBoolean())
        | other -> failwithf "Unexpected %A" other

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

            Assert.Equal(
                Axol.Motion.PoseSceneOverride.policy,
                doc.RootElement.GetProperty("pose_scene_override_policy").GetString()
            )
        | other -> failwithf "Unexpected %A" other
