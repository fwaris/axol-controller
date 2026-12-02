namespace Axol.Controller.Tests

open System
open System.Diagnostics
open System.IO
open System.Text.Json
open Axol.Client
open Axol.Controller
open Xunit

module PreparationFixtures =
    let review () =
        let model = TaskFixtures.ready ReviewInference
        // Bounded preview from a fully validated zero-to-front-carry hardware-profile route.
        use document =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "front-carry-preview.json")))

        let fixture = document.RootElement

        let number name =
            fixture.GetProperty(name: string).GetDouble()

        let vector (value: JsonElement) =
            value.EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList

        let links =
            fixture.GetProperty("links").EnumerateArray()
            |> Seq.map (fun row -> row.EnumerateArray() |> Seq.map vector |> Seq.toList)
            |> Seq.toList

        let bounds = fixture.GetProperty("bounds")
        let limits = fixture.GetProperty("limits")

        let arm =
            { model.Arms.Telemetry.Value with
                Measured = fixture.GetProperty("start") |> vector |> ArmPose.ofValues }

        let plan: PreparationPlan =
            { CarryPolicy = Axol.Motion.ForwardFoldV1
              Id = Guid.NewGuid()
              RequestId = Guid.NewGuid()
              Epoch = arm.Epoch
              ModelId = arm.ModelId
              Digest = String.replicate 64 "b"
              Kind = RaiseToCarry
              Duration = number "duration"
              Stages = fixture.GetProperty("stages") |> vector
              Start = arm.Measured
              Target = fixture.GetProperty("target") |> vector |> ArmPose.ofValues
              Links = links
              Workspace = None
              Bounds =
                { Forward = bounds.GetProperty("forward").GetDouble()
                  Rear = bounds.GetProperty("rear").GetDouble()
                  Left = bounds.GetProperty("left").GetDouble()
                  Right = bounds.GetProperty("right").GetDouble()
                  Width = bounds.GetProperty("width").GetDouble() }
              Limits =
                { Forward = limits.GetProperty("forward").GetDouble()
                  Side = limits.GetProperty("side").GetDouble()
                  Rear = limits.GetProperty("rear").GetDouble() } }

        let telemetryPlan: ArmPlanPreview =
            { Id = plan.Id
              Epoch = plan.Epoch
              ModelId = plan.ModelId
              Planner = SdkPlanner
              Start = plan.Start
              Target = plan.Target
              Duration = TimeSpan.FromSeconds plan.Duration
              TipStart =
                [ for index in [ 8; 17 ] do
                      let p = links.Head[index] in

                      yield
                          { Forward = p[0]
                            Left = p[1]
                            Up = p[2] } ]
              ElapsedSeconds = None
              TipTarget =
                [ for index in [ 8; 17 ] do
                      let p = (List.last links)[index] in

                      yield
                          { Forward = p[0]
                            Left = p[1]
                            Up = p[2] } ] }

        let prep =
            { Preparation.empty with
                Stage = ReviewingPreparation
                Supported = Some true
                Plan = Some plan
                RequestId = Some plan.RequestId
                Generation = Some arm.Generation }

        { model with
            Arms =
                ArmsConnected
                    { arm with
                        Phase = ReadyArmPlan
                        Plan = Some telemetryPlan }
            Workspace =
                { model.Workspace with
                    Preparation = prep } },
        plan

    let binding (model: Model) =
        let arm = model.Arms.Telemetry.Value

        { PlanId = Guid.NewGuid()
          Token = Guid.NewGuid()
          ArmGeneration = arm.Generation
          ArmEpoch = arm.Epoch
          ModelId = arm.ModelId
          CarryPolicy = Axol.Motion.ForwardFoldV1
          PoseDigest = String.replicate 64 "c" }

    let absent: obj | null = Unchecked.defaultof<obj>

    let feedback stage (geometry: obj | null) (plan: obj | null) =
        JsonSerializer.Serialize
            {| carry_policy = "forward_fold_v1"
               kind = "task_preparation"
               supported = true
               carry_available = true
               message = "fixture"
               stage = stage
               geometry_id = geometry
               plan = plan |}

    let planJson (plan: PreparationPlan) =
        box
            {| id = string plan.Id
               request_id = string plan.RequestId
               epoch = plan.Epoch
               model_id = plan.ModelId
               digest = plan.Digest
               carry_policy = "forward_fold_v1"
               profile =
                (match plan.Kind with
                 | RaiseToCarry -> "preparation_raise"
                 | UnfoldToReady -> "preparation_unfold"
                 | LiftClearance
                 | SplayClearance -> "surface_recovery"
                 | MoveToDefault pose -> Axol.Motion.DefaultPose.profile pose)
               default_pose_policy = Axol.Motion.DefaultPose.policy
               surface_recovery_policy =
                match plan.Kind with
                | LiftClearance -> Axol.Motion.SurfaceRecovery.policy
                | SplayClearance -> Axol.Motion.ElbowSplay.policy
                | _ -> ""
               duration = plan.Duration
               stages = plan.Stages
               start = ArmPose.values plan.Start
               target = ArmPose.values plan.Target
               links = plan.Links
               bounds =
                {| forward = plan.Bounds.Forward
                   rear = plan.Bounds.Rear
                   left = plan.Bounds.Left
                   right = plan.Bounds.Right
                   width = plan.Bounds.Width |}
               limits =
                {| forward = plan.Limits.Forward
                   side = plan.Limits.Side
                   rear = plan.Limits.Rear |}
               workspace = absent |}

module PreparationTests =
    let private hasCommand kind effects =
        effects
        |> List.exists (function
            | SendTaskCommand(_, actual, _) -> actual = kind
            | _ -> false)

    [<Fact>]
    let raisePlanningRequiresNegotiationAndNeverStartsMovement () =
        let initial = TaskFixtures.ready ReviewInference
        Assert.Empty(PreparationState.update PlanCompactRaise initial |> snd)

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Preparation =
                            { Preparation.empty with
                                Supported = Some true } } }

        let unconfirmed, blockedEffects =
            PreparationState.update PlanCompactRaise { model with ClearWorkspace = false }

        Assert.Empty blockedEffects
        Assert.Equal(PreparationIdle, unconfirmed.Workspace.Preparation.Stage)

        let planned, effects = PreparationState.update PlanCompactRaise model
        Assert.Equal(PlanningPreparation RaiseToCarry, planned.Workspace.Preparation.Stage)
        Assert.True(hasCommand "task_preparation_plan_raise" effects)
        Assert.False(hasCommand "task_preparation_start" effects)

    [<Fact>]
    let acceptedGeometryReplacesRenderDataButStalePlansAreRejected () =
        let model, plan = PreparationFixtures.review ()

        let waiting =
            { model with
                Workspace =
                    { model.Workspace with
                        Preparation =
                            { model.Workspace.Preparation with
                                Stage = PlanningPreparation RaiseToCarry
                                Plan = None } } }

        let raw =
            PreparationFixtures.feedback "review_raise" PreparationFixtures.absent (PreparationFixtures.planJson plan)

        let accepted, _ = PreparationState.feedback raw waiting
        Assert.Equal(ReviewingPreparation, accepted.Workspace.Preparation.Stage)
        Assert.Equal(Some plan.Id, accepted.Workspace.Preparation.Plan |> Option.map _.Id)
        Assert.True accepted.Workspace.ShowVisualization
        Assert.False accepted.Workspace.PreviewCompleted
        Assert.True accepted.Workspace.ActionChunk.IsNone

        let hidden =
            { accepted with
                Workspace =
                    { accepted.Workspace with
                        ShowVisualization = false
                        PreviewPosition = 0.4 } }

        let refreshed, _ =
            PreparationState.feedback
                (PreparationFixtures.feedback "review_raise" PreparationFixtures.absent PreparationFixtures.absent)
                hidden

        Assert.Equal(ReviewingPreparation, refreshed.Workspace.Preparation.Stage)
        Assert.False refreshed.Workspace.ShowVisualization
        Assert.Equal(0.4, refreshed.Workspace.PreviewPosition)
        let stale = { plan with RequestId = Guid.NewGuid() }

        let ignored, _ =
            PreparationState.feedback
                (PreparationFixtures.feedback
                    "review_raise"
                    PreparationFixtures.absent
                    (PreparationFixtures.planJson stale))
                waiting

        Assert.Equal(waiting, ignored)

    [<Fact>]
    let exactPlanRequiresClearanceAndExplicitStart () =
        let model, plan = PreparationFixtures.review ()
        Assert.Empty(PreparationState.update StartPreparationPlan model |> snd)

        let staleConfirmation =
            PreparationState.update (ConfirmPreparationEnvelope(Guid.NewGuid(), true)) model
            |> fst

        Assert.False staleConfirmation.Workspace.Preparation.EnvelopeClear

        let confirmed =
            PreparationState.update (ConfirmPreparationEnvelope(plan.Id, true)) model |> fst

        let moving, effects = PreparationState.update StartPreparationPlan confirmed
        Assert.True(hasCommand "task_preparation_start" effects)
        Assert.Equal(ExecutingPreparation RaiseToCarry, moving.Workspace.Preparation.Stage)
        let arm = confirmed.Arms.Telemetry.Value

        let stale =
            { confirmed with
                Arms = ArmsConnected { arm with Epoch = arm.Epoch + 1L } }

        Assert.Empty(PreparationState.update StartPreparationPlan stale |> snd)

    [<Fact>]
    let taskInferenceIsBlockedThroughoutPreparation () =
        let model, _ = PreparationFixtures.review ()

        for message in
            [ StartTaskFlow
              StartSingleTask model.Workspace.Cards.Head.Id
              VisualizeTask model.Workspace.Cards.Head.Id
              PreviewTrainingReadyPose
              ResumeTask ] do
            let next, effects = TaskState.update message model
            Assert.Empty effects
            Assert.True next.Workspace.Run.IsNone

    [<Fact>]
    let parkingWaitsForAcknowledgedParkedStatus () =
        let initial = TaskFixtures.ready ReviewInference
        let binding = PreparationFixtures.binding initial
        let arm = initial.Arms.Telemetry.Value

        let prep =
            { Preparation.empty with
                Stage = PositioningHold binding
                Generation = Some arm.Generation
                HasCarry = true }

        let model =
            { initial with
                Arms =
                    ArmsConnected
                        { arm with
                            Phase = PositioningHoldingArms }
                Workspace =
                    { initial.Workspace with
                        Preparation = prep } }

        let parking, effects = PreparationState.update StopAndParkPositioning model
        Assert.Equal<WorkspaceEffect list>([ ParkPositioningBase ], effects)
        Assert.Equal(ParkingPositioning binding, parking.Workspace.Preparation.Stage)

        let acknowledged, effects =
            PreparationState.update (PositioningParked(Ok initial.Runtime.Robot.Value)) parking

        Assert.True(hasCommand "task_preparation_exit_positioning" effects)
        Assert.Equal(ParkingPositioning binding, acknowledged.Workspace.Preparation.Stage)

        let held =
            { acknowledged with
                Arms = ArmsConnected arm }

        let parked, _ =
            PreparationState.feedback
                (PreparationFixtures.feedback "parked" PreparationFixtures.absent PreparationFixtures.absent)
                held

        Assert.Equal(initial.Policy.TableHeight, parked.Policy.TableHeight)
        Assert.Equal("", parked.Policy.TableFootprint)
        Assert.False parked.Workspace.Preparation.GeometryConfirmed

    [<Fact>]
    let geometryConfirmationNeedsAckAndEditsInvalidateIt () =
        let initial = TaskFixtures.ready ReviewInference
        let robot = initial.Runtime.Robot.Value

        let prep =
            { Preparation.empty with
                Supported = Some true
                Stage = ConfirmPreparationGeometry(robot.Generation, robot.Epoch)
                ParkedFrame = Some(robot.Generation, robot.Epoch) }

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Preparation = prep } }

        let confirming, effects = PreparationState.update (ConfirmParkedGeometry true) model
        Assert.False confirming.Workspace.Preparation.GeometryConfirmed
        Assert.True(hasCommand "task_preparation_confirm_geometry" effects)
        let id = confirming.Workspace.Preparation.GeometryId.Value

        let confirmed, _ =
            PreparationState.feedback
                (PreparationFixtures.feedback "parked" (box (string id)) PreparationFixtures.absent)
                confirming

        Assert.True confirmed.Workspace.Preparation.GeometryConfirmed
        let _, effects = PreparationState.update PlanTrainingUnfold confirmed
        Assert.True(hasCommand "task_preparation_plan_unfold" effects)

        let edited =
            { confirmed with
                Policy =
                    { confirmed.Policy with
                        TableHeight = "0.69" } }

        let invalidated, effects = PreparationState.synchronize edited
        Assert.False invalidated.Workspace.Preparation.GeometryConfirmed
        Assert.True invalidated.Workspace.Preparation.GeometryId.IsNone
        Assert.True(hasCommand "task_preparation_forget_geometry" effects)

    [<Fact>]
    let disconnectInterruptsOnceWithoutAnEventLoop () =
        let model, _ = PreparationFixtures.review ()

        let stopped, effects =
            PreparationState.synchronize
                { model with
                    Arms = ArmsOffline "disconnected" }

        Assert.Equal(PreparationInterrupted, stopped.Workspace.Preparation.Stage)
        Assert.Equal<WorkspaceEffect list>([ StopPositioningBase ], effects)
        Assert.Empty(PreparationState.synchronize stopped |> snd)

    [<Fact>]
    let positioningUsesSeparateProtocolAndQuarterDemand () =
        let model = TaskFixtures.ready ReviewInference
        let robot = model.Runtime.Robot.Value
        let binding = PreparationFixtures.binding model

        let input =
            { InputSnapshot.empty with
                CanDrive = true
                CapturedAt = Stopwatch.GetTimestamp()
                Keys =
                    Set.ofList[DriveKey.Deadman
                               DriveKey.Forward] }

        use doc =
            JsonDocument.Parse(Protocol.encodeTimedPositioningSample 10.49 robot 1L binding input)

        Assert.Equal("positioning_sample", doc.RootElement.GetProperty("kind").GetString())
        Assert.Equal(0.05, doc.RootElement.GetProperty("forward").GetDouble())
        Assert.Equal(string binding.PlanId, doc.RootElement.GetProperty("plan_id").GetString())
        Assert.Equal(10.49, doc.RootElement.GetProperty("input_deadline").GetDouble())

    [<Fact>]
    let preparationAuthorityIsNeverRestoredFromWorkspace () =
        let model, _ = PreparationFixtures.review ()

        let path =
            Path.Combine(Path.GetTempPath(), "axol-prep-" + string (Guid.NewGuid()) + ".json")

        try
            TaskWorkspaceStore.saveTo path model.Workspace model.Policy
            let workspace, _ = TaskWorkspaceStore.loadFrom path
            Assert.Equal(PreparationIdle, workspace.Preparation.Stage)
            Assert.True workspace.Preparation.Plan.IsNone
        finally
            File.Delete path


    [<Fact>]
    let missingOrOldCarryCapabilityCannotAuthorizePreparation () =
        let valid =
            PreparationFixtures.feedback "idle" PreparationFixtures.absent PreparationFixtures.absent

        Assert.Equal(
            Some Axol.Motion.ForwardFoldV1,
            (Preparation.decode valid |> Result.toOption |> Option.get).CarryPolicy
        )

        for version in [ "rear_fold_v0"; "" ] do
            let raw = valid.Replace("forward_fold_v1", version)
            let feedback = Preparation.decode raw |> Result.toOption |> Option.get
            Assert.True feedback.CarryPolicy.IsNone
            Assert.False feedback.Supported
            Assert.False feedback.HasCarry
            Assert.Contains("Forward-fold", feedback.Notice)

        let model = TaskFixtures.ready ReviewInference
        let _, effects = PreparationState.update CheckPreparationSupport model

        for effect in effects do
            match effect with
            | SendTaskCommand(_, _, payload) -> Assert.Contains("forward_fold_v1", payload)
            | _ -> ()


module DefaultPoseTests =
    [<Fact>]
    let planningEitherDefaultRequiresFreshWorkspaceAndOnlyProposes () =
        let initial, _ = PreparationFixtures.review ()

        let model =
            { initial with
                Workspace =
                    { initial.Workspace with
                        Preparation =
                            { Preparation.empty with
                                Supported = Some true
                                DefaultsSupported = true } } }

        for pose in [ Axol.Motion.VrReady; Axol.Motion.TableReady ] do
            Assert.Empty(PreparationState.update (PlanDefaultPose pose) model |> snd)

            let confirmed, _ =
                PreparationState.update (ConfirmDefaultLocation DefaultAwayFromTable) model

            Assert.True confirmed.Workspace.Preparation.DefaultContext.IsSome
            let planning, effects = PreparationState.update (PlanDefaultPose pose) confirmed
            Assert.Equal(PlanningPreparation(MoveToDefault pose), planning.Workspace.Preparation.Stage)

            Assert.True(
                effects
                |> List.exists (function
                    | SendTaskCommand(_, "task_preparation_plan_default", body) ->
                        body.Contains(Axol.Motion.DefaultPose.profile pose)
                        && body.Contains("compact_defaults_v1")
                        && body.Contains("away_from_table")
                    | _ -> false)
            )

            Assert.False(
                effects
                |> List.exists (function
                    | SendTaskCommand(_, "task_preparation_start", _) -> true
                    | _ -> false)
            )

            let changed =
                { planning with
                    Runtime =
                        { planning.Runtime with
                            Robot =
                                planning.Runtime.Robot
                                |> Option.map (fun robot -> { robot with Epoch = robot.Epoch + 1L }) } }

            let stale, effects = PreparationState.synchronize changed
            Assert.True stale.Workspace.Preparation.DefaultContext.IsNone
            Assert.Equal(PreparationInterrupted, stale.Workspace.Preparation.Stage)
            Assert.NotEmpty effects

    [<Fact>]
    let oldAdaptersDoNotAdvertiseDefaultPoseSupport () =
        let raw =
            PreparationFixtures.feedback "idle" PreparationFixtures.absent PreparationFixtures.absent

        Assert.False((Preparation.decode raw |> Result.toOption |> Option.get).DefaultsSupported)

    [<Fact>]
    let defaultAuthorityAndSceneAreNotPersisted () =
        let initial, _ = PreparationFixtures.review ()

        let confirmed, _ =
            PreparationState.update (ConfirmDefaultLocation DefaultAwayFromTable) initial

        let path =
            Path.Combine(Path.GetTempPath(), "axol-default-" + Guid.NewGuid().ToString() + ".json")

        try
            TaskWorkspaceStore.saveTo path confirmed.Workspace confirmed.Policy
            let restored, _ = TaskWorkspaceStore.loadFrom path
            Assert.True restored.Preparation.DefaultContext.IsNone
            Assert.False restored.Preparation.DefaultsSupported
        finally
            File.Delete path


module OperatorPosePreviewTests =
    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``Operator table-ready preview is decoded without dispatching motion`` execute =
        let model, _ = PreparationFixtures.review ()
        let request = Guid.NewGuid()
        let token = Guid.NewGuid()

        let plan =
            { model.Workspace.Preparation.Plan.Value with
                RequestId = request
                Kind = MoveToDefault Axol.Motion.TableReady }

        let model =
            { model with
                Operator =
                    { OperatorStateDefaults.empty with
                        Supported = true
                        Token = Some token
                        Request = Some request
                        Stage = OperatorReady ArmsMode
                        Intent = Some(MoveOperatorPose Axol.Motion.TableReady) } }

        let raw =
            JsonSerializer.Serialize
                {| kind = "task_operator"
                   version = 1
                   token = string token
                   stage = "pose_preview"
                   request_id = string request
                   execute = execute
                   preview = PreparationFixtures.planJson plan |}

        let next, effects = OperatorControls.update (OperatorWire raw) model
        Assert.Empty effects
        Assert.True(next.Operator.Request.IsNone)
        Assert.True(next.Operator.Intent.IsNone)
        Assert.Equal((if execute then "Moving…" else "Preview ready"), next.Operator.Notice)
        Assert.Equal((if execute then 0. else 1.), next.Workspace.PreviewPosition)

        if not execute then
            Assert.True next.Workspace.ShowVisualization

        let feedback =
            { model.Arms.Telemetry.Value with
                Phase = MovingArms
                Enabled = true
                ModeActive = true }

        if execute then
            Assert.Equal(
                Some(Choice1Of2(feedback.Generation, token)),
                OperatorControls.backgroundDefaultPose next.Operator next.Workspace (ArmsConnected feedback)
            )

        Assert.Equal(Some plan, next.Workspace.Preparation.Plan)

        match next.Workspace.Visualization with
        | VisualizationReady preview -> Assert.Equal(plan.ModelId, preview.ModelId)
        | _ -> failwith "Expected decoded display geometry"

    [<Fact>]
    let ``a commanded pose keeps one background identity from parking through movement`` () =
        let model, _ = PreparationFixtures.review ()
        let arm = model.Arms.Telemetry.Value
        let token = Guid.NewGuid()

        let op =
            { model.Operator with
                Token = Some token
                Intent = Some(MoveOperatorPose Axol.Motion.TableReadySplayed) }

        let identity state phase =
            OperatorControls.backgroundDefaultPose state model.Workspace (ArmsConnected { arm with Phase = phase })

        let expected = Some(Choice1Of2(arm.Generation, token))

        for stage, phase in
            [ OperatorParking ArmsMode, HoldingArms
              OperatorPreparing ArmsMode, HoldingArms
              OperatorReady ArmsMode, PlanningArms
              OperatorReady ArmsMode, MovingArms ] do
            Assert.Equal(expected, identity { op with Stage = stage } phase)

        let pending =
            { op with
                Stage = OperatorReady ArmsMode }

        Assert.NotEqual(
            expected,
            identity
                { pending with
                    Token = Some(Guid.NewGuid()) }
                PlanningArms
        )

        Assert.True(
            (identity
                { pending with
                    Intent = Some(PreviewOperatorPose Axol.Motion.TableReadySplayed) }
                PlanningArms)
                .IsNone
        )

        Assert.True((identity { pending with Intent = None } HoldingArms).IsNone)

    [<Fact>]
    let ``background pose identity requires an executing matching default trajectory`` () =
        let model, plan = PreparationFixtures.review ()

        let arm =
            { model.Arms.Telemetry.Value with
                Phase = MovingArms
                Enabled = true
                ModeActive = true }

        let running =
            { plan with
                Kind = MoveToDefault Axol.Motion.TableReadySplayed }

        let identity candidate feedback =
            let workspace =
                { model.Workspace with
                    Preparation =
                        { model.Workspace.Preparation with
                            Plan = Some candidate } }

            OperatorControls.executingDefaultPose workspace (ArmsConnected feedback)

        Assert.Equal(Some(arm.Generation, arm.Epoch, plan.Id), identity running arm)
        Assert.True((identity plan arm).IsNone)
        Assert.True((identity { running with Id = Guid.NewGuid() } arm).IsNone)
        Assert.True((identity running { arm with Phase = ReadyArmPlan }).IsNone)
        Assert.True((identity running { arm with Epoch = arm.Epoch + 1L }).IsNone)
