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
        let arm = model.Arms.Telemetry.Value

        let plan: PreparationPlan =
            { Id = Guid.NewGuid()
              RequestId = Guid.NewGuid()
              Epoch = arm.Epoch
              ModelId = arm.ModelId
              Digest = String.replicate 64 "b"
              Kind = RaiseToCarry
              Duration = 262.
              Stages = [ 90.; 156.; 183.; 262. ]
              Start = arm.Measured
              Target = arm.Measured
              Links = List.replicate 33 TrainingReadyPose.reference.Links
              Workspace = None
              Bounds =
                { Forward = 0.096
                  Rear = 0.79
                  Left = 0.58
                  Right = 0.58
                  Width = 1.16 }
              Limits =
                { Forward = 0.116
                  Side = 0.98
                  Rear = 0.88 } }

        let telemetryPlan: ArmPlanPreview =
            { Id = plan.Id
              Epoch = plan.Epoch
              ModelId = plan.ModelId
              Planner = SdkPlanner
              Start = plan.Start
              Target = plan.Target
              Duration = TimeSpan.FromSeconds plan.Duration
              TipStart =
                [ { Forward = 0.1; Left = 0.2; Up = 0.7 }
                  { Forward = 0.1; Left = -0.2; Up = 0.7 } ]
              TipTarget =
                [ { Forward = 0.1; Left = 0.2; Up = 0.7 }
                  { Forward = 0.1; Left = -0.2; Up = 0.7 } ] }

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
          PoseDigest = String.replicate 64 "c" }

    let absent: obj | null = Unchecked.defaultof<obj>

    let feedback stage (geometry: obj | null) (plan: obj | null) =
        JsonSerializer.Serialize
            {| kind = "task_preparation"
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
               profile = "preparation_raise"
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

        Assert.Equal("", parked.Policy.TableHeight)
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
