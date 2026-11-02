namespace Axol.Controller.Tests

open System
open System.Diagnostics
open Axol.Client
open Axol.Controller
open Xunit

module PosePanelTests =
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
        let returned = apply ReturnToPosePanel setup
        Assert.True returned.PosePanel.IsOpen
        Assert.Equal(ManualPage, returned.Workspace.Page)
        let closed = apply ClosePosePanel returned
        Assert.False closed.PosePanel.IsOpen
        Assert.Equal(ManualPage, closed.Workspace.Page)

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
