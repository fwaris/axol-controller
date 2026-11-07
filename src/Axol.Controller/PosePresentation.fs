namespace Axol.Controller

open System
open System.Diagnostics
open Axol.Client

type PoseStep =
    | ChooseDestination
    | ConfirmPoseWorkspace
    | ConfirmSupervision
    | EnablePoseHold
    | PlanPoseRoute
    | PoseBusy
    | ReviewPoseRoute
    | PoseFinished
    | PoseBlocked

type PosePresentation =
    { Step: PoseStep
      Status: string
      CanPlan: bool
      CanEnable: bool
      Destination: string
      Active: bool }

module PosePresentation =
    let destination (kind: PreparationKind) : string =
        match kind with
        | MoveToDefault pose -> Axol.Motion.DefaultPose.name pose
        | RaiseToCarry -> "Folded arms for driving"
        | UnfoldToReady -> "Table ready"
        | LiftClearance -> "Lift clear"
        | SplayClearance -> "Splay elbows"

    let startLabel (kind: PreparationKind) : string =
        match kind with
        | RaiseToCarry -> "Start folding arms"
        | _ -> "Start " + destination kind

    let derive (model: Model) : PosePresentation =
        let prep = model.Workspace.Preparation
        let arm = model.Arms.Telemetry

        let stationary =
            model.Runtime.Robot
            |> Option.exists (fun robot -> not robot.Armed && (not robot.Enabled || robot.Parked) && robot.Fault.IsNone)

        let available =
            model.Session.Stage = Ready && stationary && model.Workspace.Run.IsNone

        let canPlan =
            available && model.ClearWorkspace && (arm |> Option.exists JointControl.canPlan)

        let canEnable =
            available
            && model.ClearWorkspace
            && (arm |> Option.exists (fun arm -> arm.Phase = ReadOnlyArms && arm.Fault.IsNone))

        let elapsed = max 0. (Stopwatch.GetElapsedTime(prep.ChangedAt).TotalSeconds)

        let chosen =
            model.PosePanel.Selected
            |> Option.map Axol.Motion.DefaultPose.name
            |> Option.defaultValue "pose"

        let target =
            prep.Plan
            |> Option.map (fun plan -> destination plan.Kind)
            |> Option.defaultValue chosen

        let phase = arm |> Option.map _.Phase

        let step, status =
            match prep.Stage with
            | PlanningPreparation RaiseToCarry -> PoseBusy, sprintf "Calculating arm-fold preview · %.0f s" elapsed
            | ExecutingPreparation RaiseToCarry -> PoseBusy, "Folding arms · base stays parked"
            | PlanningPreparation kind -> PoseBusy, sprintf "Finding a route to %s · %.0f s" (destination kind) elapsed
            | ReviewingPreparation -> ReviewPoseRoute, "Review the route and confirm clearance."
            | ExecutingPreparation kind -> PoseBusy, "Moving to " + destination kind
            | DefaultPoseReached pose -> PoseFinished, Axol.Motion.DefaultPose.name pose + " reached · holding"
            | PreparationComplete -> PoseFinished, "Table ready · holding"
            | PositioningHold _ -> PoseBusy, "Manual driving · arms held fixed"
            | ParkingPositioning _ -> PoseBusy, "Parking the base…"
            | EnteringPositioning -> PoseBusy, "Verifying arm hold for manual driving…"
            | CarryReady -> PoseFinished, "Arms folded · ready for manual driving"
            | ConfirmPreparationGeometry _ -> ConfirmPoseWorkspace, "Confirm the table in the new parked frame."
            | _ when phase = Some PlanningArms -> PoseBusy, "Finding an arm route…"
            | _ when phase = Some MovingArms -> PoseBusy, "Moving arms"
            | _ when
                phase = Some ReadyArmPlan
                && (arm
                    |> Option.exists (fun arm ->
                        arm.Plan
                        |> Option.exists (fun plan -> model.PosePanel.PreparationPlanId <> Some plan.Id)))
                ->
                ReviewPoseRoute, "Review the arm route before Start."
            | _ when model.Session.Stage <> Ready -> PoseBlocked, "Connect to set a pose."
            | _ when model.Workspace.Run.IsSome -> PoseBlocked, "Finish or stop the current task first."
            | _ when not stationary -> PoseBlocked, "Stop and park the base first."
            | _ when arm.IsNone -> PoseBlocked, "Waiting for arm feedback…"
            | _ when arm.Value.Fault.IsSome -> PoseBlocked, "Arm fault · open Details."
            | _ when model.PosePanel.Tab = PosesTab && model.PosePanel.Selected.IsNone ->
                ChooseDestination, "Choose a destination."
            | _ when model.PosePanel.Tab <> AdvancedPosesTab && prep.Supported <> Some true ->
                match prep.Support with
                | SupportUnavailable reason -> PoseBlocked, reason
                | _ -> PoseBlocked, "Checking robot support…"
            | _ when model.PosePanel.Tab = PosesTab && not prep.DefaultsSupported ->
                PoseBlocked, "Ready poses need a matching adapter."
            | _ when model.PosePanel.Tab = PosesTab && prep.DefaultContext.IsNone ->
                ConfirmPoseWorkspace, "Confirm where the robot is."
            | _ when not model.ClearWorkspace -> ConfirmSupervision, "Confirm a clear workspace."
            | _ when phase = Some ReadOnlyArms -> EnablePoseHold, "Enable the arms to hold their current pose."
            | _ when canPlan -> PlanPoseRoute, "Ready to plan · grippers stay unchanged"
            | _ -> PoseBlocked, "Waiting for stationary arm hold…"

        { Step = step
          Status = status
          CanPlan = canPlan
          CanEnable = canEnable
          Destination = target
          Active = PosePanelState.locked prep model.Arms }
