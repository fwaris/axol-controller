namespace Axol.Controller

open System
open Avalonia
open Avalonia.Controls
open Avalonia.FuncUI.DSL
open Avalonia.FuncUI.Types
open Avalonia.Layout
open Avalonia.Media
open Axol.Client

module PreparationView =
    let view (model: Model) dispatch : IView =
        let prep = model.Workspace.Preparation
        let connected = model.Session.Stage = Ready
        let idle = model.Workspace.Run.IsNone && model.Workspace.Status <> WorkspaceActive

        let canPlan =
            connected
            && idle
            && model.ClearWorkspace
            && (model.Arms.Telemetry
                |> Option.exists (fun arm -> arm.Enabled && arm.Fault.IsNone && JointControl.canPlan arm))

        let canEnable =
            connected
            && idle
            && (model.Arms.Telemetry
                |> Option.exists (fun arm -> arm.Phase = ReadOnlyArms && arm.Fault.IsNone))

        let label text size =
            TextBlock.create
                [ TextBlock.text text
                  TextBlock.fontSize size
                  TextBlock.textWrapping TextWrapping.Wrap
                  TextBlock.foreground Brushes.LightGray ]
            :> IView

        let action name (text: string) enabled message =
            Button.create
                [ Button.name name
                  Button.content text
                  Button.isEnabled enabled
                  Button.padding (Thickness(10., 8.))
                  Button.onClick (
                      (fun _ -> dispatch (Work(Preparation message))),
                      subPatchOptions = SubPatchOptions.OnChangeOf message
                  ) ]
            |> View.withKey name
            :> IView

        let row children =
            WrapPanel.create[WrapPanel.children children] :> IView

        let check name (text: string) (value: bool) message =
            CheckBox.create
                [ CheckBox.name name
                  CheckBox.content text
                  CheckBox.isChecked value
                  CheckBox.onIsCheckedChanged (fun event ->
                      match event.Source with
                      | :? CheckBox as control ->
                          dispatch (Work(Preparation(message (control.IsChecked.GetValueOrDefault()))))
                      | _ -> ()) ]
            |> View.withKey name
            :> IView

        let stage =
            match prep.Stage with
            | PreparationIdle -> "1 · Compact raise"
            | CheckingPreparation -> "Checking support"
            | PreparationUnsupported -> "Adapter update required"
            | PlanningPreparation RaiseToCarry -> "Planning compact raise"
            | PlanningPreparation UnfoldToReady -> "Planning table-aware unfold"
            | ReviewingPreparation -> "Review route and clearance"
            | ExecutingPreparation RaiseToCarry -> "Raising to compact carry"
            | ExecutingPreparation UnfoldToReady -> "Unfolding to recorded ready pose"
            | CarryReady
            | EnteringPositioning -> "2 · Positioning hold"
            | PositioningHold _ -> "2 · Manual base positioning"
            | ParkingPositioning _ -> "3 · Waiting for parking"
            | ConfirmPreparationGeometry _ -> "3 · Confirm table and unfold"
            | PreparationComplete -> "4 · Ready for explicit task Start"
            | PreparationInterrupted -> "Preparation stopped"

        let supportStatus =
            if not connected then
                "Connect to check preparation support."
            elif prep.Stage = CheckingPreparation then
                "Checking preparation support…"
            else
                match prep.Supported with
                | Some true -> "Supported · compact raise and positioning hold"
                | Some false -> "Not supported · update the robot adapter and reconnect"
                | None -> "Preparation support has not been checked."

        let nextStep =
            if not connected then
                "Next: Connect to the robot."
            elif prep.Stage = CheckingPreparation then
                "Checking adapter capabilities; this does not plan or move the arms."
            elif prep.Supported = Some false then
                "Next: Update the robot adapter and reconnect."
            elif prep.Supported.IsNone then
                "Next: Check support. This checks adapter capabilities only."
            elif not idle then
                "Finish the current task before preparing the arms."
            elif prep.Stage = PreparationInterrupted then
                "Review the preparation error above. Planning again will not move the arms."
            else
                match model.Arms.Telemetry with
                | Some arm when arm.Fault.IsSome -> "Resolve the arm fault in Manual controls."
                | _ when not model.ClearWorkspace -> "Next: Confirm the clear workspace below, then enable arms."
                | Some arm when arm.Phase = ReadOnlyArms ->
                    "Next: Enable arms to hold their measured pose. Raising starts separately."
                | Some arm when arm.Phase = EnablingArms -> "Waiting for arm hold to be acknowledged…"
                | Some _ when canPlan -> "Next: Plan compact raise, then review the route and clearance."
                | Some _ -> "Wait for stationary arm hold before planning."
                | None -> "Waiting for arm telemetry."

        let children =
            [ label "Prepare for task" 18.
              label stage 14.
              TextBlock.create
                  [ TextBlock.name "PreparationSupportStatus"
                    TextBlock.text supportStatus
                    TextBlock.fontSize 14.
                    TextBlock.fontWeight FontWeight.SemiBold
                    TextBlock.textWrapping TextWrapping.Wrap
                    TextBlock.foreground Brushes.LightGray ]
              |> View.withKey "PreparationSupportStatus"
              :> IView
              label prep.Notice 12.
              match prep.Stage with
              | PreparationIdle
              | PreparationUnsupported
              | PreparationInterrupted
              | CheckingPreparation ->
                  TextBlock.create
                      [ TextBlock.name "PreparationNextStep"
                        TextBlock.text nextStep
                        TextBlock.fontSize 12.
                        TextBlock.textWrapping TextWrapping.Wrap
                        TextBlock.foreground Brushes.LightGray ]
                  |> View.withKey "PreparationNextStep"
                  :> IView

                  CheckBox.create
                      [ CheckBox.name "PreparationWorkspaceClear"
                        CheckBox.content "I will supervise; the workspace is clear"
                        CheckBox.fontSize 12.
                        CheckBox.isChecked model.ClearWorkspace
                        CheckBox.isVisible (connected && prep.Supported = Some true)
                        CheckBox.isEnabled (idle && prep.Stage <> CheckingPreparation)
                        CheckBox.onIsCheckedChanged (fun event ->
                            match event.Source with
                            | :? CheckBox as control ->
                                dispatch (WorkspaceClearChanged(control.IsChecked.GetValueOrDefault()))
                            | _ -> ()) ]
                  |> View.withKey "PreparationWorkspaceClear"
                  :> IView

                  row
                      [ action
                            "PreparationCheckSupport"
                            (if prep.Stage = CheckingPreparation then "Checking…"
                             elif prep.Supported = Some true then "Recheck support"
                             else "Check support")
                            (connected && prep.Stage <> CheckingPreparation)
                            CheckPreparationSupport
                        if canEnable then
                            Button.create
                                [ Button.name "PreparationEnableArms"
                                  Button.content "Enable arms"
                                  Button.isEnabled model.ClearWorkspace
                                  Button.onClick (fun _ -> dispatch EnableArms) ]
                            |> View.withKey "PreparationEnableArms"
                            :> IView
                        action
                            "PlanCompactRaise"
                            "Plan compact raise"
                            (canPlan && prep.Supported = Some true)
                            PlanCompactRaise
                        if prep.ParkedFrame.IsSome then
                            action
                                "ReconfirmPreparationGeometry"
                                "Review table geometry"
                                connected
                                (ConfirmParkedGeometry false)
                        if prep.HasCarry then
                            action "ReenterPositioningHold" "Enter positioning hold" canPlan EnterPositioningHold ]

                  label
                      "Raise away from the table. Side corridor: 2 m total; rear corridor: 0.9 m. Grippers stay unchanged."
                      12.
              | ReviewingPreparation ->
                  match prep.Plan with
                  | Some plan ->
                      label
                          (sprintf
                              "Swept envelope · forward %.3f m · left %.3f m · right %.3f m · rear %.3f m"
                              plan.Bounds.Forward
                              plan.Bounds.Left
                              plan.Bounds.Right
                              plan.Bounds.Rear)
                          13.

                      label
                          (sprintf
                              "Limits · forward %.3f m · each side %.3f m · rear %.3f m. %.1f s · %d stopped stages."
                              plan.Limits.Forward
                              plan.Limits.Side
                              plan.Limits.Rear
                              plan.Duration
                              plan.Stages.Length)
                          12.

                      label
                          "Inspect the planned trajectory in Actions. All distances are in the current robot frame, including open-gripper clearance."
                          12.

                      check
                          "PreparationEnvelopeClear"
                          "The displayed swept envelope is clear"
                          prep.EnvelopeClear
                          (fun value -> ConfirmPreparationEnvelope(plan.Id, value))

                      action
                          "StartPreparationPlan"
                          "Start reviewed arm transition"
                          (canPlan && prep.EnvelopeClear)
                          StartPreparationPlan
                  | None -> label "Waiting for the bounded route preview…" 12.
              | CarryReady -> action "EnterPositioningHold" "Enter positioning hold" canPlan EnterPositioningHold
              | PositioningHold _ ->
                  label
                      "Arms are held fixed. Release all drive keys before Arm; hold Shift + W/S/A/D/Q/E to drive at 25% manual demand. Space disarms."
                      12.

                  row
                      [ action
                            "PreparePositioningWheels"
                            "Prepare positioning wheels"
                            connected
                            PreparePositioningWheels
                        action
                            "ArmPositioningWheels"
                            "Arm positioning wheels"
                            (connected
                             && (model.Runtime.Robot
                                 |> Option.exists (fun robot -> not robot.Armed && robot.Enabled && robot.Fault.IsNone)))
                            ArmPositioningWheels
                        action "StopAndParkPositioning" "Stop & park" connected StopAndParkPositioning ]

                  match model.Runtime.Robot with
                  | Some robot -> label robot.Reason 12.
                  | None -> label "Wheel feedback unavailable." 12.
              | ConfirmPreparationGeometry _ ->
                  label
                      "Enter newly measured table height and footprint in Setup. Previous coordinates have been cleared after positioning."
                      12.

                  check
                      "PreparationGeometryConfirmed"
                      "Table geometry is confirmed in the new parked robot frame"
                      prep.GeometryConfirmed
                      ConfirmParkedGeometry

                  action
                      "PlanTrainingUnfold"
                      "Plan training-ready unfold"
                      (canPlan && prep.GeometryConfirmed)
                      PlanTrainingUnfold
              | ParkingPositioning _ ->
                  action "RetryStopAndParkPositioning" "Retry stop & park" connected StopAndParkPositioning
              | PreparationComplete ->
                  action "PrepareAgain" "Prepare again" canPlan PlanCompactRaise

                  label
                      "Recorded episode 0 / frame 352 reached with the base parked. Use the existing explicit task Start controls."
                      12.
              | _ -> ()
              if Preparation.blocksTasks prep && prep.Stage <> PreparationUnsupported then
                  action
                      "CancelPreparation"
                      (if prep.Stage = PreparationInterrupted then
                           "Reset preparation · retain hold"
                       else
                           "Cancel preparation · retain hold")
                      connected
                      CancelPreparation ]

        Border.create
            [ Border.name "PrepareForTaskSection"
              Border.padding (Thickness(8., 12.))
              Border.child (
                  StackPanel.create[StackPanel.spacing 8.
                                    StackPanel.children children]
              ) ]
        |> View.withKey "PrepareForTaskSection"
        :> IView
