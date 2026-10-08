namespace Axol.Controller

open System
open Avalonia.Controls
open Avalonia.FuncUI.DSL
open Avalonia.FuncUI.Types
open Avalonia.Media
open Axol.Client

module NavigationView =
    let view (model: Model) dispatch : IView =
        let nav = model.Navigation

        let text value : IView =
            SelectableTextBlock.create
                [ SelectableTextBlock.text value
                  SelectableTextBlock.textWrapping TextWrapping.Wrap ]

        let button name enabled message : IView =
            View.createWithKey
                name
                Button.create
                [ Button.content name
                  Button.isEnabled enabled
                  Button.onClick (fun _ -> dispatch message) ]

        let inHold =
            model.Arms.Telemetry
            |> Option.exists (fun arms -> arms.Phase = NavigationHoldingArms)

        let status =
            match nav.Stage with
            | NavigationStopped -> "Stopped · teach/select camera pose, then Prepare navigation"
            | PreparingNavigation _ ->
                "Preparing camera pose · review the arm preview below and press Start reviewed plan"
            | NavigationPosePrepared _ ->
                "Camera pose reached · verify forward view, confirm clearance, then Enter Navigation hold"
            | EnteringNavigation _ -> "Waiting for robot to confirm fixed-arm Navigation hold"
            | ReadyForObservation ->
                "Navigation hold · enter destination, click the live LEFT WRIST image, then Observe"
            | ObservingNavigation _ -> "Cosmos is inspecting the selected image; no movement"
            | ReviewingNavigation proposal ->
                sprintf
                    "REVIEW · %A · maximum 0.5 s at normalized demand 0.05\n%s"
                    proposal.Step.Direction
                    proposal.Evidence
            | StartingNavigation _ -> "Sending reviewed step · waiting for robot acknowledgement"
            | MovingNavigation _ -> "Executing bounded step · Stop remains available"
            | NavigationFault error -> "Navigation unavailable: " + error

        StackPanel.create
            [ StackPanel.spacing 8.
              StackPanel.children
                  [ text "COSMOS NAVIGATION · LEFT WRIST FORWARD VIEW"
                    text
                        "Supervised RGB navigation: approve every short step. Camera does not measure distance or cover blind spots. Keep arms fixed; lift disabled."
                    text status
                    button
                        "Capture Navigation camera pose"
                        (model.Arms.Telemetry |> Option.exists (fun a -> a.Phase = HoldingArms))
                        CaptureNavigationPose
                    text "Aim the camera using joint controls first, then capture. Saved pose selection:"
                    for pose in
                        model.ArmWorkspace.Poses
                        |> List.filter (fun p ->
                            p.Name.StartsWith("Navigation camera pose")
                            && p.RobotHost = ControllerState.robotIdentity model) do
                        button
                            ((if nav.SelectedPose = Some pose.Id then
                                  "SELECTED · "
                              else
                                  "Select · ")
                             + pose.Name
                             + " · "
                             + string pose.Id)
                            (not inHold)
                            (SelectNavigationPose pose.Id)
                    button
                        "Prepare navigation / Plan only"
                        (nav.SelectedPose.IsSome && not inHold && model.ClearWorkspace)
                        PrepareNavigation
                    CheckBox.create
                        [ CheckBox.content
                              "I verified the forward camera view, floor, doorway width and space around the entire robot for this step"
                          CheckBox.isChecked nav.ClearanceConfirmed
                          CheckBox.isEnabled (
                              match nav.Stage with
                              | StartingNavigation _
                              | MovingNavigation _ -> false
                              | _ -> true
                          )
                          CheckBox.onIsCheckedChanged (fun event ->
                              match event.Source with
                              | :? CheckBox as box ->
                                  dispatch (NavigationClearanceChanged(box.IsChecked.GetValueOrDefault()))
                              | _ -> ()) ]
                    button
                        "Enter Navigation hold"
                        (match nav.Stage with
                         | NavigationPosePrepared _ -> nav.ClearanceConfirmed
                         | _ -> false)
                        EnterNavigation
                    TextBox.create
                        [ TextBox.watermark "Destination / next doorway description"
                          TextBox.text nav.Destination
                          TextBox.isEnabled (
                              match nav.Stage with
                              | StartingNavigation _
                              | MovingNavigation _ -> false
                              | _ -> true
                          )
                          TextBox.onTextChanged (fun value -> dispatch (NavigationDestinationChanged value)) ]
                    text (
                        match nav.Target with
                        | Some target ->
                            sprintf
                                "Selected exact frame %d at (%.3f, %.3f) · frozen view shown beneath live cameras"
                                target.Frame.Sequence
                                target.X
                                target.Y
                        | None -> "Click the left wrist image to select the next visual destination"
                    )
                    button
                        "Prepare navigation wheels / Stationary"
                        (inHold && (model.Runtime.Robot |> Option.exists (fun robot -> not robot.Armed)))
                        PrepareNavigationWheels
                    button
                        "Observe with Cosmos"
                        (inHold
                         && nav.Target.IsSome
                         && nav.Destination <> ""
                         && nav.Stage = ReadyForObservation)
                        ObserveNavigation
                    text
                        "Review expires 5 seconds after capture. If Start is disabled, select a fresh image and Observe again."
                    button
                        "Start reviewed navigation step"
                        (match nav.Stage with
                         | ReviewingNavigation p -> nav.ClearanceConfirmed && Navigation.proposalFresh p && inHold
                         | _ -> false)
                        StartNavigationStep
                    button "Stop navigation / Hold" true Stop
                    button "Return to arm manipulation" inHold ExitNavigation
                    button "Confirm doorway passage / Arrival" inHold ConfirmNavigationArrival
                    button "Copy navigation chat" (not nav.History.IsEmpty) CopyNavigationChat
                    button "Clear navigation chat" (not nav.History.IsEmpty) ClearNavigationChat
                    TextBox.create
                        [ TextBox.text (String.concat "\n\n" nav.History)
                          TextBox.isReadOnly true
                          TextBox.acceptsReturn true
                          TextBox.textWrapping TextWrapping.Wrap
                          TextBox.maxHeight 180. ] ] ]
