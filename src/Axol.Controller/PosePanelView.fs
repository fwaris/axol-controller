namespace Axol.Controller

open System
open Avalonia
open Avalonia.Controls
open Avalonia.FuncUI.DSL
open Avalonia.FuncUI.Types
open Avalonia.Media
open Axol.Client
open Axol.Motion

module PosePanelView =
    let private text value size : IView =
        TextBlock.create
            [ TextBlock.text value
              TextBlock.fontSize size
              TextBlock.textWrapping TextWrapping.Wrap
              TextBlock.foreground Brushes.LightGray ]
        :> IView

    let private stack children : IView =
        StackPanel.create [ StackPanel.spacing 8.; StackPanel.children children ] :> IView

    let private row children : IView =
        WrapPanel.create [ WrapPanel.children children ] :> IView

    let private button name (title: string) enabled message dispatch : IView =
        Button.create
            [ Button.name name
              Button.content title
              Button.isEnabled enabled
              Button.margin (Thickness(0., 0., 6., 4.))
              Button.padding (Thickness(10., 8.))
              Button.cornerRadius 6.
              Button.onClick ((fun _ -> dispatch message), subPatchOptions = SubPatchOptions.OnChangeOf message) ]
        |> View.withKey name
        :> IView

    let private check name (title: string) (value: bool) message dispatch : IView =
        CheckBox.create
            [ CheckBox.name name
              CheckBox.content (text title 12.)
              CheckBox.isChecked value
              CheckBox.onIsCheckedChanged (fun event ->
                  match event.Source with
                  | :? CheckBox as control -> dispatch (message (control.IsChecked.GetValueOrDefault()))
                  | _ -> ()) ]
        |> View.withKey name
        :> IView

    let private prep message = Work(Preparation message)

    let private details name (title: string) children (model: Model) dispatch : IView =
        Expander.create
            [ Expander.name name
              Expander.header title
              Expander.isExpanded (Set.contains name model.PosePanel.Expanded)
              Expander.onIsExpandedChanged (fun value -> dispatch (PoseControls(ExpandPoseSection(name, value))))
              Expander.content (stack children) ]
        |> View.withKey name
        :> IView

    let private workspace (model: Model) dispatch : IView =
        let context = model.Workspace.Preparation.DefaultContext

        let configurable =
            not (PosePanelState.locked model.Workspace.Preparation model.Arms)

        let geometry =
            match PolicyTrial.workspace model.Policy with
            | Ok table ->
                sprintf
                    "Table %.2f m high · forward %.2f–%.2f m · sides %.2f–%.2f m"
                    table.Height
                    table.Near
                    table.Far
                    table.Right
                    table.Left
            | Error _ -> "Table geometry needs attention in Setup."

        stack
            [ text "Robot location" 13.
              row
                  [ button
                        "DefaultAwayFromTable"
                        (if context |> Option.exists (fun c -> c.Table.IsNone) then
                             "✓ Away from table"
                         else
                             "Away from table")
                        configurable
                        (prep (ConfirmDefaultLocation DefaultAwayFromTable))
                        dispatch
                    button
                        "DefaultAtTable"
                        (if context |> Option.exists (fun c -> c.Table.IsSome) then
                             "✓ At table"
                         else
                             "At table")
                        configurable
                        (prep (ConfirmDefaultLocation DefaultAtTable))
                        dispatch ]
              if context |> Option.exists (fun c -> c.Table.IsSome) then
                  text geometry 12.
              button "EditPoseTable" "Edit in Setup" configurable (PoseControls EditPoseTable) dispatch ]

    let private supervision (model: Model) dispatch =
        check
            "PreparationWorkspaceClear"
            "I have checked the workspace is clear and will supervise movement"
            model.ClearWorkspace
            WorkspaceClearChanged
            dispatch

    let private review (model: Model) (presentation: PosePresentation) dispatch : IView =
        let preparation = model.Workspace.Preparation
        let manualPlan = model.Arms.Telemetry |> Option.bind _.Plan

        match preparation.Stage, preparation.Plan, manualPlan with
        | ReviewingPreparation, Some plan, _ ->
            stack
                [ text ("Review · " + PosePresentation.destination plan.Kind) 18.
                  text (sprintf "%.1f s · swept clearance" plan.Duration) 13.
                  // Essential clearance information stays outside Details.
                  text
                      (sprintf
                          "Forward %.3f m    Rear %.3f m\nLeft %.3f m    Right %.3f m"
                          plan.Bounds.Forward
                          plan.Bounds.Rear
                          plan.Bounds.Left
                          plan.Bounds.Right)
                      14.
                  text "Inspect the route in Actions. Grippers stay unchanged." 12.
                  check
                      "PreparationEnvelopeClear"
                      "The displayed swept envelope is clear"
                      preparation.EnvelopeClear
                      (fun value -> prep (ConfirmPreparationEnvelope(plan.Id, value)))
                      dispatch
                  button
                      "StartPreparationPlan"
                      (PosePresentation.startLabel plan.Kind)
                      (presentation.CanPlan && preparation.EnvelopeClear)
                      (prep StartPreparationPlan)
                      dispatch
                  button "DiscardPosePlan" "Discard plan · retain hold" true (prep CancelPreparation) dispatch
                  details
                      "RouteDetails"
                      "Route details"
                      [ text
                            (sprintf
                                "Limits: forward %.3f m · each side %.3f m · rear %.3f m\n%d stopped stages"
                                plan.Limits.Forward
                                plan.Limits.Side
                                plan.Limits.Rear
                                plan.Stages.Length)
                            12.
                        text (sprintf "Target joints (radians)\n%A" (ArmPose.values plan.Target)) 12.
                        text preparation.Notice 12. ]
                      model
                      dispatch ]
        | _, _, Some plan when
            not (Preparation.blocksTasks preparation)
            && model.PosePanel.PreparationPlanId <> Some plan.Id
            ->
            stack
                [ SelectableTextBlock.create
                      [ SelectableTextBlock.name "ManualPlanPreview"
                        SelectableTextBlock.text ("PLAN PREVIEW · " + ArmPlanner.name plan.Planner)
                        SelectableTextBlock.textWrapping TextWrapping.Wrap ]
                  :> IView
                  text (sprintf "%.1f s · inspect the route in Actions" plan.Duration.TotalSeconds) 13.
                  button
                      "StartManualPosePlan"
                      "Start reviewed plan"
                      (presentation.CanPlan && model.Policy.Stage = PolicyDisconnected)
                      StartReviewedPlan
                      dispatch
                  button "DiscardPosePlan" "Discard plan · retain hold" true Stop dispatch
                  details
                      "RouteDetails"
                      "Route details"
                      [ text (ArmPlanner.name plan.Planner) 12.
                        text (sprintf "Target joints (radians)\n%A" (ArmPose.values plan.Target)) 12.
                        for side, start, target in List.zip3 [ "Left"; "Right" ] plan.TipStart plan.TipTarget do
                            text (sprintf "%s hand: %A → %A" side start target) 12. ]
                      model
                      dispatch ]
        | _ -> text "Waiting for the validated route…" 13.

    let private commonStep (model: Model) (presentation: PosePresentation) planMessage dispatch : IView =
        match presentation.Step with
        | ConfirmSupervision -> supervision model dispatch
        | EnablePoseHold -> button "PreparationEnableArms" "Enable hold" presentation.CanEnable EnableArms dispatch
        | PlanPoseRoute -> button "PlanPoseRoute" "Plan route" presentation.CanPlan planMessage dispatch
        | PoseBusy ->
            stack
                [ match model.AppPlanningProgress with
                  | Some update ->
                      text
                          (sprintf "%s · %d/%d" update.Progress.Stage update.Progress.Completed update.Progress.Total)
                          12.
                  | None -> ()
                  button
                      "CancelPoseOperation"
                      (if model.Arms.Telemetry |> Option.exists (fun arm -> arm.Phase = MovingArms) then
                           "Stop · retain hold"
                       else
                           "Cancel · retain hold")
                      true
                      (if model.Workspace.Preparation.Stage = PreparationIdle then
                           Stop
                       else
                           prep CancelPreparation)
                      dispatch ]
        | _ -> text "" 1.

    let private poses (model: Model) (presentation: PosePresentation) dispatch : IView =
        let plan = model.Workspace.Preparation.Plan

        let selected =
            match plan |> Option.map _.Kind with
            | Some(MoveToDefault pose) when presentation.Active -> Some pose
            | _ -> model.PosePanel.Selected

        stack
            [ for pose, description in [ VrReady, "Slightly bent elbows."; TableReady, "Raised grippers." ] do
                  Button.create
                      [ Button.name (
                            if pose = VrReady then
                                "SelectVrReady"
                            else
                                "SelectTableReady"
                        )
                        Button.horizontalAlignment Avalonia.Layout.HorizontalAlignment.Stretch
                        Button.padding (Thickness(12., 10.))
                        Button.cornerRadius 8.
                        Button.background (
                            SolidColorBrush(Color.Parse(if selected = Some pose then "#285C57" else "#24364D"))
                        )
                        Button.isEnabled (not presentation.Active)
                        Button.content (stack [ text (DefaultPose.name pose) 17.; text description 12. ])
                        Button.onClick (
                            (fun _ -> dispatch (PoseControls(SelectDefaultPose pose))),
                            subPatchOptions = SubPatchOptions.OnChangeOf pose
                        ) ]
                  |> View.withKey (DefaultPose.name pose)
                  :> IView
              if presentation.Step = ConfirmPoseWorkspace then
                  workspace model dispatch
              elif presentation.Step = PlanPoseRoute then
                  details "WorkspaceDetails" "Workspace" [ workspace model dispatch ] model dispatch
              let request =
                  selected
                  |> Option.map (PlanDefaultPose >> prep)
                  |> Option.defaultValue (PoseControls(OpenPosePanel None))

              commonStep model presentation request dispatch ]

    let private positioning (model: Model) (presentation: PosePresentation) dispatch : IView =
        let preparation = model.Workspace.Preparation
        let connected = model.Session.Stage = Ready

        let driving =
            match preparation.Stage with
            | PositioningHold _ -> true
            | _ -> false

        let parkedWaiting =
            match preparation.Stage with
            | ParkingPositioning _ -> true
            | _ -> false

        let bound =
            PositioningInput.permitted
                { Active = true
                  Minimized = false
                  EditingText = false }
                model.PosePanel
                model.Workspace
                model.Arms

        let robot = model.Runtime.Robot

        let canPrepare =
            connected
            && driving
            && bound
            && (robot |> Option.exists (fun r -> not r.Armed && r.Fault.IsNone))

        let canArm = canPrepare && (robot |> Option.exists _.Enabled)
        let canPark = connected && (driving || parkedWaiting)

        let driveStatus =
            if not connected then
                "Connect before driving."
            elif parkedWaiting then
                "Stopping and parking…"
            elif driving && not bound then
                "Waiting for the verified arm hold."
            elif driving then
                match robot with
                | Some r when r.Fault.IsSome -> "Wheel fault · open Details."
                | Some r when r.Armed -> "Wheels armed · hold Shift and a direction key to drive."
                | Some r when r.Enabled -> "Wheels prepared · release all drive keys, then Arm wheels."
                | _ -> "Prepare wheels, then Arm wheels."
            elif preparation.Stage = CarryReady then
                "Arms folded. Enable manual driving mode below."
            else
                "Driving is locked until the arms are folded and held."

        let phase =
            match preparation.Stage with
            | PositioningHold _
            | EnteringPositioning
            | CarryReady -> 1
            | ParkingPositioning _ -> 2
            | ConfirmPreparationGeometry _
            | PlanningPreparation UnfoldToReady
            | ExecutingPreparation UnfoldToReady
            | PreparationComplete -> 3
            | ReviewingPreparation when preparation.Plan |> Option.exists (fun p -> p.Kind = UnfoldToReady) -> 3
            | _ -> 0

        stack
            [ row
                  [ for index, title in List.indexed [ "Fold arms"; "Drive manually"; "Park"; "Table ready" ] do
                        text ((if phase = index then "● " else "○ ") + title + "  ") 12. ]
              text "Manual driving" 18.
              text driveStatus 12.
              row
                  [ button
                        "PreparePositioningWheels"
                        "Prepare wheels"
                        canPrepare
                        (prep PreparePositioningWheels)
                        dispatch
                    button "ArmPositioningWheels" "Arm wheels" canArm (prep ArmPositioningWheels) dispatch
                    button "StopAndParkPositioning" "Stop & park" canPark (prep StopAndParkPositioning) dispatch ]
              text
                  "Hold Shift + W/S to go forward/back, A/D to move sideways, Q/E to turn. Release to stop; Space disarms. Slow speed · arms held fixed."
                  12.
              match preparation.Stage with
              | CarryReady ->
                  button
                      "EnterPositioningHold"
                      "Enable manual driving mode"
                      presentation.CanPlan
                      (prep EnterPositioningHold)
                      dispatch
              | PositioningHold _ -> ()
              | ParkingPositioning _ ->
                  button
                      "RetryStopAndParkPositioning"
                      "Retry stop & park"
                      connected
                      (prep StopAndParkPositioning)
                      dispatch
              | ConfirmPreparationGeometry _ ->
                  text
                      ("Review table height "
                       + model.Policy.TableHeight
                       + " m and the new table footprint.")
                      13.

                  button "EditPoseTable" "Edit in Setup" true (PoseControls EditPoseTable) dispatch

                  check
                      "PreparationGeometryConfirmed"
                      "Table geometry is correct in the new parked frame"
                      preparation.GeometryConfirmed
                      (fun value -> prep (ConfirmParkedGeometry value))
                      dispatch

                  button
                      "PlanTrainingUnfold"
                      "Preview move to Table ready"
                      (presentation.CanPlan && preparation.GeometryConfirmed)
                      (prep PlanTrainingUnfold)
                      dispatch
              | PreparationComplete -> text "Ready. Start the task explicitly from Tasks." 13.
              | ReviewingPreparation -> ()
              | _ ->
                  if phase = 0 then
                      text "Prepare arms for driving" 16.

                      text
                          "Fold and raise the arms in front of the body. The base stays parked. Preview first; arms move only after review and Start."
                          12.

                  if presentation.Step = PlanPoseRoute then
                      button
                          "PlanCompactRaise"
                          "Preview arm fold"
                          (presentation.CanPlan && preparation.Supported = Some true)
                          (prep PlanCompactRaise)
                          dispatch
                  else
                      commonStep model presentation (prep PlanCompactRaise) dispatch
              if
                  preparation.Stage <> PreparationIdle
                  && presentation.Step <> PoseBusy
                  && presentation.Step <> ReviewPoseRoute
              then
                  button
                      "CancelPreparation"
                      "Reset preparation · retain hold"
                      connected
                      (prep CancelPreparation)
                      dispatch ]

    let entry (model: Model) dispatch : IView =
        let presentation = PosePresentation.derive model

        stack
            [ button
                  "OpenPosePanel"
                  (if presentation.Active then "Open controls" else "Set pose")
                  true
                  (PoseControls(OpenPosePanel None))
                  dispatch
              if presentation.Active then
                  text presentation.Status 12. ]

    let legacyView (model: Model) dispatch : IView =
        let ui = model.PosePanel
        let presentation = PosePresentation.derive model
        let preparation = model.Workspace.Preparation

        let supportText =
            match preparation.Support with
            | SupportUnchecked -> "Support not checked"
            | SupportChecking _ -> "Checking support…"
            | SupportAvailable -> "Robot support ready"
            | SupportUnavailable reason -> reason

        let checking =
            match preparation.Support with
            | SupportChecking _ -> true
            | _ -> false

        let failure = preparation.Failure |> Option.orElse model.Error

        let content =
            stack
                [ if failure.IsSome || preparation.Stage = PreparationInterrupted then
                      let reason = failure |> Option.defaultValue preparation.Notice

                      text
                          (if reason.Length > 110 then
                               reason.Substring(0, 107) + "…"
                           else
                               reason)
                          13.

                      button "CopyPoseDiagnostics" "Copy diagnostics" true CopyArmDiagnostics dispatch
                      details "FailureDetails" "Error details" [ text reason 12. ] model dispatch
                  ContentControl.create
                      [ ContentControl.name "PoseReviewHost"
                        ContentControl.isVisible (presentation.Step = ReviewPoseRoute)
                        ContentControl.content (
                            if presentation.Step = ReviewPoseRoute then
                                review model presentation dispatch
                            else
                                text "" 1.
                        ) ]
                  |> View.withKey "pose-review-host"
                  :> IView
                  ContentControl.create
                      [ ContentControl.name "PoseToolsHost"
                        ContentControl.content (
                            match ui.Tab with
                            | PosesTab when presentation.Step <> ReviewPoseRoute -> poses model presentation dispatch
                            | PositionRobotTab -> positioning model presentation dispatch
                            | AdvancedPosesTab ->
                                stack
                                    [ ContentControl.create
                                          [ ContentControl.content (
                                                if presentation.Step = ConfirmSupervision then
                                                    supervision model dispatch
                                                elif presentation.Step = EnablePoseHold then
                                                    button
                                                        "PreparationEnableArms"
                                                        "Enable hold"
                                                        presentation.CanEnable
                                                        EnableArms
                                                        dispatch
                                                elif presentation.Step = PoseBusy then
                                                    commonStep model presentation Stop dispatch
                                                else
                                                    text "" 1.
                                            ) ]
                                      :> IView
                                      ArmView.view model dispatch ]
                            | _ -> text "" 1.
                        ) ]
                  |> View.withKey "pose-tools-host"
                  :> IView
                  match preparation.Support with
                  | SupportUnavailable _ ->
                      button
                          "RetryPoseSupport"
                          "Retry support check"
                          (model.Session.Stage = Ready)
                          (prep CheckPreparationSupport)
                          dispatch
                  | _ -> ()
                  details
                      "PoseDetails"
                      "Details"
                      [ text supportText 12.
                        button
                            "PreparationCheckSupport"
                            "Recheck support"
                            (model.Session.Stage = Ready && not checking)
                            (prep CheckPreparationSupport)
                            dispatch
                        text "VR ready: 18° elbows, shoulders 5° outward. Table ready: episode 0 / frame 352." 12.
                        text "Arm planning runs in F# on this computer. Grippers stay unchanged." 12.
                        match model.Arms.Telemetry with
                        | Some arm ->
                            text
                                (sprintf
                                    "Measured joints (radians)\nLeft %A\nRight %A\nTracking error %.2f°"
                                    arm.Measured.Left
                                    arm.Measured.Right
                                    (arm.MaxErrorRadians * 180. / Math.PI))
                                12.

                            text arm.Reason 12.

                            match arm.Fault with
                            | Some fault -> text fault 12.
                            | None -> ()
                        | None -> ()
                        text preparation.Notice 12.
                        if ui.Tab <> AdvancedPosesTab then
                            button "CopyArmDiagnostics" "Copy arm diagnostics" true CopyArmDiagnostics dispatch
                        for item in model.ArmJournal |> List.rev |> List.truncate 5 do
                            text item 12. ]
                      model
                      dispatch ]

        Grid.create
            [ Grid.name "PosePanel"
              Grid.rowDefinitions "Auto,Auto,Auto,*"
              Grid.children
                  [ ContentControl.create
                        [ Grid.row 0
                          ContentControl.content (
                              row
                                  [ button "BackFromPoses" "← Back" true (PoseControls ClosePosePanel) dispatch
                                    text "Set pose" 20.
                                    button
                                        "StopPoseHold"
                                        "Stop / Hold Arms"
                                        (model.Arms.Telemetry |> Option.exists _.Enabled)
                                        Stop
                                        dispatch ]
                          ) ]
                    ContentControl.create
                        [ Grid.row 1
                          ContentControl.margin (Thickness(0., 8., 0., 8.))
                          ContentControl.content (
                              row
                                  [ for tab, name, title in
                                        [ PosesTab, "PosesTab", "Poses"
                                          PositionRobotTab, "PositionRobotTab", "Position robot"
                                          AdvancedPosesTab, "AdvancedPosesTab", "Advanced" ] do
                                        Button.create
                                            [ Button.name name
                                              Button.content title
                                              Button.padding (Thickness(9., 8.))
                                              Button.background (
                                                  SolidColorBrush(
                                                      Color.Parse(if ui.Tab = tab then "#285C57" else "#24364D")
                                                  )
                                              )
                                              Button.onClick (
                                                  (fun _ -> dispatch (PoseControls(SelectPosePanelTab tab))),
                                                  subPatchOptions = SubPatchOptions.OnChangeOf tab
                                              ) ]
                                        :> IView ]
                          ) ]
                    ContentControl.create
                        [ Grid.row 2
                          ContentControl.margin (Thickness(0., 0., 0., 10.))
                          ContentControl.content (
                              stack
                                  [ TextBlock.create
                                        [ TextBlock.name "PoseStatus"
                                          TextBlock.text presentation.Status
                                          TextBlock.textWrapping TextWrapping.Wrap ]
                                    :> IView
                                    if
                                        presentation.Active
                                        && presentation.Step <> ReviewPoseRoute
                                        && ui.Tab <> PosePanelState.activeTab preparation model.Arms ui.Tab
                                    then
                                        button
                                            "OpenActivePoseControls"
                                            "Show active controls"
                                            true
                                            (PoseControls(OpenPosePanel None))
                                            dispatch ]
                          ) ]
                    ScrollViewer.create
                        [ Grid.row 3
                          ScrollViewer.verticalScrollBarVisibility Primitives.ScrollBarVisibility.Auto
                          ScrollViewer.content content ] ] ]
        |> View.withKey "focused-pose-panel"
        :> IView


    let view (model: Model) dispatch : IView =
        let target = PosePanelState.tableReady model.PosePanel

        let available =
            model.Workspace.Run.IsNone
            && model.Operator.Request.IsNone
            && (model.Arms.Telemetry
                |> Option.forall (fun arm -> arm.Phase <> MovingArms && arm.Phase <> PlanningArms))

        let supported =
            target <> TableReadySplayed || model.Operator.SplayedTableReadySupported

        let canAct = OperatorControls.poseActionsAvailable model
        let canMoveTable = supported && canAct

        stack
            [ button "BackFromPoses" "← Back" true (PoseControls ClosePosePanel) dispatch
              text "Set pose" 20.
              CheckBox.create
                  [ CheckBox.name "SplayTableReady"
                    CheckBox.content "Splay elbows"
                    CheckBox.isChecked model.PosePanel.SplayTableReady
                    CheckBox.isEnabled (available && model.Operator.Intent.IsNone)
                    CheckBox.onClick (fun event ->
                        match event.Source with
                        | :? CheckBox as control ->
                            dispatch (PoseControls(SetTableReadySplay(control.IsChecked.GetValueOrDefault())))
                        | _ -> ()) ]
              |> View.withKey "SplayTableReady"

              if model.Session.Stage = Ready && not supported then
                  text "Reconnect with the matching adapter to use splayed elbows." 12.

              row
                  [ button
                        "PreviewOperatorPose"
                        "Preview Table ready"
                        canMoveTable
                        (Operator(RequestOperator(PreviewOperatorPose target)))
                        dispatch
                    button
                        "MoveOperatorPose"
                        "Move to Table ready"
                        canMoveTable
                        (Operator(RequestOperator(MoveOperatorPose target)))
                        dispatch ]

              match OperatorControls.stereoDepth model with
              | Some { Review = Some review } ->
                  if not review.Held then
                      button
                          "HoldForStereoReview"
                          "Enable arm hold & refresh review"
                          canAct
                          (Operator(RequestOperator(HoldForStereoReview review.ReducedMargin)))
                          dispatch
                  elif System.Diagnostics.Stopwatch.GetTimestamp() >= review.ExpiresAt then
                      button
                          "RefreshStereoReview"
                          "Refresh expired review"
                          canAct
                          (Operator(RequestOperator(ReviewStereoRoute review.ReducedMargin)))
                          dispatch
                  else
                      if review.RaisedReady then
                          text
                              "Verify the upward sweep is clear. This raises the arms from their current height into normal clearance."
                              12.
                      elif review.ReducedMargin then
                          text "Verify the sweep locally. This move uses 2 mm above the configured tabletop." 12.

                      if not review.Conflicts.IsEmpty then
                          text $"Override applies only to the {review.Conflicts.Length} marked cells on this route." 12.

                      button
                          "MoveReviewedStereo"
                          (if review.RaisedReady then
                               "Raise to Table ready once"
                           elif review.ReducedMargin then
                               "Override clearance & move once"
                           else
                               "Override marked cells & move once")
                          (canAct
                           && model.Workspace.ShowVisualization
                           && (not model.Workspace.Compact || model.Workspace.ShowSimulation))
                          (Operator(RequestOperator(MoveReviewedStereo review.PlanId)))
                          dispatch
              | Some depth when depth.Blocked.IsSome || depth.HeightOverrideAvailable ->
                  button
                      "ReviewStereoRoute"
                      (if depth.HeightOverrideAvailable then
                           "Review clearance override"
                       else
                           "Review stereo override route")
                      canAct
                      (Operator(RequestOperator(ReviewStereoRoute depth.HeightOverrideAvailable)))
                      dispatch
              | _ -> ()

              row
                  [ button
                        "PreviewVrReady"
                        "Preview VR ready"
                        canAct
                        (Operator(RequestOperator(PreviewOperatorPose VrReady)))
                        dispatch
                    button
                        "MoveVrReady"
                        "Move to VR ready"
                        canAct
                        (Operator(RequestOperator(MoveOperatorPose VrReady)))
                        dispatch ]

              text model.Operator.Notice 13.

              let footprint =
                  if model.Workspace.TableMode = MeasuredTable then
                      "Measured footprint required"
                  else
                      "Footprint off"

              let heightGuard =
                  if model.Workspace.TipHeightEnabled then
                      match PolicyTrial.minimumTipHeight model.Policy with
                      | Ok height ->
                          $"elbows and grippers ≥ {height + Axol.Motion.SurfacePolicy.Margin:F3} m everywhere"
                      | Error error -> error
                  else
                      "global height limit off"

              text (footprint + " · " + heightGuard) 12.
              button "EditPoseTable" "Table settings" available (PoseControls EditPoseTable) dispatch

              let lift = model.Runtime.Robot |> Option.bind _.Lift

              let pct =
                  lift
                  |> Option.bind _.Percent
                  |> Option.map (fun p -> $"Center lift · {p:F1}%%")
                  |> Option.defaultValue "Center lift · height unavailable"

              details
                  "CenterLift"
                  "Adjust table height"
                  [ text pct 14.
                    text "Park clear of the table lip and confirm the column and both arms have room above." 12.
                    let active =
                        match model.Operator.Stage with
                        | OperatorAdjustingHeight _ -> true
                        | _ -> false

                    match lift with
                    | Some status ->
                        text (sprintf "One press · up to %.2f s or 2%% rise" status.MaximumHoldSeconds) 12.

                        match status.Issue with
                        | Some problem -> text problem 12.
                        | None -> ()

                        if status.Token.IsSome && active then
                            let instruction =
                                if status.Moving then
                                    "Raising center column · release Page Up to stop"
                                elif status.Commanded then
                                    "Raise requested · waiting for measured movement. Release Page Up to stop."
                                elif status.Neutral then
                                    "Hold Page Up to raise. Release to stop and check depth."
                                else
                                    "Release Page Up before raising."

                            text instruction 14.
                        else
                            if active then
                                text
                                    (model.Runtime.Robot
                                     |> Option.map _.Reason
                                     |> Option.defaultValue "Waiting for lift")
                                    12.

                            button
                                "PrepareCenterLift"
                                "Park & hold for lift"
                                (OperatorControls.liftControlsAvailable model)
                                (Operator(RequestOperator AdjustTableHeight))
                                dispatch
                    | None -> text "Connect a matching base adapter for lift feedback." 12. ]
                  model
                  dispatch

              if model.Workspace.TipHeightEnabled && model.Operator.ElbowSplaySupported then
                  details
                      "ElbowSplay"
                      "Recovery for an elbow below the height limit"
                      [ text
                            "Preview a short outward lift from the current posture while the grippers hold position."
                            12.
                        if not (OperatorPolicy.armsReady model) then
                            button
                                "HoldForElbowSplay"
                                "Park & enable arm hold"
                                (OperatorControls.poseActionsAvailable model)
                                (Operator(RequestOperator(SelectOperatorMode ArmsMode)))
                                dispatch
                        else
                            button
                                "PreviewElbowSplay"
                                "Preview elbow splay"
                                (OperatorControls.poseActionsAvailable model)
                                (Operator(RequestOperator PreviewElbowSplay))
                                dispatch

                            match model.Workspace.Preparation.Plan with
                            | Some plan when plan.Kind = SplayClearance ->
                                text
                                    $"~{plan.Duration:F0} s · left sweep {plan.Bounds.Left:F3} m · right sweep {plan.Bounds.Right:F3} m"
                                    12.

                                text
                                    "Verify locally that the elbow is free of contact and the outward sweep is clear."
                                    12.

                                button
                                    "MoveElbowSplay"
                                    "Sweep clear · Move"
                                    (OperatorControls.poseActionsAvailable model && model.Workspace.ShowVisualization)
                                    (Operator(RequestOperator(MoveReviewedElbowSplay plan.Id)))
                                    dispatch
                            | _ -> () ]
                      model
                      dispatch

              match model.Operator.Stage with
              | OperatorProblem _ -> button "PoseFailureDetails" "Details" true (Operator OpenOperatorDetails) dispatch
              | _ -> () ]
