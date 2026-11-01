namespace Axol.Controller

open System
open Avalonia.Controls
open Avalonia.FuncUI.DSL
open Avalonia.FuncUI.Types
open Avalonia.Layout
open Avalonia.Media
open Axol.Client

module ArmView =
    let private label text : IView =
        SelectableTextBlock.create
            [ SelectableTextBlock.text text
              SelectableTextBlock.textWrapping TextWrapping.Wrap
              SelectableTextBlock.foreground (SolidColorBrush(Color.Parse "#EAF0F7")) ]

    let private button (title: string) enabled message dispatch : IView =
        View.createWithKey
            title
            Button.create
            [ Button.content title
              Button.isEnabled enabled
              Button.onClick ((fun _ -> dispatch message), subPatchOptions = SubPatchOptions.OnChangeOf message) ]

    let view (model: Model) dispatch : IView =
        let telemetry = model.Arms.Telemetry

        let proposalForPlanning = ControllerState.proposalForPlanning model

        let canPlanPose =
            model.Policy.Stage = PolicyDisconnected
            && model.Session.Stage = Ready
            && model.ClearWorkspace
            && (telemetry |> Option.exists JointControl.canPlan)

        let canPlanJoint =
            canPlanPose && (JointControl.stepRadians model.JointStepDegrees |> Result.isOk)

        let phase =
            match model.Arms with
            | ArmsOffline reason -> reason
            | ArmsConnecting -> "Reading arm positions…"
            | ArmsConnected value -> $"{value.Phase} · {value.Reason}"

        let proposal =
            match model.ArmProposal with
            | NoArmProposal -> "Type a request, or select a captured pose."
            | InterpretingArmRequest _ -> "Cosmos is interpreting the request…"
            | ArmClarification text -> "Clarification needed: " + text
            | RejectedArmProposal text -> text
            | ProposedArmAction(action, explanation) -> ArmAction.describe action + "\n" + explanation

        View.createWithKey
            "arm-panel"
            StackPanel.create
            [ StackPanel.spacing 10.0
              StackPanel.children
                  [ label "ARMS / COSMOS · POSE AND HOLD"
                    label phase
                    label (
                        if model.Session.Stage <> Ready then
                            "Connect before enabling or planning arm movement."
                        elif not model.ClearWorkspace then
                            "Confirm the clear workspace to enable arms and use movement controls."
                        else
                            match telemetry with
                            | None -> "Waiting for arm telemetry."
                            | Some value when value.Fault.IsSome -> "Arm fault: " + value.Fault.Value
                            | Some value when not value.Enabled -> "Enable Arms / Hold once to make planning available."
                            | Some value when value.Phase = PlanningArms ->
                                "Planning is running. Start becomes available when the preview is ready."
                            | Some value when value.Phase = MovingArms ->
                                "Movement is running. Stop / Hold Arms remains available."
                            | Some value when value.Phase = ReadyArmPlan && value.Plan.IsSome ->
                                "Plan ready: press Start reviewed plan. Typing or switching windows keeps this preview; movement needs the active app."
                            | Some _ ->
                                "Arms are already enabled. Choose a hand or joint plan, or optionally reset to the VR baseline."
                    )
                    label ("Hand translation planner: " + ArmPlanner.name model.HandPlanner)
                    WrapPanel.create
                        [ WrapPanel.children
                              [ button
                                    "Use SDK IK"
                                    (ControllerState.canSelectHandPlanner model)
                                    (SelectHandPlanner SdkPlanner)
                                    dispatch
                                button
                                    "Use MathNet IK"
                                    (ControllerState.canSelectHandPlanner model)
                                    (SelectHandPlanner MathNetPlanner)
                                    dispatch ] ]
                    CheckBox.create
                        [ CheckBox.name "FsIKExtraChecks"
                          CheckBox.content "FsIK extra geometry audit"
                          CheckBox.isChecked (model.HandChecks = FullChecks)
                          CheckBox.isEnabled (
                              model.HandPlanner = MathNetPlanner && ControllerState.canSelectHandPlanner model
                          )
                          CheckBox.onIsCheckedChanged (fun event ->
                              match event.Source with
                              | :? CheckBox as control ->
                                  dispatch (
                                      SelectFsIKChecks(
                                          if control.IsChecked.GetValueOrDefault() then
                                              FullChecks
                                          else
                                              RequiredChecks
                                      )
                                  )
                              | _ -> ()) ]
                    label
                        "Optional audit: stricter straightness/orientation checks. Joint bounds, speed, acceleration, collision checks and explicit Start remain required. FsIK uses continuous timing and reuses the planner worker."
                    label
                        "MathNet is an experimental hand-translation planner. It holds orientation and the other arm. Joint steps and saved poses use the SDK planner. Choosing a planner does not enable or move the arms."
                    label
                        "Base driving is locked in arm manipulation. Navigation hold permits only individually reviewed base steps while arms stay fixed. Manual arm mode leaves grippers untouched. Measured angles up to 0.2° outside a joint limit allow Enable/Hold and planning; planning uses the nearest legal boundary and shows any adjustment for review. Motion targets use model limits. Supervise with a clear workspace; external obstacles are not modeled."
                    View.createWithKey
                        "arm-clear-workspace"
                        CheckBox.create
                        [ CheckBox.content "I have checked the workspace is clear and will supervise movement"
                          CheckBox.isChecked model.ClearWorkspace
                          CheckBox.onIsCheckedChanged (fun args ->
                              match args.Source with
                              | :? CheckBox as box ->
                                  dispatch (WorkspaceClearChanged(box.IsChecked.GetValueOrDefault()))
                              | _ -> ()) ]
                    WrapPanel.create
                        [ WrapPanel.orientation Orientation.Horizontal
                          WrapPanel.children
                              [ button
                                    "Enable Arms / Hold"
                                    (model.ClearWorkspace
                                     && (telemetry
                                         |> Option.exists (fun value ->
                                             value.Phase = ReadOnlyArms && value.Fault.IsNone)))
                                    EnableArms
                                    dispatch
                                button "Set VR baseline / Plan only" canPlanPose PlanSdkRestPose dispatch
                                button "Stop / Hold Arms" (telemetry |> Option.exists _.Enabled) Stop dispatch ] ]
                    label "TRAINING READY POSE"
                    button
                        "Preview training ready pose"
                        (model.Workspace.Run.IsNone && model.Workspace.Status <> WorkspaceActive)
                        (Work PreviewTrainingReadyPose)
                        dispatch
                    button
                        "Plan training ready pose"
                        (canPlanPose
                         && (telemetry
                             |> Option.exists (fun arms -> arms.ModelId = TrainingReadyPose.reference.ModelId)))
                        PlanTrainingReadyPose
                        dispatch
                    label
                        "Recorded arms-raised working posture. Plan both arms, review, then Start reviewed plan. Grippers stay unchanged. Check the tabletop and camera view on this setup."
                    match telemetry with
                    | Some value ->
                        label
                            $"Measured joints (degrees) · max tracking error {value.MaxErrorRadians * 180.0 / Math.PI:F1}°"

                        label (
                            "L: "
                            + (value.Measured.Left
                               |> List.map (fun angle -> sprintf "%+.1f" (angle * 180.0 / Math.PI))
                               |> String.concat "  ")
                        )

                        label (
                            "R: "
                            + (value.Measured.Right
                               |> List.map (fun angle -> sprintf "%+.1f" (angle * 180.0 / Math.PI))
                               |> String.concat "  ")
                        )

                        match value.Fault with
                        | Some fault -> label ("FAULT: " + fault)
                        | None -> ()
                    | None -> ()
                    View.createWithKey
                        "arm-plan-review"
                        StackPanel.create
                        [ StackPanel.spacing 8.0
                          StackPanel.children
                              [ label ("PLAN STATUS · " + phase)
                                button "Copy arm diagnostics" true CopyArmDiagnostics dispatch
                                match model.Error with
                                | Some error -> label ("ERROR · " + error)
                                | None -> ()
                                match telemetry |> Option.bind _.Plan with
                                | Some plan ->
                                    label
                                        $"PLAN PREVIEW · {ArmPlanner.name plan.Planner} · {plan.Duration.TotalSeconds:F1} seconds · robot coordinates in metres"

                                    for side, start, target in
                                        List.zip3 [ "Left"; "Right" ] plan.TipStart plan.TipTarget do
                                        label (
                                            sprintf
                                                "%s tip: (%.3f, %.3f, %.3f) → (%.3f, %.3f, %.3f)"
                                                side
                                                start.Forward
                                                start.Left
                                                start.Up
                                                target.Forward
                                                target.Left
                                                target.Up
                                        )

                                    label "Joint targets (degrees):"

                                    label (
                                        ArmPose.values plan.Target
                                        |> List.map (fun angle -> sprintf "%+.1f" (angle * 180.0 / Math.PI))
                                        |> String.concat "  "
                                    )

                                    button
                                        "Start reviewed plan"
                                        (model.Policy.Stage = PolicyDisconnected
                                         && model.ClearWorkspace
                                         && (telemetry |> Option.exists (fun value -> value.Phase = ReadyArmPlan)))
                                        StartReviewedPlan
                                        dispatch
                                | None ->
                                    button "Start reviewed plan" false StartReviewedPlan dispatch

                                    label
                                        "Start becomes available after a validated plan preview. Connect, confirm the workspace, Enable Arms / Hold, then Set VR baseline / Plan only." ] ]
                    label
                        "Set VR baseline uses the native SDK VR reset, including its configured speed and contact guard. Review both arms, then Start. Reset is optional; other plans start from the measured pose. Later plans use fresh measured joints; grippers stay unchanged."
                    label "MANUAL JOINT CONTROL"
                    label
                        "Set a step in degrees (up to 5°). − / + plans one joint change; review the targets, then press Start reviewed plan."
                    View.createWithKey
                        "joint-step-degrees"
                        TextBox.create
                        [ TextBox.watermark "Joint step (degrees)"
                          TextBox.text model.JointStepDegrees
                          TextBox.onTextChanged (JointStepDegreesChanged >> dispatch) ]
                    for side in [ LeftArm; RightArm ] do
                        label (if side = LeftArm then "Left arm" else "Right arm")

                        for joint in ArmJoint.all do
                            let measured =
                                telemetry
                                |> Option.map (fun value ->
                                    let angles =
                                        if side = LeftArm then
                                            value.Measured.Left
                                        else
                                            value.Measured.Right

                                    sprintf "%+.3f°" (angles[ArmJoint.index joint] * 180.0 / Math.PI))
                                |> Option.defaultValue "—"

                            View.createWithKey
                                (sprintf "joint-%A-%A" side joint)
                                WrapPanel.create
                                [ WrapPanel.children
                                      [ label (ArmJoint.name joint + "  " + measured)
                                        button "−" canPlanJoint (PlanJointStep(side, joint, DecreaseAngle)) dispatch
                                        button "+" canPlanJoint (PlanJointStep(side, joint, IncreaseAngle)) dispatch ] ]
                    View.createWithKey
                        "arm-pose-name"
                        TextBox.create
                        [ TextBox.watermark "Name this measured pose"
                          TextBox.text model.PoseName
                          TextBox.onTextChanged (PoseNameChanged >> dispatch) ]
                    button "Capture measured pose" telemetry.IsSome CapturePose dispatch
                    for pose in model.ArmWorkspace.Poses do
                        View.createWithKey
                            ("saved-pose-" + string pose.Id)
                            WrapPanel.create
                            [ WrapPanel.children
                                  [ button
                                        ("Use pose: " + pose.Name)
                                        (telemetry
                                         |> Option.exists (fun value ->
                                             pose.RobotHost = ControllerState.robotIdentity model
                                             && pose.ModelId = value.ModelId))
                                        (SelectPose pose.Id)
                                        dispatch
                                    button "Delete" true (DeletePose pose.Id) dispatch ] ]
                    label "COSMOS SETTINGS"
                    View.createWithKey
                        "cosmos-base-url"
                        TextBox.create
                        [ TextBox.watermark "OpenAI-compatible /v1 base URL"
                          TextBox.text model.ArmWorkspace.Chat.BaseUrl
                          TextBox.onTextChanged (ArmChatBaseUrlChanged >> dispatch) ]
                    View.createWithKey
                        "cosmos-model"
                        TextBox.create
                        [ TextBox.watermark "Served model name"
                          TextBox.text model.ArmWorkspace.Chat.Model
                          TextBox.onTextChanged (ArmChatModelChanged >> dispatch) ]
                    button "Save Cosmos settings" true SaveArmSettings dispatch
                    View.createWithKey
                        "arm-request"
                        TextBox.create
                        [ TextBox.watermark "e.g. raise the left hand 5 cm and hold"
                          TextBox.text model.ArmText
                          TextBox.acceptsReturn true
                          TextBox.maxLength 500
                          TextBox.onTextChanged (ArmTextChanged >> dispatch) ]
                    button
                        "Ask Cosmos"
                        (telemetry.IsSome
                         && (match model.ArmProposal with
                             | InterpretingArmRequest _ -> false
                             | _ -> true))
                        AskCosmos
                        dispatch
                    WrapPanel.create
                        [ WrapPanel.children
                              [ button "Copy Cosmos chat" (not model.ArmHistory.IsEmpty) CopyCosmosChat dispatch
                                button
                                    "Clear Cosmos chat"
                                    (not model.ArmHistory.IsEmpty
                                     || model.ArmText <> ""
                                     || model.ArmProposal <> NoArmProposal)
                                    ClearCosmosChat
                                    dispatch ] ]
                    for role, content in model.ArmHistory |> List.rev |> List.truncate 6 |> List.rev do
                        label (role + ": " + content)
                    label proposal
                    button "Apply proposal / Plan only" (Result.isOk proposalForPlanning) ApplyArmProposal dispatch
                    for entry in model.ArmJournal |> List.rev |> List.truncate 5 |> List.rev do
                        label entry
                    match proposalForPlanning with
                    | Error reason -> label reason
                    | Ok _ ->
                        label
                            "Apply calculates a plan without moving. Review the preview below, then press Start reviewed plan."
                    match model.Error with
                    | Some error -> label ("ERROR · " + error)
                    | None -> ()
                    label
                        "Space, window changes, text focus, stale UI, or lost connection stop movement and retain holding torque. Restart requires a new plan and explicit Start." ] ]
