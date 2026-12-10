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

    let private sideName =
        function
        | LeftArm -> "Left"
        | RightArm -> "Right"

    let private jointRow (model: Model) dispatch side joint enabled : IView =
        let angles =
            match model.Arms with
            | ArmsConnected arm ->
                if side = LeftArm then
                    arm.Measured.Left
                else
                    arm.Measured.Right
            | ArmsInspected(_, sample) ->
                if side = sample.ActiveSide then
                    sample.Active
                else
                    sample.PassiveProximal
            | _ -> []

        let measured =
            angles
            |> List.tryItem (ArmJoint.index joint)
            |> Option.map (fun angle -> sprintf "%+.3f°" (angle * 180. / Math.PI))
            |> Option.defaultValue "—"

        let nudge direction (title: string) column =
            Button.create
                [ Grid.column column
                  Button.name (sprintf "nudge-%A-%A-%A" side joint direction)
                  Button.content title
                  Button.width 36.
                  Button.height 32.
                  Button.isEnabled (enabled && model.ReleasedArm <> Some side)
                  Button.onClick (
                      (fun _ -> dispatch (NudgeJointStep(side, joint, direction))),
                      subPatchOptions = SubPatchOptions.OnChangeOf(side, joint, direction)
                  ) ]
            :> IView

        View.createWithKey
            (sprintf "joint-%A-%A" side joint)
            Grid.create
            [ Grid.name (sprintf "joint-%A-%A" side joint)
              Grid.height 36.
              Grid.columnDefinitions "*,90,42,42"
              Grid.children
                  [ TextBlock.create
                        [ Grid.column 0
                          TextBlock.text (ArmJoint.name joint)
                          TextBlock.verticalAlignment VerticalAlignment.Center ]
                    :> IView
                    TextBlock.create
                        [ Grid.column 1
                          TextBlock.text measured
                          TextBlock.fontFamily (FontFamily "Consolas")
                          TextBlock.textAlignment TextAlignment.Right
                          TextBlock.verticalAlignment VerticalAlignment.Center
                          TextBlock.margin (Avalonia.Thickness(0., 0., 8., 0.)) ]
                    :> IView
                    nudge DecreaseAngle "−" 2
                    nudge IncreaseAngle "+" 3 ] ]

    let private jointStepInput (model: Model) dispatch : IView =
        View.createWithKey
            "joint-step-degrees"
            TextBox.create
            [ TextBox.name "JointStepDegrees"
              TextBox.watermark "Joint step (degrees)"
              TextBox.text model.JointStepDegrees
              TextBox.onTextChanged (JointStepDegreesChanged >> dispatch) ]

    let torqueRecovery (model: Model) dispatch : IView =
        let canReconnect =
            match model.Arms with
            | ArmsInspected _
            | ArmsOffline _ -> not model.TorqueReleasePending && model.ArmScopeVerified
            | _ -> false

        let title =
            if model.TorqueReleasePending then
                "Releasing torque�"
            else
                "Release torque on both arms"

        Expander.create
            [ Expander.header "Arm torque recovery"
              Expander.content (
                  StackPanel.create
                      [ StackPanel.spacing 8.
                        StackPanel.children
                            [ if model.Session.Stage = Ready && (model.Operator.NamedPosePreviewOnly) then
                                  label
                                      "Torque recovery requires physical arm control. Reconnect with Workstation planner to release torque."
                              elif model.Session.Stage = Ready then
                                  label
                                      "Support every arm you release. For single-arm nudges, keep the released arm secured and still."

                                  CheckBox.create
                                      [ CheckBox.content "The arms I will release are physically supported"
                                        CheckBox.isChecked model.TorqueReleaseConfirmed
                                        CheckBox.isEnabled (not model.TorqueReleasePending)
                                        CheckBox.onClick (fun event ->
                                            match event.Source with
                                            | :? CheckBox as control ->
                                                dispatch (ConfirmTorqueRelease(control.IsChecked.GetValueOrDefault()))
                                            | _ -> ()) ]

                                  button
                                      title
                                      (model.TorqueReleaseConfirmed
                                       && not model.TorqueReleasePending
                                       && model.ReleasedArm.IsNone)
                                      ReleaseArmTorque
                                      dispatch

                                  for side, title in [ LeftArm, "Release left arm"; RightArm, "Release right arm" ] do
                                      button
                                          title
                                          (model.TorqueReleaseConfirmed
                                           && not model.TorqueReleasePending
                                           && (model.ReleasedArm.IsNone || model.ReleasedArm = Some side))
                                          (ReleaseSingleArm side)
                                          dispatch

                                  match model.ReleasedArm with
                                  | Some released ->
                                      let powered = if released = LeftArm then RightArm else LeftArm
                                      let poweredName = sideName powered

                                      label (
                                          if model.ArmScopeVerified then
                                              sideName released + " arm released for this connection"
                                          else
                                              sideName released + " arm torque release awaiting confirmation"
                                      )

                                      button
                                          "Restore both-arm controls"
                                          (not model.TorqueReleasePending)
                                          RestoreArmPair
                                          dispatch

                                      match model.Arms with
                                      | ArmsInspected(reason, _)
                                      | ArmsOffline reason when model.ArmScopeVerified -> label reason
                                      | _ -> ()

                                      button
                                          ("Open " + poweredName.ToLowerInvariant() + " joint controls")
                                          true
                                          (SelectJointArm powered)
                                          dispatch
                                  | None -> ()

                                  button "Reconnect arm telemetry" canReconnect ReconnectArmTelemetry dispatch
                              button
                                  (if model.JogPending then "Starting Jog…" else "Jog")
                                  (ControllerState.canStartNativeJog model)
                                  StartNativeJog
                                  dispatch
                              match model.JogStatus with
                              | Some status -> label status
                              | None when model.Session.Stage <> Offline ->
                                  label "Disconnect here before starting Almond Jog."
                              | None -> label "Start Almond Jog here, then use the Almond web panel to drive and stop." ] ]
              ) ]

    let joints (model: Model) dispatch : IView =
        let side = model.SelectedJointArm
        let released = model.ReleasedArm = Some side
        let command = OperatorControls.jointEnableAction model

        let enable =
            match command, model.ReleasedArm with
            | Some(Operator PrepareJointControls), Some _ -> Some(Operator(PrepareSingleArmJoints side))
            | value, _ -> value

        let step = ControllerState.jointNudgeStep model

        StackPanel.create
            [ StackPanel.spacing 8.
              StackPanel.children
                  [ for arm in [ LeftArm; RightArm ] do
                        let status =
                            if model.ReleasedArm = Some arm then
                                if model.ArmScopeVerified then
                                    "Torque released"
                                else
                                    "Torque unconfirmed"
                            else
                                match model.Arms with
                                | ArmsConnected telemetry when telemetry.Enabled -> "Holding"
                                | ArmsConnected _ -> "Read-only"
                                | ArmsConnecting -> "Connecting"
                                | ArmsInspected(_, sample) when sample.ActiveSide = arm -> "Startup snapshot"
                                | ArmsInspected _ -> "WRIST_3 unresolved"
                                | ArmsOffline _ -> "Feedback unavailable"

                        button (sideName arm + " arm · " + status) true (SelectJointArm arm) dispatch
                    if model.Session.Stage = Ready && not model.Simulation && model.ReleasedArm.IsNone then
                        button
                            "Set up single-arm control"
                            (not model.TorqueReleasePending)
                            (OpenRobotSection RobotRecovery)
                            dispatch

                    if released then
                        label "This arm is released."
                    else
                        match enable with
                        | Some ReconnectArmTelemetry -> button "Retry telemetry" true ReconnectArmTelemetry dispatch
                        | Some action ->
                            let title =
                                if model.ReleasedArm.IsSome then
                                    "Enable " + (sideName side).ToLowerInvariant() + " hold"
                                else
                                    "Enable both-arm hold"

                            Button.create
                                [ Button.name "EnableJointControls"
                                  Button.content title
                                  Button.onClick (
                                      (fun _ -> dispatch action),
                                      subPatchOptions = SubPatchOptions.OnChangeOf action
                                  ) ]
                            :> IView
                        | None ->
                            Button.create
                                [ Button.name "EnableJointControls"
                                  Button.content "Enable hold"
                                  Button.isEnabled false ]
                            :> IView

                        match model.Arms with
                        | ArmsInspected(reason, _)
                        | ArmsOffline reason -> label reason
                        | _ -> ()
                    match model.Arms with
                    | ArmsInspected _ ->
                        label "Joint angles are from the last startup check. Retry telemetry to refresh."
                    | _ -> ()
                    label (sideName side + " arm · step per click (degrees)")
                    jointStepInput model dispatch
                    for joint in ArmJoint.all do
                        jointRow model dispatch side joint (Result.isOk step && not released) ] ]

    let cosmosSettings (model: Model) dispatch : IView list =
        [ label "Chat server URL"
          View.createWithKey
              "cosmos-base-url"
              TextBox.create
              [ TextBox.watermark "OpenAI-compatible /v1 base URL"
                TextBox.text model.ArmWorkspace.Chat.BaseUrl
                TextBox.onTextChanged (ArmChatBaseUrlChanged >> dispatch) ]
          label "Chat model name"
          View.createWithKey
              "cosmos-model"
              TextBox.create
              [ TextBox.watermark "Served model name"
                TextBox.text model.ArmWorkspace.Chat.Model
                TextBox.onTextChanged (ArmChatModelChanged >> dispatch) ]
          button "Save chat settings" true SaveArmSettings dispatch ]

    let view (model: Model) dispatch : IView =
        let telemetry = model.Arms.Telemetry

        let proposalForPlanning = ControllerState.proposalForPlanning model

        let proposal =
            match model.ArmProposal with
            | NoArmProposal -> "Type a request for Cosmos."
            | InterpretingArmRequest _ -> "Interpreting the request…"
            | ArmClarification text -> text
            | RejectedArmProposal text -> text
            | ProposedArmAction(action, explanation) -> ArmAction.describe action + "\n" + explanation

        let group name (title: string) children : IView =
            Expander.create
                [ Expander.name name
                  Expander.header title
                  Expander.isExpanded (Set.contains name model.PosePanel.Expanded)
                  Expander.onIsExpandedChanged (fun value -> dispatch (PoseControls(ExpandPoseSection(name, value))))
                  Expander.content (StackPanel.create [ StackPanel.spacing 8.; StackPanel.children children ]) ]
            |> View.withKey name
            :> IView

        StackPanel.create
            [ StackPanel.spacing 8.
              StackPanel.children
                  [ group
                        "CosmosControls"
                        "Cosmos"
                        [ View.createWithKey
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
                          button
                              "Apply proposal / Plan only"
                              (Result.isOk proposalForPlanning)
                              ApplyArmProposal
                              dispatch ]
                    group
                        "ArmDiagnostics"
                        "Diagnostics"
                        [ button "Copy arm diagnostics" true CopyArmDiagnostics dispatch
                          match telemetry with
                          | Some arm ->
                              label arm.Reason
                              label (sprintf "Tracking error %.2f°" (arm.MaxErrorRadians * 180. / Math.PI))
                          | None -> label "Waiting for arm feedback."
                          for entry in model.ArmJournal |> List.rev |> List.truncate 8 |> List.rev do
                              label entry ] ] ]
        |> View.withKey "advanced-arm-tools"
        :> IView
