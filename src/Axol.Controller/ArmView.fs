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
        let measured =
            model.Arms.Telemetry
            |> Option.map (fun arm ->
                let angles =
                    if side = LeftArm then
                        arm.Measured.Left
                    else
                        arm.Measured.Right

                sprintf "%+.3f°" (angles[ArmJoint.index joint] * 180. / Math.PI))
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
                            [ if model.Session.Stage = Ready then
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
                                      | ArmsOffline reason when model.ArmScopeVerified -> label reason
                                      | _ -> ()

                                      let enable = OperatorControls.jointEnableAction model

                                      button
                                          ("Enable " + poweredName.ToLowerInvariant() + " joint controls")
                                          (enable = Some(Operator PrepareJointControls))
                                          (Operator(PrepareSingleArmJoints powered))
                                          dispatch

                                      label (poweredName + " arm · step per click (degrees)")
                                      jointStepInput model dispatch
                                      let canNudge = ControllerState.jointNudgeStep model |> Result.isOk

                                      for joint in ArmJoint.all do
                                          jointRow model dispatch powered joint canNudge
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

    let view (model: Model) dispatch : IView =
        let telemetry = model.Arms.Telemetry

        let proposalForPlanning = ControllerState.proposalForPlanning model

        let canPlanPose =
            model.JointNudge.IsNone
            && model.Policy.Stage = PolicyDisconnected
            && model.Session.Stage = Ready
            && (model.ClearWorkspace || OperatorPolicy.armsReady model)
            && (telemetry |> Option.exists JointControl.canPlan)

        let nudgeStep = ControllerState.jointNudgeStep model
        let canPlanJoint = Result.isOk nudgeStep

        let enabledSides =
            [ LeftArm; RightArm ]
            |> List.filter (fun side -> model.ReleasedArm <> Some side)

        let enableAction =
            match model.ReleasedArm, enabledSides, OperatorControls.jointEnableAction model with
            | Some _, [ side ], Some(Operator PrepareJointControls) -> Some(Operator(PrepareSingleArmJoints side))
            | _, _, action -> action

        let proposal =
            match model.ArmProposal with
            | NoArmProposal -> "Type a request, or select a saved pose."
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
                        "SavedPoses"
                        "Saved poses"
                        [ View.createWithKey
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
                                          button "Delete" true (DeletePose pose.Id) dispatch ] ] ]
                    group
                        "JointControls"
                        "Joint controls"
                        [ label "JOINT NUDGES"
                          label (
                              match model.Arms with
                              | ArmsOffline reason when model.Session.Stage = Ready ->
                                  reason
                                  + "\nEnable joint controls retries the arm connection. Once measured angles appear, click again to enable hold."
                              | _ -> "− / + moves one step, then holds. No separate Start. Up to 5° per click."
                          )
                          View.createWithKey
                              "joint-controls-enable"
                              Button.create
                              [ Button.name "EnableJointControls"
                                Button.content (
                                    match model.Arms with
                                    | ArmsConnecting -> "Connecting to arm telemetry…"
                                    | ArmsConnected arm when
                                        arm.Enabled && (model.ClearWorkspace || OperatorPolicy.armsReady model)
                                        ->
                                        "Joint controls enabled"
                                    | _ -> "Enable joint controls"
                                )
                                Button.height 36.
                                Button.minWidth 210.
                                Button.isEnabled enableAction.IsSome
                                Button.onClick (
                                    (fun _ -> enableAction |> Option.iter dispatch),
                                    subPatchOptions = SubPatchOptions.OnChangeOf enableAction
                                ) ]
                          label "Step per click (degrees)"
                          jointStepInput model dispatch
                          label "1 = 1° per click. Use 0.5 for half-degree steps."
                          for side in enabledSides do
                              label (sideName side + " arm")

                              for joint in ArmJoint.all do
                                  jointRow model dispatch side joint canPlanJoint ]
                    group
                        "CosmosControls"
                        "Cosmos"
                        [ label "COSMOS SETTINGS"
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
                          button
                              "Apply proposal / Plan only"
                              (Result.isOk proposalForPlanning)
                              ApplyArmProposal
                              dispatch ]
                    group
                        "SdkRecovery"
                        "SDK recovery"
                        [ label "Optional SDK reset. Plan and review before Start."
                          button "SDK VR reset recovery / Plan only" canPlanPose PlanSdkRestPose dispatch ]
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
