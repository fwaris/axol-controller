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
            model.JointNudge.IsNone
            && model.Policy.Stage = PolicyDisconnected
            && model.Session.Stage = Ready
            && (model.ClearWorkspace || OperatorPolicy.armsReady model)
            && (telemetry |> Option.exists JointControl.canPlan)

        let nudgeStep = ControllerState.jointNudgeStep model
        let canPlanJoint = Result.isOk nudgeStep

        let needsJointHold =
            not (model.ClearWorkspace || OperatorPolicy.armsReady model)
            || (telemetry
                |> Option.exists (fun arm -> not arm.Enabled || arm.Phase = ReadOnlyArms))

        let canPrepareJoint =
            OperatorControls.poseActionsAvailable model
            && model.Operator.Supported
            && model.JointNudge.IsNone
            && model.Policy.Stage = PolicyDisconnected
            && not (Preparation.blocksTasks model.Workspace.Preparation)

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
                          label "− / + moves one step, then holds. No separate Start. Up to 5° per click."
                          View.createWithKey
                              "joint-controls-enable"
                              Button.create
                              [ Button.name "EnableJointControls"
                                Button.content (
                                    if needsJointHold then
                                        "Enable joint controls"
                                    else
                                        "Joint controls enabled"
                                )
                                Button.height 36.
                                Button.minWidth 210.
                                Button.isEnabled (needsJointHold && canPrepareJoint)
                                Button.onClick (fun _ -> dispatch (Operator PrepareJointControls)) ]
                          label "Step per click (degrees)"
                          View.createWithKey
                              "joint-step-degrees"
                              TextBox.create
                              [ TextBox.name "JointStepDegrees"
                                TextBox.watermark "Joint step (degrees)"
                                TextBox.text model.JointStepDegrees
                                TextBox.onTextChanged (JointStepDegreesChanged >> dispatch) ]
                          label "1 = 1° per click. Use 0.5 for half-degree steps."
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

                                  let nudge direction (title: string) =
                                      Button.create
                                          [ Button.name (sprintf "nudge-%A-%A-%A" side joint direction)
                                            Button.content title
                                            Button.width 36.
                                            Button.height 32.
                                            Button.isEnabled canPlanJoint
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
                                              ContentControl.create
                                                  [ Grid.column 2; ContentControl.content (nudge DecreaseAngle "−") ]
                                              :> IView
                                              ContentControl.create
                                                  [ Grid.column 3; ContentControl.content (nudge IncreaseAngle "+") ]
                                              :> IView ] ] ]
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
