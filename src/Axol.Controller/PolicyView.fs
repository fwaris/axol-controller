namespace Axol.Controller

open Avalonia.Controls
open Avalonia.FuncUI.DSL
open Avalonia.FuncUI.Types
open Avalonia.Layout
open Avalonia.Media
open Axol.Client

module PolicyView =
    let backendSelector (model: Model) dispatch : IView =
        let policy = model.Policy
        let urls = policy.Backends |> List.map _.Url

        ComboBox.create
            [ ComboBox.name "PolicyBackendSelector"
              ComboBox.dataItems (policy.Backends |> List.map _.Name)
              ComboBox.selectedIndex (List.tryFindIndex ((=) policy.Endpoint) urls |> Option.defaultValue -1)
              ComboBox.isEnabled (PolicyBackendSelection.canChange model)
              ComboBox.onSelectedIndexChanged (
                  (fun index ->
                      if index >= 0 && index < urls.Length && urls[index] <> policy.Endpoint then
                          dispatch (Work(PolicyBackends(SelectBackend urls[index])))),
                  subPatchOptions = SubPatchOptions.OnChangeOf(urls, policy.Endpoint)
              ) ]
        :> IView

    let view (model: Model) dispatch : IView =
        let policy = model.Policy

        let moving =
            model.Arms.Telemetry
            |> Option.exists (fun arm -> arm.Phase = MovingArms || arm.Phase = EnablingArms)

        let holding = model.Arms.Telemetry |> Option.exists JointControl.canPlan
        let validTable = PolicyTrial.workspace policy |> Result.isOk
        let ready = model.Session.Stage = Ready && model.ClearWorkspace && validTable

        let label text : IView =
            TextBlock.create
                [ TextBlock.text text
                  TextBlock.textWrapping TextWrapping.Wrap
                  TextBlock.foreground "#EAF0F7" ]

        let button (title: string) enabled message : IView =
            Button.create
                [ Button.content title
                  Button.isEnabled enabled
                  Button.onClick (fun _ -> dispatch message) ]

        let input name watermark value changed : IView =
            TextBox.create
                [ TextBox.name name
                  TextBox.watermark watermark
                  TextBox.text value
                  TextBox.isEnabled (not moving)
                  TextBox.onTextChanged (fun text ->
                      if text <> value then
                          dispatch (changed text)) ]

        let check (title: string) (value: bool) enabled changed : IView =
            CheckBox.create
                [ CheckBox.content title
                  CheckBox.isChecked value
                  CheckBox.isEnabled enabled
                  CheckBox.onIsCheckedChanged (fun event ->
                      match event.Source with
                      | :? CheckBox as box -> dispatch (changed (box.IsChecked.GetValueOrDefault()))
                      | _ -> ()) ]

        let previewing =
            match policy.Stage with
            | PolicyPreviewing _ -> true
            | _ -> false

        let reviewed =
            match policy.Stage with
            | PolicyReviewed _ -> true
            | _ -> false

        let canObserve =
            match policy.Stage with
            | PolicyIdle
            | PolicyFailed _ -> holding && ready
            | _ -> false

        StackPanel.create
            [ StackPanel.name "FineTunedPolicyWorkflow"
              StackPanel.spacing 8.
              StackPanel.children
                  [ label "FINE-TUNED COSMOS · SIMULATE EACH SEGMENT"
                    label
                        "Observe four views → predict → validate → play simulator → approve → run ≤0.5 s → hold and observe again."
                    label
                        "Left arm only. Right arm, wheels and lift remain parked. Native grippers are included. An onsite supervisor and a clear, measured tabletop are required."
                    TextBox.create
                        [ TextBox.name "PolicyTask"
                          TextBox.watermark "Task for the fine-tuned model"
                          TextBox.text policy.Task
                          TextBox.acceptsReturn true
                          TextBox.textWrapping TextWrapping.Wrap
                          TextBox.minHeight 80.
                          TextBox.isEnabled (not moving)
                          TextBox.onTextChanged (fun text ->
                              if text <> policy.Task then
                                  dispatch (PolicyTaskChanged text)) ]
                    Button.create
                        [ Button.content "Motion policy settings"
                          Button.isEnabled (not moving)
                          Button.onClick (fun _ -> BackendSettingsWindow.showInference ()) ]
                    :> IView
                    label "Policy-serving backend"
                    backendSelector model dispatch
                    label
                        "Table coordinates: robot-root metres, +x forward, +y left, +z up. Measure the entire table, including its nearest edge."
                    input
                        "PolicyTableHeight"
                        "Tabletop z (m; 30 in = 0.762 m)"
                        policy.TableHeight
                        PolicyTableHeightChanged
                    input
                        "PolicyTableFootprint"
                        "Footprint: near far right left (x_min x_max y_min y_max)"
                        policy.TableFootprint
                        PolicyTableFootprintChanged
                    WrapPanel.create
                        [ WrapPanel.children
                              [ button
                                    "Start local vLLM server"
                                    (not moving && policy.Endpoint = PolicyEndpoint.defaultUrl)
                                    PolicyStartServer
                                button "Initialize policy + grippers" (ready && not moving) PolicyInitialize
                                button "Observe + predict" canObserve PolicyObserve
                                button "Check simulator playback" previewing PolicyCheckPreview ] ]
                    check
                        "Repeat observation and preview after each completed segment"
                        policy.Repeat
                        (not moving)
                        PolicyRepeatChanged
                    check
                        "I reviewed the simulator; the live scene is unchanged and the next segment is clear"
                        policy.SceneClear
                        reviewed
                        PolicySceneClearChanged
                    WrapPanel.create
                        [ WrapPanel.children
                              [ button
                                    "Run approved 0.5 s segment"
                                    (ready && reviewed && policy.SceneClear)
                                    PolicyRunSegment
                                button "Stop / Hold" (model.Session.Stage = Ready) Stop ] ]
                    label policy.Message
                    label
                        "Simulator playback checks the exact joint/gripper trajectory and measured table clearance. Cup contact, grasp success, and movable objects require your visual review. Initializing cold grippers may open them." ] ]
