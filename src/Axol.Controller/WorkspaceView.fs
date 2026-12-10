namespace Axol.Controller

open System
open Avalonia
open Avalonia.Controls
open Avalonia.FuncUI.DSL
open Avalonia.FuncUI.Types
open Avalonia.Layout
open Avalonia.Media
open Axol.Client

module WorkspaceView =
    [<Literal>]
    let StatusAreaHeight = 96.

    let private color (hex: string) =
        SolidColorBrush(Color.Parse hex) :> IBrush

    let private panelColor =
        function
        | TasksPage -> "#193133"
        | ManualPage -> "#1D2D43"
        | SetupPage -> "#2C293E"

    let private label text size muted : IView =
        TextBlock.create
            [ TextBlock.text text
              TextBlock.fontSize size
              TextBlock.foreground (color (if muted then "#92A3BA" else "#E9EFF7"))
              TextBlock.textWrapping TextWrapping.Wrap ]

    let private stack children : IView =
        StackPanel.create [ StackPanel.spacing 10.; StackPanel.children children ]

    let private card key children : IView =
        Border.create
            [ Border.background Brushes.Transparent
              Border.cornerRadius 12.
              Border.padding (Thickness(8., 16.))
              Border.child (stack children) ]
        |> View.withKey key
        :> IView

    let private button name (title: string) enabled shade message dispatch : IView =
        Button.create
            [ Button.name name
              Button.content title
              Button.isEnabled enabled
              Button.background (color shade)
              Button.foreground (color "#F4F7FC")
              Button.padding (Thickness(14., 10.))
              Button.cornerRadius 7.
              Button.onClick ((fun _ -> dispatch message), subPatchOptions = SubPatchOptions.OnChangeOf message) ]
        |> View.withKey name
        :> IView

    let private action name title enabled message dispatch =
        button name title enabled "#24364D" (Work message) dispatch

    let private row children : IView =
        WrapPanel.create [ WrapPanel.children children ]

    let private fieldWithHint hint name title value enabled changed dispatch : IView =
        StackPanel.create
            [ StackPanel.spacing 10.
              StackPanel.children
                  [ label title 12. true
                    TextBox.create
                        [ TextBox.name name
                          if not (String.IsNullOrEmpty hint) then
                              TextBox.watermark hint
                          TextBox.textWrapping TextWrapping.Wrap
                          TextBox.text value
                          TextBox.isEnabled enabled
                          TextBox.onTextChanged (
                              (fun text ->
                                  if text <> value then
                                      dispatch (changed text)),
                              subPatchOptions = SubPatchOptions.OnChangeOf value
                          ) ] ] ]
        |> View.withKey name
        :> IView

    let private field name title value enabled changed dispatch =
        fieldWithHint "" name title value enabled changed dispatch

    let private scroll (content: IView) : IView =
        ScrollViewer.create
            [ ScrollViewer.verticalScrollBarVisibility Primitives.ScrollBarVisibility.Auto
              ScrollViewer.content content ]

    let private readiness name =
        function
        | NotChecked -> name + " · not checked"
        | CheckingService -> name + " · checking"
        | ServiceReady -> name + " · ready"
        | ServiceSingleChunk -> "Cartesian · One chunk ready"
        | ServiceCartesianContinuous -> "Cartesian · Continuous ready"
        | ServicePreviewOnly reason -> reason
        | ServiceUnavailable _ -> name + " · unavailable"

    let private details name (title: string) children (model: Model) dispatch : IView =
        Expander.create
            [ Expander.name name
              Expander.header title
              Expander.isExpanded (
                  Set.contains name model.PosePanel.Expanded
                  || (name = "SetupConnectionSettings" && model.Session.Stage <> Ready)
              )
              Expander.onIsExpandedChanged (fun expanded -> dispatch (PoseControls(ExpandPoseSection(name, expanded))))
              Expander.content (stack children) ]
        |> View.withKey name
        :> IView

    let private tasks (model: Model) dispatch =
        let work = model.Workspace
        let available = work.Run.IsNone

        let validTime =
            match Int32.TryParse work.LimitText with
            | true, seconds -> seconds >= 1 && seconds <= 600
            | _ -> false

        let validText = work.Draft.Length <= 1000 && work.DoneWhen.Length <= 1000

        let validDraft =
            validTime && validText && not (String.IsNullOrWhiteSpace work.Draft)

        let canStart =
            available
            && model.ReleasedArm.IsNone
            && model.ArmScopeVerified
            && (match work.MotionReady, model.Operator.Stage with
                | ServicePreviewOnly _, _
                | _, OperatorCheckingModels _ -> false
                | _ -> true)

        scroll (
            stack
                [ match work.MotionReady with
                  | ServicePreviewOnly reason -> label reason 13. true
                  | _ -> ()
                  field "TaskComposer" "What should Axol do?" work.Draft available (TaskDraftChanged >> Work) dispatch
                  fieldWithHint
                      (if String.IsNullOrWhiteSpace work.Draft then
                           "Uses the task instruction"
                       else
                           work.Draft.Trim())
                      "TaskCondition"
                      "Done when (optional)"
                      work.DoneWhen
                      available
                      (TaskConditionChanged >> Work)
                      dispatch
                  field
                      "TaskLimit"
                      "Time limit (seconds, 1–600)"
                      work.LimitText
                      available
                      (TaskLimitChanged >> Work)
                      dispatch
                  if not validTime then
                      label "Enter a whole number from 1 to 600 seconds." 12. false
                  if not validText then
                      label "Instruction and Done when can each contain up to 1,000 characters." 12. false
                  label "Execution mode" 12. true
                  row
                      [ button
                            "OneChunkMode"
                            "One chunk"
                            available
                            (if work.DraftMode = ReviewInference then
                                 "#285C57"
                             else
                                 "#24364D")
                            (Work(TaskModeChanged ReviewInference))
                            dispatch
                        button
                            "ContinuousMode"
                            "Continuous"
                            available
                            (if work.DraftMode = ContinuousTask then
                                 "#285C57"
                             else
                                 "#24364D")
                            (Work(TaskModeChanged ContinuousTask))
                            dispatch ]
                  if work.DraftMode = ContinuousTask then
                      label "Continuous completion" 12. true

                      row
                          [ for mode, title in
                                [ StopOrTimeLimit, "Stop / time limit"
                                  DetectCompletion, "Automatic goal detection" ] do
                                button
                                    (string mode)
                                    title
                                    available
                                    (if mode = work.CompletionMode then "#285C57" else "#24364D")
                                    (Work(TaskCompletionModeChanged mode))
                                    dispatch ]
                  row
                      [ button
                            "PreviewDraft"
                            "Preview"
                            (available && validDraft)
                            "#24364D"
                            (Operator PreviewOperatorDraft)
                            dispatch
                        button
                            "StartDraft"
                            (if model.Operator.GrippersInitialized then
                                 "Start"
                             else
                                 "Initialize grippers & Start")
                            (canStart
                             && validDraft
                             && (work.MotionReady <> ServiceSingleChunk || work.DraftMode = ReviewInference))
                            "#285C57"
                            (Operator StartOperatorDraft)
                            dispatch
                        button "OpenPosePanel" "Set pose" available "#24364D" (OpenRobotSection RobotPoses) dispatch ]
                  if canStart && not model.Operator.GrippersInitialized then
                      label "First task start may calibrate and open cold grippers." 12. true
                  match model.Operator.Stage with
                  | OperatorProblem _ ->
                      row
                          [ button "RetryOperator" "Retry" true "#24364D" (Operator OperatorRetry) dispatch
                            button "OperatorDetails" "Details" true "#24364D" (Operator OpenOperatorDetails) dispatch ]
                  | _ -> () ]
        )

    let private setup (model: Model) dispatch =
        let work = model.Workspace
        let editable = work.Run.IsNone
        let canChangeBackend = PolicyBackendSelection.canChange model

        scroll (
            stack
                [ Button.create
                      [ Button.name "MotionBackendSettings"
                        Button.content "Motion backend"
                        Button.onClick (fun _ ->
                            BackendSettingsWindow.show model.Settings.Transport (model.Session.Stage = Offline)) ]
                  :> IView
                  details
                      "SetupConnectionSettings"
                      "Connection"
                      [ ControllerView.connectionSettings model dispatch ]
                      model
                      dispatch
                  details
                      "SetupCosmos"
                      "Cosmos models"
                      [ label "Motion policy" 16. false
                        label "Cartesian execution" 12. true
                        ComboBox.create
                            [ ComboBox.name "CartesianExecutionStrategy"
                              ComboBox.dataItems [ "Observe → Move → Hold"; "Streaming handoffs (experimental)" ]
                              ComboBox.selectedIndex (if work.CartesianStrategy = ObserveMoveHold then 0 else 1)
                              ComboBox.isEnabled (work.Run.IsNone && editable)
                              ComboBox.onSelectedIndexChanged (fun index ->
                                  if index >= 0 then
                                      let strategy = if index = 0 then ObserveMoveHold else ExperimentalStreaming

                                      if strategy <> work.CartesianStrategy then
                                          dispatch (Work(TaskStrategyChanged strategy))) ]
                        :> IView
                        label "Policy-serving backend" 12. true
                        PolicyView.backendSelector model dispatch
                        label model.Policy.Endpoint 12. true
                        row
                            [ action
                                  "AddPolicyBackend"
                                  "Add"
                                  canChangeBackend
                                  (PolicyBackends(BeginBackendEdit false))
                                  dispatch
                              action
                                  "EditPolicyBackend"
                                  "Edit"
                                  canChangeBackend
                                  (PolicyBackends(BeginBackendEdit true))
                                  dispatch
                              action
                                  "RemovePolicyBackend"
                                  "Remove"
                                  (canChangeBackend && model.Policy.Backends.Length > 1)
                                  (PolicyBackends RemoveBackend)
                                  dispatch ]
                        match model.Policy.BackendDraft with
                        | Some draft ->
                            field
                                "PolicyBackendName"
                                "Backend name"
                                draft.Entry.Name
                                canChangeBackend
                                (ChangeBackendName >> PolicyBackends >> Work)
                                dispatch

                            field
                                "TaskMotionEndpoint"
                                "Loopback HTTP base URL"
                                draft.Entry.Url
                                canChangeBackend
                                (ChangeBackendUrl >> PolicyBackends >> Work)
                                dispatch

                            row
                                [ action
                                      "SavePolicyBackend"
                                      "Save and select"
                                      canChangeBackend
                                      (PolicyBackends SaveBackend)
                                      dispatch
                                  action
                                      "CancelPolicyBackend"
                                      "Cancel"
                                      canChangeBackend
                                      (PolicyBackends CancelBackendEdit)
                                      dispatch ]

                            match model.Policy.BackendError with
                            | Some reason -> label reason 12. false
                            | None -> ()
                        | None -> ()
                        Button.create
                            [ Button.content "Motion policy settings"
                              Button.isEnabled editable
                              Button.onClick (fun _ -> BackendSettingsWindow.showInference ()) ]
                        :> IView
                        action "CheckTaskServices" "Retry models" editable CheckTaskServices dispatch
                        if model.Policy.Endpoint = PolicyEndpoint.blazeUrl then
                            label "Start the rust-cosmos Blaze server locally, then select Retry models." 12. true
                        elif model.Policy.Endpoint = PolicyEndpoint.defaultUrl then
                            button
                                "StartPolicyServer"
                                "Start local vLLM server"
                                editable
                                "#24364D"
                                PolicyStartServer
                                dispatch
                        label (readiness "Motion" work.MotionReady) 12. true
                        label "Completion verifier" 16. false
                        field
                            "TaskVisionUrl"
                            "Completion endpoint"
                            work.VerifierUrl
                            editable
                            (VerifierUrlChanged >> Work)
                            dispatch

                        field
                            "TaskVisionModel"
                            "Completion model"
                            work.VerifierModel
                            editable
                            (VerifierModelChanged >> Work)
                            dispatch
                        label
                            (if work.CompletionMode = StopOrTimeLimit then
                                 "Completion detection · off"
                             else
                                 readiness "Completion" work.VerifierReady)
                            12.
                            true
                        label "Arm chat and navigation" 16. false
                        yield! ArmView.cosmosSettings model dispatch ]
                      model
                      dispatch
                  details
                      "SetupGuards"
                      "Guards"
                      [ if not editable then
                            label "End the current task to edit its guards. You can keep the robot connected." 12. true
                        yield! ControllerView.remoteTimeoutSettings model.Settings editable dispatch
                        ControllerView.taskCompletionSettings model dispatch
                        Button.create
                            [ Button.content "Joint speed, acceleration and hand speed limits"
                              Button.isEnabled editable
                              Button.onClick (fun _ ->
                                  BackendSettingsWindow.show model.Settings.Transport (model.Session.Stage = Offline)) ]
                        :> IView
                        label "Scene height clearance" 16. false
                        row
                            [ button
                                  "TipHeightOff"
                                  "Off"
                                  editable
                                  (if not work.TipHeightEnabled then "#285C57" else "#24364D")
                                  (Work(TipHeightEnabledChanged false))
                                  dispatch
                              button
                                  "TipHeightOn"
                                  "On"
                                  editable
                                  (if work.TipHeightEnabled then "#285C57" else "#24364D")
                                  (Work(TipHeightEnabledChanged true))
                                  dispatch ]
                        label "One height applies to both elbows and both grippers everywhere in the scene." 12. true
                        field
                            "WorkspaceTableHeight"
                            "Scene tabletop height (robot m)"
                            model.Policy.TableHeight
                            editable
                            PolicyTableHeightChanged
                            dispatch
                        label
                            (match work.TipHeightEnabled, PolicyTrial.minimumTipHeight model.Policy with
                             | false, _ -> "Scene height clearance off."
                             | true, Ok height ->
                                 $"Tabletop {height:F3} m + 10 mm = {height + Axol.Motion.SurfacePolicy.Margin:F3} m minimum for elbows and grippers in the current lift frame."
                             | true, Error error -> error)
                            12.
                            true
                        label "Measured table footprint" 14. false
                        row
                            [ button
                                  "TableModelOff"
                                  "Off"
                                  editable
                                  (if work.TableMode = ModelLed then "#285C57" else "#24364D")
                                  (Work(TaskTableModeChanged ModelLed))
                                  dispatch
                              button
                                  "TableModelMeasured"
                                  "Measured"
                                  editable
                                  (if work.TableMode = MeasuredTable then
                                       "#285C57"
                                   else
                                       "#24364D")
                                  (Work(TaskTableModeChanged MeasuredTable))
                                  dispatch ]
                        if work.TableMode = MeasuredTable then
                            field
                                "WorkspaceTableFootprint"
                                "Near, far, right, left (m)"
                                model.Policy.TableFootprint
                                editable
                                PolicyTableFootprintChanged
                                dispatch

                            match PolicyTrial.workspace model.Policy with
                            | Error reason -> label reason 12. true
                            | Ok _ -> ()

                            button
                                "SaveOperatorTable"
                                "Save table measurements"
                                (editable
                                 && model.Session.Stage = Ready
                                 && Result.isOk (PolicyTrial.workspace model.Policy))
                                "#24364D"
                                (Operator SaveOperatorTable)
                                dispatch
                        details
                            "SetupCycleThresholds"
                            "Task and motion thresholds"
                            [ label
                                  "Camera, observation and start-pose limits apply to task execution. Cycle budgets, progress and endpoint checks apply to Observe → Move → Hold. Additional swept clearance applies to workstation-solved joint chunks."
                                  12.
                                  true
                              for key, title, choices, _ in CycleGuardSettings.controls do
                                  label title 14. false

                                  ComboBox.create
                                      [ ComboBox.name ("Guard-" + key)
                                        ComboBox.dataItems (choices |> List.map (CycleGuardSettings.displayValue key))
                                        ComboBox.selectedIndex (List.findIndex ((=) work.CycleGuards[key]) choices)
                                        ComboBox.isEnabled editable
                                        ComboBox.onSelectedIndexChanged (fun i ->
                                            match List.tryItem i choices with
                                            | Some value when value <> work.CycleGuards[key] ->
                                                dispatch (Work(CycleGuardChanged(key, value)))
                                            | _ -> ()) ]
                                  :> IView ]
                            model
                            dispatch
                        let guards = work.ProgressGuards

                        let toggle name title enabled change =
                            row
                                [ label title 14. false
                                  for value, caption in [ true, "On"; false, "Off" ] do
                                      button
                                          (name + caption)
                                          caption
                                          editable
                                          (if enabled = value then "#285C57" else "#24364D")
                                          (Work(TaskProgressGuardsChanged(change value)))
                                          dispatch ]

                        toggle
                            "MeasuredResponseGuard"
                            "Stop after commands with little measured response"
                            guards.MeasuredResponse
                            (fun value -> { guards with MeasuredResponse = value })

                        toggle "NegligibleGuard" "Stop after negligible commands" guards.Negligible (fun value ->
                            { guards with Negligible = value })

                        toggle "ReversingGuard" "Stop after reversing moves" guards.Reversing (fun value ->
                            { guards with Reversing = value })

                        toggle "RejectedGuard" "Stop after consecutive rejected plans" guards.Rejections (fun value ->
                            { guards with Rejections = value })

                        label "Preferences apply on the next task. Each rejected route stays blocked." 12. true

                        details
                            "SetupAlwaysOnChecks"
                            "Enforced interlocks and validation checks (read-only)"
                            [ for title, owner in
                                  [ "Joint reference validity", "SDK and adapter"
                                    "Measured joint feedback age (100 ms)", "Adapter"
                                    "Servo loop gap (50 ms)", "Adapter"
                                    "Released arm movement", "Adapter"
                                    "Exclusive arm ownership", "Adapter"
                                    "Contact detection", "SDK and adapter"
                                    "Fault or limp state", "SDK"
                                    "Hardware watchdog", "SDK"
                                    "Joint tracking error during motion", "Adapter"
                                    "Joint angle limits", "Planner and adapter"
                                    "Joint speed", "Planner and adapter"
                                    "Joint acceleration", "Planner and adapter"
                                    "Hand speed", "Planner and adapter"
                                    "Self-collision", "Planner and adapter"
                                    "Cross-arm clearance", "Planner and adapter"
                                    "Stopping sweep", "Planner and adapter"
                                    "Command epoch", "Adapter"
                                    "Connection generation", "Adapter"
                                    "Base parking", "Adapter"
                                    "Neutral drive keys", "App and adapter"
                                    "Drive deadman", "App and adapter"
                                    "Manual input focus", "App"
                                    "Lift travel limits", "Adapter"
                                    "Lift board status", "Hardware and adapter"
                                    "Camera freshness", "App and adapter"
                                    "Inter-camera timing", "App and adapter"
                                    "Camera and joint alignment", "Adapter"
                                    "Observation expiry", "App and adapter"
                                    "Model and action contract", "App and adapter"
                                    "Measured start pose", "Planner and adapter"
                                    "Plan identity", "Adapter"
                                    "Handoff timing", "Planner and adapter"
                                    "Gripper action order", "Planner and adapter"
                                    "Motion time budget", "Planner and adapter"
                                    "Hand travel budget", "Planner and adapter" ] do
                                  label (title + " · " + owner + " · enforced") 12. true ]
                            model
                            dispatch ]
                      model
                      dispatch
                  details
                      "SetupAdvanced"
                      "Advanced"
                      [ details
                            "OperatorDiagnostics"
                            "Diagnostics"
                            [ label "Desktop log verbosity" 14. false
                              ComboBox.create
                                  [ ComboBox.name "DiagnosticVerbosity"
                                    ComboBox.dataItems (DiagnosticVerbosity.choices |> List.map snd)
                                    ComboBox.selectedIndex (
                                        DiagnosticVerbosity.choices
                                        |> List.findIndex (fst >> (=) work.DiagnosticVerbosity)
                                    )
                                    ComboBox.onSelectedIndexChanged (fun index ->
                                        DiagnosticVerbosity.choices
                                        |> List.tryItem index
                                        |> Option.iter (fst >> DiagnosticVerbosityChanged >> Work >> dispatch)) ]
                              label
                                  "Rolling JSON logs in the Axol.Controller diagnostics folder under Local AppData. Maximum 32 MiB."
                                  12.
                                  true
                              button "CopyArmDiagnostics" "Copy diagnostics" true "#24364D" CopyArmDiagnostics dispatch
                              label work.CycleReport 12. true
                              label
                                  "Cycle evidence: D:\\s\\diagnostics\\axol-cycles · 100 cycles / 500 MiB maximum"
                                  12.
                                  true
                              label (ControllerState.armDiagnostics model) 12. true ]
                            model
                            dispatch ]
                      model
                      dispatch ]
        )

    let private manual (model: Model) dispatch =
        let park =
            match model.Operator.Stage, model.ReleasedArm with
            | OperatorReady WheelsMode, None when model.ArmScopeVerified ->
                Operator(RequestOperator(SelectOperatorMode ArmsMode))
            | _ -> Work FreezeRobot

        scroll (
            stack
                [ label "Keyboard driving" 20. false
                  label "Arms stay in their current posture." 13. true
                  label "Hold Shift + W/S to drive forward/back, A/D sideways, Q/E to turn. Release to stop." 14. false
                  label "Slow speed · Space or Freeze stops and disarms." 12. true
                  button "StopAndParkOperator" "Stop & park" (model.Session.Stage = Ready) "#24364D" park dispatch
                  PosePanelView.liftControls model dispatch
                  match model.Operator.Stage with
                  | OperatorInactive
                  | OperatorReady ArmsMode
                  | OperatorProblem _ ->
                      button
                          "ReactivateWheels"
                          "Enable Wheels"
                          (model.Session.Stage = Ready
                           && model.ReleasedArm.IsNone
                           && model.ArmScopeVerified)
                          "#285C57"
                          (Operator(RequestOperator(SelectOperatorMode WheelsMode)))
                          dispatch
                  | _ -> () ]
        )

    let tabMessage (_: Model) page = Work(SelectWorkspacePage page)

    let view (model: Model) dispatch (observation: Control) =
        let work = model.Workspace
        let connected = model.Session.Stage = Ready

        let tab name (title: string) page =
            let selected = work.Page = page

            let message = tabMessage model page

            Button.create
                [ Button.name name
                  Button.content title
                  Button.background (color (panelColor page))
                  Button.foreground (color (if selected then "#F4F7FC" else "#B3C0D1"))
                  Button.fontWeight (if selected then FontWeight.SemiBold else FontWeight.Normal)
                  Button.borderBrush (color (if selected then "#8CD6CF" else panelColor page))
                  Button.borderThickness (Thickness(0., 0., 0., 3.))
                  Button.padding (Thickness(14., 10.))
                  Button.cornerRadius (CornerRadius(7., 7., 0., 0.))
                  Button.onClick ((fun _ -> dispatch message), subPatchOptions = SubPatchOptions.OnChangeOf message) ]

        let robot =
            let subnavigation =
                WrapPanel.create
                    [ DockPanel.dock Dock.Top
                      WrapPanel.children
                          [ for section, title in
                                [ RobotJoints, "Joints"
                                  RobotPoses, "Poses"
                                  RobotBaseAndLift, "Base & lift"
                                  RobotRecovery, "Recovery" ] do
                                button
                                    title
                                    title
                                    true
                                    (if model.RobotSection = section then
                                         "#285C57"
                                     else
                                         "#24364D")
                                    (OpenRobotSection section)
                                    dispatch ] ]
                :> IView

            let panel =
                match model.RobotSection with
                | RobotJoints -> scroll (ArmView.joints model dispatch)
                | RobotPoses ->
                    scroll (
                        stack
                            [ PosePanelView.view model dispatch
                              ArmView.view model dispatch
                              if
                                  model.Arms.Telemetry
                                  |> Option.exists (fun arm ->
                                      arm.Plan.IsSome && arm.Phase = ReadyArmPlan && model.JointNudge.IsNone)
                              then
                                  button
                                      "StartAdvancedArmPlan"
                                      "Move planned arm action"
                                      (OperatorPolicy.armsReady model)
                                      "#285C57"
                                      StartReviewedPlan
                                      dispatch ]
                    )
                | RobotBaseAndLift -> manual model dispatch
                | RobotRecovery -> scroll (ArmView.torqueRecovery model dispatch)

            DockPanel.create [ DockPanel.children [ subnavigation; panel ] ] :> IView

        let navigation =
            row
                [ tab "ArmsTab" "Tasks" TasksPage
                  tab "WheelsTab" "Robot" ManualPage
                  tab "SetupTab" "Settings" SetupPage ]

        let header =
            Grid.create
                [ Grid.columnDefinitions "Auto,*,Auto"
                  Grid.margin (Thickness(22., 14.))
                  Grid.children
                      [ ContentControl.create
                            [ Grid.column 0
                              ContentControl.margin (Thickness(0., 0., 24., 0.))
                              ContentControl.content (
                                  stack
                                      [ label "AXOL" 22. false
                                        label (if model.Simulation then "SIMULATION" else "REAL ROBOT") 10. true ]
                              ) ]
                        ContentControl.create [ Grid.column 1; ContentControl.content navigation ]
                        ContentControl.create
                            [ Grid.column 2
                              ContentControl.content (
                                  row
                                      [ label
                                            (if connected then
                                                 "● Connected   "
                                             else
                                                 "○ " + string model.Session.Stage + "   ")
                                            12.
                                            true
                                        button
                                            "WorkspaceConnect"
                                            (if model.Session.Stage = Offline then
                                                 "Connect"
                                             else
                                                 "Disconnect")
                                            (not model.JogPending)
                                            "#24364D"
                                            (if model.Session.Stage = Offline then
                                                 Connect
                                             else
                                                 Disconnect)
                                            dispatch ]
                              ) ] ] ]

        let body =
            Grid.create
                [ Grid.columnDefinitions "Auto,*"
                  Grid.margin (Thickness(22., 4., 22., 12.))
                  Grid.children
                      [ ContentControl.create
                            [ Grid.column 0
                              ContentControl.width (
                                  match work.Page, work.Compact with
                                  | TasksPage, true -> 360.
                                  | TasksPage, false -> 420.
                                  | _, true -> 420.
                                  | _, false -> 480.
                              )
                              ContentControl.margin (Thickness(0., 0., 18., 0.))
                              ContentControl.content (
                                  Border.create
                                      [ Border.name "WorkspacePanel"
                                        Border.background (color (panelColor work.Page))
                                        Border.cornerRadius 10.
                                        Border.padding (Thickness(8., 12.))
                                        Border.child (
                                            match model.PosePanel.IsOpen, work.Page with
                                            | true, _ -> PosePanelView.view model dispatch
                                            | _, TasksPage -> tasks model dispatch
                                            | _, ManualPage -> robot
                                            | _, SetupPage ->
                                                if model.PosePanel.EditingTable then
                                                    DockPanel.create
                                                        [ DockPanel.children
                                                              [ Button.create
                                                                    [ DockPanel.dock Dock.Top
                                                                      Button.name "ReturnToPoses"
                                                                      Button.content "← Back to pose controls"
                                                                      Button.onClick (fun _ ->
                                                                          dispatch (OpenRobotSection RobotPoses)) ]
                                                                :> IView
                                                                setup model dispatch ] ]
                                                    :> IView
                                                else
                                                    setup model dispatch
                                        ) ]
                              ) ]
                        ContentControl.create [ Grid.column 1; ContentControl.content observation ] ] ]

        let startName =
            TaskState.selectedStart model
            |> Option.map _.Name
            |> Option.defaultValue "not selected"

        let jointStatus =
            match model.JointNudge with
            | Some(PlanningJointNudge _) -> Some "Planning joint step…"
            | Some(StartingJointNudge _) -> Some "Starting joint step…"
            | Some(MovingJointNudge _) -> Some "Moving joint step…"
            | None when work.Page = ManualPage && model.RobotSection = RobotJoints ->
                match ControllerState.jointNudgeStep model with
                | Ok step -> Some(sprintf "Joint controls ready · %g° per click" (step * 180. / System.Math.PI))
                | Error reason -> Some reason
            | None -> None

        let status =
            if jointStatus.IsSome && work.Run.IsNone then
                jointStatus.Value
            elif work.Status <> WorkspaceIdle then
                TaskWorkspace.status work
            else
                match model.Session.Stage with
                | Offline -> "Disconnected"
                | Starting -> "Connecting…"
                | Stopping -> "Disconnecting…"
                | Ready -> model.Operator.Notice

        let notice =
            if jointStatus.IsSome && work.Run.IsNone && model.Session.Stage = Ready then
                ""
            elif model.Session.Stage = Starting || model.Session.Stage = Stopping then
                model.Session.Progress
            else
                match work.Status with
                | WorkspaceAttention reason -> reason
                | _ when work.Run.IsSome -> work.Notice
                | _ -> ""

        let errors =
            [ model.Session.Error; model.Runtime.Error; model.Error ]
            |> List.choose id
            |> List.distinct
            |> String.concat "\n"

        let info =
            stack
                [ label status 16. false
                  if model.Session.Stage = Ready then
                      let measured =
                          model.Arms.Telemetry
                          |> Option.filter (fun arm ->
                              Diagnostics.Stopwatch.GetElapsedTime(arm.CapturedAt).TotalSeconds <= 1.)
                          |> Option.bind _.LowestParts

                      let heightText =
                          match measured with
                          | Some(left, right) ->
                              let format (part: ArmPartHeight) =
                                  let name = part.Part.Substring(1 + part.Part.IndexOf('_')).Replace('_', ' ')
                                  $"{part.HeightMetres:F3} m ({name})"

                              $"Lowest part · Left {format left} · Right {format right}"
                          | None -> "Lowest part · Left — · Right —"

                      label heightText 12. true
                  match model.AppPlanningProgress with
                  | Some value when model.Arms.Telemetry |> Option.exists (fun arm -> arm.Phase = PlanningArms) ->
                      let progress = value.Progress
                      label ($"App planner · {progress.Stage} · {progress.Completed}/{progress.Total}") 11. true
                  | _ -> ()
                  if notice <> "" then
                      label notice 12. true
                  if errors <> "" then
                      TextBox.create
                          [ TextBox.name "ErrorDetails"
                            TextBox.text errors
                            TextBox.isReadOnly true
                            TextBox.textWrapping TextWrapping.Wrap
                            TextBox.maxHeight 120. ]
                      :> IView ]

        let stopButton =
            button "FreezeRobot" "■ FREEZE / HOLD" true "#A82F44" (Work FreezeRobot) dispatch

        let copyButton =
            button "CopyConnectionErrors" "Copy error" (errors <> "") "#24364D" (CopyErrorText errors) dispatch

        let footerLayout =
            Grid.create
                [ Grid.columnDefinitions "*,Auto,Auto"
                  Grid.rowDefinitions "*"
                  Grid.children
                      [ ScrollViewer.create
                            [ Grid.column 0
                              ScrollViewer.name "WorkspaceStatus"
                              ScrollViewer.margin (Thickness(0., 0., 18., 0.))
                              ScrollViewer.verticalScrollBarVisibility Primitives.ScrollBarVisibility.Auto
                              ScrollViewer.horizontalScrollBarVisibility Primitives.ScrollBarVisibility.Disabled
                              ScrollViewer.content info ]
                        :> IView
                        ContentControl.create
                            [ Grid.column 1
                              ContentControl.width 112.
                              ContentControl.margin (Thickness(0., 0., 10., 0.))
                              ContentControl.verticalAlignment VerticalAlignment.Center
                              ContentControl.content copyButton ]
                        :> IView
                        ContentControl.create
                            [ Grid.column 2
                              ContentControl.verticalAlignment VerticalAlignment.Center
                              ContentControl.content stopButton ]
                        :> IView ] ]

        let footer =
            Border.create
                [ Border.name "WorkspaceFooter"
                  Border.height StatusAreaHeight
                  Border.background (color "#182438")
                  Border.padding (Thickness(22., 12.))
                  Border.child footerLayout ]

        Grid.create
            [ Grid.background (color "#0B1320")
              Grid.rowDefinitions "Auto,*,Auto"
              Grid.children
                  [ ContentControl.create [ Grid.row 0; ContentControl.content header ]
                    ContentControl.create [ Grid.row 1; ContentControl.content body ]
                    ContentControl.create [ Grid.row 2; ContentControl.content footer ] ] ]
