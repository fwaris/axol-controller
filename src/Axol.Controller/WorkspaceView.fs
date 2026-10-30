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

    let private card children : IView =
        Border.create
            [ Border.background Brushes.Transparent
              Border.cornerRadius 12.
              Border.padding (Thickness(8., 16.))
              Border.child (stack children) ]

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

    let private action name title enabled message dispatch =
        button name title enabled "#24364D" (Work message) dispatch

    let private row children : IView =
        WrapPanel.create [ WrapPanel.children children ]

    let private field name title value enabled changed dispatch : IView =
        stack
            [ label title 12. true
              TextBox.create
                  [ TextBox.name name
                    TextBox.text value
                    TextBox.isEnabled enabled
                    TextBox.onTextChanged (fun text ->
                        if text <> value then
                            dispatch (changed text)) ] ]

    let private scroll (content: IView) : IView =
        ScrollViewer.create
            [ ScrollViewer.verticalScrollBarVisibility Primitives.ScrollBarVisibility.Auto
              ScrollViewer.content content ]

    let private readiness name =
        function
        | NotChecked -> name + " · not checked"
        | CheckingService -> name + " · checking"
        | ServiceReady -> name + " · ready"
        | ServiceUnavailable _ -> name + " · unavailable"

    let private tasks (model: Model) dispatch =
        let work = model.Workspace
        let running = work.Status = WorkspaceActive

        let cards =
            [ if work.Cards.IsEmpty then
                  card
                      [ label "What would you like Axol to do?" 24. false
                        label
                            "Give a concrete instruction. Preview the proposed motion, or start a continuous task."
                            14.
                            true
                        label "For example: move the empty cup onto the marked target using the left gripper." 13. true ]
              for item in work.Cards do
                  let pinned =
                      work.Run
                      |> Option.exists (fun r -> r.TaskId = item.Id || List.contains item.Id r.Remaining)

                  card
                      [ row
                            [ label ((TaskWorkspace.cardStatus item.Status).ToUpperInvariant()) 11. true
                              label
                                  ("  ·  "
                                   + TaskWorkspace.modeName item.Mode
                                   + "  ·  "
                                   + string item.LimitSeconds
                                   + " s limit")
                                  11.
                                  true ]
                        label item.Instruction 17. false
                        label ("Done when: " + item.DoneWhen) 13. true
                        if item.Evidence <> "" then
                            label item.Evidence 13. false
                        row
                            [ action
                                  ("StartTask-" + string item.Id)
                                  (if item.Mode = ContinuousTask then
                                       "Start task"
                                   else
                                       "Preview inference")
                                  (not running)
                                  (StartSingleTask item.Id)
                                  dispatch
                              if item.Mode = ContinuousTask then
                                  action
                                      ("PreviewFirst-" + string item.Id)
                                      "Preview first motion"
                                      (not running)
                                      (PreviewContinuousTask item.Id)
                                      dispatch
                              action ("EditTask-" + string item.Id) "Edit" (not running) (EditTask item.Id) dispatch
                              action ("MoveTask-" + string item.Id) "↑" (not running) (MoveTask(item.Id, -1)) dispatch
                              action
                                  ("RemoveTask-" + string item.Id)
                                  "Remove"
                                  (not pinned)
                                  (RemoveTask item.Id)
                                  dispatch ] ] ]

        let composer =
            card
                [ TextBox.create
                      [ TextBox.name "TaskComposer"
                        TextBox.watermark "Give Axol a task…"
                        TextBox.text work.Draft
                        TextBox.acceptsReturn true
                        TextBox.textWrapping TextWrapping.Wrap
                        TextBox.minHeight 78.
                        TextBox.maxHeight 130.
                        TextBox.onTextChanged (fun value ->
                            if value <> work.Draft then
                                dispatch (Work(TaskDraftChanged value))) ]
                  Expander.create
                      [ Expander.header "Success condition and run limit"
                        Expander.content (
                            stack
                                [ field
                                      "TaskCondition"
                                      "Done when (defaults to your instruction)"
                                      work.DoneWhen
                                      true
                                      (TaskConditionChanged >> Work)
                                      dispatch
                                  field
                                      "TaskLimit"
                                      "Time limit in seconds"
                                      work.LimitText
                                      true
                                      (TaskLimitChanged >> Work)
                                      dispatch ]
                        ) ]
                  row
                      [ button
                            "ReviewMode"
                            "Review each inference"
                            true
                            (if work.DraftMode = ReviewInference then
                                 "#285C57"
                             else
                                 "#24364D")
                            (Work(TaskModeChanged ReviewInference))
                            dispatch
                        button
                            "ContinuousMode"
                            "Continuous"
                            true
                            (if work.DraftMode = ContinuousTask then
                                 "#285C57"
                             else
                                 "#24364D")
                            (Work(TaskModeChanged ContinuousTask))
                            dispatch
                        button
                            "AddTask"
                            "Send task ↑"
                            (not (String.IsNullOrWhiteSpace work.Draft))
                            "#286B60"
                            (Work AddTask)
                            dispatch ] ]

        Grid.create
            [ Grid.rowDefinitions "Auto,*,Auto"
              Grid.children
                  [ ContentControl.create
                        [ Grid.row 0
                          ContentControl.margin (Thickness(0., 0., 0., 12.))
                          ContentControl.content (
                              row
                                  [ action
                                        "StartFlow"
                                        "Start queued flow"
                                        (not running && work.Cards |> List.exists (fun c -> c.Status = PendingTask))
                                        StartTaskFlow
                                        dispatch ]
                          ) ]
                    ContentControl.create [ Grid.row 1; ContentControl.content (scroll (stack cards)) ]
                    ContentControl.create
                        [ Grid.row 2
                          ContentControl.margin (Thickness(0., 12., 0., 0.))
                          ContentControl.content composer ] ] ]
        :> IView

    let private setup (model: Model) dispatch =
        let work = model.Workspace
        let editable = work.Status <> WorkspaceActive

        scroll (
            stack
                [ ContentControl.create
                      [ ContentControl.content (
                            if model.Error.IsSome || model.Session.Error.IsSome || model.Runtime.Error.IsSome then
                                let details =
                                    [ model.Error; model.Session.Error; model.Runtime.Error ]
                                    |> List.choose id
                                    |> List.distinct
                                    |> String.concat "\n"

                                card
                                    [ label "Connection needs attention" 16. false
                                      TextBox.create
                                          [ TextBox.name "ErrorDetails"
                                            TextBox.text details
                                            TextBox.isReadOnly true
                                            TextBox.acceptsReturn true
                                            TextBox.textWrapping TextWrapping.Wrap
                                            TextBox.maxHeight 140. ]
                                      button
                                          "CopyConnectionErrors"
                                          "Copy errors"
                                          true
                                          "#24364D"
                                          (CopyErrorText details)
                                          dispatch ]
                            else
                                TextBlock.create []
                        ) ]
                  card
                      [ label "Robot connection" 18. false
                        ToggleSwitch.create
                            [ ToggleSwitch.name "WorkspaceRobotMode"
                              ToggleSwitch.content "Connection mode"
                              ToggleSwitch.onContent "Simulation"
                              ToggleSwitch.offContent "Real Axol"
                              ToggleSwitch.isChecked model.Simulation
                              ToggleSwitch.isEnabled (ControllerState.canSelectRobotMode model)
                              ToggleSwitch.onIsCheckedChanged (fun e ->
                                  match e.Source with
                                  | :? ToggleSwitch as control when
                                      control.IsChecked.GetValueOrDefault() <> model.Simulation
                                      ->
                                      dispatch (
                                          SelectRobotMode(
                                              if control.IsChecked.GetValueOrDefault() then
                                                  SimulatedRobot
                                              else
                                                  RealRobot
                                          )
                                      )
                                  | _ -> ()) ]
                        if not model.Simulation then
                            ControllerView.connectionSettings model dispatch ]
                  card
                      [ label "Workspace and preparation" 18. false
                        label "Measured table coordinates in robot-root metres: +x forward, +y left, +z up." 12. true
                        field
                            "WorkspaceTableHeight"
                            "Tabletop height (z)"
                            model.Policy.TableHeight
                            editable
                            PolicyTableHeightChanged
                            dispatch
                        field
                            "WorkspaceTableFootprint"
                            "Near, far, right, left (x min, x max, y min, y max)"
                            model.Policy.TableFootprint
                            editable
                            PolicyTableFootprintChanged
                            dispatch
                        CheckBox.create
                            [ CheckBox.content "The workspace is clear; I will supervise movement"
                              CheckBox.isChecked model.ClearWorkspace
                              CheckBox.isEnabled editable
                              CheckBox.onIsCheckedChanged (fun e ->
                                  match e.Source with
                                  | :? CheckBox as control ->
                                      dispatch (WorkspaceClearChanged(control.IsChecked.GetValueOrDefault()))
                                  | _ -> ()) ]
                        label
                            "Prepare robot initializes arm and gripper hold. Cold grippers may open during calibration."
                            12.
                            true
                        button
                            "PrepareTaskRobot"
                            "Prepare robot"
                            (editable && model.Session.Stage = Ready && model.ClearWorkspace)
                            "#285C57"
                            PolicyInitialize
                            dispatch
                        label model.Policy.Message 12. true ]
                  card
                      [ label "Saved start pose" 18. false
                        label
                            "Return moves both arms to this pose and preserves the current gripper positions."
                            12.
                            true
                        for pose in model.ArmWorkspace.Poses do
                            let selected = work.StartPose = Some pose.Id

                            action
                                ("SelectStart-" + string pose.Id)
                                ((if selected then "●  " else "○  ") + pose.Name)
                                editable
                                (ChooseStartPose(Some pose.Id, model.Simulation))
                                dispatch
                        if model.ArmWorkspace.Poses.IsEmpty then
                            label "No saved poses. Capture the current measured arm pose below." 12. true
                        field "StartPoseName" "Name for captured pose" model.PoseName editable PoseNameChanged dispatch
                        button
                            "CaptureStartPose"
                            "Capture measured pose"
                            (editable
                             && model.Arms.Telemetry.IsSome
                             && not (String.IsNullOrWhiteSpace model.PoseName))
                            "#24364D"
                            CapturePose
                            dispatch
                        action
                            "ClearStartPose"
                            "Clear selection"
                            editable
                            (ChooseStartPose(None, model.Simulation))
                            dispatch ]
                  card
                      [ label "Local models" 18. false
                        field
                            "TaskMotionEndpoint"
                            "Fine-tuned motion endpoint"
                            model.Policy.Endpoint
                            editable
                            PolicyEndpointChanged
                            dispatch
                        button "StartTaskModel" "Start fine-tuned model" editable "#24364D" PolicyStartServer dispatch
                        field
                            "TaskVisionEndpoint"
                            "Completion checker endpoint"
                            work.VerifierUrl
                            editable
                            (VerifierUrlChanged >> Work)
                            dispatch
                        field
                            "TaskVisionModel"
                            "Completion checker model"
                            work.VerifierModel
                            editable
                            (VerifierModelChanged >> Work)
                            dispatch
                        action "CheckTaskServices" "Check both models" editable CheckTaskServices dispatch
                        label
                            (if work.RobotReady then
                                 "Robot adapter · task controls ready"
                             else
                                 "Robot adapter · connect to check task support")
                            13.
                            false
                        label (readiness "Motion" work.MotionReady) 13. false
                        match work.MotionReady with
                        | ServiceUnavailable reason -> label reason 12. true
                        | _ -> ()
                        match work.VerifierReady with
                        | ServiceUnavailable reason -> label reason 12. true
                        | _ -> ()
                        label (readiness "Completion" work.VerifierReady) 13. false
                        for status in [ work.MotionReady; work.VerifierReady ] do
                            match status with
                            | ServiceUnavailable error -> label error 12. true
                            | _ -> () ] ]
        )

    let private manual (model: Model) dispatch =
        scroll (
            stack
                [ label "Freeze the active task before using manual controls." 13. true
                  Border.create
                      [ Border.isEnabled (model.Workspace.Status <> WorkspaceActive)
                        Border.child (
                            stack
                                [ card
                                      [ label "Base driving" 18. false
                                        label
                                            "Hold Shift + W/S, A/D or Q/E. Release keys to stop; Space disarms."
                                            13.
                                            true
                                        button
                                            "ManualArmBase"
                                            "Arm wheels"
                                            (model.Session.Stage = Ready
                                             && not model.Arms.ModeActive
                                             && ControllerPolicy.canArm model.Runtime)
                                            "#285C57"
                                            Arm
                                            dispatch ]
                                  card [ NavigationView.view model dispatch ]
                                  card [ ArmView.view model dispatch ] ]
                        ) ] ]
        )

    let view (model: Model) dispatch (cameras: Control) (canvas: Control) =
        let work = model.Workspace
        let connected = model.Session.Stage = Ready

        let tab name (title: string) page =
            let selected = work.Page = page
            let message = Work(SelectWorkspacePage page)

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

        let navigation =
            row
                [ tab "TasksTab" "Tasks" TasksPage
                  tab "ManualTab" "Manual controls" ManualPage
                  tab "SetupTab" "Setup" SetupPage ]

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
                        ContentControl.create
                            [ Grid.column 1
                              ContentControl.content (
                                  stack
                                      [ navigation
                                        row
                                            [ label (readiness "Motion" work.MotionReady) 11. true
                                              label ("   " + readiness "Completion" work.VerifierReady) 11. true ] ]
                              ) ]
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
                                            true
                                            "#24364D"
                                            (if model.Session.Stage = Offline then
                                                 Connect
                                             else
                                                 Disconnect)
                                            dispatch ]
                              ) ] ] ]

        let preview =
            Grid.create
                [ Grid.rowDefinitions "Auto,*,Auto"
                  Grid.children
                      [ ContentControl.create
                            [ Grid.row 0
                              ContentControl.content (
                                  stack
                                      [ label "MOTION PREVIEW" 12. true
                                        label
                                            (if work.Preview.IsSome then
                                                 "Predicted arms · teal / gold    Measured · blue"
                                             else
                                                 "Your next validated motion will appear here.")
                                            12.
                                            true ]
                              ) ]
                        ContentControl.create [ Grid.row 1; ContentControl.content canvas ]
                        ContentControl.create
                            [ Grid.row 2
                              ContentControl.content (
                                  stack
                                      [ Slider.create
                                            [ Slider.name "TaskPreviewScrubber"
                                              Slider.minimum 0.
                                              Slider.maximum 1.
                                              Slider.value work.PreviewPosition
                                              Slider.isEnabled work.Preview.IsSome
                                              Slider.onValueChanged (fun value ->
                                                  if abs (value - work.PreviewPosition) > 0.001 then
                                                      dispatch (Work(ScrubTaskPreview value))) ]
                                        row
                                            [ action
                                                  "PlayTaskPreview"
                                                  "▶ Play / replay"
                                                  (work.Preview.IsSome && not work.PreviewPlaying)
                                                  PlayTaskPreview
                                                  dispatch
                                              action "NormalPreviewSpeed" "1×" true (SetTaskPreviewSpeed 1.) dispatch
                                              action "SlowPreviewSpeed" "¼×" true (SetTaskPreviewSpeed 0.25) dispatch
                                              button
                                                  "ExecuteTaskPreview"
                                                  "Execute this motion"
                                                  (work.PreviewCompleted
                                                   && (work.Run
                                                       |> Option.exists (fun run ->
                                                           match run.Motion with
                                                           | ReviewingMotion(_, true) -> true
                                                           | _ -> false)))
                                                  "#286B60"
                                                  (Work ExecuteTaskPreview)
                                                  dispatch ]
                                        label
                                            "Kinematic motion preview · contact and grasp success are not simulated"
                                            11.
                                            true ]
                              ) ] ] ]

        let observation =
            Grid.create
                [ Grid.rowDefinitions (
                      if work.Preview.IsNone then "Auto,*,0"
                      elif not work.Compact then "Auto,*,*"
                      elif work.ShowSimulation then "Auto,0,*"
                      else "Auto,*,0"
                  )
                  Grid.children
                      [ ContentControl.create
                            [ Grid.row 0
                              ContentControl.isVisible work.Compact
                              ContentControl.content (
                                  row
                                      [ action
                                            "ShowLiveCameras"
                                            "Live cameras"
                                            true
                                            (ShowSimulationChanged false)
                                            dispatch
                                        action
                                            "ShowMotionPreview"
                                            "Motion preview"
                                            work.Preview.IsSome
                                            (ShowSimulationChanged true)
                                            dispatch ]
                              ) ]
                        // Native video/preview controls retain their visual parents.
                        // Compact layout changes visibility, never their lifetime.
                        ContentControl.create
                            [ Grid.row 1
                              ContentControl.isVisible (
                                  work.Preview.IsNone || not work.Compact || not work.ShowSimulation
                              )
                              ContentControl.content cameras ]
                        ContentControl.create
                            [ Grid.row 2
                              ContentControl.isVisible (
                                  work.Preview.IsSome && (not work.Compact || work.ShowSimulation)
                              )
                              ContentControl.margin (Thickness(0., 12., 0., 0.))
                              ContentControl.content preview ] ] ]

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
                                            match work.Page with
                                            | TasksPage -> tasks model dispatch
                                            | ManualPage -> manual model dispatch
                                            | SetupPage -> setup model dispatch
                                        ) ]
                              ) ]
                        ContentControl.create [ Grid.column 1; ContentControl.content observation ] ] ]

        let startName =
            TaskState.selectedStart model
            |> Option.map _.Name
            |> Option.defaultValue "not selected"

        let status =
            if work.Status <> WorkspaceIdle then
                TaskWorkspace.status work
            else
                match model.Session.Stage with
                | Offline -> "Disconnected"
                | Starting -> "Connecting…"
                | Stopping -> "Disconnecting…"
                | Ready -> "Connected · no task running"

        let notice =
            if model.Session.Stage = Starting || model.Session.Stage = Stopping then
                model.Session.Progress
            else
                work.Notice

        let errors =
            [ model.Session.Error; model.Runtime.Error; model.Error ]
            |> List.choose id
            |> List.distinct
            |> String.concat "\n"

        let footer =
            Border.create
                [ Border.background (color "#182438")
                  Border.padding (Thickness(22., 12.))
                  Border.child (
                      Grid.create
                          [ Grid.columnDefinitions "*,Auto"
                            Grid.children
                                [ ContentControl.create
                                      [ Grid.column 0
                                        ContentControl.margin (Thickness(0., 0., 16., 0.))
                                        ContentControl.content (
                                            stack
                                                [ label status 16. false
                                                  if work.Run.IsSome then
                                                      let run = work.Run.Value

                                                      label
                                                          ($"{System.Diagnostics.Stopwatch.GetElapsedTime(run.Started).TotalSeconds:F0} s elapsed · {run.Remaining.Length} queued in this flow")
                                                          12.
                                                          true
                                                  if work.Run.IsSome then
                                                      let latency =
                                                          work.Run.Value.Latency
                                                          |> List.tryHead
                                                          |> Option.defaultValue 0.

                                                      label
                                                          ($"Motion inference {latency:F1}s · completion check {work.VerifierSeconds:F1}s")
                                                          11.
                                                          true
                                                  label
                                                      (if notice.Length > 220 then
                                                           notice.Substring(0, 217) + "…"
                                                       else
                                                           notice)
                                                      12.
                                                      true
                                                  if errors <> "" then
                                                      label
                                                          (if errors.Length > 220 then
                                                               errors.Substring(0, 217) + "…"
                                                           else
                                                               errors)
                                                          12.
                                                          false ]
                                        ) ]
                                  ContentControl.create
                                      [ Grid.column 1
                                        ContentControl.content (
                                            stack
                                                [ row
                                                      [ action
                                                            "PauseTask"
                                                            "Pause"
                                                            (work.Status = WorkspaceActive)
                                                            PauseTask
                                                            dispatch
                                                        action
                                                            "ResumeTask"
                                                            "Resume"
                                                            (work.Status = WorkspacePaused)
                                                            ResumeTask
                                                            dispatch
                                                        button
                                                            "FreezeRobot"
                                                            "■  FREEZE / HOLD"
                                                            true
                                                            "#9C3446"
                                                            (Work FreezeRobot)
                                                            dispatch
                                                        button
                                                            "ReturnToStart"
                                                            "↶  Return to start & stop"
                                                            (TaskState.canReturn model)
                                                            "#87602B"
                                                            (Work ReturnToStart)
                                                            dispatch ]
                                                  label
                                                      ("Start pose: " + startName + "    ·    Software hold controls")
                                                      11.
                                                      true ]
                                        ) ] ] ]
                  ) ]

        Grid.create
            [ Grid.background (color "#0B1320")
              Grid.rowDefinitions "Auto,*,Auto"
              Grid.children
                  [ ContentControl.create [ Grid.row 0; ContentControl.content header ]
                    ContentControl.create [ Grid.row 1; ContentControl.content body ]
                    ContentControl.create [ Grid.row 2; ContentControl.content footer ] ] ]
