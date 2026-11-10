namespace Axol.Controller

open System
open System.Globalization
open Avalonia
open Avalonia.Controls
open Avalonia.Controls.Primitives
open Avalonia.Layout
open Avalonia.Media
open Avalonia.Threading
open Axol.Client

type ActionSectionLayout =
    | NoActionSections
    | VisualizationSection
    | RawActionSection
    | SideBySideSections
    | StackedSections

type ObservationPresentation =
    { CamerasVisible: bool
      ActionsVisible: bool
      Expanded: bool
      Sections: ActionSectionLayout }

module ObservationLayout =
    let select (work: TaskWorkspace) (width: float) : ObservationPresentation =
        let sections =
            match work.ShowVisualization, work.ShowRawActions with
            | false, false -> NoActionSections
            | true, false -> VisualizationSection
            | false, true -> RawActionSection
            | true, true when width >= 800. -> SideBySideSections
            | true, true -> StackedSections

        let expanded =
            (work.ShowVisualization && TaskWorkspace.hasPreview work)
            || (work.ShowRawActions && work.ActionChunk.IsSome)

        { CamerasVisible = not (expanded && work.Compact && work.ShowSimulation)
          ActionsVisible = sections <> NoActionSections && (not work.Compact || work.ShowSimulation)
          Expanded = expanded
          Sections = sections }

module ActionTable =
    let toolColumns =
        [ for side in [ "left"; "right" ] do
              for name in [ "x"; "y"; "z"; "r00"; "r10"; "r20"; "r01"; "r11"; "r21"; "gripper" ] do
                  yield side + "_" + name ]

    let columns: string list =
        [ for side in [ "left"; "right" ] do
              for joint in ArmJoint.all do
                  yield side + "_" + ArmJoint.name joint

              yield side + "_gripper" ]

    let number (value: float) : string =
        value.ToString("G17", CultureInfo.InvariantCulture)

/// Framework boundary: controls and their parent chain live for the window lifetime.
type ObservationPanel(cameras: Control, canvas: Control) as this =
    inherit Grid(RowDefinitions = RowDefinitions("Auto,*,Auto,0"), ClipToBounds = true)

    let brush (value: string) = SolidColorBrush(Color.Parse value)
    let mutable send: Msg -> unit = ignore
    let mutable updating = false
    let mutable work = TaskWorkspace.empty
    let mutable displayedChunk: TaskActionChunk option = None

    let text name value size =
        TextBlock(Name = name, Text = value, FontSize = size, TextWrapping = TextWrapping.Wrap)

    let playingPosition () =
        match canvas with
        | :? MotionCanvas as motion when motion.IsPlaying -> Some motion.PlaybackPosition
        | _ -> None

    let button name title message =
        let value = Button(Name = name, Content = title, Padding = Thickness(10., 6.))

        value.Click.Add(fun _ ->
            match message, playingPosition () with
            | PlayTaskPreview, Some progress -> send (Work(PauseTaskPreviewAt progress))
            | (ShowSimulationChanged false | SetTaskPreviewSpeed _), Some progress ->
                send (Work(PauseTaskPreviewAt progress))
                send (Work message)
            | _ -> send (Work message))

        value

    let cameraChoice = button "ShowLiveCameras" "Cameras" (ShowSimulationChanged false)
    let actionChoice = button "ShowMotionPreview" "Actions" (ShowSimulationChanged true)
    let selector = StackPanel(Orientation = Orientation.Horizontal, Spacing = 6.)

    let toolbar =
        WrapPanel(Name = "ActionPanelToolbar", Margin = Thickness(0., 6., 0., 6.))

    let emptyStatus = text "ActionPanelStatus" "No action chunk yet." 12.

    let visualizationToggle =
        CheckBox(Name = "ShowVisualization", Content = "Visualization", Margin = Thickness(10., 0.))

    let rawToggle =
        CheckBox(Name = "ShowRawActions", Content = "Raw actions", Margin = Thickness(10., 0.))

    let sections =
        Grid(
            Name = "ActionPanel",
            RowDefinitions = RowDefinitions("*,0,0"),
            ColumnDefinitions = ColumnDefinitions("*,0,0")
        )

    let preview =
        Grid(Name = "MotionPreviewPanel", RowDefinitions = RowDefinitions("Auto,*,Auto"))

    let previewHeader = StackPanel(Spacing = 4.)
    let warning = text "VisualizationWarning" "" 12.
    let gripperWarning = text "VisualizationGripperWarning" "" 12.
    let legend = text "MotionPreviewLegend" "" 12.
    let emptyPreview = text "MotionPreviewStatus" "" 13.
    let scene = Grid(RowDefinitions = RowDefinitions("Auto,*"))
    let scrubber = Slider(Name = "TaskPreviewScrubber", Minimum = 0., Maximum = 1.)
    let play = button "PlayTaskPreview" "▶ Play / replay" PlayTaskPreview
    let normal = button "NormalPreviewSpeed" "1×" (SetTaskPreviewSpeed 1.)
    let slow = button "SlowPreviewSpeed" "¼×" (SetTaskPreviewSpeed 0.25)
    let execute = button "ExecuteTaskPreview" "Execute this motion" ExecuteTaskPreview
    let playback = WrapPanel()
    let footer = StackPanel(Spacing = 4.)

    let previewScroll =
        ScrollViewer(
            Name = "MotionPreviewScroll",
            Content = preview,
            HorizontalScrollBarVisibility = ScrollBarVisibility.Disabled,
            VerticalScrollBarVisibility = ScrollBarVisibility.Auto
        )

    let raw = Grid(Name = "RawActionPanel", RowDefinitions = RowDefinitions("Auto,*"))
    let rawHeading = text "RawActionHeading" "" 12.
    let table = Grid(Name = "RawActionTable", Background = brush "#0B1420")

    let tableScroll =
        ScrollViewer(
            Name = "RawActionScroll",
            Content = table,
            HorizontalScrollBarVisibility = ScrollBarVisibility.Auto,
            VerticalScrollBarVisibility = ScrollBarVisibility.Auto
        )

    let setRow index value =
        if this.RowDefinitions[index].Height <> value then
            this.RowDefinitions[index].Height <- value

    let relayout () =
        let presentation = ObservationLayout.select work this.Bounds.Width
        cameras.IsVisible <- presentation.CamerasVisible
        sections.IsVisible <- presentation.ActionsVisible && presentation.Expanded
        emptyStatus.IsVisible <- presentation.ActionsVisible && not presentation.Expanded
        selector.IsVisible <- work.Compact
        previewScroll.IsVisible <- work.ShowVisualization
        raw.IsVisible <- work.ShowRawActions

        setRow
            1
            (if presentation.CamerasVisible then
                 GridLength.Star
             else
                 GridLength(0.))

        setRow
            3
            (if not presentation.ActionsVisible then GridLength(0.)
             elif presentation.Expanded then GridLength.Star
             else GridLength.Auto)

        let sideBySide = presentation.Sections = SideBySideSections
        let stacked = presentation.Sections = StackedSections
        let gap = GridLength(8.)
        sections.ColumnDefinitions[1].Width <- if sideBySide then gap else GridLength(0.)
        sections.ColumnDefinitions[2].Width <- if sideBySide then GridLength.Star else GridLength(0.)
        sections.RowDefinitions[1].Height <- if stacked then gap else GridLength(0.)
        sections.RowDefinitions[2].Height <- if stacked then GridLength.Star else GridLength(0.)
        Grid.SetRow(raw, if stacked then 2 else 0)
        Grid.SetColumn(raw, if sideBySide then 2 else 0)

    let renderTable chunk =
        let values =
            Option.map (fun (value: TaskActionChunk) ->
                value.RequestId, value.ObservationId, value.InputState, value.Actions)

        if values chunk <> values displayedChunk then
            displayedChunk <- chunk
            table.Children.Clear()
            table.RowDefinitions.Clear()
            table.ColumnDefinitions.Clear()

            match chunk with
            | None -> ()
            | Some chunk ->
                let tools = chunk.InputState.Length = 20

                for _ in 0 .. chunk.InputState.Length do
                    table.ColumnDefinitions.Add(ColumnDefinition(GridLength.Auto))

                for _ in 0..33 do
                    table.RowDefinitions.Add(RowDefinition(GridLength.Auto))

                let cell row column name value background =
                    let label =
                        SelectableTextBlock(
                            Name = name,
                            Text = value,
                            FontFamily = FontFamily("Consolas"),
                            FontSize = 12.,
                            Foreground =
                                brush (
                                    if column = 0 then "#B4C6D9"
                                    elif column <= (if tools then 10 else 8) then "#60D9C7"
                                    else "#DBB77D"
                                ),
                            Margin = Thickness(7., 4.)
                        )

                    let border = Border(Child = label, Background = brush background)
                    Grid.SetRow(border, row)
                    Grid.SetColumn(border, column)
                    table.Children.Add border

                cell 0 0 "RawActionStepHeader" "Step" "#1B2B3F"

                (if tools then
                     ActionTable.toolColumns
                 else
                     ActionTable.columns)
                |> List.iteri (fun column name ->
                    let unit =
                        if name.EndsWith("_gripper", StringComparison.Ordinal) then
                            "0 closed / 1 open"
                        elif tools then
                            if name.EndsWith("_x") || name.EndsWith("_y") || name.EndsWith("_z") then
                                "m"
                            else
                                "rot6d"
                        else
                            "rad"

                    cell 0 (column + 1) ("RawActionColumn-" + string column) (name + "\n" + unit) "#1B2B3F")

                for index, values in (chunk.InputState :: chunk.Actions) |> List.indexed do
                    let row = index + 1
                    let background = if index % 2 = 0 then "#142131" else "#0B1420"

                    cell
                        row
                        0
                        ("RawActionStep-" + string index)
                        (if index = 0 then
                             (if tools then "Input (root)" else "Input state")
                         else
                             (if tools then
                                  string (index - 1) + " (anchor)"
                              else
                                  string (index - 1)))
                        background

                    values
                    |> List.iteri (fun column value ->
                        cell row (column + 1) $"RawActionValue-{index}-{column}" (ActionTable.number value) background)

    let status () =
        match work.Visualization with
        | CapturingVisualization _ -> "Capturing camera views…"
        | ObservingVisualization _ -> "Reading input state…"
        | PredictingVisualization _ -> "Predicting action chunk…"
        | RenderingVisualization _ -> "Building visualization…"
        | VisualizationError error -> error
        | _ when work.Run.IsSome && not (TaskWorkspace.hasPreview work) -> work.Notice
        | _ -> "Request a prediction to inspect its visualization and native action chunk."

    do
        selector.Children.Add cameraChoice
        selector.Children.Add actionChoice
        toolbar.Children.Add(text "ActionPanelHeading" "ACTIONS" 12.)
        toolbar.Children.Add visualizationToggle
        toolbar.Children.Add rawToggle
        emptyStatus.MaxWidth <- 300.
        emptyStatus.MaxLines <- 2
        emptyStatus.TextTrimming <- TextTrimming.CharacterEllipsis
        emptyStatus.VerticalAlignment <- VerticalAlignment.Center
        toolbar.Children.Add emptyStatus
        previewHeader.Children.Add(text "MotionPreviewHeading" "MOTION PREVIEW" 12.)
        previewHeader.Children.Add warning
        previewHeader.Children.Add gripperWarning
        previewHeader.Children.Add legend
        preview.Children.Add previewHeader
        scene.Children.Add emptyPreview
        Grid.SetRow(canvas, 1)
        scene.Children.Add canvas
        Grid.SetRow(scene, 1)
        preview.Children.Add scene
        playback.Children.Add play
        playback.Children.Add normal
        playback.Children.Add slow
        playback.Children.Add execute
        footer.Children.Add scrubber
        footer.Children.Add playback

        footer.Children.Add(
            text "MotionPreviewDisclaimer" "Kinematic motion preview · contact and grasp success are not simulated" 11.
        )

        Grid.SetRow(footer, 2)
        preview.Children.Add footer
        raw.Children.Add rawHeading
        Grid.SetRow(tableScroll, 1)
        raw.Children.Add tableScroll
        sections.Children.Add previewScroll
        sections.Children.Add raw
        this.Children.Add selector
        Grid.SetRow(cameras, 1)
        this.Children.Add cameras
        Grid.SetRow(toolbar, 2)
        this.Children.Add toolbar
        Grid.SetRow(sections, 3)
        this.Children.Add sections

        visualizationToggle.PropertyChanged.Add(fun change ->
            if not updating && change.Property = ToggleButton.IsCheckedProperty then
                let visible = visualizationToggle.IsChecked.GetValueOrDefault()

                if not visible then
                    playingPosition ()
                    |> Option.iter (fun progress -> send (Work(PauseTaskPreviewAt progress)))

                send (Work(ShowVisualizationChanged visible)))

        rawToggle.PropertyChanged.Add(fun change ->
            if not updating && change.Property = ToggleButton.IsCheckedProperty then
                send (Work(ShowRawActionsChanged(rawToggle.IsChecked.GetValueOrDefault()))))

        scrubber.PropertyChanged.Add(fun change ->
            if
                not updating
                && change.Property = RangeBase.ValueProperty
                && abs (scrubber.Value - work.PreviewPosition) > 0.001
            then
                send (Work(ScrubTaskPreview scrubber.Value)))

        this.SizeChanged.Add(fun _ -> relayout ())

        previewScroll.SizeChanged.Add(fun _ ->
            let width = max 100. (previewScroll.Bounds.Width - 12.)
            warning.MaxWidth <- width
            gripperWarning.MaxWidth <- width
            legend.MaxWidth <- width

            preview.MinHeight <-
                if TaskWorkspace.hasPreview work then
                    previewScroll.Bounds.Height
                else
                    0.)

        this.AttachedToVisualTree.Add(fun _ ->
            relayout ()
            this.InvalidateMeasure()
            canvas.InvalidateVisual())

    member _.Update(model: Model, dispatch: Msg -> unit) : unit =
        let wasVisible = sections.IsVisible && previewScroll.IsVisible && canvas.IsVisible
        work <- model.Workspace
        send <- dispatch
        updating <- true

        try
            visualizationToggle.IsChecked <- Nullable work.ShowVisualization
            rawToggle.IsChecked <- Nullable work.ShowRawActions
            scrubber.Value <- work.PreviewPosition

            let animated =
                match work.Visualization with
                | VisualizationReady { Depth = Some depth } when depth.PostureOnly -> false
                | _ -> TaskWorkspace.hasPreview work

            scrubber.IsEnabled <- animated
            play.IsEnabled <- animated && not work.PreviewPlaying

            execute.IsVisible <- not model.Operator.Supported

            execute.IsEnabled <-
                work.PreviewCompleted
                && work.Visualization = NoVisualization
                && (work.Run
                    |> Option.exists (fun run ->
                        match run.Motion with
                        | ReviewingMotion(_, true) -> true
                        | _ -> false))

            canvas.IsVisible <- TaskWorkspace.hasPreview work
            emptyPreview.IsVisible <- not canvas.IsVisible
            emptyPreview.Text <- status ()

            emptyStatus.Text <-
                match work.Visualization, work.Run with
                | NoVisualization, None -> "No action chunk yet."
                | _ -> status ()

            ToolTip.SetTip(emptyStatus, status ())
            footer.IsVisible <- canvas.IsVisible
            preview.MinHeight <- if canvas.IsVisible then previewScroll.Bounds.Height else 0.

            warning.IsVisible <-
                (work.Preview |> Option.exists (fun plan -> plan.TableMode = ModelLed))
                || (match work.Visualization with
                    | VisualizationReady _ -> true
                    | _ -> false)

            gripperWarning.IsVisible <-
                match work.Visualization with
                | VisualizationReady value -> not value.GrippersMeasured
                | _ -> false

            legend.IsVisible <- canvas.IsVisible

            match work.Visualization with
            | VisualizationReady value ->
                warning.Text <-
                    match work.Preparation.Plan with
                    | Some plan when obj.ReferenceEquals(plan.Links, value.Links) ->
                        "Front +X · arrows: fingers · outline: target"
                    | _ when work.ActionChunk |> Option.exists (fun chunk -> chunk.InputState.Length = 20) ->
                        work.Notice
                        + "\nRaw actions: observation-anchored tool poses; input state: robot-root tool poses. Execution disabled."
                    | _ ->
                        match value.SurfaceAudit with
                        | Some audit ->
                            let detail =
                                match audit.FirstStep with
                                | Some step ->
                                    let where = if step < 0 then "Input pose" else $"Step {step}"
                                    $"{where}: {audit.Part} {audit.Height:F4} m; minimum {audit.Minimum:F3} m ({(audit.Height - audit.Minimum) * 1000.:F1} mm clearance). Red outline marks first low pose."
                                | None -> $"Raw gripper surfaces clear {audit.Minimum:F3} m."

                            detail + "\n" + audit.Status
                        | None -> TaskWorkspace.visualizationWarning

                gripperWarning.Text <-
                    match work.Preparation.Plan with
                    | Some plan when obj.ReferenceEquals(plan.Links, value.Links) ->
                        "Open-gripper clearance · jaws unchanged"
                    | _ -> "Input gripper positions are unmeasured; this illustration assumes open grippers."

                legend.Text <- "Left · teal   Right · gold   Preview"
            | _ -> legend.Text <- "Robot left · teal / right · gold    Measured · blue"

            match work.Visualization with
            | VisualizationReady { Depth = Some depth } ->
                warning.IsVisible <- true

                warning.Text <-
                    match depth.Review with
                    | Some review when review.RaisedReady ->
                        "Upward recovery review · grippers above tabletop · elbows rising to normal clearance"
                    | Some review when review.Conflicts.IsEmpty ->
                        "Clearance review · 2 mm above the configured tabletop"
                    | Some review -> $"Override review · {review.Conflicts.Length} intersecting stereo cells in red"
                    | None when depth.PostureOnly -> "Measured at capture · no accepted route"
                    | None -> "Table ready route checked against this depth capture"

                legend.Text <-
                    "Left · teal     Right · gold     Stereo returns · blue (4 cm cells)     Gaps · unknown"
                    + (if depth.Blocked.IsSome then
                           "     Red ring · blocked cell"
                       else
                           "")
            | _ -> ()

            match work.Visualization with
            | VisualizationReady { IllustratedPose = Some pose } ->
                warning.IsVisible <- true

                warning.Text <-
                    $"Move blocked · direct motion to {Axol.Motion.DefaultPose.name pose} · illustration only"
            | _ -> ()

            if work.Preview |> Option.exists (fun plan -> plan.TableMode = ModelLed) then
                warning.Text <- "Model-led task · no independent table collision check"

            renderTable work.ActionChunk
            tableScroll.IsVisible <- work.ActionChunk.IsSome

            rawHeading.Text <-
                match work.ActionChunk with
                | None -> "RAW ACTION CHUNK\n" + status ()
                | Some chunk ->
                    let tools = chunk.InputState.Length = 20

                    let measurement =
                        match chunk.GrippersMeasured with
                        | Some false -> "\nInput grippers are assumed open, not measured."
                        | None -> "\nInput grippers may be assumed open; measurement status is unavailable."
                        | Some true -> ""

                    let boundedGrippers =
                        chunk.Actions
                        |> List.exists (fun row ->
                            let left, right = if tools then 9, 19 else 7, 15
                            row[left] < 0. || row[left] > 1. || row[right] < 0. || row[right] > 1.)

                    let commands =
                        if boundedGrippers then
                            "\nGripper commands saturate to 0–1; raw values are preserved."
                        else
                            ""

                    let jointCommands =
                        match work.Preview with
                        | Some plan when plan.JointCorrections > 0 ->
                            $"\n{plan.JointCorrections} predicted joint values clamped to native limits (up to 10%% of joint range); raw values are preserved."
                        | _ -> ""

                    let execution =
                        match work.Preview with
                        | Some { PredictionExtent = PredictionPrefix(step, _) } ->
                            $"\nExecution uses a short prefix toward step {step}; this table preserves the full prediction."
                        | _ -> ""

                    let description =
                        if tools then
                            "Tool positions in metres · 6D orientation · observation anchors · Preview only"
                        else
                            "Native joint targets in radians"

                    $"RAW ACTION CHUNK · {chunk.Actions.Length} × {chunk.InputState.Length}\n{description} · grippers: 0 closed / 1 open\nObservation: {chunk.ObservationId}{commands}"
                    + measurement
                    + jointCommands
                    + execution

            relayout ()
        finally
            updating <- false

        if
            not wasVisible
            && sections.IsVisible
            && previewScroll.IsVisible
            && canvas.IsVisible
        then
            this.InvalidateMeasure()
            Dispatcher.UIThread.Post(Action(fun () -> canvas.InvalidateVisual()), DispatcherPriority.Loaded)
