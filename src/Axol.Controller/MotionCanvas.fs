namespace Axol.Controller

open System
open System.Globalization
open System.Diagnostics
open Avalonia.Threading
open Avalonia
open Avalonia.Controls
open Avalonia.Input
open Avalonia.Media
open Axol.Client

/// Display geometry only; reference edges never become collision measurements.
module TablePlane =
    let height (text: string) : float option =
        match Double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture) with
        | true, value when Double.IsFinite value && value > -1. && value < 2. -> Some value
        | _ -> None

    let corners (height: float option) (workspace: PolicyWorkspace option) : float list list =
        let bounds =
            match workspace, height with
            | Some table, _ -> Some(table.Height, table.Near, table.Far, table.Right, table.Left)
            | None, Some z -> Some(z, -0.35, 0.85, -0.65, 0.65)
            | None, None -> None

        match bounds with
        | None -> []
        | Some(z, near, far, right, left) ->
            [ [ near; right; z ]
              [ far; right; z ]
              [ far; left; z ]
              [ near; left; z ]
              [ near; right; z ] ]

type private MotionScene =
    | ValidatedScene of MotionPreview
    | VisualizationScene of VisualizationPreview
    | PreparationScene of PreparationPlan

/// Read-only rendering boundary. This control has no runtime or motor endpoint.
type MotionCanvas() as this =
    inherit Control(MinHeight = 180.)
    let mutable preview: MotionScene option = None
    let mutable depth: PoseDepthOverlay option = None
    let mutable depthPoints: float list list = []
    let mutable depthBounds: float list list = []
    let mutable tabletop: float option = None
    let mutable position = 0.
    let mutable yaw = 0.8
    let mutable measured: float list list = []
    let mutable playback: (int64 * float * float) option = None

    let playbackTimer =
        DispatcherTimer(Interval = TimeSpan.FromMilliseconds(1000. / 60.))

    let brush (color: string) =
        SolidColorBrush(Color.Parse color) :> IBrush

    let setView angle =
        yaw <- angle
        this.InvalidateVisual()

    let frontAngle () =
        let frames =
            match preview with
            | Some(ValidatedScene plan) -> plan.Links
            | Some(VisualizationScene plan) -> plan.Links
            | Some(PreparationScene plan) -> plan.Links
            | None -> []

        match frames with
        | points :: _ ->
            let left, right = points[0], points[9]
            Math.Atan2(-(left[1] - right[1]), left[0] - right[0])
        | [] -> Math.PI

    do
        playbackTimer.Tick.Add(fun _ ->
            match playback with
            | Some(started, speed, duration) ->
                position <- Math.Clamp(Stopwatch.GetElapsedTime(started).TotalSeconds * speed / duration, 0., 1.)
                this.InvalidateVisual()

                if position >= 1. then
                    playbackTimer.Stop()
            | None -> playbackTimer.Stop())

        this.DetachedFromVisualTree.Add(fun _ ->
            playbackTimer.Stop()
            playback <- None)

        this.ClipToBounds <- true
        ToolTip.SetTip(this, "Shift + scroll to rotate. Right-click for front/rear views. L/R are the robot's sides.")
        let menu = ContextMenu()
        let front = MenuItem(Header = "Front view")
        let rear = MenuItem(Header = "Rear view")
        front.Click.Add(fun _ -> setView (frontAngle ()))
        rear.Click.Add(fun _ -> setView (frontAngle () + Math.PI))
        menu.Items.Add front |> ignore
        menu.Items.Add rear |> ignore
        this.ContextMenu <- menu

        this.PointerWheelChanged.Add(fun e ->
            if e.KeyModifiers.HasFlag KeyModifiers.Shift then
                let delta = if e.Delta.Y <> 0. then e.Delta.Y else e.Delta.X
                setView (yaw + delta * 0.12)
                e.Handled <- true)

    let update value progress actual =
        if preview <> value then
            playbackTimer.Stop()
            playback <- None

        let nextPosition = if playback.IsSome then position else progress

        if preview <> value || position <> nextPosition || measured <> actual then
            preview <- value
            position <- nextPosition
            measured <- actual
            this.InvalidateVisual()

    member _.PlaybackPosition = position
    member _.IsPlaying = playback.IsSome

    member _.SetPlayback(playing, started, speed, duration, progress) =
        let next =
            if playing && duration > 0. then
                Some(started, speed, duration)
            else
                None

        if playback <> next then
            playback <- next

            match next with
            | Some _ -> playbackTimer.Start()
            | None ->
                playbackTimer.Stop()
                position <- progress
                this.InvalidateVisual()

    member _.Update(value: MotionPreview option, progress, actual) =
        update (value |> Option.map ValidatedScene) progress actual

    member _.SetTabletop(text: string) =
        let value = TablePlane.height text

        if value <> tabletop then
            tabletop <- value
            this.InvalidateVisual()

    member _.SetDepth(value: PoseDepthOverlay option) =
        if not (obj.ReferenceEquals(depth, value)) then
            depth <- value

            depthPoints <-
                value
                |> Option.map (fun overlay -> overlay.Grid.Points)
                |> Option.defaultValue []

            depthBounds <-
                if depthPoints.IsEmpty then
                    []
                else
                    let axis i =
                        let values = depthPoints |> List.map (List.item i) in [ List.min values; List.max values ]

                    let xs, ys, zs = axis 0, axis 1, axis 2

                    [ for x in xs do
                          for y in ys do
                              for z in zs do
                                  yield [ x; y; z ] ]

            this.InvalidateVisual()

    member _.UpdateVisualization(value: VisualizationPreview, progress, actual) =
        update (Some(VisualizationScene value)) progress actual

    member _.UpdatePreparation(value: PreparationPlan, progress, actual) =
        update (Some(PreparationScene value)) progress actual

    override _.Render context =
        base.Render context
        context.DrawRectangle(brush "#0C1420", null, Rect(this.Bounds.Size))

        match preview with
        | None -> ()
        | Some scene ->
            let links, workspace =
                match scene with
                | VisualizationScene value -> value.Links, None
                | ValidatedScene plan ->
                    plan.Links,
                    (if plan.TableMode = MeasuredTable then
                         plan.Workspace
                     else
                         None)
                | PreparationScene plan -> plan.Links, plan.Workspace

            let corners = TablePlane.corners tabletop workspace

            // Named shoulders define the robot reference independently of hand pose.
            let leftShoulder, rightShoulder = links.Head[0], links.Head[9]

            let center =
                List.map2 (fun left right -> (left + right) / 2.) leftShoulder rightShoulder

            let sideX, sideY =
                leftShoulder[0] - rightShoulder[0], leftShoulder[1] - rightShoulder[1]

            let shoulderWidth = max 0.001 (Math.Sqrt(sideX * sideX + sideY * sideY))

            let front =
                [ center[0] + 0.18 * sideY / shoulderWidth
                  center[1] - 0.18 * sideX / shoulderWidth
                  center[2] ]

            let torso = [ center[0]; center[1]; center[2] - 0.22 ]

            let raw =
                function
                | [ x; y; z ] ->
                    Math.Cos(yaw) * x - Math.Sin(yaw) * y, -(z + 0.28 * (Math.Sin(yaw) * x + Math.Cos(yaw) * y))
                | _ -> 0., 0.

            // Fit the complete planned motion, independently of live feedback.
            // Playback and expiring measured poses must not move the camera.
            let corrected =
                match scene with
                | VisualizationScene value -> value.CorrectedLinks
                | _ -> []

            let points =
                [ center; front; torso ]
                @ depthBounds
                @ corners
                @ List.concat links
                @ List.concat corrected

            let projected = points |> List.map raw
            let xs, ys = projected |> List.unzip
            let xmin, xmax, ymin, ymax = List.min xs, List.max xs, List.min ys, List.max ys

            let scale =
                min
                    ((this.Bounds.Width - 60.) / max 0.2 (xmax - xmin))
                    ((this.Bounds.Height - 50.) / max 0.2 (ymax - ymin))

            let project point =
                let x, y = raw point

                Point(
                    this.Bounds.Width / 2. + scale * (x - (xmin + xmax) / 2.),
                    this.Bounds.Height / 2. + scale * (y - (ymin + ymax) / 2.)
                )

            let line color width points =
                let pen = Pen(brush color, width)

                for a, b in List.pairwise points do
                    context.DrawLine(pen, project a, project b)

            let caption content color origin =
                let text =
                    FormattedText(
                        content,
                        CultureInfo.InvariantCulture,
                        FlowDirection.LeftToRight,
                        Typeface.Default,
                        12.,
                        brush color
                    )

                context.DrawText(text, origin)

            if not corners.IsEmpty then
                let surface =
                    let geometry = StreamGeometry()
                    use outline = geometry.Open()
                    outline.BeginFigure(project corners.Head, true)

                    for point in List.tail corners do
                        outline.LineTo(project point)

                    outline.EndFigure(true)
                    geometry

                context.DrawGeometry(brush "#306AA5B5", Pen(brush "#888ECAD9", 1.), surface)

                let description =
                    if workspace.IsSome then
                        $"Tabletop {corners.Head[2]:F3} m"
                    else
                        $"Tabletop {corners.Head[2]:F3} m (height reference)"

                caption description "#B8D9E4" (project corners[3])

            let dot = brush "#8367A8EA"
            let radius = max 1. (0.012 * scale)

            for point in depthPoints do
                context.DrawEllipse(dot, null, project point, radius, radius)

            match depth |> Option.bind _.Review with
            | Some review ->
                let conflict = brush "#FF655B"

                for point in review.Conflicts do
                    context.DrawEllipse(conflict, null, project point, radius * 1.5, radius * 1.5)
            | None -> ()

            line "#42556B" 1.5 corners
            line "#4B627C" 3. [ torso; center ]
            line "#9BB8CB" 2. [ center; front ]
            let origin, tip = project center, project front
            let length = max 1. (Math.Sqrt((tip.X - origin.X) ** 2. + (tip.Y - origin.Y) ** 2.))
            let dx, dy = (tip.X - origin.X) / length, (tip.Y - origin.Y) / length
            let arrow = Pen(brush "#9BB8CB", 2.)
            context.DrawLine(arrow, tip, Point(tip.X - 7. * dx + 3. * dy, tip.Y - 7. * dy - 3. * dx))
            context.DrawLine(arrow, tip, Point(tip.X - 7. * dx - 3. * dy, tip.Y - 7. * dy + 3. * dx))
            caption "Front (+X)" "#9BB8CB" (Point(tip.X + 5., tip.Y + 4.))

            match depth |> Option.bind _.Blocked with
            | Some point ->
                context.DrawEllipse(
                    null,
                    Pen(brush "#FF655B", 3.),
                    project point,
                    max 6. (scale * 0.028),
                    max 6. (scale * 0.028)
                )
            | None -> ()

            let cursor = Math.Clamp(position, 0., 1.) * float (links.Length - 1)
            let index = min (links.Length - 1) (int cursor)
            let blend = cursor - float index

            let joints =
                if index = links.Length - 1 then
                    links[index]
                else
                    List.map2 (List.map2 (fun a b -> a + (b - a) * blend)) links[index] links[index + 1]

            let handArrow color (points: float list list) offset =
                let origin, tip = project points[offset + 7], project points[offset + 8]
                let length = max 1. (Math.Sqrt((tip.X - origin.X) ** 2. + (tip.Y - origin.Y) ** 2.))
                let dx, dy = (tip.X - origin.X) / length, (tip.Y - origin.Y) / length
                let pen = Pen(brush color, 2.)
                context.DrawLine(pen, origin, tip)
                context.DrawLine(pen, tip, Point(tip.X - 8. * dx + 4. * dy, tip.Y - 8. * dy - 4. * dx))
                context.DrawLine(pen, tip, Point(tip.X - 8. * dx - 4. * dy, tip.Y - 8. * dy + 4. * dx))

            match scene with
            | PreparationScene _
            | VisualizationScene { IllustratedPose = Some _ } ->
                let target = List.last links
                line "#286057" 2. (List.take 9 target)
                line "#66563D" 2. (List.skip 9 target)
                handArrow "#3F8E81" target 0
                handArrow "#8B7553" target 9
                caption "Faint outline: target · arrows: fingers" "#9BB8CB" (Point(8., 8.))
            | _ -> ()

            match scene with
            | VisualizationScene value ->
                // Keep the raw prediction visible. The independently timed numerical
                // route is a blue overlay; neither illustration grants authority.
                if not corrected.IsEmpty then
                    for frame in
                        corrected
                        |> List.indexed
                        |> List.choose (fun (i, frame) ->
                            if i % 8 = 0 || i = corrected.Length - 1 then
                                Some frame
                            else
                                None) do
                        line "#334E70" 1. (List.take 9 frame)
                        line "#334E70" 1. (List.skip 9 frame)

                    let route =
                        corrected[min
                                      (corrected.Length - 1)
                                      (int (Math.Clamp(position, 0., 1.) * float (corrected.Length - 1)))]

                    line "#81B7FF" 2. (List.take 9 route)
                    line "#81B7FF" 2. (List.skip 9 route)

                match value.SurfaceAudit |> Option.bind _.FirstStep with
                | Some step ->
                    let violating = links[step + 1]
                    line "#F16C7A" 2. (List.take 9 violating)
                    line "#F16C7A" 2. (List.skip 9 violating)

                    caption
                        (if step < 0 then
                             "Red: input below clearance"
                         else
                             $"Red: first low step {step}")
                        "#F16C7A"
                        (Point(8., 8.))
                | None -> ()
            | _ -> ()

            handArrow "#60D9C7" joints 0
            handArrow "#DBB77D" joints 9
            line "#4B627C" 3. [ joints[0]; joints[9] ]
            line "#60D9C7" 4. (joints |> List.take 9)
            line "#DBB77D" 4. (joints |> List.skip 9)

            for point in [ joints[8]; joints[17] ] do
                context.DrawEllipse(brush "#F1F6FC", null, project point, 4., 4.)

            if measured.Length = 18 then
                line "#8FA9CB" 2. (measured |> List.take 9)
                line "#8FA9CB" 2. (measured |> List.skip 9)

            match scene with
            | PreparationScene { Kind = MoveToDefault pose
                                 Links = frames } when Axol.Motion.DefaultPose.isTable pose ->
                // Each arm has nine displayed points. Its fourth point is the e2 elbow frame.
                let target = List.last frames
                let left, right = target[3], target[12]
                let widthMm = abs (left[1] - right[1]) * 1000.
                let name = Axol.Motion.DefaultPose.name pose
                caption $"{name} · target elbow width {widthMm:F0} mm" "#F1F6FC" (Point(8., 25.))

                for label, color, elbow in [ "L elbow", "#60D9C7", left; "R elbow", "#DBB77D", right ] do
                    let point = project elbow
                    context.DrawEllipse(null, Pen(brush color, 2.5), point, 7., 7.)
                    let x = Math.Clamp(point.X - 18., 0., max 0. (this.Bounds.Width - 50.))
                    caption label color (Point(x, max 0. (point.Y - 24.)))
            | _ -> ()

            for side, color, shoulder in [ "L", "#60D9C7", leftShoulder; "R", "#DBB77D", rightShoulder ] do
                let point = project shoulder
                let offset = if point.X <= origin.X then -22. else 10.
                context.DrawEllipse(brush color, null, point, 5., 5.)
                caption side color (Point(point.X + offset, point.Y - 22.))
