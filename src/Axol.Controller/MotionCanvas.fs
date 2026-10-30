namespace Axol.Controller

open System
open Avalonia
open Avalonia.Controls
open Avalonia.Media
open Axol.Client

/// Read-only rendering boundary. This control has no runtime or motor endpoint.
type MotionCanvas() as this =
    inherit Control(MinHeight = 180.)
    let mutable preview: MotionPreview option = None
    let mutable position = 0.
    let mutable yaw = 0.8
    let mutable measured: float list list = []

    let brush (color: string) =
        SolidColorBrush(Color.Parse color) :> IBrush

    do
        this.ClipToBounds <- true

        this.PointerWheelChanged.Add(fun e ->
            yaw <- yaw + e.Delta.Y * 0.12
            e.Handled <- true
            this.InvalidateVisual())

    member _.Update(value, progress, actual) =
        if preview <> value || position <> progress || measured <> actual then
            preview <- value
            position <- progress
            measured <- actual
            this.InvalidateVisual()

    override _.Render context =
        base.Render context
        context.DrawRectangle(brush "#0C1420", null, Rect(this.Bounds.Size))

        match preview with
        | None -> ()
        | Some plan ->
            let table = plan.Workspace

            let corners =
                [ [ table.Near; table.Right; table.Height ]
                  [ table.Far; table.Right; table.Height ]
                  [ table.Far; table.Left; table.Height ]
                  [ table.Near; table.Left; table.Height ]
                  [ table.Near; table.Right; table.Height ] ]

            let raw =
                function
                | [ x; y; z ] ->
                    Math.Cos(yaw) * x - Math.Sin(yaw) * y, -(z + 0.28 * (Math.Sin(yaw) * x + Math.Cos(yaw) * y))
                | _ -> 0., 0.

            let points = corners @ List.head plan.Links @ List.last plan.Links @ measured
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

            line "#42556B" 1.5 corners

            let index =
                min (plan.Links.Length - 1) (int (position * float (plan.Links.Length - 1)))

            let joints = plan.Links[index]
            line "#4B627C" 3. [ joints[0]; joints[9] ]
            line "#60D9C7" 4. (joints |> List.take 9)
            line "#DBB77D" 4. (joints |> List.skip 9)

            for point in [ joints[8]; joints[17] ] do
                context.DrawEllipse(brush "#F1F6FC", null, project point, 4., 4.)

            if measured.Length = 18 then
                line "#8FA9CB" 2. (measured |> List.take 9)
                line "#8FA9CB" 2. (measured |> List.skip 9)
