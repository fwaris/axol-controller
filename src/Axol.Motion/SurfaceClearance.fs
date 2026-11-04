namespace Axol.Motion

open System
open System.Threading
open FsIK

type SurfaceViolation =
    { Part: string
      Height: float
      Minimum: float }

exception SurfaceRejected of SurfaceViolation

/// SDK mesh hulls include both ends of jaw travel. Their minimum bounds every opening.
module SurfaceClearance =
    let minimum (model: MotionModel) =
        model.MinimumTipHeight |> Option.map (fun h -> h + SurfacePolicy.Margin)

    let lowest (model: MotionModel) (frames: Map<string, Pose>) =
        if
            model.Surfaces.Length <> 6
            || model.Surfaces |> List.exists (fun p -> p.Vertices.IsEmpty)
        then
            invalidOp "Full gripper surface geometry unavailable; reconnect matching app and adapter"

        model.Surfaces
        |> List.map (fun part ->
            let frame = frames[part.Link]

            part.Name,
            (part.Vertices
             |> List.map (fun p -> (Geometry.add frame.Position (Geometry.rotate frame.Orientation p)).Z)
             |> List.min))
        |> List.minBy snd

    let describe (failure: SurfaceViolation) =
        $"Gripper surface clearance: {failure.Part} reaches {failure.Height:F4} m; requires {failure.Minimum:F4} m including 10 mm clearance. Hold retained; supervised recovery required if already below the floor."

    let checkFrames (model: MotionModel) frames =
        match minimum model with
        | None -> ()
        | Some floor ->
            let part, height = lowest model frames

            if height < floor - 1e-9 then
                raise (
                    SurfaceRejected
                        { Part = part
                          Height = height
                          Minimum = floor }
                )

    let checkPose model q =
        checkFrames model (MotionModel.frames model q)

    /// The controller linearly interpolates joint samples. A sum of link lengths
    /// bounds each vertex's displacement under every upstream joint rotation.
    let checkPath (model: MotionModel) (rows: float list list) (token: CancellationToken) =
        match minimum model with
        | None -> ()
        | Some floor ->
            let height q =
                token.ThrowIfCancellationRequested()
                let part, low = lowest model (MotionModel.frames model q)

                if low < floor - 1e-9 then
                    raise (
                        SurfaceRejected
                            { Part = part
                              Height = low
                              Minimum = floor }
                    )

                low

            let rec interval depth a ha b hb =
                let displacement =
                    model.SurfaceRadius * (List.map2 (fun x y -> abs (x - y)) a b |> List.sum) * 0.5

                if min ha hb - displacement < floor then
                    if depth >= 16 then
                        invalidOp "Cannot certify gripper clearance between trajectory samples"

                    let middle = List.map2 (fun x y -> (x + y) * 0.5) a b
                    let hm = height middle
                    interval (depth + 1) a ha middle hm
                    interval (depth + 1) middle hm b hb

            match rows with
            | [] -> invalidArg "rows" "A complete surface path is required"
            | first :: rest ->
                rest
                |> List.fold
                    (fun (previous, low) q ->
                        let current = height q
                        interval 0 previous low q current
                        q, current)
                    (first, height first)
                |> ignore

    /// Bounded vertical IK; no jaws or horizontal/orientation targets are changed.
    let private liftPose (model: MotionModel) desired (original: float list) (token: CancellationToken) =
        let options =
            { Solver.defaults with
                PositionTolerance = 0.0001
                OrientationTolerance = Math.PI / 1800.
                MaxIterations = 300 }

        let mutable q = original
        let floor = desired
        let mutable maximumLift = 0.

        for side, offset in [ "left", 0; "right", 7 ] do
            token.ThrowIfCancellationRequested()
            let originalFrames = MotionModel.frames model q
            let frame = originalFrames[side + "_gripper"]

            let low =
                model.Surfaces
                |> List.filter (fun p -> p.Link = side + "_gripper")
                |> List.collect (fun p -> p.Vertices)
                |> List.map (fun p -> (Geometry.add frame.Position (Geometry.rotate frame.Orientation p)).Z)
                |> List.min

            let lift = if low >= floor then 0. else floor + 0.0001 - low

            if lift > 0.030 then
                invalidOp "Gripper surface correction exceeds 30 mm"

            if lift > 0. then
                let target =
                    { frame with
                        Position = Geometry.add frame.Position (Geometry.v 0. 0. lift) }

                let chain = if offset = 0 then model.Left else model.Right
                let seed = q |> List.skip offset |> List.take 7

                match Solver.solveNear options 0.5 chain target seed with
                | Failed _ -> invalidOp "Cannot lift prediction within the gripper surface correction bound"
                | Solved result ->
                    let next =
                        if offset = 0 then
                            result.Angles @ (q |> List.skip 7)
                        else
                            (q |> List.take 7) @ result.Angles

                    let actual = (MotionModel.frames model next)[side + "_gripper"]
                    let delta = Geometry.subtract actual.Position frame.Position

                    let relative =
                        Geometry.multiply (Geometry.conjugate frame.Orientation) actual.Orientation

                    let angle = 2. * acos (min 1. (abs relative.W))

                    if
                        sqrt (delta.X * delta.X + delta.Y * delta.Y) > 0.001
                        || delta.Z < -1e-9
                        || delta.Z > 0.030
                        || angle > Math.PI / 180.
                    then
                        invalidOp "Surface correction exceeds horizontal, vertical or orientation bounds"

                    maximumLift <- max maximumLift delta.Z
                    q <- next

        checkPose model q
        let _, low = lowest model (MotionModel.frames model q)

        if low < desired - 1e-9 then
            invalidOp "Lifted waypoint did not achieve the required surface height"

        q, maximumLift


    /// Task predictions may be raised; keep their original jaws and ordered prefix.
    let repair (model: MotionModel) (rows: float list list) (token: CancellationToken) =
        let arms row =
            List.take 7 row @ (row |> List.skip 8 |> List.take 7)

        let native (q: float list) (row: float list) =
            List.take 7 q @ [ row[7] ] @ (q |> List.skip 7) @ [ row[15] ]

        let adjust row =
            match minimum model with
            | None -> row
            | Some floor -> liftPose model floor (arms row) token |> fst |> (fun q -> native q row)

        match minimum model with
        | None -> rows, rows.Length
        | Some _ ->
            let rec collect accepted rest =
                match rest with
                | [] -> List.rev accepted, rows.Length
                | row :: tail ->
                    let adjusted =
                        try
                            Ok(adjust row)
                        with
                        | :? InvalidOperationException as error -> Error error.Message
                        | SurfaceRejected failure -> Error(describe failure)

                    match adjusted with
                    | Ok next -> collect (next :: accepted) tail
                    | Error reason ->
                        match accepted with
                        | [] -> invalidOp ("No safe task prefix fits gripper surface clearance: " + reason)
                        | last :: _ -> List.rev accepted @ List.replicate rest.Length last, accepted.Length

            collect [] rows

    /// Adjust only interior waypoints. Start and requested destination remain exact.
    /// Each correction is bounded against the immutable original route, preventing
    /// repeated subdivision from accumulating horizontal or vertical drift.
    let raiseRoute (model: MotionModel) (points: float list list) (token: CancellationToken) =
        if points.Length < 2 then
            invalidArg "points" "A complete pose route is required"

        match minimum model with
        | None -> points, 0, 0.
        | Some floor ->
            checkPose model points.Head
            checkPose model (List.last points)
            let original = List.toArray points

            let at phase =
                let edge = min (original.Length - 2) (int phase)
                let fraction = phase - float edge
                List.map2 (fun a b -> a + (b - a) * fraction) original[edge] original[edge + 1]

            let adjust phase =
                liftPose model (floor + 0.002) (at phase) token

            let anchors =
                points
                |> List.mapi (fun i q ->
                    if i = 0 || i = points.Length - 1 then
                        float i, q, 0.
                    else
                        let repaired, lift = adjust (float i) in float i, repaired, lift)

            let rec refine attempt anchors =
                token.ThrowIfCancellationRequested()

                let violating =
                    anchors
                    |> List.pairwise
                    |> List.collect (fun ((ta, a, _), (tb, b, _)) ->
                        [ for step in 1..31 ->
                              let t = float step / 32.
                              let phase = ta + (tb - ta) * t
                              let q = List.map2 (fun x y -> x + (y - x) * t) a b
                              let _, height = lowest model (MotionModel.frames model q)
                              phase, height ])
                    |> List.filter (fun (_, height) -> height < floor - 1e-9)
                    |> List.sortBy snd
                    |> List.tryHead

                match violating with
                | None ->
                    let rows = anchors |> List.map (fun (_, q, _) -> q)
                    checkPath model rows token
                    let changes = anchors |> List.filter (fun (_, _, lift) -> lift > 0.)
                    rows, changes.Length, (changes |> List.map (fun (_, _, lift) -> lift) |> List.fold max 0.)
                | Some(phase, _) when attempt < 8 ->
                    let q, lift = adjust phase

                    if anchors |> List.exists (fun (t, _, _) -> abs (t - phase) < 1e-10) then
                        invalidOp "Height detour made no progress"

                    refine (attempt + 1) ((phase, q, lift) :: anchors |> List.sortBy (fun (t, _, _) -> t))
                | _ -> invalidOp "No bounded upward detour meets the gripper surface minimum"

            refine 0 anchors
