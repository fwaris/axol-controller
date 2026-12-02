namespace Axol.Motion

open System
open System.Threading
open FsIK

/// Cartesian lift, transfer at height, then settle at the exact requested pose.
module TableReadyLift =
    type private Phase =
        | Lift
        | Transfer
        | Settle

    let policy = "table_lift_then_retract_v1"
    let liftWaypoint = 8

    /// A real backward hand transfer needs lift-first ordering. Tiny calibration
    /// changes and forward moves keep their existing checked pose-route search.
    let requiresRetraction (model: MotionModel) (start: float list) (finish: float list) : bool =
        let first, last = MotionModel.frames model start, MotionModel.frames model finish

        [ "left"; "right" ]
        |> List.exists (fun side -> first[side + "_gripper"].Position.X - last[side + "_gripper"].Position.X > 0.010)

    let private orientation t (a: Quaternion) (b: Quaternion) =
        let sign =
            if a.W * b.W + a.X * b.X + a.Y * b.Y + a.Z * b.Z < 0. then
                -1.
            else
                1.

        let w, x, y, z =
            (1. - t) * a.W + t * sign * b.W,
            (1. - t) * a.X + t * sign * b.X,
            (1. - t) * a.Y + t * sign * b.Y,
            (1. - t) * a.Z + t * sign * b.Z

        let n = sqrt (w * w + x * x + y * y + z * z)

        { W = w / n
          X = x / n
          Y = y / n
          Z = z / n }

    let heights (model: MotionModel) (q: float list) : float list =
        let frames = MotionModel.frames model q

        [ for side in [ "left"; "right" ] do
              let frame = frames[side + "_gripper"]

              yield
                  model.Surfaces
                  |> List.filter (fun p -> p.Link = side + "_gripper")
                  |> List.collect _.Vertices
                  |> List.map (fun p -> (Geometry.add frame.Position (Geometry.rotate frame.Orientation p)).Z)
                  |> List.min

              for link in [ side + "_e2"; side + "_w0" ] do
                  let envelope = model.Envelope |> List.find (fun p -> p.Link = link)

                  yield
                      envelope.Corners
                      |> List.map (fun p ->
                          (Geometry.add frames[link].Position (Geometry.rotate frames[link].Orientation p)).Z)
                      |> List.min ]

    let private solve
        (model: MotionModel)
        (current: float list)
        (goal: Pose list)
        (preferred: float list)
        (lower: float list)
        (token: CancellationToken)
        =
        let options =
            { Solver.defaults with
                PositionTolerance = 0.0001
                OrientationTolerance = Math.PI / 1800.
                MaxIterations = 100
                MaxStep = 0.08 }

        [ "left", 0, model.Left; "right", 7, model.Right ]
        |> List.fold
            (fun q (side, offset, chain) ->
                let seed = q |> List.skip offset |> List.take 7

                let solveSeed angles =
                    token.ThrowIfCancellationRequested()

                    match NativeIk.solveNear options 0.6 chain goal[offset / 7] angles with
                    | Failed _ -> None
                    | Solved solution ->
                        let candidate = List.take offset q @ solution.Angles @ List.skip (offset + 7) q
                        let hs = heights model candidate |> List.skip (offset / 7 * 3) |> List.take 3
                        let bounds = lower |> List.skip (offset / 7 * 3) |> List.take 3

                        if List.forall2 (fun h b -> h >= b - 0.000001) hs bounds then
                            Some candidate
                        else
                            None

                let primary =
                    solveSeed (preferred |> List.skip offset |> List.take 7)
                    |> Option.orElseWith (fun () -> solveSeed seed)

                match primary with
                | Some candidate -> candidate
                | None ->
                    [ for joint in [ 2; 0; 1; 3 ] do
                          for delta in [ -0.08; 0.08; -0.16; 0.16; -0.30; 0.30; -0.60; 0.60; -0.90; 0.90 ] do
                              yield
                                  seed
                                  |> List.mapi (fun i v ->
                                      let b = model.Limits[offset + i] in
                                      Math.Clamp(v + (if i = joint then delta else 0.), b.Lower, b.Upper)) ]
                    |> List.tryPick solveSeed
                    |> Option.defaultWith (fun () ->
                        invalidOp $"No upward {side} arm solution keeps the elbow and forearm raised"))
            current

    /// Certify the commanded interpolation, including the initial vertical/outward lift.
    let private check certifyIntervals (model: MotionModel) (rows: float list list) liftEnd (token: CancellationToken) =
        if rows.Length < 2 || liftEnd < 0 || liftEnd >= rows.Length then
            invalidArg "rows" "Complete lift-first route and valid phase boundary required"

        let initial = heights model rows.Head

        let lower =
            List.map2 (fun a b -> min a b - 0.000001) initial (heights model (List.last rows))

        let liftedLower =
            List.map2 (fun (i, h) bound -> if i % 3 = 0 then h - 0.000001 else bound) (List.indexed initial) lower

        let inspect bounds q =
            token.ThrowIfCancellationRequested()
            let values = heights model q

            if List.exists2 (fun h limit -> h < limit - 1e-10) values bounds then
                invalidOp "Lift-first route lowers a gripper, elbow or forearm below its protected envelope"

            values

        let rec certify depth bounds a ha b hb =
            // Each vertex has |height''| <= R * (sum |joint delta|)^2.
            // Its deviation below the endpoint chord is therefore at most M/8.
            // Unlike a first-order displacement bound this remains useful on
            // the constant-height portion of the Cartesian transfer.
            let angularTravel = List.map2 (fun x y -> abs (x - y)) a b |> List.sum
            let displacement = model.SurfaceRadius * angularTravel * angularTravel / 8.

            if
                (List.zip3 ha hb bounds
                 |> List.exists (fun (x, y, limit) -> min x y - displacement < limit))
            then
                if depth >= 24 then
                    invalidOp "Cannot certify lift-first interpolation"

                let middle = List.map2 (fun x y -> (x + y) * 0.5) a b
                let hm = inspect bounds middle
                certify (depth + 1) bounds a ha middle hm
                certify (depth + 1) bounds middle hm b hb

        rows
        |> List.pairwise
        |> List.iteri (fun i (a, b) ->
            let bounds = if i < liftEnd then liftedLower else lower
            let ha, hb = inspect bounds a, inspect bounds b

            if certifyIntervals then
                certify 0 bounds a ha b hb)

        if liftEnd > 0 then
            let first, last =
                MotionModel.frames model rows.Head, MotionModel.frames model rows[liftEnd]

            let finish = MotionModel.frames model (List.last rows)

            for side in [ "left"; "right" ] do
                let a, b = first[side + "_gripper"], last[side + "_gripper"]

                let retracting = a.Position.X - finish[side + "_gripper"].Position.X > 0.010

                if retracting && b.Position.Z < a.Position.Z + 0.019 then
                    invalidOp "Each retracting arm must lift at least 19 mm before transfer"

                for q in List.take (liftEnd + 1) rows do
                    let actual = (MotionModel.frames model q)[side + "_gripper"]

                    if abs (actual.Position.X - a.Position.X) > 0.001 then
                        invalidOp "Lift must precede forward/backward hand transfer"

    let checkPath (model: MotionModel) (rows: float list list) (liftEnd: int) (token: CancellationToken) : unit =
        check true model rows liftEnd token

    let checkWaypoints (model: MotionModel) (rows: float list list) (liftEnd: int) (token: CancellationToken) : unit =
        check false model rows liftEnd token

    let private generate
        liftOnly
        retargetLift
        (model: MotionModel)
        (start: float list)
        (finish: float list)
        (height: float)
        (outward: float)
        (token: CancellationToken)
        : float list list =
        if
            not (Double.IsFinite height && Double.IsFinite outward)
            || height < 0.02
            || height > 0.08
            || outward < 0.
            || outward > 0.12
        then
            invalidArg "height" "Lift-first candidates require 20–80 mm lift and at most 120 mm outward travel"

        token.ThrowIfCancellationRequested()
        let first = MotionModel.frames model start
        let last = MotionModel.frames model finish
        let sides = [ "left"; "right" ]
        let initial = heights model start
        let lower = List.map2 min initial (heights model finish)

        let liftLower =
            List.map2 (fun (i, h) bound -> if i % 3 = 0 then h else bound) (List.indexed initial) lower

        let lift =
            sides
            |> List.mapi (fun i side ->
                let p = first[side + "_gripper"] in

                if p.Position.X - last[side + "_gripper"].Position.X <= 0.010 then
                    p
                else
                    { p with
                        Position = Geometry.add p.Position (Geometry.v 0. (if i = 0 then outward else -outward) height) })

        let high =
            List.map2
                (fun (a: Pose) (b: Pose) ->
                    { b with
                        Position =
                            { b.Position with
                                Z = max a.Position.Z b.Position.Z } })
                lift
                (sides |> List.map (fun s -> last[s + "_gripper"]))

        let path = ResizeArray<float list>()
        path.Add start
        let mutable current = start
        let mutable poses = sides |> List.map (fun s -> first[s + "_gripper"])
        let final = sides |> List.map (fun s -> last[s + "_gripper"])

        let phases =
            if liftOnly then
                [ Lift, lift, liftLower ]
            else
                [ Lift, lift, liftLower; Transfer, high, lower; Settle, final, lower ]

        for phase, target, bounds in phases do
            let from = poses
            let fromJoints = current

            for step in 1..8 do
                token.ThrowIfCancellationRequested()
                let t = float step / 8.

                let wanted =
                    List.map3
                        (fun (a: Pose) (b: Pose) (destination: Pose) ->
                            let handOrientation =
                                match phase, retargetLift with
                                | Lift, Some(orientationFraction, _) ->
                                    orientation (t * orientationFraction) a.Orientation destination.Orientation
                                | _ -> orientation t a.Orientation b.Orientation

                            { Position =
                                Geometry.add a.Position (Geometry.scale t (Geometry.subtract b.Position a.Position))
                              Orientation = handOrientation })
                        from
                        target
                        final

                let preferred =
                    match phase, retargetLift with
                    | Lift, Some(_, postureFraction) ->
                        List.map2 (fun a b -> a + t * postureFraction * (b - a)) fromJoints finish
                    | Lift, None -> current
                    | Transfer, _ -> List.map2 (fun a b -> a + t * (b - a)) fromJoints finish
                    | Settle, _ -> finish

                try
                    current <- solve model current wanted preferred bounds token
                with error ->
                    invalidOp $"Phase {phase}, step {step}: {error.Message}"

                path.Add current

            poses <- target

        if not liftOnly then
            path.Add finish

        List.ofSeq path

    let points model start finish height outward token =
        generate false None model start finish height outward token

    let liftPoints model start finish height outward token =
        generate true None model start finish height outward token

    let retargetedLiftPoints model start finish height outward orientationFraction token =
        // Seed IK toward the destination elbow posture while holding each hand's
        // forward position. The destination itself stays fixed.
        generate true (Some(orientationFraction, 0.4)) model start finish height outward token
