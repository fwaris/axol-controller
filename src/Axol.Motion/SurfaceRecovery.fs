namespace Axol.Motion

open System
open System.Threading
open FsIK

type SurfaceEscape =
    | MarginRecovery
    | TableRetraction

/// Bounded non-lowering entry for explicitly requested pose moves.
/// Ordinary task and manual trajectories retain the full starting margin.
module SurfaceRecovery =
    let policy = "upward_margin_v1"
    let entryMargin = 0.002
    let maximumLift = 0.012
    let retractionPolicy = "lift_first_v1"

    let private entryForMode =
        function
        | MarginRecovery -> entryMargin
        | TableRetraction -> -0.005

    let private liftForMode =
        function
        | MarginRecovery -> maximumLift
        | TableRetraction -> 0.030

    let private sides = [ "left", 0; "right", 7 ]

    let heights (model: MotionModel) q =
        let frames = MotionModel.frames model q

        sides
        |> List.map (fun (side, _) ->
            let frame = frames[side + "_gripper"]

            model.Surfaces
            |> List.filter (fun p -> p.Link = side + "_gripper")
            |> List.collect _.Vertices
            |> List.map (fun p -> (Geometry.add frame.Position (Geometry.rotate frame.Orientation p)).Z)
            |> List.min)

    let entryFor mode (model: MotionModel) q =
        let table =
            model.MinimumTipHeight
            |> Option.defaultWith (fun () -> invalidOp "Enable scene height clearance before recovery")

        SurfaceClearance.checkElbows model (MotionModel.frames model q)
        let lows = heights model q

        if List.min lows < table + entryForMode mode then
            let index, lowest = lows |> List.indexed |> List.minBy snd
            let side = fst sides[index]
            let limit = table + entryForMode mode

            invalidOp (
                sprintf
                    "Recovery blocked: %s gripper %.4f m < starting limit %.4f m; local supervised recovery required"
                    side
                    lowest
                    limit
            )

        if lows |> List.forall (fun h -> h >= table + SurfacePolicy.Margin) then
            invalidOp "Gripper surfaces already clear the margin; choose the requested pose"

        lows |> List.map (fun h -> h < table + SurfacePolicy.Margin)

    let entry model q = entryFor MarginRecovery model q

    let targetFor mode (model: MotionModel) start (token: CancellationToken) =
        let affected = entryFor mode model start
        let initial = heights model start
        let floor = model.MinimumTipHeight.Value + SurfacePolicy.Margin

        let options =
            { Solver.defaults with
                PositionTolerance = 0.0001
                OrientationTolerance = Math.PI / 1800.
                MaxIterations = 300 }

        List.zip sides affected
        |> List.fold
            (fun q ((side, offset), lift) ->
                token.ThrowIfCancellationRequested()

                if not lift then
                    q
                else
                    let pose = (MotionModel.frames model q)[side + "_gripper"]

                    let goal =
                        { pose with
                            Position =
                                Geometry.add
                                    pose.Position
                                    (Geometry.v
                                        0.
                                        0.
                                        (match mode with
                                         | MarginRecovery -> 0.0101
                                         | TableRetraction -> max 0.0101 (floor + 0.0051 - initial[offset / 7]))) }

                    let chain = if offset = 0 then model.Left else model.Right

                    match NativeIk.solveNear options 0.5 chain goal (q |> List.skip offset |> List.take 7) with
                    | Failed _ -> invalidOp "No bounded upward recovery found"
                    | Solved result ->
                        if offset = 0 then
                            result.Angles @ List.skip 7 q
                        else
                            List.take 7 q @ result.Angles)
            start

    let target model start token =
        targetFor MarginRecovery model start token

    /// Check every pose and certify the interpolation against the starting envelope.
    /// The 1 micrometre numerical allowance is not a configurable safety margin.
    let checkPathFor mode (model: MotionModel) (rows: float list list) (token: CancellationToken) =
        if rows.Length < 2 || rows.Length > 1201 then
            invalidArg "rows" "Recovery must contain a complete route of at most 10 seconds"

        SurfaceClearance.checkElbowPath model rows token
        let start = rows.Head
        let affected = entryFor mode model start
        let first = MotionModel.frames model start
        let initial = heights model start
        let floor = model.MinimumTipHeight.Value + SurfacePolicy.Margin

        let lower =
            List.map2 (fun h lift -> if lift then h - 0.000001 else floor) initial affected

        let inspect q =
            token.ThrowIfCancellationRequested()
            let frames = MotionModel.frames model q

            for (side, offset), lift in List.zip sides affected do
                let a, b = first[side + "_gripper"], frames[side + "_gripper"]

                if
                    not lift
                    && List.take 7 (List.skip offset q) <> List.take 7 (List.skip offset start)
                then
                    invalidOp "Recovery changed an already-clear arm"

                let delta = Geometry.subtract b.Position a.Position
                let relative = Geometry.multiply (Geometry.conjugate a.Orientation) b.Orientation

                if
                    sqrt (delta.X * delta.X + delta.Y * delta.Y) > 0.001
                    || delta.Z < -0.000001
                    || delta.Z > liftForMode mode
                    || 2. * acos (min 1. (abs relative.W)) > Math.PI / 180.
                then
                    invalidOp "Recovery must remain vertical within 1 mm, 1 degree and its bounded lift"

            let lows = heights model q

            if List.exists2 (fun h bound -> h < bound - 1e-10) lows lower then
                invalidOp "Recovery lowers a gripper below its starting envelope"

            lows

        let rec interval depth a ha b hb =
            let displacement =
                model.SurfaceRadius * (List.map2 (fun x y -> abs (x - y)) a b |> List.sum) * 0.5

            if
                List.zip3 ha hb lower
                |> List.exists (fun (x, y, bound) -> min x y - displacement < bound)
            then
                if depth >= 16 then
                    invalidOp "Cannot certify upward recovery interpolation"

                let middle = List.map2 (fun x y -> (x + y) * 0.5) a b
                let hm = inspect middle
                interval (depth + 1) a ha middle hm
                interval (depth + 1) middle hm b hb

        rows.Tail
        |> List.fold
            (fun (a, ha) b ->
                let hb = inspect b

                if List.exists2 (fun x y -> y < x - 0.000001) ha hb then
                    invalidOp "Recovery must rise monotonically"

                interval 0 a ha b hb
                b, hb)
            (start, inspect start)
        |> ignore

        let last = MotionModel.frames model (List.last rows)

        for (side, _), lift in List.zip sides affected do
            let delta =
                Geometry.subtract last[side + "_gripper"].Position first[side + "_gripper"].Position

            if lift && delta.Z < 0.008 then
                invalidOp "Recovery did not provide the required upward lift"

        if heights model (List.last rows) |> List.exists (fun h -> h < floor + 0.001) then
            invalidOp "Recovery destination does not clear the normal margin"


    let checkPath model rows token =
        checkPathFor MarginRecovery model rows token
