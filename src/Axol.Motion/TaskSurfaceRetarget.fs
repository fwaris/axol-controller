namespace Axol.Motion

open System
open System.Threading
open FsIK
open MathNet.Numerics.LinearAlgebra

/// Cartesian task retargeting; this module has no transport or movement authority.
module TaskSurfaceRetarget =
    let policy = "cartesian_table_retarget_v2"
    let maximumLift = 0.200

    /// Numerical reserve is separate from the unchanged 10 mm scene margin.
    let reserve = 0.002

    type Repaired =
        { Rows: float list list
          AcceptedSteps: int
          ApproachScale: float option
          ApproachLifts: float list option
          LimitedBy: string option }

    let private arms row =
        List.take 7 row @ (row |> List.skip 8 |> List.take 7)

    let private native (q: float list) (jaws: float list) =
        List.take 7 q @ [ jaws[0] ] @ List.skip 7 q @ [ jaws[1] ]

    let private mixPose fraction (a: Pose) (b: Pose) : Pose =
        let qa, qb = a.Orientation, b.Orientation

        let sign =
            if qa.W * qb.W + qa.X * qb.X + qa.Y * qb.Y + qa.Z * qb.Z < 0. then
                -1.
            else
                1.

        let mix x y =
            (1. - fraction) * x + fraction * sign * y

        let w, x, y, z = mix qa.W qb.W, mix qa.X qb.X, mix qa.Y qb.Y, mix qa.Z qb.Z
        let norm = sqrt (w * w + x * x + y * y + z * z)

        { Position = Geometry.add a.Position (Geometry.scale fraction (Geometry.subtract b.Position a.Position))
          Orientation =
            { W = w / norm
              X = x / norm
              Y = y / norm
              Z = z / norm } }

    let private gripperLow (model: MotionModel) side (pose: Pose) =
        model.Surfaces
        |> List.filter (fun part -> part.Link = side + "_gripper")
        |> List.collect _.Vertices
        |> List.map (fun p -> (Geometry.add pose.Position (Geometry.rotate pose.Orientation p)).Z)
        |> List.min

    let private options =
        { Solver.defaults with
            MaxIterations = 120
            PositionTolerance = 0.0001
            OrientationTolerance = Math.PI / 1800. }

    /// Advance along the wrist Jacobian's one-dimensional null space, restoring
    /// the wrist with the library solver after every bounded numerical step.
    let private raiseElbow (model: MotionModel) side offset chain target desired seed (token: CancellationToken) =
        let height arm =
            let q = List.replicate offset 0. @ arm @ List.replicate (7 - offset) 0.
            SurfaceClearance.elbowHeight model (MotionModel.frames model q) side

        let rec improve count angles =
            token.ThrowIfCancellationRequested()
            let h = height angles

            if h >= desired || count >= 80 then
                angles
            else
                let pose = Geometry.forward chain angles

                let columns =
                    [ for joint in 0..6 ->
                          let changed =
                              angles |> List.mapi (fun i q -> q + (if i = joint then 0.00001 else 0.))

                          let other = Geometry.forward chain changed
                          let dp = Geometry.subtract other.Position pose.Position
                          let qr = Geometry.multiply (Geometry.conjugate pose.Orientation) other.Orientation
                          let sign = if qr.W < 0. then -1. else 1.

                          [ dp.X; dp.Y; dp.Z; 0.5 * sign * qr.X; 0.5 * sign * qr.Y; 0.5 * sign * qr.Z ]
                          |> List.map (fun value -> value / 0.00001) ]

                let jacobian = Matrix<float>.Build.Dense(6, 7, fun row col -> columns[col][row])
                let direction = jacobian.Svd(true).VT.Row(6).ToArray() |> Array.toList
                let probe = List.map2 (fun q d -> q + 0.0001 * d) angles direction
                let sign = if height probe > h then 1. else -1.

                let next =
                    [ 0.10; 0.05; 0.02 ]
                    |> List.tryPick (fun step ->
                        let proposed =
                            List.mapi2
                                (fun i q d ->
                                    let limit = model.Limits[offset + i]
                                    Math.Clamp(q + sign * step * d, limit.Lower, limit.Upper))
                                angles
                                direction

                        match Solver.solveNear options 0.15 chain target proposed with
                        | Solved solution when height solution.Angles > h + 0.000001 -> Some solution.Angles
                        | _ -> None)

                match next with
                | Some q -> improve (count + 1) q
                | None -> angles

        improve 0 seed

    type private Target =
        { Side: string
          Offset: int
          Pose: Pose
          Lift: float }

    type private Failure =
        | HandLift of side: string * required: float
        | HandReach of side: string
        | ElbowPosture of side: string * bestHeight: float
        | Geometry of string

    let private describe floor =
        function
        | HandLift(side, required) ->
            $"{side} hand needs {required * 1000.:F1} mm upward retargeting; maximum {maximumLift * 1000.:F0} mm"
        | HandReach side -> $"{side} corrected hand pose is unreachable within native joint limits"
        | ElbowPosture(side, best) ->
            $"No {side} elbow configuration preserves the corrected hand target; best elbow surface {best:F4} m, target {floor + reserve:F4} m"
        | Geometry reason -> reason

    let repair (model: MotionModel) (start: float list) (rows: float list list) (token: CancellationToken) : Repaired =
        let floor =
            SurfaceClearance.minimum model
            |> Option.defaultWith (fun () -> invalidOp "Cartesian table retargeting requires a bound tabletop")

        let initial = arms start
        SurfaceClearance.checkPose model initial
        let initialFrames = MotionModel.frames model initial
        let began = Diagnostics.Stopwatch.StartNew()
        let geometryModel = { model with MinimumTipHeight = None }

        let checkpoint () = token.ThrowIfCancellationRequested()
        let exhausted () = began.Elapsed.TotalSeconds >= 4.

        let inject full offset arm =
            List.take offset full @ arm @ List.skip (offset + 7) full

        // First project the Cartesian hand pose, before choosing elbow angles.
        // A partial approach projects the blended pose itself, rather than rejecting
        // it because an unexecuted full destination would need a larger correction.
        let targets raw fraction =
            let rawFrames = MotionModel.frames model (arms raw)

            [ "left", 0; "right", 7 ]
            |> List.map (fun (side, offset) ->
                let origin = rawFrames[side + "_gripper"]

                let requested =
                    if fraction = 1. then
                        origin
                    else
                        mixPose fraction initialFrames[side + "_gripper"] origin

                let lift = max 0. (floor + reserve - gripperLow model side requested)

                { Side = side
                  Offset = offset
                  Pose =
                    { requested with
                        Position = Geometry.add requested.Position (Geometry.v 0. 0. lift) }
                  Lift = lift })

        // Then use the arm's redundancy to clear its elbow without moving that hand.
        // Search native robot joint branches; no human-anatomy angle restrictions.
        let solveSide current raw target =
            checkpoint ()
            let side, offset = target.Side, target.Offset
            let chain = if offset = 0 then model.Left else model.Right
            let high = current |> List.skip offset |> List.take 7
            let predicted = arms raw |> List.skip offset |> List.take 7

            let perturb joint angle seed =
                seed
                |> List.mapi (fun i q ->
                    let limit = model.Limits[offset + i]
                    Math.Clamp((if i = joint then angle else q), limit.Lower, limit.Upper))

            let seeds =
                seq {
                    yield high
                    yield predicted

                    for joint in [ 0; 1; 2; 4; 5 ] do
                        for delta in [ -0.6; 0.6 ] do
                            yield perturb joint (high[joint] + delta) high

                    for plane in [ -2.8; -2.; -1.2; 0.; 1.2; 2.; 2.8 ] do
                        for roll in [ -1.4; 0.; 1.4 ] do
                            yield high |> perturb 2 plane |> perturb 6 roll
                }

            let mutable bestHeight = Double.NegativeInfinity

            let solved =
                seeds
                |> Seq.takeWhile (fun _ -> not (exhausted ()))
                |> Seq.tryPick (fun seed ->
                    checkpoint ()

                    match Solver.solve options chain target.Pose seed with
                    | Failed _ -> None
                    | Solved solution ->
                        let arm =
                            raiseElbow model side offset chain target.Pose (floor + reserve) solution.Angles token

                        let q = inject current offset arm
                        let frames = MotionModel.frames model q
                        let hand = frames[side + "_gripper"]
                        let dp = Geometry.subtract hand.Position target.Pose.Position

                        let rotation =
                            Geometry.multiply (Geometry.conjugate target.Pose.Orientation) hand.Orientation

                        let elbow = SurfaceClearance.elbowHeight model frames side
                        bestHeight <- max bestHeight elbow

                        if
                            Geometry.norm dp > 0.001
                            || 2. * acos (min 1. (abs rotation.W)) > Math.PI / 180.
                            || elbow < floor + reserve - 1e-9
                            || gripperLow model side hand < floor + reserve - 0.0002
                        then
                            None
                        else
                            Some q)

            solved
            |> Option.map Ok
            |> Option.defaultWith (fun () ->
                Error(
                    if Double.IsFinite bestHeight then
                        ElbowPosture(side, bestHeight)
                    else
                        HandReach side
                ))

        let solveTargets anchor raw targets =
            match targets |> List.tryFind (fun target -> target.Lift > maximumLift + 1e-9) with
            | Some target -> Error(HandLift(target.Side, target.Lift))
            | None ->
                targets
                |> List.fold (fun result target -> result |> Result.bind (fun q -> solveSide q raw target)) (Ok anchor)
                |> Result.bind (fun q ->
                    try
                        MotionGeometry.check geometryModel q None None None |> ignore
                        Ok q
                    with MotionGeometryRejected _ as error ->
                        Error(Geometry(MotionGeometry.errorText error)))

        let solveRow anchor raw fraction =
            let requested = targets raw fraction
            let rawFrames = MotionModel.frames model (arms raw)

            let unchanged =
                fraction = 1.
                && requested
                   |> List.forall (fun target ->
                       target.Lift = 0.
                       && SurfaceClearance.elbowHeight model rawFrames target.Side >= floor + reserve)
            // Preserve a safe prediction exactly. Elbow correction may change joint
            // configuration, not inflate an already-correct hand height.
            if unchanged then
                Ok(arms raw, [ 0.; 0. ])
            else
                solveTargets anchor raw requested
                |> Result.map (fun q -> q, requested |> List.map _.Lift)

        let prefix reason (accepted: float list list) (remaining: float list list) =
            { Rows = List.rev accepted @ List.replicate remaining.Length (List.head accepted)
              AcceptedSteps = accepted.Length
              ApproachScale = None
              ApproachLifts = None
              LimitedBy = Some reason }

        let rec collect anchor accepted remaining =
            checkpoint ()

            match remaining with
            | [] ->
                { Rows = List.rev accepted
                  AcceptedSteps = rows.Length
                  ApproachScale = None
                  ApproachLifts = None
                  LimitedBy = None }
            | _ when exhausted () && not accepted.IsEmpty ->
                prefix "Cartesian retargeting reached its four-second budget" accepted remaining
            | raw :: tail ->
                match solveRow anchor raw 1. with
                | Ok(q, _) -> collect q (native q [ raw[7]; raw[15] ] :: accepted) tail
                | Error failure ->
                    match accepted with
                    | _ :: _ -> prefix (describe floor failure) accepted remaining
                    | [] ->
                        [ 0.75; 0.5; 0.25; 0.125; 0.0625 ]
                        |> List.tryPick (fun fraction ->
                            match solveRow initial raw fraction with
                            | Error _ -> None
                            | Ok(q, lifts) ->
                                let moved = List.map2 (fun a b -> abs (a - b)) initial q |> List.max

                                if moved < Math.PI / 360. then
                                    None
                                else
                                    try
                                        SurfaceClearance.checkPath model [ initial; q ] token

                                        Some
                                            { Rows = List.replicate rows.Length (native q [ start[7]; start[15] ])
                                              AcceptedSteps = 1
                                              ApproachScale = Some fraction
                                              ApproachLifts = Some lifts
                                              LimitedBy = Some(describe floor failure) }
                                    with
                                    | SurfaceRejected _
                                    | :? InvalidOperationException -> None)
                        |> Option.defaultWith (fun () ->
                            invalidOp ("Cartesian table retargeting failed: " + describe floor failure))

        collect initial [] rows
