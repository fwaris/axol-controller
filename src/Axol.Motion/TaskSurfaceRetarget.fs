namespace Axol.Motion

open System
open System.Threading
open FsIK
open MathNet.Numerics.LinearAlgebra

/// Cartesian task retargeting; this module has no transport or movement authority.
module TaskSurfaceRetarget =
    let policy = "cartesian_table_retarget_v6"
    let maximumLift = 0.200

    /// Shared Cartesian IK allowance; execution and observation deadlines are separate.
    let ikBudgetSeconds = 10.

    /// Keep tracking room through the complete retimed path, not only its targets.
    let pathReserve = 0.005

    /// Another 2 mm lets IK/smoothing approach the retained path reserve.
    /// Neither reserve changes the scene's 10 mm live guard or the 200 mm lift cap.
    let reserve = pathReserve + 0.002

    type Repaired =
        { Rows: float list list
          HandLifts: float list list
          AcceptedSteps: int
          ApproachScale: float option
          ApproachLifts: float list option
          LimitedBy: string option }

    let private arms row =
        List.take 7 row @ (row |> List.skip 8 |> List.take 7)

    let private native (q: float list) (jaws: float list) =
        List.take 7 q @ [ jaws[0] ] @ List.skip 7 q @ [ jaws[1] ]

    let internal mixPose fraction (a: Pose) (b: Pose) : Pose =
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

    /// Find a nearby corrected wrist pose while keeping the limiting link above
    /// the planning floor. XY and orientation are checked again after native IK.
    let fitClearWrist
        (model: MotionModel)
        side
        offset
        chain
        (start: float list)
        (goal: Pose)
        floor
        (token: CancellationToken)
        =
        let initial = start[offset .. offset + 6] |> List.toArray

        let evaluate (q: float[]) =
            let arm = Array.toList q
            let both = if offset = 0 then arm @ start[7..] else start[..6] @ arm
            let frames = MotionModel.frames model both
            let _, low = SurfaceClearance.armLowest model frames side

            let gap =
                model.RepairGap
                |> Option.map (fun measure -> measure side frames)
                |> Option.defaultValue 1.

            let pose = Geometry.forward chain arm
            let dp = Geometry.subtract pose.Position goal.Position
            let dr = Geometry.rotationError goal.Orientation pose.Orientation
            // Soft costs within the permitted upward lift and small orientation
            // adjustment leave redundancy available for clearing the elbow.
            let wz = if dp.Z > 0. then 0.01 else 1.
            let wr = 0.25 * max 0.005 (1. - 0.080 / max 1e-10 (Geometry.norm dr))

            let residual =
                Vector<float>.Build.DenseOfArray
                    [| dp.X
                       dp.Y
                       wz * dp.Z
                       wr * dr.X
                       wr * dr.Y
                       wr * dr.Z
                       3. * min 0. (low - floor - 0.002)
                       3. * min 0. (gap - 0.002) |]

            residual, pose, dp, Geometry.norm dr, min (low - floor) gap

        let rec refine remaining q =
            token.ThrowIfCancellationRequested()
            let residual, pose, dp, rotation, clearanceReserve = evaluate q

            if
                sqrt (dp.X * dp.X + dp.Y * dp.Y) <= 0.0008
                && dp.Z >= -0.0002
                && dp.Z <= maximumLift - 0.0002
                && rotation <= 0.084
                && clearanceReserve >= 0.0002
            then
                match NativeIk.solveNear options 0.15 chain pose (Array.toList q) with
                | Solved solution -> Some solution.Angles
                | Failed _ -> None
            elif remaining = 0 then
                None
            else
                let jacobian = Matrix<float>.Build.Dense(residual.Count, 7)

                for i in 0..6 do
                    let probe = Array.copy q
                    probe[i] <- probe[i] + 0.00001
                    let sample, _, _, _, _ = evaluate probe
                    jacobian.SetColumn(i, (sample - residual) / 0.00001)

                let normal =
                    jacobian.TransposeThisAndMultiply(jacobian)
                    + 0.00001 * Matrix<float>.Build.DenseIdentity(7)

                let delta = normal.Cholesky().Solve(-jacobian.TransposeThisAndMultiply(residual))
                let scale = min 1. (0.15 / max 1e-12 (delta.InfinityNorm()))

                [ 1.; 0.5; 0.25; 0.125; 0.0625 ]
                |> List.tryPick (fun k ->
                    let candidate =
                        Array.mapi
                            (fun i x ->
                                let limit = model.Limits[offset + i] in
                                Math.Clamp(x + k * scale * delta[i], limit.Lower, limit.Upper))
                            q

                    let sample, _, _, _, _ = evaluate candidate

                    if sample.L2Norm() < residual.L2Norm() - 1e-10 then
                        Some candidate
                    else
                        None)
                |> Option.bind (refine (remaining - 1))

        refine 80 initial

    /// Advance along the wrist Jacobian's one-dimensional null space, restoring
    /// the wrist with the library solver after every bounded numerical step.
    let private raiseElbow
        (model: MotionModel)
        side
        offset
        chain
        target
        desired
        routeMargin
        seed
        expired
        (token: CancellationToken)
        =
        let height arm =
            let q = List.replicate offset 0. @ arm @ List.replicate (7 - offset) 0.
            SurfaceClearance.elbowHeight model (MotionModel.frames model q) side

        let rec improve count angles =
            token.ThrowIfCancellationRequested()
            // Reach endpoint clearance before spending the remaining budget
            // improving the approach while preserving the same wrist pose.
            let endpointLow = height angles < desired

            let score arm =
                let endpoint = height arm - desired

                if endpointLow then
                    endpoint
                else
                    min endpoint (routeMargin arm)

            let merit = score angles

            if (not endpointLow && merit >= -1e-9) || count >= 80 || expired () then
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
                let sign = if score probe > merit then 1. else -1.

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

                        match NativeIk.solveNear options 0.15 chain target proposed with
                        | Solved solution when score solution.Angles > merit + 0.000001 -> Some solution.Angles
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
        | SearchBudget of string

    let private describe floor =
        function
        | HandLift(side, required) ->
            $"{side} hand needs {required * 1000.:F1} mm upward retargeting; maximum {maximumLift * 1000.:F0} mm"
        | HandReach side -> $"{side} corrected hand pose is unreachable within native joint limits"
        | ElbowPosture(side, best) ->
            $"No clear {side} hand/elbow approach found within the bounded search; best endpoint elbow surface {best:F4} m, endpoint target {floor + reserve:F4} m"
        | Geometry reason -> reason
        | SearchBudget reason -> "Cartesian search budget exhausted: " + reason

    let private repairCore
        allowEntry
        shortCycle
        searchSeconds
        (model: MotionModel)
        (start: float list)
        (rows: float list list)
        (token: CancellationToken)
        : Repaired =
        let floor =
            SurfaceClearance.minimum model
            |> Option.defaultWith (fun () -> invalidOp "Cartesian table retargeting requires a bound tabletop")

        let initial = arms start
        SurfaceClearance.checkPose model initial
        let initialFrames = MotionModel.frames model initial
        let began = Diagnostics.Stopwatch.StartNew()
        let geometryModel = { model with MinimumTipHeight = None }

        let checkApproach path =
            if allowEntry then
                SurfaceClearance.checkReserveEntryPath pathReserve false model path token
            else
                SurfaceClearance.checkPathWithReserve pathReserve model path token

        let checkpoint () = token.ThrowIfCancellationRequested()

        let exhausted () =
            began.Elapsed.TotalSeconds >= searchSeconds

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

        // Search increasing hand heights and elbow redundancy together. A failed
        // fixed wrist target cannot consume the time reserved for later heights.
        let solveSide deadline current raw target =
            checkpoint ()
            let side, offset = target.Side, target.Offset
            let chain = if offset = 0 then model.Left else model.Right
            let high = current |> List.skip offset |> List.take 7
            let predicted = arms raw |> List.skip offset |> List.take 7
            let expired () = began.Elapsed.TotalSeconds >= deadline
            let mutable bestHeight = Double.NegativeInfinity
            let mutable hitBudget = false
            let mutable warm = high

            let perturb joint angle seed =
                seed
                |> List.mapi (fun i q ->
                    let limit = model.Limits[offset + i]
                    Math.Clamp((if i = joint then angle else q), limit.Lower, limit.Upper))

            let seeds () =
                seq {
                    yield warm
                    yield high
                    yield predicted

                    for joint in [ 0; 1; 2; 4; 5 ] do
                        for delta in [ -0.6; 0.6 ] do
                            yield perturb joint (high[joint] + delta) high

                    for plane in [ -2.8; -2.; -1.2; 0.; 1.2; 2.; 2.8 ] do
                        for roll in [ -1.4; 0.; 1.4 ] do
                            yield high |> perturb 2 plane |> perturb 6 roll
                }

            let lifts =
                [ yield target.Lift
                  for extra in 1 .. int (ceil ((maximumLift - target.Lift) / 0.010)) do
                      yield min maximumLift (target.Lift + float extra * 0.010) ]
                |> List.distinct

            let routeMargin arm =
                let target = inject current offset arm

                let lower =
                    SurfaceClearance.partHeights model current
                    |> List.map (fun h ->
                        if allowEntry then
                            min h (floor + pathReserve)
                        else
                            floor + pathReserve)

                [ 1..16 ]
                |> List.map (fun step ->
                    checkpoint ()
                    let fraction = float step / 16.
                    let q = List.map2 (fun a b -> a + fraction * (b - a)) current target

                    List.map2 (-) (SurfaceClearance.partHeights model q) lower |> List.min)
                |> List.min

            let attempt lift seconds =
                let stop = min deadline (began.Elapsed.TotalSeconds + seconds)
                let doneHere () = began.Elapsed.TotalSeconds >= stop

                let pose =
                    { target.Pose with
                        Position = Geometry.add target.Pose.Position (Geometry.v 0. 0. (lift - target.Lift)) }

                let solved =
                    seeds ()
                    |> Seq.distinct
                    |> Seq.takeWhile (fun _ -> not (doneHere ()))
                    |> Seq.tryPick (fun seed ->
                        checkpoint ()

                        // Prefer a nearby redundant posture before allowing a
                        // distant branch. A small tool advance must not require
                        // restarting a large elbow/wrist rearrangement each cycle.
                        // The same endpoint and complete approach checks follow.
                        let solution =
                            match NativeIk.solveNear options 0.15 chain pose seed with
                            | Solved solution -> Solved solution
                            | Failed _ -> NativeIk.solve options chain pose seed

                        match solution with
                        | Failed _ -> None
                        | Solved solution ->
                            let arm =
                                raiseElbow
                                    model
                                    side
                                    offset
                                    chain
                                    pose
                                    (floor + reserve)
                                    routeMargin
                                    solution.Angles
                                    doneHere
                                    token

                            let q = inject current offset arm
                            let frames = MotionModel.frames model q
                            let hand = frames[side + "_gripper"]
                            let dp = Geometry.subtract hand.Position pose.Position

                            let rotation =
                                Geometry.multiply (Geometry.conjugate pose.Orientation) hand.Orientation

                            let elbow = SurfaceClearance.elbowHeight model frames side

                            if elbow > bestHeight then
                                bestHeight <- elbow
                                warm <- arm

                            let actualLift = hand.Position.Z - target.Pose.Position.Z + target.Lift

                            if
                                actualLift < -1e-9
                                || actualLift > maximumLift + 1e-9
                                || Geometry.norm dp > 0.001
                                || 2. * acos (min 1. (abs rotation.W)) > Math.PI / 180.
                                || elbow < floor + reserve - 1e-9
                                || gripperLow model side hand < floor + reserve - 0.0002
                                || routeMargin arm < -1e-9
                            then
                                None
                            else
                                // A high endpoint can still take the elbow down on the
                                // way there. Reject that IK branch during the search,
                                // while alternatives and extra wrist lift remain available.
                                try
                                    checkApproach [ current; q ]
                                    Some(q, lift)
                                with
                                | SurfaceRejected _
                                | SurfaceReserveRejected _
                                | :? InvalidOperationException -> None)

                if solved.IsNone && doneHere () then
                    hitBudget <- true

                solved

            let rec search (previous: float option) remaining =
                match remaining with
                | [] -> None
                | _ when expired () -> None
                | lift :: tail ->
                    let available = deadline - began.Elapsed.TotalSeconds

                    let slice =
                        if previous.IsNone then
                            min 0.20 (available * 0.3)
                        else
                            available / float (tail.Length + 1)

                    match attempt lift slice with
                    | None -> search (Some lift) tail
                    | Some found ->
                        // Refine the first successful 10 mm interval to 2 mm.
                        // Retain the validated candidate if refinement runs out.
                        match previous with
                        | None -> Some found
                        | Some lower ->
                            [ for step in 1..4 -> lower + float step * 0.002 ]
                            |> List.filter (fun value -> value < lift)
                            |> List.tryPick (fun value -> if expired () then None else attempt value 0.04)
                            |> Option.orElse (Some found)

            match search None lifts with
            | Some result -> Ok result
            | None ->
                let failure =
                    if Double.IsFinite bestHeight then
                        ElbowPosture(side, bestHeight)
                    else
                        HandReach side

                Error(
                    if expired () || hitBudget then
                        SearchBudget(describe floor failure)
                    else
                        failure
                )

        let solveTargets deadline anchor raw targets =
            match targets |> List.tryFind (fun target -> target.Lift > maximumLift + 1e-9) with
            | Some target -> Error(HandLift(target.Side, target.Lift))
            | None ->
                targets
                |> List.indexed
                |> List.fold
                    (fun result (index, target) ->
                        result
                        |> Result.bind (fun (q, lifts) ->
                            let remaining = deadline - began.Elapsed.TotalSeconds

                            let sideDeadline =
                                if index = 0 then
                                    began.Elapsed.TotalSeconds + remaining * 0.5
                                else
                                    deadline

                            solveSide sideDeadline q raw target
                            |> Result.map (fun (q, lift) -> q, lifts @ [ lift ])))
                    (Ok(anchor, []))
                |> Result.bind (fun (q, lifts) ->
                    try
                        MotionGeometry.check geometryModel q None None None |> ignore
                        Ok(q, lifts)
                    with MotionGeometryRejected _ as error ->
                        Error(Geometry(MotionGeometry.errorText error)))

        let solveRow deadline anchor raw fraction =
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
            let clearApproach =
                if not unchanged then
                    false
                else
                    try
                        checkApproach [ anchor; arms raw ]
                        true
                    with
                    | SurfaceRejected _
                    | SurfaceReserveRejected _
                    | :? InvalidOperationException -> false

            if clearApproach then
                Ok(arms raw, [ 0.; 0. ])
            else
                solveTargets deadline anchor raw requested

        let prefix reason (accepted: float list list) lifts (remaining: float list list) =
            { Rows = List.rev accepted @ List.replicate remaining.Length (List.head accepted)
              HandLifts = List.rev lifts @ List.replicate remaining.Length (List.head lifts)
              AcceptedSteps = accepted.Length
              ApproachScale = None
              ApproachLifts = None
              LimitedBy = Some reason }

        let rec collect anchor accepted lifts remaining =
            checkpoint ()

            match remaining with
            | [] ->
                { Rows = List.rev accepted
                  HandLifts = List.rev lifts
                  AcceptedSteps = rows.Length
                  ApproachScale = None
                  ApproachLifts = None
                  LimitedBy = None }
            | _ when exhausted () && not accepted.IsEmpty ->
                prefix $"Cartesian search budget exhausted after {searchSeconds:F1} seconds" accepted lifts remaining
            | raw :: tail ->
                // Reserve time for partial approaches when the first row fails.
                let deadline =
                    if accepted.IsEmpty then
                        min searchSeconds (max 1.8 (began.Elapsed.TotalSeconds + 0.9))
                    else
                        searchSeconds

                let solved =
                    if not accepted.IsEmpty && raw = rows[accepted.Length - 1] then
                        Ok(arms accepted.Head, lifts.Head)
                    else
                        solveRow deadline anchor raw 1.

                match solved with
                | Ok(q, handLifts) -> collect q (native q [ raw[7]; raw[15] ] :: accepted) (handLifts :: lifts) tail
                | Error failure ->
                    match accepted with
                    | _ :: _ -> prefix (describe floor failure) accepted lifts remaining
                    | [] ->
                        let nearBoundary =
                            snd (SurfaceClearance.lowest model initialFrames) < floor + reserve

                        let fractions =
                            if nearBoundary then
                                [ 0.03125; 0.75; 0.5; 0.25; 0.125; 0.0625; 0.015625 ]
                            else
                                [ 0.75; 0.5; 0.25; 0.125; 0.0625; 0.03125; 0.015625 ]

                        fractions
                        |> List.indexed
                        // Retain a feasible seed, then spend the remaining bounded budget
                        // on larger advances. A tiny near-floor success is not a reason
                        // to restart another tiny approach on the next prediction.
                        |> List.fold
                            (fun best (index, fraction) ->
                                if best |> Option.exists (fun found -> found.ApproachScale.Value >= fraction) then
                                    best
                                else
                                    let remaining = max 0. (searchSeconds - began.Elapsed.TotalSeconds)

                                    let slice =
                                        if nearBoundary && index = 0 then
                                            remaining * 0.35
                                        else
                                            remaining / float (fractions.Length - index)

                                    let deadline = began.Elapsed.TotalSeconds + slice

                                    match solveRow deadline initial raw fraction with
                                    | Error _ -> best
                                    | Ok(q, lifts) ->
                                        let moved = List.map2 (fun a b -> abs (a - b)) initial q |> List.max

                                        if moved < Math.PI / 360. then
                                            best
                                        else
                                            try
                                                checkApproach [ initial; q ]

                                                Some
                                                    { Rows =
                                                        List.replicate rows.Length (native q [ start[7]; start[15] ])
                                                      HandLifts = List.replicate rows.Length lifts
                                                      AcceptedSteps = 1
                                                      ApproachScale = Some fraction
                                                      ApproachLifts = Some lifts
                                                      LimitedBy = Some(describe floor failure) }
                                            with
                                            | SurfaceRejected _
                                            | SurfaceReserveRejected _
                                            | :? InvalidOperationException -> best)
                            None
                        |> Option.defaultWith (fun () ->
                            invalidOp ("Cartesian table retargeting failed: " + describe floor failure))

        // Search in the joint box that can finish inside a stopped short cycle.
        // A far IK branch can otherwise consume the cycle rearranging the elbow
        // while the hand remains almost stationary. The final trajectory still
        // passes the unchanged dynamics, swept geometry and stopping checks.
        // Reserve-entry recovery keeps its original small IK box. Ordinary
        // cycles may use farther targets; the retimed path independently checks
        // cumulative travel, speed, acceleration, geometry and the full stop.
        let approachTravel = if allowEntry then 0.009 else 0.029
        let approachJointChange = if allowEntry then 0.07 else 0.30

        let nearbyApproach deadline fraction =
            let goals = targets rows.Head fraction
            let finalGoals = targets rows.Head 1.
            let localOptions = { options with MaxIterations = 80 }

            let orientationError a b =
                let delta = Geometry.multiply (Geometry.conjugate a) b
                2. * acos (min 1. (abs delta.W))

            let progress side (pose: Pose) =
                let before = initialFrames[side + "_gripper"]
                let goal = finalGoals |> List.find (fun target -> target.Side = side) |> _.Pose

                let position =
                    Geometry.norm (Geometry.subtract before.Position goal.Position)
                    - Geometry.norm (Geometry.subtract pose.Position goal.Position)

                let rotation =
                    orientationError before.Orientation goal.Orientation
                    - orientationError pose.Orientation goal.Orientation

                max 0. (1000. * position) + max 0. (rotation * 180. / Math.PI)

            let solveLocal sideDeadline (target: Target) =
                let high = initial |> List.skip target.Offset |> List.take 7
                let chain = if target.Offset = 0 then model.Left else model.Right
                let pose = Geometry.forward chain high

                let columns =
                    [ for joint in 0..6 ->
                          let changed = high |> List.mapi (fun i q -> q + (if i = joint then 0.00001 else 0.))
                          let other = Geometry.forward chain changed
                          let dp = Geometry.subtract other.Position pose.Position
                          let qr = Geometry.multiply (Geometry.conjugate pose.Orientation) other.Orientation
                          let sign = if qr.W < 0. then -1. else 1.

                          [ dp.X; dp.Y; dp.Z; 0.5 * sign * qr.X; 0.5 * sign * qr.Y; 0.5 * sign * qr.Z ]
                          |> List.map (fun x -> x / 0.00001) ]

                let jacobian = Matrix<float>.Build.Dense(6, 7, fun row col -> columns[col][row])
                let direction = jacobian.Svd(true).VT.Row(6).ToArray() |> Array.toList
                let scale = direction |> List.map abs |> List.max |> max 1e-12

                let seeds =
                    [ yield high
                      for step in [ 0.03; -0.03; 0.06; -0.06; 0.12; -0.12; 0.24; -0.24; 0.30; -0.30 ] do
                          yield
                              List.mapi2
                                  (fun i q d ->
                                      let limit = model.Limits[target.Offset + i]
                                      Math.Clamp(q + step * d / scale, limit.Lower, limit.Upper))
                                  high
                                  direction ]
                    |> List.distinct

                let orientations =
                    seq {
                        yield 0., target.Pose.Orientation
                        // Stay inside the existing one-degree repair audit,
                        // including the numerical solver's angular tolerance.
                        for degrees in [ 0.5; 0.9 ] do
                            for axis in [ Geometry.v 1. 0. 0.; Geometry.v 0. 1. 0.; Geometry.v 0. 0. 1. ] do
                                for sign in [ -1.; 1. ] do
                                    let half = sign * degrees * Math.PI / 360.

                                    let delta =
                                        { W = cos half
                                          X = axis.X * sin half
                                          Y = axis.Y * sin half
                                          Z = axis.Z * sin half }

                                    yield degrees, Geometry.multiply target.Pose.Orientation delta
                    }

                seq {
                    for correction, orientation in orientations do
                        for extraLift in [ 0.; 0.002; 0.004; 0.006; 0.008 ] do
                            if began.Elapsed.TotalSeconds < sideDeadline then
                                checkpoint ()
                                let lift = target.Lift + extraLift

                                if lift <= maximumLift then
                                    let pose =
                                        { target.Pose with
                                            Orientation = orientation
                                            Position = Geometry.add target.Pose.Position (Geometry.v 0. 0. extraLift) }

                                    for seed in seeds do
                                        if began.Elapsed.TotalSeconds < sideDeadline then
                                            match
                                                NativeIk.solveNear localOptions approachJointChange chain pose seed
                                            with
                                            | Failed _ -> ()
                                            | Solved solution ->
                                                let q = inject initial target.Offset solution.Angles
                                                let frames = MotionModel.frames model q
                                                let hand = frames[target.Side + "_gripper"]
                                                let dp = Geometry.subtract hand.Position pose.Position
                                                let actualLift = hand.Position.Z - target.Pose.Position.Z + target.Lift

                                                let jointChange =
                                                    List.map2 (fun a b -> abs (a - b)) high solution.Angles |> List.max

                                                let beforeTip = (MotionGeometry.tips model initial)[target.Offset / 7]
                                                let afterTip = (MotionGeometry.tips model q)[target.Offset / 7]

                                                if
                                                    actualLift >= -1e-9
                                                    && actualLift <= maximumLift + 1e-9
                                                    && Geometry.norm dp <= 0.001
                                                    && orientationError target.Pose.Orientation hand.Orientation
                                                       <= Math.PI / 180.
                                                    && SurfaceClearance.elbowHeight model frames target.Side
                                                       >= floor + reserve - 1e-9
                                                    && gripperLow model target.Side hand >= floor + reserve - 0.0002
                                                    && jointChange <= approachJointChange + 1e-12
                                                    && Geometry.norm (Geometry.subtract beforeTip afterTip)
                                                       <= approachTravel
                                                then
                                                    yield
                                                        solution.Angles,
                                                        lift,
                                                        progress target.Side hand,
                                                        jointChange,
                                                        correction,
                                                        min
                                                            0.005
                                                            (SurfaceClearance.elbowHeight model frames target.Side
                                                             - floor
                                                             - reserve)
                }
                |> Seq.distinctBy (fun (q, _, _, _, _, _) -> q)
                |> Seq.groupBy (fun (_, _, _, _, correction, _) -> correction)
                |> Seq.map (fun (_, candidates) ->
                    // Extra lift and rotation are clearance corrections, not a
                    // way to inflate progress when the requested pose is clear.
                    candidates
                    |> Seq.minBy (fun (_, lift, score, change, _, headroom) -> lift, change, -score, -headroom))
                |> Seq.toList

            let leftDeadline =
                began.Elapsed.TotalSeconds
                + max 0. (deadline - began.Elapsed.TotalSeconds) * 0.5

            let leftCandidates = solveLocal leftDeadline goals[0]
            let rightCandidates = solveLocal deadline goals[1]

            [ for l, ll, lp, lc, la, _ in leftCandidates do
                  for r, rl, rp, rc, ra, _ in rightCandidates do
                      checkpoint ()
                      let q = l @ r

                      try
                          checkApproach [ initial; q ]

                          MotionGeometry.checkPath geometryModel [ initial; q ] None None None token
                          |> ignore

                          yield q, [ ll; rl ], lp + rp, max lc rc, max la ra
                      with
                      | SurfaceRejected _
                      | SurfaceReserveRejected _
                      | MotionGeometryRejected _
                      | :? InvalidOperationException -> () ]
            |> List.sortBy (fun (_, lifts, score, change, correction) -> correction, List.sum lifts, -score, change)
            |> List.tryHead
            |> Option.map (fun (q, lifts, _, _, _) -> q, lifts)

        let boundedApproach maximumSeconds requireEntry fractions =
            let accept fraction (q, lifts) =
                let distance =
                    List.map2
                        (fun a b -> Geometry.norm (Geometry.subtract a b))
                        (MotionGeometry.tips model initial)
                        (MotionGeometry.tips model q)
                    |> List.max

                let delta = List.map2 (fun a b -> abs (a - b)) initial q |> List.max

                if distance > approachTravel || delta > approachJointChange then
                    None
                else
                    try
                        if requireEntry then
                            SurfaceClearance.checkReserveEntryPath pathReserve true model [ initial; q ] token
                        else
                            checkApproach [ initial; q ]

                        Some
                            { Rows = List.replicate rows.Length (native q [ start[7]; start[15] ])
                              HandLifts = List.replicate rows.Length lifts
                              AcceptedSteps = 1
                              ApproachScale = Some fraction
                              ApproachLifts = Some lifts
                              LimitedBy = Some "Nearby IK selected for useful hand progress within the short cycle" }
                    with
                    | SurfaceRejected _
                    | SurfaceReserveRejected _
                    | :? InvalidOperationException -> None

            let ranked =
                fractions
                |> List.indexed
                |> List.choose (fun (index, fraction) ->
                    let remaining = max 0. (maximumSeconds - began.Elapsed.TotalSeconds)

                    if remaining <= 0. then
                        None
                    else
                        let deadline =
                            began.Elapsed.TotalSeconds + remaining / float (fractions.Length - index)

                        nearbyApproach deadline fraction |> Option.bind (accept fraction))
                |> List.sortByDescending (fun found ->
                    let q = arms found.Rows.Head
                    let before = initialFrames
                    let after = MotionModel.frames model q

                    let score =
                        targets rows.Head 1.
                        |> List.sumBy (fun target ->
                            let a = before[target.Side + "_gripper"].Position
                            let b = after[target.Side + "_gripper"].Position

                            Geometry.norm (Geometry.subtract a target.Pose.Position)
                            - Geometry.norm (Geometry.subtract b target.Pose.Position))

                    let change = List.map2 (fun a b -> abs (a - b)) initial q |> List.max
                    score, -change)

            match ranked with
            | found :: _ -> Some found
            | [] ->
                fractions
                |> List.tryPick (fun fraction ->
                    let deadline = min searchSeconds (began.Elapsed.TotalSeconds + 0.9)

                    if deadline <= began.Elapsed.TotalSeconds then
                        None
                    else
                        match solveRow deadline initial rows.Head fraction with
                        | Error _ -> None
                        | Ok found -> accept fraction found)

        if allowEntry then
            boundedApproach searchSeconds true [ 0.125; 0.0625; 0.03125; 0.015625 ]
            |> Option.defaultWith (fun () ->
                invalidOp "No bounded model approach can establish the task execution reserve")
        elif shortCycle then
            // Resolve the nearby model-directed destination before searching a
            // distant elbow configuration that cannot finish in this cycle.
            // Preserve the existing audited fractions and held jaw commands.
            let requested =
                List.map2
                    (fun a b -> Geometry.norm (Geometry.subtract a b))
                    (MotionGeometry.tips model initial)
                    (MotionGeometry.tips model (arms rows.Head))
                |> List.max

            let fractions =
                [ 0.75; 0.5; 0.25; 0.125; 0.0625; 0.03125; 0.015625 ]
                |> List.filter (fun fraction -> requested > approachTravel && requested * fraction <= approachTravel)

            boundedApproach (min searchSeconds 4.) false fractions
            |> Option.defaultWith (fun () -> collect initial [] [] rows)
        else
            collect initial [] [] rows

    let repairWithReserveEntry allowEntry model start rows token =
        repairCore allowEntry false 4. model start rows token

    let repairShortCycle allowEntry model start rows token =
        repairCore allowEntry true ikBudgetSeconds model start rows token

    /// The first Cartesian solve and surface IK share one bounded allowance.
    let repairWithinBudget allowEntry shortCycle seconds model start rows token =
        if not (Double.IsFinite seconds) || seconds <= 0. || seconds > ikBudgetSeconds then
            invalidArg "seconds" "Cartesian IK budget exhausted before clearance retargeting"

        repairCore allowEntry shortCycle seconds model start rows token

    let repair model start rows token =
        repairWithReserveEntry false model start rows token
