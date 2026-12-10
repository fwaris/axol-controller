namespace Axol.Motion

open System
open System.Diagnostics
open System.Text.Json
open System.Threading
open FsIK
open FsMotion

/// Numerical posture preference only; never substitutes for measured state.
type CartesianIkReference =
    | MeasuredPosture
    | TableReadyPosture
    | CommittedPosture of float list

type ResolvedCartesian =
    { Rows: float list list
      AcceptedSteps: int
      LimitedBy: string option }

/// Bounded Cartesian resolution. Produces joint waypoints, never movement authority.
module CartesianPlanner =
    let private require =
        function
        | Ok value -> value
        | Error error -> invalidOp error

    let private arms (row: float list) = row[0..6] @ row[8..14]

    let private native (q: float list) (tool: DualToolAction) =
        q[0..6]
        @ [ Math.Clamp(tool.Left.Jaw, 0., 1.) ]
        @ q[7..13]
        @ [ Math.Clamp(tool.Right.Jaw, 0., 1.) ]

    let private angle (a: Quaternion) (b: Quaternion) =
        let d = Geometry.multiply (Geometry.conjugate a) b
        2. * acos (min 1. (abs d.W))

    /// Resolve ordered bimanual targets, including bounded tabletop corrections.
    let private solvePrefix
        shortCycle
        maximumFraction
        (scene: MotionModel option)
        left
        right
        (state: float list)
        (binding: JsonElement)
        (token: CancellationToken)
        =
        let anchor =
            { Left =
                { Pose = Geometry.forward left state[..6]
                  Jaw = state[7] }
              Right =
                { Pose = Geometry.forward right state[8..14]
                  Jaw = state[15] } }

        let supplied = MotionJson.numbers 20 (binding.GetProperty "anchor")

        if
            List.map2 (fun a b -> abs (a - b)) supplied (CartesianActions.encode anchor)
            |> List.max > 1e-6
        then
            invalidOp "Cartesian anchor differs from measured observation FK"

        let source = binding.GetProperty "actions"

        if source.GetArrayLength() <> 32 then
            invalidOp "Expected 32 Cartesian source rows"

        let targets =
            source.EnumerateArray()
            |> Seq.mapi (fun index item ->
                token.ThrowIfCancellationRequested()

                let decoded =
                    MotionJson.numbers 20 item
                    |> CartesianActions.decode
                    |> Result.defaultWith (fun why -> invalidOp $"Cosmos row {index}: {why}")

                // Project policy jaw channels before IK and clearance searches, as in native policy execution.
                { Left =
                    { decoded.Left with
                        Jaw = Math.Clamp(decoded.Left.Jaw, 0., 1.) }
                  Right =
                    { decoded.Right with
                        Jaw = Math.Clamp(decoded.Right.Jaw, 0., 1.) } }
                |> CartesianActions.absolute anchor)
            |> Seq.toList

        let options =
            { Solver.defaults with
                MaxIterations = 100
                PositionTolerance = 0.0002
                OrientationTolerance = Math.PI / 1800.
                MaxStep = 0.2
                OrientationWeight = 0.1 }

        let solve side chain seed (target: ToolAction) =
            if target.Jaw < 0. || target.Jaw > 1. then
                Error $"{side} gripper outside [0,1]"
            else
                match NativeIk.solve options chain target.Pose seed with
                | Failed(NoConvergence best) ->
                    Error
                        $"{side} IK residual {best.PositionError * 1000.:F3} mm, {best.OrientationError * 180. / Math.PI:F3} deg"
                | Failed _ -> Error $"{side} IK invalid input"
                | Solved solution ->
                    let actual = Geometry.forward chain solution.Angles

                    let mm =
                        Geometry.norm (Geometry.subtract actual.Position target.Pose.Position) * 1000.

                    let degrees = angle actual.Orientation target.Pose.Orientation * 180. / Math.PI

                    if not (Double.IsFinite mm && Double.IsFinite degrees) || mm > 1. || degrees > 5. then
                        Error $"{side} FK residual {mm:F3} mm, {degrees:F3} deg"
                    else
                        Ok(solution.Angles @ [ target.Jaw ], (mm, degrees))

        let checkEdge seed row =
            match scene with
            | None -> Ok()
            | Some model ->
                try
                    let q = arms row
                    SurfaceClearance.checkFullArmPath model [ arms seed; q ] token
                    MotionGeometry.check model q None None None |> ignore

                    let configuration positions =
                        List.zip model.NativeJoints positions |> Map.ofList

                    match model.Collision.Edge (configuration (arms seed)) (configuration q) token with
                    | Ok ClearEdge -> Ok()
                    | Ok InterruptedEdge ->
                        token.ThrowIfCancellationRequested()
                        Error "Joint transition interrupted"
                    | Ok(BlockedEdge(Some pair)) -> Error $"Joint transition collision: {pair.First}/{pair.Second}"
                    | Ok _ -> Error "Joint transition collision clearance could not be certified"
                    | Error reason -> Error reason
                with
                | SurfaceRejected failure -> Error(SurfaceClearance.describe failure)
                | MotionGeometryRejected failure -> Error(MotionGeometry.describe failure)
                | :? InvalidOperationException as error when
                    error.Message = "Cannot certify scene height clearance between trajectory samples"
                    ->
                    Error error.Message

        let alternatives side chain seed target original =
            seq {
                yield original

                match scene with
                | None -> ()
                | Some model ->
                    let offset = if side = "left" then 0 else 7

                    for index in [ 2; 0; 1; 3 ] do
                        for displacement in [ -0.15; 0.15; -0.35; 0.35 ] do
                            token.ThrowIfCancellationRequested()
                            let limit = model.Limits[offset + index]

                            let adjusted =
                                seed
                                |> List.mapi (fun i q ->
                                    if i = index then
                                        Math.Clamp(q + displacement, limit.Lower, limit.Upper)
                                    else
                                        q)

                            match solve side chain adjusted target with
                            | Ok candidate -> yield candidate
                            | Error _ -> ()
            }
            |> Seq.cache

        let select seed (target: DualToolAction) leftSolution rightSolution =
            let validate (l, le) (r, re) =
                let row = l @ r
                checkEdge seed row |> Result.map (fun () -> row, (le, re))

            match validate leftSolution rightSolution with
            | Ok row -> Ok row
            | Error initial ->
                let ls = alternatives "left" left seed[..6] target.Left leftSolution
                let rs = alternatives "right" right seed[8..14] target.Right rightSolution
                // Try changing only the limiting arm before trying both together.
                let candidates =
                    seq {
                        for r in Seq.skip 1 rs do
                            yield leftSolution, r

                        for l in Seq.skip 1 ls do
                            yield l, rightSolution

                        for l in Seq.skip 1 ls do
                            for r in Seq.skip 1 rs do
                                yield l, r
                    }

                candidates
                |> Seq.tryPick (fun (l, r) ->
                    token.ThrowIfCancellationRequested()
                    validate l r |> Result.toOption)
                |> Option.map Ok
                |> Option.defaultValue (Error initial)

        let solvePair (seed: float list) (target: DualToolAction) =
            match solve "left" left seed[..6] target.Left, solve "right" right seed[8..14] target.Right with
            | Ok l, Ok r -> select seed target l r
            | Error why, _
            | _, Error why -> Error why

        // Search world-Z corrections independently. Preserve XY, orientation,
        // source row ordering and jaw commands. Certify the combined transition.
        let search = Stopwatch.StartNew()

        let withClearance hasPrefix (seed: float list) (target: DualToolAction) =
            let fitPair model =
                let floor = SurfaceClearance.minimum model |> Option.get

                let fit side offset chain (tool: ToolAction) =
                    TaskSurfaceRetarget.fitClearWrist model side offset chain (arms seed) tool.Pose floor token
                    |> Option.map (fun q ->
                        let pose = Geometry.forward chain q

                        q @ [ tool.Jaw ],
                        (Geometry.norm (Geometry.subtract pose.Position tool.Pose.Position) * 1000.,
                         angle pose.Orientation tool.Pose.Orientation * 180. / Math.PI))

                match fit "left" 0 left target.Left, fit "right" 7 right target.Right with
                | Some(l, le), Some(r, re) when checkEdge seed (l @ r) |> Result.isOk -> Some(Ok(l @ r, (le, re)))
                | _ -> None

            let solved =
                match scene with
                | Some model when
                    shortCycle
                    && target.Left.Jaw >= 0.
                    && target.Left.Jaw <= 1.
                    && target.Right.Jaw >= 0.
                    && target.Right.Jaw <= 1.
                    ->
                    match solve "left" left seed[..6] target.Left, solve "right" right seed[8..14] target.Right with
                    | Ok(l, le), Ok(r, re) when checkEdge seed (l @ r) |> Result.isOk -> Ok(l @ r, (le, re))
                    | _ ->
                        fitPair model
                        |> Option.defaultWith (fun () ->
                            if hasPrefix then
                                Error "Next row needs a new clearance-aware approach"
                            else
                                solvePair seed target)
                | _ -> solvePair seed target

            match solved, scene with
            | Error original, Some model when not (shortCycle && hasPrefix) ->
                let candidates side offset chain (tool: ToolAction) =
                    seq {
                        for step in 0 .. int (round (TaskSurfaceRetarget.maximumLift / TaskSurfaceRetarget.pathReserve)) do
                            token.ThrowIfCancellationRequested()
                            let dz = float step * TaskSurfaceRetarget.pathReserve

                            let raised =
                                { tool with
                                    Pose =
                                        { tool.Pose with
                                            Position = Geometry.add tool.Pose.Position (Geometry.v 0. 0. dz) } }

                            let warm = seed[offset .. offset + 6]
                            let mutable found = false

                            for delta in [ 0.; -0.35; 0.35; -0.7; 0.7 ] do
                                if not found && search.Elapsed.TotalSeconds < TaskSurfaceRetarget.ikBudgetSeconds then
                                    let limit = model.Limits[(if offset = 0 then 0 else 7) + 2]

                                    let hint =
                                        warm
                                        |> List.mapi (fun i q ->
                                            if i = 2 then
                                                Math.Clamp(q + delta, limit.Lower, limit.Upper)
                                            else
                                                q)

                                    match solve side chain hint raised with
                                    | Ok(q, (_, degrees)) ->
                                        let row = if offset = 0 then q @ seed[8..] else seed[..7] @ q

                                        if checkEdge seed row |> Result.isOk then
                                            let actual = Geometry.forward chain q[..6]

                                            let mm =
                                                Geometry.norm (Geometry.subtract actual.Position tool.Pose.Position)
                                                * 1000.

                                            found <- true
                                            yield q, (mm, degrees)
                                    | Error _ -> ()
                    }
                    |> Seq.cache

                let ls = candidates "left" 0 left target.Left
                let rs = candidates "right" 8 right target.Right

                seq {
                    for l, le in ls do
                        for r, re in rs do
                            let row = l @ r

                            if checkEdge seed row |> Result.isOk then
                                yield row, (le, re)
                }
                |> Seq.tryHead
                |> Option.map Ok
                |> Option.defaultValue (
                    Error $"No clear target within the permitted vertical correction. Original target: {original}"
                )
            | result, _ -> result

        let rec loop index (seed: float list) rows residuals remaining =
            token.ThrowIfCancellationRequested()

            match remaining with
            | [] -> List.rev rows, List.rev residuals, None
            | target :: tail ->
                match withClearance (index > 0) seed target with
                | Ok(row, errors) -> loop (index + 1) row (row :: rows) (errors :: residuals) tail
                | Error why -> List.rev rows, List.rev residuals, Some $"Cosmos row {index}: {why}"

        let approach () =
            let requested = targets.Head

            let distance (a: ToolAction) (b: ToolAction) =
                Geometry.norm (Geometry.subtract a.Pose.Position b.Pose.Position)

            let travel =
                max (distance anchor.Left requested.Left) (distance anchor.Right requested.Right)

            let tryFraction fraction =
                let approachHand (start: ToolAction) (finish: ToolAction) correction =
                    let pose = TaskSurfaceRetarget.mixPose fraction start.Pose finish.Pose

                    { Pose =
                        { pose with
                            Position = Geometry.add pose.Position (Geometry.v 0. 0. correction) }
                      Jaw = start.Jaw }

                let fit model side offset chain start finish =
                    let nominal = approachHand start finish 0.
                    let floor = SurfaceClearance.minimum model |> Option.get

                    TaskSurfaceRetarget.fitClearWrist model side offset chain (arms state) nominal.Pose floor token
                    |> Option.bind (fun q ->
                        let tool =
                            { nominal with
                                Pose = Geometry.forward chain q }

                        let dp = Geometry.subtract tool.Pose.Position nominal.Pose.Position
                        let correction = angle tool.Pose.Orientation nominal.Pose.Orientation

                        let change =
                            List.map2 (fun a b -> abs (a - b)) q ((arms state)[offset .. offset + 6])
                            |> List.max

                        if
                            sqrt (dp.X * dp.X + dp.Y * dp.Y) <= 0.001
                            && dp.Z >= -0.001
                            && dp.Z <= TaskSurfaceRetarget.maximumLift
                            && correction <= Math.PI / 36.
                            && change <= 0.30
                            && distance start tool <= 0.029
                        then
                            let jaw = if fraction = 1. then finish.Jaw else start.Jaw

                            Some(
                                q @ [ jaw ],
                                (distance tool finish * 1000.,
                                 angle tool.Pose.Orientation finish.Pose.Orientation * 180. / Math.PI)
                            )
                        else
                            None)

                scene
                |> Option.bind (fun model ->
                    match
                        fit model "left" 0 left anchor.Left requested.Left,
                        fit model "right" 7 right anchor.Right requested.Right
                    with
                    | Some(l, le), Some(r, re) when checkEdge state (l @ r) |> Result.isOk ->
                        Some([ l @ r ], [ (le, re) ], None, (if fraction = 1. then None else Some fraction))
                    | _ -> None)

            let exactFitsCycle =
                travel <= 0.029
                && match solvePair state requested with
                   | Ok(row, _) -> List.map2 (fun a b -> abs (a - b)) (arms state) (arms row) |> List.max <= 0.30
                   | Error _ -> false

            if maximumFraction = 1. && exactFitsCycle then
                None
            else
                [ 1.; 0.75; 0.5; 0.25; 0.125; 0.0625; 0.03125; 0.015625 ]
                |> Seq.filter (fun f ->
                    requested.Left.Jaw >= 0.
                    && requested.Left.Jaw <= 1.
                    && requested.Right.Jaw >= 0.
                    && requested.Right.Jaw <= 1.
                    && travel > 0.001
                    && f <= maximumFraction
                    && f * travel <= 0.029)
                |> Seq.tryPick tryFraction

        match checkEdge state state with
        | Error why -> [], [], Some $"Measured task start: {why}", None
        | Ok() ->
            (if shortCycle then approach () else None)
            |> Option.defaultWith (fun () ->
                if maximumFraction < 1. then
                    [], [], Some "No smaller clearance-aware approach fits this cycle", None
                else
                    let rows, errors, failure = loop 0 state [] [] targets in rows, errors, failure, None)

    let solveJointChunkWithin maximumFraction shortCycle (model: MotionModel) state (binding: JsonElement) token =
        if
            not model.RustNumerics
            || MotionJson.text (binding.GetProperty "geometry_id") <> model.Id
        then
            invalidOp "Matching robot geometry and Rust IK are required"

        let scene =
            model.MinimumTipHeight
            |> Option.map (fun height ->
                { model with
                    MinimumTipHeight = Some(height + TaskSurfaceRetarget.pathReserve) })

        solvePrefix shortCycle maximumFraction scene model.Left model.Right state binding token

    let solveJointChunk shortCycle model state binding token =
        solveJointChunkWithin 1. shortCycle model state binding token

    let solveJointPrefix model state binding token =
        let rows, residuals, failure, _ = solveJointChunk false model state binding token
        rows, residuals, failure

    let private referenceJoints model reference measured =
        match reference with
        | MeasuredPosture -> measured
        | TableReadyPosture -> DefaultPose.target model TableReady
        | CommittedPosture joints -> joints

    let private resolveCore
        allowPrefix
        budgetSeconds
        sequential
        (reference: CartesianIkReference)
        (model: MotionModel)
        (state: float list)
        (binding: JsonElement)
        (token: CancellationToken)
        =
        let text (name: string) =
            MotionJson.text (binding.GetProperty name)

        if
            binding.GetProperty("version").GetInt32() <> 1
            || text "representation" <> CartesianActions.Contract
            || text "geometry_id" <> model.Id
            || (text "contract_id").Length <> 64
            || String.IsNullOrWhiteSpace(text "observation_id")
            || MotionJson.number (binding.GetProperty "capture_time_s") <= 0.
        then
            invalidArg "binding" "Incompatible Cartesian observation binding"

        let anchor = CartesianActions.measured model state |> require
        let supplied = MotionJson.numbers 20 (binding.GetProperty "anchor")

        if
            List.map2 (fun a b -> abs (a - b)) supplied (CartesianActions.encode anchor)
            |> List.max > 1e-6
        then
            invalidArg "binding" "Cartesian anchor differs from measured observation FK"

        let targets =
            binding.GetProperty("actions").EnumerateArray()
            |> Seq.map (
                MotionJson.numbers 20
                >> CartesianActions.decode
                >> require
                >> CartesianActions.absolute anchor
            )
            |> Seq.toList

        if targets.Length <> 32 then
            invalidArg "actions" "Expected 32 Cartesian targets"

        let measured = arms state
        let reference = referenceJoints model reference measured

        if
            reference.Length <> 14
            || List.exists2
                (fun q limit -> not (Double.IsFinite q) || q < limit.Lower || q > limit.Upper)
                reference
                model.Limits
        then
            invalidOp "Cartesian IK reference posture is outside the current model's joint limits"

        let began = Stopwatch.StartNew()

        let options =
            { Solver.defaults with
                MaxIterations = 100
                PositionTolerance = 0.0002
                OrientationTolerance = Math.PI / 1800. }

        let check () =
            token.ThrowIfCancellationRequested()

            if began.Elapsed.TotalSeconds > budgetSeconds then
                invalidOp $"Cartesian IK reached its {budgetSeconds:F0}-second planning budget"

        let solve side offset chain (seed: float list) (target: ToolAction) =
            let minimumLift =
                match SurfaceClearance.minimum model with
                | None -> 0.
                | Some floor ->
                    let low =
                        model.Surfaces
                        |> List.filter (fun p -> p.Link = side + "_gripper")
                        |> List.collect _.Vertices
                        |> List.map (fun p ->
                            (Geometry.add target.Pose.Position (Geometry.rotate target.Pose.Orientation p)).Z)
                        |> List.min

                    max 0. (floor + TaskSurfaceRetarget.reserve - low)

            if minimumLift > TaskSurfaceRetarget.maximumLift then
                invalidOp $"{side} Cartesian hand requires {minimumLift * 1000.:F1} mm lift; maximum 200 mm"

            let desired =
                { target.Pose with
                    Position = Geometry.add target.Pose.Position (Geometry.v 0. 0. minimumLift) }

            let warm = seed |> List.skip offset |> List.take 7

            let seeds =
                seq {
                    yield warm
                    yield measured |> List.skip offset |> List.take 7
                    yield reference |> List.skip offset |> List.take 7

                    for joint in [ 2; 0; 4 ] do
                        for delta in [ -0.5; 0.5 ] do
                            yield
                                warm
                                |> List.mapi (fun i q ->
                                    let limit = model.Limits[offset + i] in
                                    Math.Clamp(q + (if i = joint then delta else 0.), limit.Lower, limit.Upper))
                }
                |> Seq.distinct

            let orientations =
                seq {
                    yield desired.Orientation

                    for degrees in [ 1.; 2.; 3.; 5. ] do
                        for axis in [ Geometry.v 1. 0. 0.; Geometry.v 0. 1. 0.; Geometry.v 0. 0. 1. ] do
                            for sign in [ -1.; 1. ] do
                                let half = sign * degrees * Math.PI / 360.

                                let q =
                                    { W = cos half
                                      X = axis.X * sin half
                                      Y = axis.Y * sin half
                                      Z = axis.Z * sin half }

                                yield Geometry.multiply desired.Orientation q
                }

            orientations
            |> Seq.tryPick (fun orientation ->
                seeds
                |> Seq.tryPick (fun seed ->
                    check ()

                    match
                        NativeIk.solve
                            options
                            chain
                            { desired with
                                Orientation = orientation }
                            seed
                    with
                    | Failed _ -> None
                    | Solved solution ->
                        let actual = Geometry.forward chain solution.Angles
                        let delta = Geometry.subtract actual.Position target.Pose.Position

                        if
                            sqrt (delta.X * delta.X + delta.Y * delta.Y) > 0.001
                            || delta.Z < -0.001
                            || delta.Z > TaskSurfaceRetarget.maximumLift + 0.001
                            || Geometry.norm (Geometry.subtract actual.Position desired.Position) > 0.001
                            || angle actual.Orientation target.Pose.Orientation > 5. * Math.PI / 180. + 1e-6
                        then
                            None
                        else
                            Some solution.Angles))
            |> Option.defaultWith (fun () ->
                invalidOp $"No bounded {side} Cartesian IK solution (1 mm XY, 5° orientation, 200 mm lift)")

        let rec resolveSteps current reversed (remaining: DualToolAction list) =
            match remaining with
            | [] -> List.rev reversed, None
            | target :: tail ->
                let next =
                    try
                        check ()
                        let left = solve "left" 0 model.Left current target.Left
                        let right = solve "right" 7 model.Right (left @ current[7..13]) target.Right
                        Ok(left @ right)
                    with :? InvalidOperationException as error when allowPrefix && not (List.isEmpty reversed) ->
                        Error error.Message

                match next with
                | Ok q ->
                    let row = native q target
                    let accepted = row :: reversed
                    let history = state :: List.rev accepted

                    let tipDistance a b =
                        List.map2
                            (fun x y -> Geometry.norm (Geometry.subtract x y))
                            (MotionGeometry.tips model (arms a))
                            (MotionGeometry.tips model (arms b))
                        |> List.max

                    if
                        sequential
                        && (TaskTrajectory.segmentDurations tipDistance history |> List.sum) >= 3.
                    then
                        List.rev accepted, Some "Short cycle has enough ordered motion"
                    else
                        resolveSteps q accepted tail
                | Error reason -> List.rev reversed, Some reason

        // Retain only a contiguous, completely solved bimanual prefix. The normal
        // task planner still validates its full path and stopping reserve.
        let rows, reason = resolveSteps reference [] targets

        { Rows = rows @ List.replicate (32 - rows.Length) (List.last rows)
          AcceptedSteps = rows.Length
          LimitedBy = reason }

    let resolveWithReference reference model state binding token =
        (resolveCore false TaskSurfaceRetarget.ikBudgetSeconds false reference model state binding token).Rows

    let resolveChunk model state binding token =
        resolveCore true TaskSurfaceRetarget.ikBudgetSeconds false TableReadyPosture model state binding token

    let resolve model state binding token =
        resolveWithReference TableReadyPosture model state binding token

    /// Audit final retargeted waypoints against the original tool predictions.
    /// Prefix padding holds the last solved target, including its jaw state.
    let private auditRowsCore targetSteps approach (model: MotionModel) (binding: JsonElement) (rows: float list list) =
        let anchor =
            MotionJson.numbers 20 (binding.GetProperty "anchor")
            |> CartesianActions.decode
            |> require

        let targets =
            binding.GetProperty("actions").EnumerateArray()
            |> Seq.map (
                MotionJson.numbers 20
                >> CartesianActions.decode
                >> require
                >> CartesianActions.absolute anchor
            )
            |> Seq.toList

        if
            targetSteps < 1
            || targetSteps > 32
            || rows.IsEmpty
            || rows.Length > 32
            || targets.Length <> 32
        then
            invalidOp "Invalid Cartesian correction rows"

        let approachTool fraction (origin: ToolAction) (target: ToolAction) =
            let a, b = origin.Pose.Orientation, target.Pose.Orientation

            let sign =
                if a.W * b.W + a.X * b.X + a.Y * b.Y + a.Z * b.Z < 0. then
                    -1.
                else
                    1.

            let mix x y =
                (1. - fraction) * x + fraction * sign * y

            let w, x, y, z = mix a.W b.W, mix a.X b.X, mix a.Y b.Y, mix a.Z b.Z
            let norm = sqrt (w * w + x * x + y * y + z * z)

            { origin with
                Pose =
                    { Position =
                        Geometry.add
                            origin.Pose.Position
                            (Geometry.scale fraction (Geometry.subtract target.Pose.Position origin.Pose.Position))
                      Orientation =
                        { W = w / norm
                          X = x / norm
                          Y = y / norm
                          Z = z / norm } } }

        let targets =
            match approach with
            | None -> targets
            | Some(fraction, origin) ->
                if
                    rows.Length <> 1
                    || not (List.contains fraction [ 0.75; 0.5; 0.25; 0.125; 0.0625; 0.03125; 0.015625 ])
                then
                    invalidOp "Invalid Cartesian approach fraction"

                let origin = origin |> Option.defaultValue anchor
                // Approach the first raw tool target, with committed jaws held.
                // Audit cumulative correction, including any earlier IK lift.
                [ { Left = approachTool fraction origin.Left targets.Head.Left
                    Right = approachTool fraction origin.Right targets.Head.Right } ]

        rows
        |> List.iteri (fun index row ->
            let actual = CartesianActions.measured model row |> require
            let target = targets[min index (targetSteps - 1)]

            for observed, desired in [ actual.Left, target.Left; actual.Right, target.Right ] do
                let delta = Geometry.subtract observed.Pose.Position desired.Pose.Position

                if
                    sqrt (delta.X * delta.X + delta.Y * delta.Y) > 0.001001
                    || delta.Z < -0.001001
                    || delta.Z > 0.201001
                    || angle desired.Pose.Orientation observed.Pose.Orientation > 5. * Math.PI / 180. + 1e-5
                    || abs (observed.Jaw - Math.Clamp(desired.Jaw, 0., 1.)) > 1e-8
                then
                    invalidOp $"Cartesian correction exceeds bounds at step {index}")

    let auditRows model binding rows =
        auditRowsCore 32 None model binding rows

    let auditApproach model binding fraction row =
        auditRowsCore 1 (Some(fraction, None)) model binding [ row ]

    let auditCommittedApproach model binding origin fraction row =
        let tools = CartesianActions.measured model origin |> require
        auditRowsCore 1 (Some(fraction, Some tools)) model binding [ row ]

    let private validateExecution (input: JsonElement) =
        let action = input.GetProperty "action"
        let binding = action.GetProperty "cartesian"

        let continuous = MotionJson.optional "continuity_version" action
        let negotiated = MotionJson.optional "cartesian_continuity_version" action

        let validMode =
            match continuous, negotiated, MotionJson.optional "splice" action with
            | None, None, None -> true
            | Some version, Some cartesian, _ -> version.GetInt32() = 1 && cartesian.GetInt32() = 1
            | _ -> false

        if
            not validMode
            || action.GetProperty("cartesian_execution_version").GetInt32() <> 1
            || MotionJson.text (action.GetProperty "observation_id")
               <> MotionJson.text (binding.GetProperty "observation_id")
            || action.GetProperty("actions").GetRawText()
               <> binding.GetProperty("actions").GetRawText()
        then
            invalidOp "Cartesian task requires a bound observation and matching execution support"

    let private planResolved
        preprocessingSeconds
        (resolved: ResolvedCartesian)
        (model: MotionModel)
        request
        (input: JsonElement)
        token
        =
        validateExecution input
        let binding = input.GetProperty("action").GetProperty "cartesian"
        let rows = resolved.Rows

        auditRowsCore resolved.AcceptedSteps None model binding rows
        let copy = MotionResult.raw input
        let copiedAction = copy["action"] |> Option.ofObj |> Option.get
        copiedAction["actions"] <- MotionResult.value rows

        let route =
            TaskPlanner.planWithPreprocessing preprocessingSeconds model request (MotionResult.element copy) token

        match MotionJson.optional "surface_repair" route with
        | Some repair ->
            let count = repair.GetProperty("accepted_steps").GetInt32()

            let repaired =
                repair.GetProperty("rows").EnumerateArray()
                |> Seq.map (MotionJson.numbers 16)
                |> Seq.toList

            if count < 1 || count > 32 || repaired.Length <> 32 then
                invalidOp "Invalid Cartesian repair prefix"

            match MotionJson.optional "approach_scale" repair with
            | Some fraction when fraction.ValueKind <> JsonValueKind.Null ->
                if count <> 1 || List.exists ((<>) repaired.Head) repaired.Tail then
                    invalidOp "Cartesian approach must stop at a single target"

                match MotionJson.optional "splice" (input.GetProperty "action") with
                | Some splice ->
                    auditCommittedApproach
                        model
                        binding
                        (MotionJson.numbers 16 (splice.GetProperty "q"))
                        (MotionJson.number fraction)
                        repaired.Head
                | None -> auditApproach model binding (MotionJson.number fraction) repaired.Head
            | _ -> auditRowsCore resolved.AcceptedSteps None model binding (List.take count repaired)
        | None -> ()

        let result = MotionResult.raw route

        let boundedCycle =
            [ "continuity_version"; "execution_strategy" ]
            |> List.exists (fun key -> MotionJson.optional key (input.GetProperty "action") |> Option.isSome)

        result["cartesian_ik"] <-
            MotionResult.value
                {| version = 1
                   binding = binding
                   resolved_actions = rows
                   resolved_steps = resolved.AcceptedSteps
                   limited_by = resolved.LimitedBy
                   preprocessing_seconds = preprocessingSeconds
                   ik_budget_seconds = TaskSurfaceRetarget.ikBudgetSeconds
                   ik_reference =
                    (if boundedCycle then
                         "committed_or_measured"
                     else
                         "table_ready")
                   execution =
                    (if
                         MotionJson.optional "execution_strategy" (input.GetProperty "action")
                         |> Option.isSome
                     then
                         "observe_move_hold_v1"
                     elif
                         MotionJson.optional "continuity_version" (input.GetProperty "action")
                         |> Option.isSome
                     then
                         "continuous_v1"
                     else
                         "single_chunk_v1") |}

        MotionResult.element result

    let plan (model: MotionModel) request (input: JsonElement) token =
        let began = Stopwatch.GetTimestamp()
        validateExecution input
        let action = input.GetProperty "action"
        // Continuous control needs a useful, ordered prefix promptly. Spending
        // eight seconds resolving later rows can exhaust the upload/handoff
        // window before the already-solved prefix is retimed and validated.
        // This bounds search work only; all tool and trajectory checks remain.
        let sequential = MotionJson.optional "execution_strategy" action |> Option.isSome
        let budgetSeconds = TaskSurfaceRetarget.ikBudgetSeconds

        let resolved =
            let reference =
                match MotionJson.optional "splice" action, MotionJson.optional "continuity_version" action with
                | Some splice, Some _ -> CommittedPosture(arms (MotionJson.numbers 16 (splice.GetProperty "q")))
                | None, Some _ -> MeasuredPosture
                | _ when sequential -> MeasuredPosture
                | _ -> TableReadyPosture

            resolveCore
                true
                budgetSeconds
                sequential
                reference
                model
                (MotionJson.numbers 16 (action.GetProperty "state"))
                (action.GetProperty "cartesian")
                token

        planResolved (Stopwatch.GetElapsedTime(began).TotalSeconds) resolved model request input token

    let preview (model: MotionModel) (input: JsonElement) token =
        let began = Stopwatch.GetTimestamp()
        let action = input.GetProperty "action"
        let state = MotionJson.numbers 16 (action.GetProperty "state")
        let binding = action.GetProperty "cartesian"

        let sequential =
            (MotionJson.optional "preview_strategy" action |> Option.map MotionJson.text) = Some "observe_move_hold_v1"

        let resolved =
            if sequential then
                resolveCore true TaskSurfaceRetarget.ikBudgetSeconds true MeasuredPosture model state binding token
            else
                resolveChunk model state binding token

        let referenceLabel =
            if sequential then
                "Observe → Move → Hold · measured IK reference"
            else
                "Table ready IK reference"

        let rows = resolved.Rows

        let copy =
            System.Text.Json.Nodes.JsonNode.Parse(input.GetRawText())
            |> Option.ofObj
            |> Option.get

        let copiedAction = copy["action"] |> Option.ofObj |> Option.get
        copiedAction["actions"] <- System.Text.Json.Nodes.JsonNode.Parse(JsonSerializer.Serialize rows)
        use parsed = JsonDocument.Parse(copy.ToJsonString())
        let preview = SurfacePreview.create model parsed.RootElement token

        let output =
            System.Text.Json.Nodes.JsonNode.Parse(preview.GetRawText())
            |> Option.ofObj
            |> Option.get

        let validated, reason =
            try
                // Numerical-only identities; this object never leaves the planner or
                // enters an adapter execution queue. The existing planner checks the
                // full retimed path, reserves, collisions, joints and enabled floor.
                copiedAction["kind"] <- System.Text.Json.Nodes.JsonValue.Create "task_policy"
                copiedAction["operator_direct"] <- System.Text.Json.Nodes.JsonValue.Create true
                copiedAction["operator_token"] <- System.Text.Json.Nodes.JsonValue.Create(Guid.Empty.ToString())
                copiedAction["run_id"] <- System.Text.Json.Nodes.JsonValue.Create(Guid.Empty.ToString())
                copiedAction["observation_id"] <- MotionResult.raw (binding.GetProperty "observation_id")
                copiedAction["cartesian_execution_version"] <- MotionResult.value 1
                copiedAction["actions"] <- MotionResult.raw (binding.GetProperty "actions")

                if isNull copiedAction["table_mode"] then
                    copiedAction["table_mode"] <- System.Text.Json.Nodes.JsonValue.Create "model_led"

                copiedAction["task_execution_policy"] <- System.Text.Json.Nodes.JsonValue.Create "bounded_prefix_v1"
                copiedAction["joint_target_policy"] <- System.Text.Json.Nodes.JsonValue.Create "range_margin_10pct_v1"

                if sequential then
                    copiedAction["execution_strategy"] <- MotionResult.value "observe_move_hold_v1"
                    // Numerical preview has no running pipeline. This estimate
                    // cannot change live authority or the negotiated cycle cap.
                    if isNull copiedAction["latency_budget"] then
                        copiedAction["latency_budget"] <- MotionResult.value 1.

                    copiedAction["observation_budget"] <-
                        MotionResult.value
                            {| version = 1
                               age_seconds = 0.
                               force_prefix = false
                               delivery_reserve_seconds = 3. |}

                if model.MinimumTipHeight.IsSome then
                    copiedAction["surface_retarget_policy"] <-
                        System.Text.Json.Nodes.JsonValue.Create TaskSurfaceRetarget.policy

                use request = JsonDocument.Parse(copy.ToJsonString())

                let route =
                    planResolved
                        (Stopwatch.GetElapsedTime(began).TotalSeconds)
                        resolved
                        model
                        (request.RootElement.GetRawText())
                        request.RootElement
                        token

                output["corrected_links"] <-
                    System.Text.Json.Nodes.JsonNode.Parse(route.GetProperty("links").GetRawText())

                if sequential then
                    output["duration"] <- MotionResult.raw (route.GetProperty "duration")

                true,
                $"{referenceLabel} · {resolved.AcceptedSteps}/32 targets resolved · Full joint trajectory validation passed; read-only Preview."
            with
            | :? OperationCanceledException -> reraise ()
            | error ->
                false,
                referenceLabel
                + " · Read-only targets shown; trajectory rejected: "
                + MotionGeometry.errorText error

        output["cartesian_validation"] <-
            System.Text.Json.Nodes.JsonNode.Parse(
                JsonSerializer.Serialize
                    {| accepted = validated
                       reason = reason |}
            )

        output["cartesian_ik"] <-
            System.Text.Json.Nodes.JsonNode.Parse(
                JsonSerializer.Serialize
                    {| version = 1
                       binding = binding
                       resolved_actions = rows
                       resolved_steps = resolved.AcceptedSteps
                       limited_by = resolved.LimitedBy
                       ik_reference = (if sequential then "measured" else "table_ready")
                       execution = "preview_only" |}
            )

        JsonSerializer.SerializeToElement output
