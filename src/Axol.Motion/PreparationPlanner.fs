namespace Axol.Motion

open System
open System.Collections.Generic
open System.Text.Json
open System.Threading
open FSharp.Control
open FsIK
open FsMotion

type private PreparationCandidate =
    { Points: float list list
      Bounds: SweepBounds
      Limits: SweepLimits
      Score: float * float * float * float
      SurfaceAdjustment: (int * float) option }

module PreparationPlanner =
    let private radians degrees = degrees * Math.PI / 180.

    let private interpolate (a: float list) b t =
        List.map2 (fun x y -> x + (y - x) * t) a b

    let private distance a b =
        List.map2 (fun x y -> (x - y) * (x - y)) a b |> List.sum |> sqrt

    let private mapCandidates workers (token: CancellationToken) work inputs =
        inputs
        |> AsyncSeq.ofSeq
        |> AsyncSeq.mapAsyncParallelThrottled workers (fun input ->
            async {
                do! Async.SwitchToThreadPool()
                token.ThrowIfCancellationRequested()
                return work input
            })
        |> AsyncSeq.toListAsync

    let private sampled points =
        let fractions =
            ([ for i in 0..32 -> float i / 32. ]
             @ [ 0.00001; 0.00004; 0.00017; 0.0007; 0.003; 0.012; 0.05 ]
             @ [ 0.95; 0.988; 0.997; 0.9993; 0.99983; 0.99996; 0.99999 ])
            |> List.distinct
            |> List.sort

        points
        |> List.pairwise
        |> List.collect (fun (a, b) -> fractions |> List.map (interpolate a b))

    let rec private permutations =
        function
        | [] -> [ [] ]
        | values ->
            [ for value in values do
                  for rest in permutations (List.filter ((<>) value) values) do
                      yield value :: rest ]

    let private jointStages start (goal: float list) order =
        let mutable current = start
        let points = ResizeArray<float list>()
        points.Add start

        for joint in order do
            let next =
                current
                |> List.mapi (fun index value ->
                    if index = joint || index = joint + 7 then
                        goal[index]
                    else
                        value)

            if next <> current then
                points.Add next

            current <- next

        if current <> goal then
            points.Add goal

        List.ofSeq points

    let private wristAttitude (model: MotionModel) (initial: float list) (goal: float list) =
        let start = MotionModel.frames model initial

        let zero =
            goal
            |> List.mapi (fun index value ->
                if List.contains index [ 4; 5; 6; 11; 12; 13 ] then
                    0.
                else
                    value)

        let frames = MotionModel.frames model zero

        let joints =
            Model.jointDefinitions model.Robot
            |> List.map (fun joint -> joint.Name, joint)
            |> Map.ofList

        let result = List.toArray goal

        for side, offset in [ "left", 0; "right", 7 ] do
            let names = [ 4; 5; 6 ] |> List.map (fun i -> model.NativeJoints[offset + i])
            let selected = names |> List.map (fun name -> joints[name])
            let basePose = Geometry.compose frames[selected[0].Parent] selected[0].Origin

            let fixedRotation =
                Geometry.multiply (Geometry.conjugate basePose.Orientation) frames[side + "_gripper"].Orientation

            let relative =
                Geometry.multiply
                    (Geometry.multiply (Geometry.conjugate basePose.Orientation) start[side + "_gripper"].Orientation)
                    (Geometry.conjugate fixedRotation)

            let x = Geometry.rotate relative (Geometry.v 1. 0. 0.)
            let y = Geometry.rotate relative (Geometry.v 0. 1. 0.)
            let z = Geometry.rotate relative (Geometry.v 0. 0. 1.)
            let angles = [ atan2 x.Y x.X; asin (Math.Clamp(-x.Z, -1., 1.)); atan2 y.Z z.Z ]
            let mutable basis = Geometry.identity.Orientation

            for index in 0..2 do
                if index > 0 then
                    basis <- Geometry.multiply basis selected[index].Origin.Orientation

                let axis = Geometry.rotate basis selected[index].Axis

                let sign =
                    if index = 0 then axis.Z
                    elif index = 1 then axis.Y
                    else axis.X

                if abs (abs sign - 1.) > 1e-8 then
                    invalidOp "Unsupported wrist axis convention"

                let raw = angles[index] / sign
                let slot = offset + 4 + index
                let bound = model.Limits[slot]

                let options =
                    [ raw - 2. * Math.PI; raw; raw + 2. * Math.PI ]
                    |> List.filter (fun q -> q >= bound.Lower && q <= bound.Upper)

                if options.IsEmpty then
                    invalidOp "Held gripper attitude exceeds wrist limits"

                result[slot] <- options |> List.minBy (fun q -> abs (q - initial[slot]))

        Array.toList result

    let private attitudeStages model start goal =
        start
        :: ([ 0.0001
              0.0005
              0.001
              0.0025
              0.005
              0.01
              0.02
              0.04
              0.08
              0.16
              0.3
              0.5
              0.75
              1. ]
            |> List.map (fun t -> wristAttitude model start (interpolate start goal t)))

    let private coordinated (goals: float list list) (current: float list) =
        seq {
            for back in [ -10.; -25.; -35.; -45. ] do
                for outward in [ -5.; -10.; -20.; -30.; -45.; -55. ] do
                    for fold in [ 5.; 10.; 20.; 40.; 60.; 90. ] do
                        for leftPlane, rightPlane in goals |> List.map (fun q -> q[2], q[9]) |> List.distinct do
                            for plane in [ 0.; 0.25; 0.5; 1. ] do
                                for wrist in [ Some 0.; Some 0.25; Some 0.5; Some 1.; None ] do
                                    let q = List.toArray current
                                    q[0] <- radians back
                                    q[7] <- radians -back
                                    q[1] <- radians outward
                                    q[8] <- radians -outward
                                    q[3] <- radians fold
                                    q[10] <- radians -fold
                                    q[2] <- current[2] + (leftPlane - current[2]) * plane
                                    q[9] <- current[9] + (rightPlane - current[9]) * plane

                                    match wrist with
                                    | Some fraction ->
                                        for index in [ 4; 5; 6; 11; 12; 13 ] do
                                            q[index] <- current[index] * (1. - fraction)

                                        yield Array.toList q, false
                                    | None ->
                                        let goal = Array.toList q
                                        yield goal, true
        }

    let private cartesianLift (model: MotionModel) start height ratio (token: CancellationToken) =
        let frames = MotionModel.frames model start
        let points = ResizeArray<float list>()
        let mutable current = start
        points.Add current

        let options =
            { Solver.defaults with
                PositionTolerance = 2e-7
                OrientationTolerance = 1e-6
                MaxIterations = 350
                MaxStep = 0.08
                OrientationWeight = 0.2 }

        for z in
            [ 1e-7
              1e-6
              1e-5
              0.0001
              0.0005
              0.002
              0.005
              0.01
              0.02
              0.04
              0.06
              0.08
              0.10
              0.12 ] do
            if z <= height + 1e-9 then
                for side, offset, sign in [ "left", 0, 1.; "right", 7, -1. ] do
                    token.ThrowIfCancellationRequested()
                    let initial = frames[side + "_gripper"]

                    let target =
                        { initial with
                            Position = Geometry.add initial.Position (Geometry.v 0. (sign * min z 0.04 * ratio) z) }

                    let chain = if side = "left" then model.Left else model.Right

                    let seed =
                        current
                        |> List.skip offset
                        |> List.take 7
                        |> List.mapi (fun index q -> if index = 3 && abs q < 0.001 then sign * 0.001 else q)

                    match NativeIk.solveNear options 0.35 chain target seed with
                    | Solved solution ->
                        current <-
                            if offset = 0 then
                                solution.Angles @ (current |> List.skip 7)
                            else
                                (current |> List.take 7) @ solution.Angles
                    | Failed failure -> invalidOp $"Measured upward lift IK failed: {failure}"

                points.Add current

        List.ofSeq points

    let plan
        (options: PlanningOptions)
        (model: MotionModel)
        request
        (input: JsonElement)
        (context: JsonElement)
        (report: PlanningProgress -> unit)
        (cancellation: CancellationToken)
        =
        async {
            let model = MotionModel.withFrameCache model
            let action = input.GetProperty "action"
            let kind = MotionJson.text (action.GetProperty "kind")
            let raising = kind = "preparation_raise"

            let destination = DefaultPose.parse kind
            let sceneOverride = PoseSceneOverride.enabled action

            if not raising && kind <> "preparation_unfold" && destination.IsNone then
                invalidArg "kind" "Unknown preparation operation"

            if MotionJson.text (action.GetProperty "model_id") <> model.Id then
                invalidArg "model" "Preparation model identity mismatch"

            let policy =
                MotionJson.optional "carry_policy" action
                |> Option.map MotionJson.text
                |> Option.defaultValue ""
                |> CarryPolicy.parse
                |> function
                    | Ok value -> value
                    | Error error -> invalidArg "carry_policy" error

            let binding = action.GetProperty "preparation_binding"

            if
                MotionJson.optional "carry_policy" binding |> Option.map MotionJson.text
                <> Some(CarryPolicy.identifier policy)
            then
                invalidArg "preparation_binding" "Forward-fold carry binding required"

            if destination.IsSome then
                if
                    MotionJson.text (action.GetProperty "default_pose_policy") <> DefaultPose.policy
                    || MotionJson.text (binding.GetProperty "default_pose_policy")
                       <> DefaultPose.policy
                then
                    invalidArg "default_pose_policy" "Matching compact default-pose support required"

                let location = MotionJson.text (binding.GetProperty "location")

                if
                    (location = "unmodeled_scene"
                     && (MotionJson.optional "operator_direct" action
                         |> Option.map (fun v -> v.ValueKind = JsonValueKind.True))
                        <> Some true)
                    || not (List.contains location [ "away_from_table"; "at_table"; "unmodeled_scene" ])
                    || (location = "at_table") <> (MotionJson.optional "workspace" action).IsSome
                then
                    invalidArg "location" "Confirm the current default-pose workspace"

            let measured = MotionJson.numbers 14 (input.GetProperty "start")
            let start, adjustments = MotionGeometry.normalize model "start" measured
            let references = MotionGeometry.references model measured start

            let goals =
                if raising then
                    CarryPolicy.candidates model
                    |> CarryPolicy.rank (MotionGeometry.bounds model) (fun _ -> 0.)
                else
                    [ destination
                      |> Option.map (DefaultPose.targetForAction model action)
                      |> Option.defaultValue model.TrainingReady ]

            if goals.IsEmpty then
                invalidOp "No forward-fold carry endpoint satisfies this model's posture requirements."

            let corridor =
                destination
                |> Option.bind (fun pose -> DefaultPose.transferRoute model start pose goals.Head)

            let liftFirst =
                corridor.IsNone
                && (destination |> Option.exists DefaultPose.isTable)
                && TableReadyLift.requiresRetraction model start (List.exactlyOne goals)

            let startBounds = MotionGeometry.bounds model start

            let floor =
                MotionGeometry.boxesFromFrames model (MotionModel.frames model start)
                |> List.find (fun (name, _) -> name = "base")
                |> snd
                |> List.minBy _.Z
                |> _.Z

            let reference =
                if sceneOverride then
                    { Tips = []; Grippers = Map.empty }
                elif raising then
                    references
                elif destination.IsSome then
                    let endpoint = MotionGeometry.references model goals.Head goals.Head

                    { Tips = []
                      Grippers =
                        references.Grippers
                        |> Map.map (fun name height -> min (floor + 0.02) (min height endpoint.Grippers[name])) }
                else
                    { Tips = []
                      Grippers = references.Grippers |> Map.map (fun _ _ -> floor + 0.02) }

            let table =
                if raising then
                    None
                elif destination.IsSome then
                    MotionJson.optional "workspace" action |> Option.map MotionGeometry.table
                else
                    Some(MotionGeometry.table (action.GetProperty "workspace"))

            let side =
                MotionJson.optional "side_limit" action
                |> Option.map MotionJson.number
                |> Option.defaultValue 1.
                |> fun x -> x - 0.02

            let rear =
                MotionJson.optional "rear_limit" action
                |> Option.map MotionJson.number
                |> Option.defaultValue 0.9
                |> fun x -> x - 0.02

            if side < 0.1 || side > 0.98 || rear < 0.1 || rear > 0.88 then
                invalidArg "corridor" "Preparation exceeds the confirmed corridor"

            let limitsFor goal : SweepLimits =
                { Forward =
                    if sceneOverride then
                        Double.PositiveInfinity
                    else
                        max startBounds.Forward (MotionGeometry.bounds model goal).Forward + 0.02
                  Side = side
                  Rear = rear
                  Floor = floor }

            let broad = goals |> List.map limitsFor |> List.maxBy _.Forward

            let requestId = MotionJson.text (action.GetProperty "request_id")

            let emit stage completed total =
                report
                    { RequestId = requestId
                      Stage = stage
                      Completed = completed
                      Total = total }

            use budget = CancellationTokenSource.CreateLinkedTokenSource cancellation
            budget.CancelAfter(TimeSpan.FromSeconds options.MaxSearchSeconds)
            let token = budget.Token
            let workers = max 1 (min 16 options.Workers)

            for index in 0..16 do
                let q = interpolate measured start (float index / 16.)

                MotionGeometry.checkFrames model (MotionModel.frames model q) (Some reference) (Some broad) table
                |> ignore

            match destination with
            | Some pose ->
                try
                    MotionGeometry.check model goals.Head (Some reference) (Some(limitsFor goals.Head)) table
                    |> ignore
                with SurfaceRejected failure ->
                    invalidOp
                        $"{DefaultPose.name pose} destination puts {failure.Part} at {failure.Height:F4} m. The global gripper minimum is {failure.Minimum:F4} m everywhere, including beside the table. Review Table settings."
            | None -> ()

            let errors = ResizeArray<string>()
            let checkedLiftRoutes = HashSet<float list list>()
            let mutable fullyChecked = 0

            let mutable accepted
                : (SweepBounds * FsMotion.CoordinatedTrajectory * SweepLimits * (int * float) option) list =
                []

            let tryCandidate (points, limits) =
                try
                    let points, corrected, maximumLift =
                        if corridor.IsSome then
                            points, 0, 0.
                        elif liftFirst then
                            TableReadyLift.checkWaypoints model points TableReadyLift.liftWaypoint token
                            points, 0, 0.
                        else
                            SurfaceClearance.raiseRoute model points token

                    let bounds =
                        MotionGeometry.checkPath model (sampled points) (Some reference) (Some limits) table token

                    let score =
                        bounds.Forward,
                        bounds.Width,
                        bounds.Rear,
                        (List.pairwise points |> List.sumBy (fun (a, b) -> distance a b))

                    Choice1Of2
                        { Points = points
                          Bounds = bounds
                          Limits = limits
                          Score = score
                          SurfaceAdjustment = if corrected > 0 then Some(corrected, maximumLift) else None }
                with
                | :? OperationCanceledException as error -> raise error
                | SurfaceRejected reason -> Choice2Of2(SurfaceClearance.describe reason)
                | MotionGeometryRejected reason -> Choice2Of2(MotionGeometry.describe reason)
                | :? InvalidOperationException as error -> Choice2Of2 error.Message
                | :? ArgumentException as error -> Choice2Of2 error.Message

            let evaluateBatch checkLimit points =
                async {
                    let! results = mapCandidates workers token tryCandidate points

                    let candidates =
                        results
                        |> List.choose (function
                            | Choice1Of2 result -> Some result
                            | Choice2Of2 error ->
                                errors.Add error
                                None)
                        |> List.distinctBy _.Points
                        |> fun candidates ->
                            match candidates with
                            | [] -> []
                            | _ ->
                                let first = candidates |> List.minBy _.Score

                                first
                                :: (candidates
                                    |> List.filter ((<>) first)
                                    |> (if destination.IsSome then
                                            List.sortBy _.Score
                                        else
                                            CarryPolicy.rank _.Bounds (fun candidate ->
                                                let _, _, _, cost = candidate.Score in cost)))

                    for candidate in candidates do
                        if fullyChecked < checkLimit then
                            token.ThrowIfCancellationRequested()

                            let dominated =
                                not accepted.IsEmpty
                                && candidate.Bounds.Forward > (accepted
                                                               |> List.map (fun (b, _, _, _) -> b.Forward)
                                                               |> List.min)
                                                              + (if destination.IsSome then 1e-7 else 0.05)
                                                              + 1e-9

                            if not dominated && (not liftFirst || checkedLiftRoutes.Add candidate.Points) then
                                fullyChecked <- fullyChecked + 1
                                emit "Retiming and checking complete trajectories" fullyChecked 8

                                try
                                    let retime =
                                        if destination |> Option.exists DefaultPose.isTable then
                                            BasicPlanner.tableReadyTrackingTiming options.TableReadyElbowRadPerSec
                                        else
                                            BasicPlanner.timing

                                    let schedule points =
                                        retime model points (600. - 0.2 * float (max 0 (List.length points - 2))) token

                                    let trajectory =
                                        try
                                            schedule candidate.Points
                                        with :? InvalidOperationException when
                                            destination |> Option.exists DefaultPose.isTable && not liftFirst ->
                                            // Keep the same joint-space path and add stops to fit the per-stage time bound.
                                            let subdivided =
                                                candidate.Points.Head
                                                :: (List.pairwise candidate.Points
                                                    |> List.collect (fun (a, b) -> [ interpolate a b 0.5; b ]))

                                            schedule subdivided

                                    if liftFirst then
                                        let liftEnd =
                                            int (Math.Round(trajectory.Stages[TableReadyLift.liftWaypoint - 1] * 120.))

                                        TableReadyLift.checkPath model trajectory.Positions liftEnd token

                                    let bounds =
                                        MotionGeometry.checkTimedPath
                                            workers
                                            model
                                            trajectory.Positions
                                            (Some reference)
                                            (Some candidate.Limits)
                                            table
                                            token
                                        |> MotionGeometry.merge candidate.Bounds

                                    MotionGeometry.checkDepthSweep model trajectory.Positions token
                                    SurfaceClearance.checkPath model trajectory.Positions token

                                    accepted <-
                                        (bounds, trajectory, candidate.Limits, candidate.SurfaceAdjustment) :: accepted
                                with
                                | :? OperationCanceledException as error -> raise error
                                | error -> errors.Add(MotionGeometry.errorText error)

                    return not accepted.IsEmpty
                }

            let evaluateUpTo checkLimit points =
                let rec batches remaining =
                    async {
                        match remaining with
                        | [] -> return not accepted.IsEmpty
                        | batch :: rest ->
                            let! found = evaluateBatch checkLimit batch

                            if found || fullyChecked >= checkLimit then
                                return found
                            else
                                return! batches rest
                    }

                points |> List.chunkBySize 96 |> batches

            let evaluate points = evaluateUpTo 8 points

            let tails prefixes =
                [ for prefix in prefixes do
                      for goal in goals do
                          let limits = limitsFor goal
                          yield prefix @ [ goal ], limits

                          for order in permutations [ 0; 1; 2; 3 ] do
                              let tail = jointStages (List.last prefix) goal order

                              if tail.Length > 1 then
                                  yield prefix @ List.tail tail, limits ]

            try
                emit "Checking direct preparation routes" 0 goals.Length
                let direct = tails [ [ start ] ]

                let routes =
                    match destination, model.TableReady with
                    | Some TableReadySplayed, Some standard ->
                        let goal = List.exactlyOne goals
                        let limits = limitsFor goal

                        let staged =
                            [ if start <> standard then
                                  yield [ start; standard; goal ], limits

                                  for order in permutations [ 0; 1; 2; 3 ] do
                                      yield (jointStages start standard order) @ [ goal ], limits ]

                        direct @ staged
                    | _ -> direct

                let! selectedRoutes =
                    async {
                        if corridor.IsSome then
                            emit "Checking sideways VR–Table ready transfer" 0 1
                            return [ corridor.Value, limitsFor goals.Head ]
                        elif not liftFirst then
                            return routes
                        else
                            emit "Lifting arms before moving to Table ready" 0 8
                            let goal = List.exactlyOne goals

                            let! candidates =
                                [ 0.02, 0.
                                  0.02, 0.02
                                  0.03, 0.04
                                  0.04, 0.04
                                  0.03, 0.06
                                  0.04, 0.06
                                  0.02, 0.08
                                  0.03, 0.12 ]
                                |> mapCandidates workers token (fun (height, outward) ->
                                    try
                                        let prefix = TableReadyLift.liftPoints model start goal height outward token
                                        let staged = tails [ prefix ]

                                        let cartesian =
                                            try
                                                [ TableReadyLift.points model start goal height outward token,
                                                  limitsFor goal ]
                                            with :? InvalidOperationException ->
                                                []

                                        Ok(cartesian @ staged)
                                    with
                                    | :? OperationCanceledException as error -> raise error
                                    | :? InvalidOperationException as error -> Error error.Message)

                            return
                                candidates
                                |> List.choose (function
                                    | Ok route -> Some route
                                    | Error reason ->
                                        errors.Add reason
                                        None)
                                |> List.concat
                    }

                // A clear-scene coordinated move lets the elbows travel alongside the shoulders.
                let preferred, remaining =
                    if
                        sceneOverride
                        && not liftFirst
                        && destination = Some TableReadySplayed
                        && table.IsNone
                    then
                        let directPoints = [ start; List.exactlyOne goals ]
                        selectedRoutes |> List.partition (fun (points, _) -> points = directPoints)
                    else
                        [], selectedRoutes

                let! directAccepted = evaluateUpTo 1 (List.truncate 1 preferred)

                if not directAccepted then
                    // Reserve part of the full-path validation budget for lift retargeting.
                    let! _ = evaluateUpTo (if liftFirst then 4 else 8) remaining
                    ()

                if corridor.IsSome && accepted.IsEmpty then
                    invalidOp ("Sideways VR–Table ready transfer rejected. " + String.concat "; " errors)

                if liftFirst && accepted.IsEmpty && fullyChecked < 8 then
                    emit "Checking retargeted elbow lifts" 0 1
                    let goal = List.exactlyOne goals

                    let! candidates =
                        [ 0.06, 0.09, 0.60
                          0.04, 0.09, 0.60
                          0.02, 0.09, 0.60
                          0.04, 0.09, 0.45
                          0.02, 0.06, 0.60
                          0.02, 0.09, 0.45 ]
                        |> mapCandidates workers token (fun (height, outward, orientationFraction) ->
                            try
                                let lift =
                                    TableReadyLift.retargetedLiftPoints
                                        model
                                        start
                                        goal
                                        height
                                        outward
                                        orientationFraction
                                        token

                                Ok(lift @ [ goal ], limitsFor goal)
                            with
                            | :? OperationCanceledException as error -> raise error
                            | :? InvalidOperationException as error -> Error error.Message)

                    let routes =
                        candidates
                        |> List.choose (function
                            | Ok route -> Some route
                            | Error error ->
                                errors.Add("Retargeted lift: " + error)
                                None)

                    let! _ = evaluateUpTo 6 routes

                    if accepted.IsEmpty then
                        let! _ = evaluate selectedRoutes
                        ()

                // Give a hand room to pass a local return mid-sweep. Both endpoints
                // stay exact. The ordinary shortlist, retiming and swept checks apply.
                if not liftFirst && model.DepthScene.IsSome && accepted.IsEmpty && fullyChecked < 8 then
                    emit "Checking lateral detours around stereo returns" 0 1
                    let goal = List.exactlyOne goals

                    let detours =
                        [ for left, right in [ true, false; false, true; true, true ] do
                              for outward in [ 12.; 24.; 36. ] do
                                  for back in [ 0.; 10.; 20. ] do
                                      let intermediate phase =
                                          let amount = sin (Math.PI * phase)

                                          interpolate start goal phase
                                          |> List.mapi (fun i q ->
                                              let moving = if i < 7 then left else right
                                              let sign = if i < 7 then -1. else 1.

                                              let offset =
                                                  match i % 7 with
                                                  | 0 -> back
                                                  | 1 -> outward
                                                  | _ -> 0.

                                              if moving then q + sign * amount * radians offset else q)

                                      yield
                                          [ start; intermediate 0.25; intermediate 0.5; intermediate 0.75; goal ],
                                          limitsFor goal ]

                    let! _ = evaluate detours
                    ()

                if
                    not liftFirst
                    && accepted.IsEmpty
                    && (raising || destination.IsSome)
                    && fullyChecked < 8
                then
                    emit "Calculating measured upward and sideways lifts" 0 18

                    let! adaptive =
                        [ for ratio in [ 1.; 2.; 3.; 4.; 5.; 6. ] do
                              for height in [ 0.04; 0.08; 0.12 ] do
                                  yield height, ratio ]
                        |> mapCandidates workers token (fun (height, ratio) ->
                            try
                                let points = cartesianLift model start height ratio token

                                MotionGeometry.checkPath
                                    model
                                    (sampled points)
                                    (Some reference)
                                    (Some broad)
                                    table
                                    token
                                |> ignore

                                Ok points
                            with
                            | :? OperationCanceledException as error -> raise error
                            | error -> Error(MotionGeometry.errorText error))

                    for result in adaptive do
                        match result with
                        | Error error -> errors.Add("Measured lift: " + error)
                        | Ok _ -> ()

                    let prefixes = adaptive |> List.choose Result.toOption

                    if prefixes.IsEmpty then
                        let reason =
                            adaptive
                            |> List.choose (function
                                | Error error -> Some error
                                | _ -> None)
                            |> List.tryHead
                            |> Option.defaultValue "No feasible lift"

                        emit ("Measured lifts rejected: " + reason.Substring(0, min 150 reason.Length)) 18 18

                    let! _ = evaluate (tails prefixes)
                    ()

                let mutable beam = [ [ start ] ]

                for depth in 0..2 do
                    if not liftFirst && accepted.IsEmpty && fullyChecked < 8 && not beam.IsEmpty then
                        emit "Searching coordinated shoulder and elbow stages" depth 3

                        let nodes =
                            [ for prefix in beam do
                                  for goal, attitude in coordinated goals (List.last prefix) do
                                      yield prefix, goal, attitude ]

                        let! results =
                            nodes
                            |> mapCandidates workers token (fun (prefix, goal, attitude) ->
                                try
                                    let edge =
                                        if attitude then
                                            attitudeStages model (List.last prefix) goal
                                        else
                                            [ List.last prefix; goal ]

                                    let points = prefix @ List.tail edge

                                    let bounds =
                                        MotionGeometry.checkPath
                                            model
                                            (sampled points)
                                            (Some reference)
                                            (Some broad)
                                            table
                                            token

                                    let height =
                                        MotionGeometry.tips model (List.last points) |> List.map _.Z |> List.min

                                    if height < 0.03 then
                                        None
                                    else
                                        Some((bounds.Forward, -height, bounds.Rear, bounds.Width), points)
                                with
                                | :? OperationCanceledException as error -> raise error
                                | SurfaceRejected _ -> None
                                | MotionGeometryRejected reason -> None
                                | :? InvalidOperationException -> None
                                | :? ArgumentException -> None)

                        beam <- results |> List.choose id |> List.sortBy fst |> List.truncate 8 |> List.map snd
                        let! _ = evaluate (tails beam)
                        ()
            with
            | :? OperationCanceledException when not cancellation.IsCancellationRequested ->
                errors.Add "Preparation search reached its bounded time budget"
            | :? AggregateException as error when
                error.Flatten().InnerExceptions
                |> Seq.forall (fun inner -> inner :? OperationCanceledException)
                ->
                cancellation.ThrowIfCancellationRequested()
                errors.Add "Preparation search reached its bounded time budget"


            cancellation.ThrowIfCancellationRequested()

            if accepted.IsEmpty then
                let details =
                    errors
                    |> Seq.countBy id
                    |> Seq.sortByDescending snd
                    |> Seq.truncate 3
                    |> Seq.map (fun (error, count) -> $"{count} × {error}")
                    |> String.concat "; "

                invalidOp (
                    (if destination.IsSome then
                         (if liftFirst then
                              "No validated lift-first route to "
                          else
                              "No validated compact route to ")
                         + DefaultPose.name destination.Value
                         + ". "
                     elif raising then
                         "No validated forward-fold carry route. "
                     else
                         "No validated table-aware operating route. ")
                    + details
                )

            let bounds, trajectory, limits, surfaceAdjustment =
                accepted
                |> (if destination.IsSome then
                        List.sortBy (fun (bounds, trajectory, _, _) ->
                            bounds.Forward, bounds.Width, bounds.Rear, trajectory.Duration)
                    else
                        CarryPolicy.rank (fun (bounds, _, _, _) -> bounds) (fun (_, trajectory, _, _) ->
                            trajectory.Duration))
                |> List.head

            // An explicit scene override publishes the validated forward sweep in the preview.
            let limits =
                if sceneOverride then
                    { limits with
                        Forward = bounds.Forward + 0.000001 }
                else
                    limits

            emit "Plan calculated; waiting for robot acceptance" 1 1
            let samples = trajectory.Positions |> List.toArray

            let links =
                [ for index in 0..32 do
                      yield
                          MotionGeometry.links
                              model
                              samples[int (Math.Round(float index * float (samples.Length - 1) / 32.))] ]

            let grippers =
                references.Grippers
                |> Map.toList
                |> List.map (fun (name, height) -> name, MotionResult.value height)
                |> MotionResult.objectOf

            let normalization =
                MotionResult.objectOf
                    [ "measured_start", MotionResult.value measured
                      "boundary_adjustments", MotionResult.value adjustments
                      "tip_height_change_mm",
                      MotionResult.value (
                          List.map2
                              (fun (a: FsIK.Vec3) (b: FsIK.Vec3) -> (a.Z - b.Z) * 1000.)
                              (MotionGeometry.tips model start)
                              (MotionGeometry.tips model measured)
                      )
                      "tip_height_reference", MotionResult.value references.Tips
                      "gripper_height_reference", grippers ]

            let preview =
                MotionResult.objectOf
                    [ "carry_policy", MotionResult.value (CarryPolicy.identifier policy)
                      "profile", MotionResult.value kind
                      "model_id", MotionResult.value model.Id
                      "start", MotionResult.value start
                      "target", MotionResult.value (List.last trajectory.Positions)
                      "duration", MotionResult.value trajectory.Duration
                      "stages", MotionResult.value trajectory.Stages
                      "bounds", MotionResult.value bounds
                      "limits", MotionResult.value limits
                      "links", MotionResult.value links
                      "normalization", normalization
                      "minimum_gripper_heights",
                      (reference.Grippers
                       |> Map.toList
                       |> List.map (fun (name, height) -> name, MotionResult.value height)
                       |> MotionResult.objectOf
                       |> fun item -> item :> System.Text.Json.Nodes.JsonNode)
                      "preparation_binding", MotionResult.raw (action.GetProperty "preparation_binding") ]

            if liftFirst then
                preview["motion_order"] <-
                    MotionResult.value
                        {| policy = TableReadyLift.policy
                           lift_end_seconds = trajectory.Stages[TableReadyLift.liftWaypoint - 1]
                           transfer_end_seconds =
                            trajectory.Stages[min (trajectory.Stages.Length - 1) (2 * TableReadyLift.liftWaypoint - 1)] |}

            surfaceAdjustment
            |> Option.iter (fun (count, maximumLift) ->
                preview["surface_adjustment"] <-
                    MotionResult.value
                        {| version = SurfacePolicy.Version
                           corrected_waypoints = count
                           maximum_lift_m = maximumLift |})

            if (MotionJson.optional "table_ready_goal_height" action).IsSome then
                let _, lowest =
                    SurfaceClearance.fullArmLowest model (MotionModel.frames model (List.last trajectory.Positions))

                preview["table_ready_surface"] <- MotionResult.value lowest

            if table.IsSome then
                preview["workspace"] <- MotionResult.raw (action.GetProperty "workspace")

            if destination.IsSome then
                preview["default_pose_policy"] <- MotionResult.value DefaultPose.policy

            let extras =
                [ "carry_policy", MotionResult.value (CarryPolicy.identifier policy)
                  "preparation_profile", MotionResult.value kind
                  "request_id", MotionResult.value requestId
                  "preparation_preview", preview
                  "preparation_binding", MotionResult.raw (action.GetProperty "preparation_binding") ]

            let extras =
                if destination.IsSome then
                    [ "default_pose_policy", MotionResult.value DefaultPose.policy ]
                    @ (if destination = Some VrReady || PoseSceneOverride.enabled action then
                           let threshold = MotionJson.number (context.GetProperty "default_contact_threshold")

                           if threshold <= 0. then
                               invalidArg "context" "Positive contact guard required"

                           [ "rest_contact_threshold", MotionResult.value threshold ]
                       else
                           [])
                    @ extras
                else
                    extras

            let extras =
                if PoseSceneOverride.enabled action then
                    preview["pose_scene_override_policy"] <- MotionResult.value PoseSceneOverride.policy

                    ("pose_scene_override_policy", MotionResult.value PoseSceneOverride.policy)
                    :: extras
                else
                    extras

            return MotionResult.create model request trajectory.Positions adjustments extras
        }
