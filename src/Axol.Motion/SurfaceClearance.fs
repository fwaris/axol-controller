namespace Axol.Motion

open System
open System.Threading
open FsIK

type SurfaceViolation =
    { Part: string
      Height: float
      Minimum: float }

exception SurfaceRejected of SurfaceViolation
exception SurfaceReserveRejected of SurfaceViolation * reserve: float

/// SDK mesh hulls include both ends of jaw travel. Their minimum bounds every opening.
module SurfaceClearance =
    let minimum (model: MotionModel) =
        model.MinimumTipHeight |> Option.map (fun h -> h + SurfacePolicy.Margin)

    let private lowestVertex model frame points =
        if model.RustNumerics then
            (NativeFrames.vertexBounds true frame points)[2]
        else
            points
            |> List.map (fun p -> (Geometry.add frame.Position (Geometry.rotate frame.Orientation p)).Z)
            |> List.min

    let lowestGripper (model: MotionModel) (frames: Map<string, Pose>) =
        if
            model.Surfaces.Length <> 6
            || model.Surfaces |> List.exists (fun p -> p.Vertices.IsEmpty)
        then
            invalidOp "Full gripper surface geometry unavailable; reconnect matching app and adapter"

        model.Surfaces
        |> List.map (fun part ->
            let frame = frames[part.Link]

            part.Name, lowestVertex model frame part.Vertices)
        |> List.minBy snd

    let private minByHeight a b = if snd a <= snd b then a else b

    let elbowHeight (model: MotionModel) (frames: Map<string, Pose>) side =
        let link = side + "_e2"

        let envelope =
            model.Envelope
            |> List.tryFind (fun part -> part.Link = link && part.Corners.Length = 8)
            |> Option.defaultWith (fun () -> invalidOp $"Missing modeled {side} elbow envelope")

        let frame = frames[link]

        lowestVertex model frame envelope.Corners

    let private lowestElbow model frames =
        minByHeight ("left_elbow", elbowHeight model frames "left") ("right_elbow", elbowHeight model frames "right")

    let lowest (model: MotionModel) frames =
        minByHeight (lowestGripper model frames) (lowestElbow model frames)

    /// Same moving link boxes and full-jaw hulls used by Jetson arm_surface_lows.
    let armLowest model frames side =
        let frameLow link points =
            let frame = Map.find link frames

            lowestVertex model frame points

        let gripper = side + "_gripper"
        let hulls = model.Surfaces |> List.filter (fun part -> part.Link = gripper)

        if hulls.Length <> 3 || hulls |> List.exists (fun hull -> hull.Vertices.IsEmpty) then
            invalidOp "Full gripper surface geometry unavailable"

        [ yield! hulls |> List.map (fun hull -> hull.Name, frameLow gripper hull.Vertices)
          yield side + "_elbow", elbowHeight model frames side
          for suffix in [ "s2"; "s3"; "e1"; "w0"; "w1"; "w2" ] do
              let link = side + "_" + suffix
              let box = model.Envelope |> List.find (fun part -> part.Link = link)
              yield link, frameLow link box.Corners ]
        |> List.minBy snd

    let fullArmLowest model frames =
        minByHeight (armLowest model frames "left") (armLowest model frames "right")

    let describe (failure: SurfaceViolation) =
        $"Scene height clearance: {failure.Part} reaches {failure.Height:F4} m; requires {failure.Minimum:F4} m including 10 mm clearance. Hold retained; supervised recovery required if already below the floor."

    let describeReserve (failure: SurfaceViolation) reserve =
        $"Task planning clearance: {failure.Part} reaches {failure.Height:F6} m; needs {failure.Minimum:F4} m ({failure.Minimum - reserve:F4} m live limit + {reserve * 1000.:F0} mm execution reserve); short by {(failure.Minimum - failure.Height) * 1000.:F3} mm."

    let private checkFramesWith lowest (model: MotionModel) frames =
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

    let checkFrames model frames = checkFramesWith lowest model frames

    let checkElbows model frames =
        checkFramesWith lowestElbow model frames

    let checkPose model q =
        checkFrames model (MotionModel.frames model q)

    /// The controller linearly interpolates joint samples. A sum of link lengths
    /// bounds each vertex's displacement under every upstream joint rotation.
    let private checkPathWith lowest (model: MotionModel) (rows: float list list) (token: CancellationToken) =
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
                        invalidOp "Cannot certify scene height clearance between trajectory samples"

                    let middle = List.map2 (fun x y -> (x + y) * 0.5) a b
                    let hm = height middle
                    interval (depth + 1) a ha middle hm
                    interval (depth + 1) middle hm b hb

            let certify =
                if model.RustNumerics then
                    NativeCollision.certifySurface height floor model.SurfaceRadius 16u
                else
                    interval 0

            match rows with
            | [] -> invalidArg "rows" "A complete surface path is required"
            | first :: rest ->
                rest
                |> List.fold
                    (fun (previous, low) q ->
                        let current = height q
                        certify previous low q current
                        q, current)
                    (first, height first)
                |> ignore


    [<Struct; System.Runtime.InteropServices.StructLayout(System.Runtime.InteropServices.LayoutKind.Sequential)>]
    type internal Hull =
        { Frame: unativeint
          Offset: unativeint
          Count: unativeint }

    [<System.Runtime.InteropServices.UnmanagedFunctionPointer(System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    type private Cancel = delegate of unit -> int

    [<System.Runtime.InteropServices.DllImport("axol_camera",
                                               CallingConvention =
                                                   System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    extern int private axol_check_surface_path(
        NativeFrames.Mounted[] tree,
        unativeint n,
        Hull[] hulls,
        unativeint nh,
        NativePairs.Point[] points,
        unativeint nv,
        float[] path,
        unativeint count,
        float floor,
        float radius,
        int& limiting,
        float& low,
        Cancel cancelled
    )

    type internal HullScene =
        { Tree: NativeFrames.Mounted array
          Hulls: Hull array
          Names: string array
          Points: NativePairs.Point array }

    let private hullScenes =
        System.Runtime.CompilerServices.ConditionalWeakTable<MotionModel, HullScene>()

    let private packHulls (model: MotionModel) =
        let tree, links = NativeFrames.tree model.Robot model.NativeJoints
        let points = ResizeArray<NativePairs.Point>()

        let shape name link (vertices: Vec3 list) =
            if vertices.IsEmpty then
                invalidOp "Empty moving part geometry"

            let index = Array.findIndex ((=) link) links
            let offset = points.Count

            for v in vertices do
                points.Add { X = v.X; Y = v.Y; Z = v.Z }

            name,
            { Frame = unativeint index
              Offset = unativeint offset
              Count = unativeint vertices.Length }

        let shapes =
            [| for side in [ "left"; "right" ] do
                   let gripper = side + "_gripper"
                   let hulls = model.Surfaces |> List.filter (fun h -> h.Link = gripper)

                   if hulls.Length <> 3 then
                       invalidOp "Full gripper surface geometry unavailable"

                   for h in hulls do
                       yield shape h.Name h.Link h.Vertices

                   let elbow =
                       model.Envelope
                       |> List.find (fun h -> h.Link = side + "_e2" && h.Corners.Length = 8)

                   yield shape (side + "_elbow") elbow.Link elbow.Corners

                   for suffix in [ "s2"; "s3"; "e1"; "w0"; "w1"; "w2" ] do
                       let link = side + "_" + suffix
                       let box = model.Envelope |> List.find (fun part -> part.Link = link)
                       yield shape link link box.Corners |]

        let names, hulls = Array.unzip shapes

        { Tree = tree
          Hulls = hulls
          Names = names
          Points = points.ToArray() }

    let internal taskHulls model =
        hullScenes.GetValue(model, fun key -> packHulls key)

    [<System.Runtime.InteropServices.DllImport("axol_camera",
                                               CallingConvention =
                                                   System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    extern int private axol_scene_wrist(
        NativeIk.ChainHandle chain,
        float[] state,
        unativeint offset,
        float[] goal,
        float[] lower,
        float[] upper,
        float[] settings,
        int iterations,
        float lift,
        NativeFrames.Mounted[] tree,
        unativeint count,
        Hull[] hulls,
        unativeint nh,
        NativePairs.Point[] points,
        unativeint nv,
        float floor,
        NativePairs.Shape[] shapes,
        unativeint ns,
        NativePairs.BoxShape[] boxes,
        unativeint nb,
        NativePairs.Rule[] rules,
        unativeint nc,
        unativeint nr,
        float reserve,
        Cancel cancel,
        [<System.Runtime.InteropServices.Out>] float[] output
    )

    let internal fitTaskWrist
        model
        side
        offset
        chain
        (state: float list)
        (goal: Pose)
        floor
        (options: Options)
        lift
        (token: CancellationToken)
        =
        if
            state.Length <> 14
            || (offset, side) <> (0, "left") && (offset, side) <> (7, "right")
        then
            invalidArg "state" "Invalid task wrist configuration"

        let scene = hullScenes.GetValue(model, fun key -> packHulls key)
        // packHulls emits the ten calibrated shapes for each arm in profile order.
        let hulls = if offset = 0 then scene.Hulls[..9] else scene.Hulls[10..]
        let limits = model.Limits[offset .. offset + 6]
        let p, r = goal.Position, goal.Orientation
        let output = Array.zeroCreate<float> 7

        let shapes, boxes, rules, capsules, reserve =
            match MotionModel.activeRepair model side with
            | None -> [||], [||], [||], 0, 0.
            | Some repair ->
                let _, links = NativeFrames.tree model.Robot model.NativeJoints

                let shapes, boxes, rules =
                    NativePairs.pack links model.Shapes model.BoxShapes (repair.Capsules @ repair.Boxes)

                shapes, boxes, rules, repair.Capsules.Length, repair.Reserve

        let code =
            axol_scene_wrist (
                NativeIk.taskHandle chain,
                List.toArray state,
                unativeint offset,
                [| p.X; p.Y; p.Z; r.W; r.X; r.Y; r.Z |],
                (limits |> List.map _.Lower |> Array.ofList),
                (limits |> List.map _.Upper |> Array.ofList),
                [| options.PositionTolerance
                   options.OrientationTolerance
                   options.MaxStep
                   options.OrientationWeight |],
                options.MaxIterations,
                lift,
                scene.Tree,
                unativeint scene.Tree.Length,
                hulls,
                unativeint hulls.Length,
                scene.Points,
                unativeint scene.Points.Length,
                floor,
                shapes,
                unativeint shapes.Length,
                boxes,
                unativeint boxes.Length,
                rules,
                unativeint capsules,
                unativeint rules.Length,
                reserve,
                Cancel(fun () -> if token.IsCancellationRequested then 1 else 0),
                output
            )

        token.ThrowIfCancellationRequested()

        match code with
        | 0 -> Some(List.ofArray output)
        | 1 -> None
        | _ -> invalidOp "Invalid task wrist scene"

    let checkFullArmPath model (rows: float list list) (token: CancellationToken) =
        match minimum model with
        | None -> ()
        | Some floor when model.RustNumerics && NativeFrames.isCanonical model.FrameProvider ->
            token.ThrowIfCancellationRequested()

            if rows.IsEmpty || rows |> List.exists (fun q -> q.Length <> 14) then
                invalidArg "rows" "A complete 14-joint surface path is required"

            let scene = hullScenes.GetValue(model, fun key -> packHulls key)
            let mutable part = -1
            let mutable low = 0.

            let code =
                axol_check_surface_path (
                    scene.Tree,
                    unativeint scene.Tree.Length,
                    scene.Hulls,
                    unativeint scene.Hulls.Length,
                    scene.Points,
                    unativeint scene.Points.Length,
                    Array.concat (rows |> List.map List.toArray),
                    unativeint rows.Length,
                    floor,
                    model.SurfaceRadius,
                    &part,
                    &low,
                    Cancel(fun () -> if token.IsCancellationRequested then 1 else 0)
                )

            match code with
            | 0 -> ()
            | 1 ->
                raise (
                    SurfaceRejected
                        { Part = scene.Names[part]
                          Height = low
                          Minimum = floor }
                )
            | 2 -> raise (OperationCanceledException(token))
            | 3 -> invalidOp "Cannot certify scene height clearance between trajectory samples"
            | _ -> invalidOp "Invalid full-arm surface path or collision profile"
        | Some _ -> checkPathWith fullArmLowest model rows token


    let checkPath model rows token = checkPathWith lowest model rows token

    let private reserved reserve (model: MotionModel) check =
        if not (Double.IsFinite reserve) || reserve < 0. then
            invalidArg "reserve" "A finite nonnegative planning reserve is required"

        let planning =
            { model with
                MinimumTipHeight = model.MinimumTipHeight |> Option.map ((+) reserve) }

        try
            check planning
        with SurfaceRejected failure when reserve > 0. ->
            raise (SurfaceReserveRejected(failure, reserve))

    let checkPoseWithReserve reserve model q =
        reserved reserve model (fun planning -> checkPose planning q)

    let checkPathWithReserve reserve model rows token =
        reserved reserve model (fun planning -> checkPath planning rows token)

    /// Stable part order for independently audited entry into the extra planning reserve.
    let partHeights (model: MotionModel) q =
        let frames = MotionModel.frames model q

        (model.Surfaces
         |> List.map (fun part ->
             let pose = frames[part.Link]

             part.Vertices
             |> List.map (fun p -> (Geometry.add pose.Position (Geometry.rotate pose.Orientation p)).Z)
             |> List.min))
        @ [ elbowHeight model frames "left"; elbowHeight model frames "right" ]

    /// Only for a stationary short task cycle already above the unchanged live floor.
    /// Each low part must rise from its measured envelope; the stopped destination
    /// must establish the full reserve. No permission to recover from below the floor.
    let checkReserveEntryPath reserve requireEnd (model: MotionModel) rows (token: CancellationToken) =
        checkPath model rows token

        let required =
            minimum model
            |> Option.map ((+) reserve)
            |> Option.defaultWith (fun () -> invalidOp "Reserve entry requires scene clearance")

        let initial = partHeights model rows.Head

        let bounds =
            initial |> List.map (fun h -> if h < required then h - 0.000001 else required)

        let inspect q =
            token.ThrowIfCancellationRequested()
            let heights = partHeights model q

            if List.exists2 (fun h bound -> h < bound - 1e-10) heights bounds then
                invalidOp "Clearance entry lowers a part below its starting envelope"

            heights

        let rec interval depth a ha b hb =
            let lower =
                List.map3 (fun x y original -> if min x y >= required then required else original) ha hb bounds

            // FK height's second derivative is bounded by radius * summed
            // joint travel squared. A chord can deviate by at most M / 8.
            // Unlike a first-derivative ball, this certifies a rising endpoint
            // without exponential refinement around stationary low parts.
            let travel = List.map2 (fun x y -> abs (x - y)) a b |> List.sum
            let displacement = model.SurfaceRadius * travel * travel / 8.

            if
                List.map3 (fun x y bound -> min x y - displacement < bound) ha hb lower
                |> List.exists id
            then
                if depth >= 16 then
                    invalidOp "Cannot certify clearance entry between samples"

                let middle = List.map2 (fun x y -> (x + y) * 0.5) a b
                let hm = inspect middle
                interval (depth + 1) a ha middle hm
                interval (depth + 1) middle hm b hb

        rows.Tail
        |> List.fold
            (fun (a, ha) b ->
                let hb = inspect b

                if
                    List.map3
                        (fun original x y ->
                            original < required && y < (if x >= required then required else x - 0.000001))
                        initial
                        ha
                        hb
                    |> List.exists id
                then
                    invalidOp "Clearance entry must raise low parts monotonically"

                interval 0 a ha b hb
                b, hb)
            (rows.Head, inspect rows.Head)
        |> ignore

        if
            requireEnd
            && (partHeights model (List.last rows) |> List.exists (fun h -> h < required))
        then
            invalidOp "Short move cannot establish the full 5 mm execution reserve; hold retained"

    let checkElbowPath model rows token =
        checkPathWith lowestElbow model rows token

    let private elbowDetour (model: MotionModel) floor side offset (original: float list) (token: CancellationToken) =
        let originalFrames = MotionModel.frames model original
        let initialHeight = elbowHeight model originalFrames side

        if initialHeight >= floor || initialHeight < floor - 0.015 then
            invalidOp "Predicted elbow is outside the bounded splay repair range"

        let sign = if offset = 0 then 1. else -1.
        let link = side + "_e2"
        let originalY = originalFrames[link].Position.Y
        let originalHand = originalFrames[side + "_gripper"]

        let target =
            { originalHand with
                Position = Geometry.add originalHand.Position (Geometry.v 0. 0. 0.0001) }

        let chain = if offset = 0 then model.Left else model.Right
        let seed = original |> List.skip offset |> List.take 7

        let options =
            { Solver.defaults with
                PositionTolerance = 0.00004
                OrientationTolerance = Math.PI / 1800.
                MaxIterations = 60 }

        [ for joint in 0..3 do
              for delta in [ -0.045; 0.045; -0.09; 0.09; -0.15; 0.15 ] do
                  token.ThrowIfCancellationRequested()

                  let perturbed =
                      seed
                      |> List.mapi (fun i value ->
                          let bound = model.Limits[offset + i]
                          Math.Clamp(value + (if i = joint then delta else 0.), bound.Lower, bound.Upper))

                  match NativeIk.solveNear options 0.2 chain target perturbed with
                  | Failed _ -> ()
                  | Solved solution ->
                      let changes = List.map2 (fun a b -> abs (a - b)) seed solution.Angles

                      if List.max changes <= 0.18 then
                          let candidate =
                              List.take offset original @ solution.Angles @ List.skip (offset + 7) original

                          let frames = MotionModel.frames model candidate
                          let outward = sign * (frames[link].Position.Y - originalY)

                          if
                              outward > 0.00001
                              && outward <= 0.06
                              && elbowHeight model frames side >= floor + 0.002
                          then
                              yield List.sumBy (fun d -> d * d) changes, candidate ]
        |> List.sortBy fst
        |> List.tryHead
        |> Option.map snd
        |> Option.defaultWith (fun () -> invalidOp "No bounded outward elbow correction meets scene height clearance")

    let private liftPose repairElbows (model: MotionModel) desired (original: float list) (token: CancellationToken) =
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
                |> List.collect _.Vertices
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

                match NativeIk.solveNear options 0.5 chain target seed with
                | Failed _ -> invalidOp "Cannot lift prediction within the gripper surface correction bound"
                | Solved result ->
                    q <-
                        if offset = 0 then
                            result.Angles @ List.skip 7 q
                        else
                            List.take 7 q @ result.Angles

            let splay =
                repairElbows && elbowHeight model (MotionModel.frames model q) side < floor

            if splay then
                q <- elbowDetour model floor side offset q token

            if splay || lift > 0. then
                let actual = (MotionModel.frames model q)[side + "_gripper"]
                let delta = Geometry.subtract actual.Position frame.Position

                let relative =
                    Geometry.multiply (Geometry.conjugate frame.Orientation) actual.Orientation

                let angle = 2. * acos (min 1. (abs relative.W))

                if
                    sqrt (delta.X * delta.X + delta.Y * delta.Y) > 0.001
                    || delta.Z < -1e-9
                    || delta.Z > 0.030
                    || angle > Math.PI / 180.
                    || (splay && lift = 0. && Geometry.norm delta > 0.001)
                then
                    invalidOp "Surface correction exceeds horizontal, vertical or orientation bounds"

                maximumLift <- max maximumLift delta.Z

        checkPose model q
        let _, low = lowest model (MotionModel.frames model q)

        if low < desired - 1e-9 then
            invalidOp "Lifted waypoint did not achieve the required surface height"

        q, maximumLift

    let private approach (model: MotionModel) floor (start: float list) (first: float list) token =
        let arms row =
            List.take 7 row @ (row |> List.skip 8 |> List.take 7)

        let measured, predicted = arms start, arms first
        let _, rawGripper = lowestGripper model (MotionModel.frames model predicted)

        if rawGripper >= floor - 0.0299 then
            None
        else
            // This is only a stationary approach to the first prediction. Keep the measured jaws.
            [ 0.75; 0.5; 0.375; 0.25; 0.125; 0.0625 ]
            |> List.tryPick (fun fraction ->
                let target = List.map2 (fun a b -> a + fraction * (b - a)) measured predicted
                let moved = List.map2 (fun a b -> abs (a - b)) measured target |> List.max

                if
                    moved < Math.PI / 360.
                    || snd (lowest model (MotionModel.frames model target)) < floor + 0.002
                then
                    None
                else
                    try
                        checkPath model [ measured; target ] token
                        Some(List.take 7 target @ [ start[7] ] @ List.skip 7 target @ [ start[15] ], fraction)
                    with
                    | SurfaceRejected _
                    | :? InvalidOperationException -> None)

    /// Preserve the original jaws and ordered prefix, or hold the observed jaws on a partial approach.
    let repairWithApproach
        (model: MotionModel)
        (start: float list option)
        (rows: float list list)
        (token: CancellationToken)
        =
        let arms row =
            List.take 7 row @ (row |> List.skip 8 |> List.take 7)

        let native (q: float list) (row: float list) =
            List.take 7 q @ [ row[7] ] @ (q |> List.skip 7) @ [ row[15] ]

        let adjust row =
            match minimum model with
            | None -> row
            | Some floor -> liftPose true model floor (arms row) token |> fst |> (fun q -> native q row)

        match minimum model with
        | None -> rows, rows.Length, None
        | Some floor ->
            let rec collect accepted rest =
                match rest with
                | [] -> List.rev accepted, rows.Length, None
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
                        | [] ->
                            match start |> Option.bind (fun observed -> approach model floor observed row token) with
                            | Some(target, fraction) -> List.replicate rows.Length target, 1, Some fraction
                            | None -> invalidOp ("No safe task prefix meets scene height clearance: " + reason)
                        | last :: _ -> List.rev accepted @ List.replicate rest.Length last, accepted.Length, None

            collect [] rows

    let repair model rows token =
        let repaired, count, _ = repairWithApproach model None rows token
        repaired, count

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
                liftPose false model (floor + 0.002) (at phase) token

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
                | _ -> invalidOp "No bounded upward detour meets the scene height minimum"

            refine 0 anchors
