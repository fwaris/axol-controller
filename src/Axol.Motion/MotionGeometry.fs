namespace Axol.Motion

open System
open System.Threading
open FsIK
open FsMotion

type TableBounds =
    { Height: float
      Near: float
      Far: float
      Right: float
      Left: float }

type SweepBounds =
    { Forward: float
      Rear: float
      Left: float
      Right: float
      Width: float
      MinimumZ: float }

type SweepLimits =
    { Forward: float
      Side: float
      Rear: float
      Floor: float }

type HeightReference =
    { Tips: float list
      Grippers: Map<string, float> }

type BoundaryAdjustment =
    { Joint: string
      Source: string
      MeasuredDeg: float
      PlannedDeg: float }

type GeometryFailure =
    | JointLimit of int * float
    | SdkClearance of string * string * float * float
    | CrossArmClearance of float
    | GripperIntersection of string * string
    | SweptLimit of string
    | LoweredHand of string * float * float
    | LoweredGripper of string * float * float
    | TableIntersection of string
    | FloorIntersection of string
    | TipHeightBelowFloor of finger: string * height: float * minimum: float

exception MotionGeometryRejected of GeometryFailure

module MotionGeometry =
    let describe (failure: GeometryFailure) : string =
        match failure with
        | SdkClearance(first, second, distance, minimum) ->
            $"Modeled clearance {first} / {second} is {(minimum - distance) * 1000.:F3} mm short ({distance * 1000.:F3} mm; requires {minimum * 1000.:F3} mm)."
        | JointLimit(index, angle) -> $"Joint {index} exceeds its model limit ({angle:F6} rad)."
        | CrossArmClearance distance -> $"Cross-arm clearance is {distance * 1000.:F3} mm; requires 100 mm."
        | GripperIntersection(first, second) -> $"The open-gripper envelope {first} intersects {second}."
        | SweptLimit direction -> $"The planned sweep exceeds the confirmed {direction} clearance."
        | LoweredHand(side, height, minimum) ->
            $"{side} hand lowers to {height:F6} m below its {minimum:F6} m starting height."
        | LoweredGripper(name, height, minimum) ->
            $"{name} lowers to {height:F6} m below its {minimum:F6} m starting envelope."
        | TableIntersection name -> $"{name} intersects the confirmed tabletop clearance."
        | FloorIntersection name -> $"{name} intersects the modeled floor clearance."
        | TipHeightBelowFloor(finger, height, minimum) ->
            $"Fingertip height: {finger} center {height:F3} m is below the {minimum:F3} m minimum. No movement authorized; a safe recovery is required if the current pose is already below the limit."

    let rec errorText (error: exn) : string =
        match error with
        | MotionGeometryRejected failure -> describe failure
        | SurfaceRejected failure -> SurfaceClearance.describe failure
        | SurfaceReserveRejected(failure, reserve) -> SurfaceClearance.describeReserve failure reserve
        | :? AggregateException as aggregate ->
            aggregate.Flatten().InnerExceptions
            |> Seq.map errorText
            |> Seq.distinct
            |> Seq.truncate 3
            |> String.concat "; "
        | _ -> error.Message

    let private transform (pose: Pose) (p: Vec3) =
        Geometry.add pose.Position (Geometry.rotate pose.Orientation p)

    /// Check both fingers for every jaw opening, without requiring calibration
    /// or changing the jaws. Their prismatic travel is linear, so its endpoint
    /// heights bound every intermediate opening at this arm configuration.
    let checkTipHeight (model: MotionModel) (frames: Map<string, Pose>) : unit =
        SurfaceClearance.checkFrames model frames

    let tipsFromFrames (frames: Map<string, Pose>) : Vec3 list =
        [ for side in [ "left"; "right" ] -> transform frames[side + "_gripper"] (Geometry.v 0. 0. -0.145) ]

    let tips (model: MotionModel) (q: float list) =
        MotionModel.frames model q |> tipsFromFrames

    let normalize (model: MotionModel) source (q: float list) =
        if q.Length <> 14 || not (List.forall Double.IsFinite q) then
            invalidArg "start" "Fourteen finite joints required"

        let corrections =
            List.zip3 model.NativeJoints model.Limits q
            |> List.choose (fun (name, limit, value) ->
                if value < limit.Lower - Math.PI / 900. || value > limit.Upper + Math.PI / 900. then
                    invalidArg source $"Measured joint {name} exceeds the 0.2-degree boundary allowance"

                let target = Math.Clamp(value, limit.Lower, limit.Upper)

                if target = value then
                    None
                else
                    Some
                        { Joint = name
                          Source = source
                          MeasuredDeg = value * 180. / Math.PI
                          PlannedDeg = target * 180. / Math.PI })

        List.map2 (fun limit value -> Math.Clamp(value, limit.Lower, limit.Upper)) model.Limits q, corrections

    let boxesFromFrames (model: MotionModel) (frames: Map<string, Pose>) =
        model.Envelope
        |> List.map (fun box -> box.Link, box.Corners |> List.map (transform frames[box.Link]))

    let private extrema (points: Vec3 list) =
        let lo =
            Geometry.v (points |> List.minBy _.X).X (points |> List.minBy _.Y).Y (points |> List.minBy _.Z).Z

        let hi =
            Geometry.v (points |> List.maxBy _.X).X (points |> List.maxBy _.Y).Y (points |> List.maxBy _.Z).Z

        lo, hi

    let private sweepBounds (lo: Vec3, hi: Vec3) : SweepBounds =
        { Forward = hi.X
          Rear = -lo.X
          Left = hi.Y
          Right = -lo.Y
          Width = hi.Y - lo.Y
          MinimumZ = lo.Z }

    let boundsFromFrames (model: MotionModel) (frames: Map<string, Pose>) : SweepBounds =
        if model.RustNumerics then
            let bounds =
                model.Envelope
                |> List.map (fun box -> NativeFrames.vertexBounds false frames[box.Link] box.Corners)

            let minAt i =
                bounds |> List.map (fun b -> b[i]) |> List.min

            let maxAt i =
                bounds |> List.map (fun b -> b[i]) |> List.max

            sweepBounds (Geometry.v (minAt 0) (minAt 1) (minAt 2), Geometry.v (maxAt 3) (maxAt 4) (maxAt 5))
        else
            boxesFromFrames model frames |> List.collect snd |> extrema |> sweepBounds

    let bounds (model: MotionModel) (q: float list) =
        MotionModel.frames model q |> boundsFromFrames model

    let merge (a: SweepBounds) (b: SweepBounds) =
        let left, right = max a.Left b.Left, max a.Right b.Right

        { Forward = max a.Forward b.Forward
          Rear = max a.Rear b.Rear
          Left = left
          Right = right
          Width = left + right
          MinimumZ = min a.MinimumZ b.MinimumZ }

    let private gripperBottoms (model: MotionModel) (frames: Map<string, Pose>) =
        boxesFromFrames model frames
        |> List.choose (fun (name, points) ->
            if name.EndsWith("_gripper", StringComparison.Ordinal) then
                Some(name, (points |> List.minBy _.Z).Z)
            else
                None)
        |> Map.ofList

    let references (model: MotionModel) (measured: float list) (normalized: float list) : HeightReference =
        let measuredFrames, normalizedFrames =
            MotionModel.frames model measured, MotionModel.frames model normalized

        let first, last = tipsFromFrames measuredFrames, tipsFromFrames normalizedFrames

        let a, b =
            gripperBottoms model measuredFrames, gripperBottoms model normalizedFrames

        { Tips = List.map2 (fun (a: Vec3) (b: Vec3) -> min a.Z b.Z) first last
          Grippers = a |> Map.map (fun name height -> min height b[name]) }

    let linksFromFrames (frames: Map<string, Pose>) =
        [ for side, index in [ "left", 0; "right", 1 ] do
              for suffix in [ "s2"; "s3"; "e1"; "e2"; "w0"; "w1"; "w2"; "gripper" ] do
                  yield frames[side + "_" + suffix].Position

              yield (tipsFromFrames frames)[index] ]

    let links (model: MotionModel) (q: float list) =
        MotionModel.frames model q
        |> linksFromFrames
        |> List.map (fun p -> [ p.X; p.Y; p.Z ])

    let private intersects margin (a: Vec3 * Vec3) (b: Vec3 * Vec3) =
        let lo, hi = a
        let otherLo, otherHi = b

        hi.X + margin >= otherLo.X
        && otherHi.X + margin >= lo.X
        && hi.Y + margin >= otherLo.Y
        && otherHi.Y + margin >= lo.Y
        && hi.Z + margin >= otherLo.Z
        && otherHi.Z + margin >= lo.Z

    let private tableOverlap (table: TableBounds) (lo: Vec3, hi: Vec3) =
        hi.X >= table.Near - 0.035
        && lo.X <= table.Far + 0.035
        && hi.Y >= table.Right - 0.035
        && lo.Y <= table.Left + 0.035
        && lo.Z <= table.Height + 0.035

    let private checkDepth model frames travel =
        match model.DepthScene with
        | None -> ()
        | Some(grid, surfaces) ->
            for surface in surfaces do
                let lo, hi =
                    surface.Vertices
                    |> List.map (transform (Map.find surface.Link frames))
                    |> extrema

                grid.CheckBox(surface.Name, lo, hi, travel)

    /// Expanding each starting box by an upper bound on joint-induced displacement
    /// covers linear interpolation all the way to the next controller sample.
    let checkDepthSweep model rows (token: Threading.CancellationToken) =
        if model.DepthScene.IsSome then
            for a, b in List.pairwise rows do
                token.ThrowIfCancellationRequested()

                let travel =
                    model.SurfaceRadius * (List.map2 (fun x y -> abs (x - y)) a b |> List.sum)

                checkDepth model (MotionModel.frames model a) travel

    /// Applies every enabled pair in the imported SDK collision policy.
    let collisionAtFrames (model: MotionModel) (frames: Map<string, Pose>) =
        for struct (first, second, separation, minimum) in MotionModel.collisionCandidates model frames do
            if not (Double.IsFinite separation) then
                invalidOp "Non-finite collision distance"

            if separation < minimum then
                raise (MotionGeometryRejected(SdkClearance(first, second, separation, minimum)))

    let checkFrames
        (model: MotionModel)
        (frames: Map<string, Pose>)
        (reference: HeightReference option)
        (limits: SweepLimits option)
        (table: TableBounds option)
        =
        checkDepth model frames 0.
        checkTipHeight model frames
        collisionAtFrames model frames
        let links = linksFromFrames frames |> List.toArray

        let leftSegments =
            Array.init 8 (fun index ->
                { A = links[index]
                  B = links[index + 1]
                  Radius = 0. })

        let rightSegments =
            Array.init 8 (fun index ->
                { A = links[index + 9]
                  B = links[index + 10]
                  Radius = 0. })

        let minimumCrossArm = 0.1

        let segmentBounds (segments: Capsule array) =
            if CollisionBounds.enabled then
                segments
                |> Array.map (fun segment -> CollisionBounds.segment segment.A segment.B)
            else
                [||]

        let leftBounds = segmentBounds leftSegments
        let rightBounds = segmentBounds rightSegments
        let mutable cross = Double.PositiveInfinity

        for left in 0..7 do
            for right in 0..7 do
                if
                    not CollisionBounds.enabled
                    || not (CollisionBounds.separated leftBounds[left] rightBounds[right] minimumCrossArm)
                then
                    cross <- min cross (Collision.distance leftSegments[left] rightSegments[right])

        if cross < minimumCrossArm then
            raise (MotionGeometryRejected(CrossArmClearance cross))

        let boxes =
            boxesFromFrames model frames
            |> List.map (fun (name, points) -> name, extrema points)

        for name, bounds in boxes do
            if name.EndsWith("_gripper", StringComparison.Ordinal) then
                let other =
                    if name.StartsWith("left_", StringComparison.Ordinal) then
                        "right_"
                    else
                        "left_"

                for otherName, otherBounds in boxes do
                    if
                        otherName.StartsWith(other, StringComparison.Ordinal)
                        && intersects 0.005 bounds otherBounds
                    then
                        raise (MotionGeometryRejected(GripperIntersection(name, otherName)))

            match table with
            | Some table when tableOverlap table bounds -> raise (MotionGeometryRejected(TableIntersection name))
            | _ -> ()

            match limits with
            | Some limits ->
                let lo, hi = bounds

                if hi.X > limits.Forward + 1e-7 then
                    raise (MotionGeometryRejected(SweptLimit "forward"))

                if max (abs lo.Y) (abs hi.Y) > limits.Side + 1e-7 then
                    raise (MotionGeometryRejected(SweptLimit "side"))

                if -lo.X > limits.Rear + 1e-7 then
                    raise (MotionGeometryRejected(SweptLimit "rear"))

                if
                    (name.StartsWith("left_", StringComparison.Ordinal)
                     || name.StartsWith("right_", StringComparison.Ordinal))
                    && not (name.EndsWith("_gripper", StringComparison.Ordinal))
                    && lo.Z < limits.Floor - 1e-6
                then
                    raise (MotionGeometryRejected(FloorIntersection name))
            | _ -> ()

        match reference with
        | Some reference ->
            if reference.Tips.Length = 2 then
                for side, tip, minimum in List.zip3 [ "left"; "right" ] (tipsFromFrames frames) reference.Tips do
                    if tip.Z < minimum - 1e-6 then
                        raise (MotionGeometryRejected(LoweredHand(side, tip.Z, minimum)))

            for KeyValue(name, minimum) in reference.Grippers do
                let _, (lo, _) = boxes |> List.findBack (fun (link, _) -> link = name)

                if lo.Z < minimum - 1e-6 then
                    raise (MotionGeometryRejected(LoweredGripper(name, lo.Z, minimum)))
        | None -> ()

        boxes |> List.map (snd >> sweepBounds) |> List.reduce merge

    let check (model: MotionModel) (q: float list) reference limits table =
        if q.Length <> 14 then
            invalidArg "q" "Fourteen joint positions required"

        List.zip model.Limits q
        |> List.iteri (fun index (limit, value) ->
            if not (Double.IsFinite value) || value < limit.Lower || value > limit.Upper then
                raise (MotionGeometryRejected(JointLimit(index, value))))

        MotionModel.frames model q
        |> fun frames -> checkFrames model frames reference limits table

    [<System.Runtime.InteropServices.UnmanagedFunctionPointer(System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    type private PlanWithScene = delegate of nativeint -> unit

    [<System.Runtime.InteropServices.DllImport("axol_camera",
                                               CallingConvention =
                                                   System.Runtime.InteropServices.CallingConvention.Cdecl)>]
    extern int private axol_with_task_scene(
        NativeFrames.Mounted[] tree,
        unativeint n,
        unativeint[] links,
        float[] limits,
        NativePairs.Shape[] shapes,
        unativeint ns,
        NativePairs.BoxShape[] boxes,
        unativeint nb,
        NativePairs.Rule[] rules,
        unativeint nc,
        unativeint nr,
        SurfaceClearance.Hull[] envelopes,
        unativeint ne,
        NativePairs.Point[] corners,
        unativeint nv,
        int[] groups,
        SurfaceClearance.Hull[] surfaces,
        unativeint nh,
        NativePairs.Point[] vertices,
        unativeint np,
        float floor,
        float radius,
        float reach,
        float uncertainty,
        NativePairs.Rule[] repairs,
        unativeint nrc,
        unativeint nrr,
        int active,
        float reserve,
        float[] wristOptions,
        int iterations,
        PlanWithScene run
    )

    let private withSdkScene (model: MotionModel) (wrist: Options) (reach, uncertainty) plan =
        let tree, links = NativeFrames.tree model.Robot model.NativeJoints

        let index name =
            Array.findIndex ((=) name) links |> unativeint

        let skeleton =
            [| for side in [ "left"; "right" ] do
                   for suffix in [ "s2"; "s3"; "e1"; "e2"; "w0"; "w1"; "w2"; "gripper" ] -> index (side + "_" + suffix) |]

        let shapes, boxes, rules =
            NativePairs.pack links model.Shapes model.BoxShapes (model.PairRules @ model.BoxRules)

        let points = ResizeArray<NativePairs.Point>()

        let hulls =
            model.Envelope
            |> List.map (fun box ->
                let start = points.Count

                for p in box.Corners do
                    points.Add { X = p.X; Y = p.Y; Z = p.Z }

                ({ Frame = index box.Link
                   Offset = unativeint start
                   Count = unativeint box.Corners.Length }
                : SurfaceClearance.Hull))
            |> Array.ofList

        let vertices = points.ToArray()

        let groups =
            model.Envelope
            |> List.map (fun box ->
                let side =
                    if box.Link.StartsWith("left_") then 1
                    elif box.Link.StartsWith("right_") then -1
                    else 0

                if box.Link.EndsWith("_gripper") then 2 * side else side)
            |> Array.ofList

        let limits =
            model.Limits |> Seq.collect (fun l -> [ l.Lower; l.Upper ]) |> Array.ofSeq

        let surface = SurfaceClearance.taskHulls model

        let repairs, nrc, mask, reserve =
            match model.BodyRepair with
            | None -> [||], 0, 0, 0.
            | Some r ->
                let _, _, repairs =
                    NativePairs.pack links model.Shapes model.BoxShapes (r.Capsules @ r.Boxes)

                let side name bit =
                    if (MotionModel.activeRepair model name).IsSome then
                        bit
                    else
                        0

                repairs, r.Capsules.Length, (side "left" 1 ||| side "right" 2), r.Reserve

        let mutable result = None
        let mutable failure = None

        let run =
            PlanWithScene(fun address ->
                try
                    result <- Some(plan address)
                with ex ->
                    failure <- Some(System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture ex))

        let code =
            axol_with_task_scene (
                tree,
                unativeint tree.Length,
                skeleton,
                limits,
                shapes,
                unativeint shapes.Length,
                boxes,
                unativeint boxes.Length,
                rules,
                unativeint model.PairRules.Length,
                unativeint rules.Length,
                hulls,
                unativeint hulls.Length,
                vertices,
                unativeint vertices.Length,
                groups,
                surface.Hulls,
                unativeint surface.Hulls.Length,
                surface.Points,
                unativeint surface.Points.Length,
                Option.get (SurfaceClearance.minimum model),
                model.SurfaceRadius,
                reach,
                uncertainty,
                repairs,
                unativeint nrc,
                unativeint repairs.Length,
                mask,
                reserve,
                [| wrist.PositionTolerance
                   wrist.OrientationTolerance
                   wrist.MaxStep
                   wrist.OrientationWeight |],
                wrist.MaxIterations,
                run
            )

        failure |> Option.iter (fun ex -> ex.Throw())

        match code, result with
        | 0, Some value -> value
        | _ -> invalidOp "Invalid native task scene"

    let internal withTaskScene scene wrist plan =
        match scene with
        | Some model when
            model.RustNumerics
            && NativeFrames.isCanonical model.FrameProvider
            && model.DepthScene.IsNone
            ->
            match MotionModel.sdkEdgeParameters model with
            | Some parameters -> withSdkScene model wrist parameters plan
            | None -> plan 0n
        | _ -> plan 0n

    let checkPath
        (model: MotionModel)
        (rows: float list list)
        reference
        limits
        table
        (cancellation: CancellationToken)
        =
        rows
        |> List.mapi (fun index q ->
            if index % 64 = 0 then
                cancellation.ThrowIfCancellationRequested()

            check model q reference limits table)
        |> List.reduce merge

    /// Validate contiguous slices independently and reduce in trajectory order, including failures.
    let checkTimedPath workers model rows reference limits table (token: CancellationToken) =
        if workers <= 1 || List.length rows < 2048 then
            checkPath model rows reference limits table token
        else
            let chunks = rows |> List.chunkBySize 512 |> List.toArray
            let results = Array.zeroCreate<Result<SweepBounds, exn>> chunks.Length

            let options =
                System.Threading.Tasks.ParallelOptions(MaxDegreeOfParallelism = workers, CancellationToken = token)

            System.Threading.Tasks.Parallel.For(
                0,
                chunks.Length,
                options,
                fun index (loop: System.Threading.Tasks.ParallelLoopState) ->
                    try
                        results[index] <- Ok(checkPath model chunks[index] reference limits table token)
                    with error ->
                        results[index] <- Error error
                        loop.Break()
            )
            |> ignore

            token.ThrowIfCancellationRequested()

            results
            |> Array.map (function
                | Ok bounds -> bounds
                | Error error -> raise error)
            |> Array.reduce merge

    /// Bound the entire joint polyline before resorting to the calibrated edge checker.
    /// Summing absolute travel includes reversals between the two sampled endpoints.
    let certifyCollisionPath (model: MotionModel) (rows: float list list) (token: CancellationToken) =
        if model.PairRules.IsEmpty && model.BoxRules.IsEmpty then
            None
        else
            let path = List.toArray rows
            let checker = model.Collision

            let boxReach =
                model.BoxShapes
                |> List.fold
                    (fun reach box -> max reach (Geometry.norm box.Pose.Position + Geometry.norm box.HalfExtent))
                    0.

            let reach = 2. * (Model.reach model.Robot + boxReach)

            let searchError =
                if model.BoxRules.IsEmpty then
                    0.
                else
                    model.Shapes
                    |> List.map (fun shape -> SdkBodyCollision.searchError shape.Shape)
                    |> List.max

            let clearance i =
                token.ThrowIfCancellationRequested()

                match checker.Configuration(MotionModel.configuration model path[i]) with
                | Error reason -> invalidOp reason
                | Ok report when not (Double.IsFinite report.MinimumClearance) -> invalidOp "Nonfinite swept clearance"
                | Ok report -> report.MinimumClearance

            let mutable refusal = None

            let edge i =
                token.ThrowIfCancellationRequested()

                match
                    checker.Edge
                        (MotionModel.configuration model path[i])
                        (MotionModel.configuration model path[i + 1])
                        token
                with
                | Ok ClearEdge -> true
                | Ok InterruptedEdge ->
                    token.ThrowIfCancellationRequested()
                    invalidOp "Interrupted swept edge"
                | Error reason -> invalidOp reason
                | Ok reason ->
                    refusal <- Some reason
                    false

            if path.Length < 2 then
                None
            else
                NativeCollision.certifyPath path reach searchError clearance edge
                |> Option.map (fun index ->
                    index,
                    MotionGeometryRejected(
                        SweptLimit(sprintf "Uncertified SDK collision edge %d: %A" (index - 1) refusal)
                    ))

    let table (value: System.Text.Json.JsonElement) =
        let result =
            { Height = MotionJson.number (value.GetProperty "height")
              Near = MotionJson.number (value.GetProperty "near")
              Far = MotionJson.number (value.GetProperty "far")
              Right = MotionJson.number (value.GetProperty "right")
              Left = MotionJson.number (value.GetProperty "left") }

        if
            result.Height <= -1.
            || result.Height >= 2.
            || result.Near < -0.5
            || result.Near >= result.Far
            || result.Far > 2.
            || result.Right < -2.
            || result.Right >= result.Left
            || result.Left > 2.
        then
            invalidArg "workspace" "Invalid confirmed table geometry"

        result
