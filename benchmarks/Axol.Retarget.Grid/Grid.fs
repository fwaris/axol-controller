namespace Axol.Motion

open System
open System.Diagnostics
open System.Text.Json
open System.Threading
open FsIK
open FsMotion

open System.Runtime.InteropServices
open Microsoft.FSharp.Reflection

module Grid =
    [<DllImport("grid", CallingConvention = CallingConvention.Cdecl)>]
    extern int grid_run(float[] links, int count, float[] request, int levels, float dz, [<Out>] float[] output)

    [<DllImport("axol_replay_primary", CallingConvention = CallingConvention.Cdecl)>]
    extern int primary(
        [<MarshalAs(UnmanagedType.LPUTF8Str)>] string path,
        [<MarshalAs(UnmanagedType.LPUTF8Str)>] string tip,
        float[] seed,
        float[] pose,
        [<Out>] float[] output
    )

    let acquireSlot () =
        match Environment.GetEnvironmentVariable "AXOL_REPLAY_GPU_SLOT" with
        | null -> null
        | directory ->
            let timer = Stopwatch.StartNew()
            let waiting = IO.Path.Combine(directory, "inference.waiting")
            let path = IO.Path.Combine(directory, "device.lock")
            let mutable lease: IO.FileStream | null = null

            while isNull lease do
                if timer.Elapsed.TotalSeconds >= TaskSurfaceRetarget.ikBudgetSeconds then
                    invalidOp "GPU slot deadline exceeded"

                if not (IO.File.Exists waiting) then
                    try
                        let slot =
                            new IO.FileStream(
                                path,
                                IO.FileMode.OpenOrCreate,
                                IO.FileAccess.ReadWrite,
                                IO.FileShare.None
                            )

                        if IO.File.Exists waiting then
                            slot.Dispose()
                        else
                            lease <- slot
                    with :? IO.IOException as e when e.HResult &&& 65535 = 32 ->
                        ()

                if isNull lease then
                    Thread.Sleep 1

            lease

    let mutable gpuCalls = 0
    let mutable gpuSeconds = 0.
    // Inspect the opaque FsIK chain only in this offline harness.
    let pack (chain: Chain) =
        let _, fields = FSharpValue.GetUnionFields(chain, typeof<Chain>, true)

        nonNull fields[0] :?> Joint list
        |> List.collect (fun j ->
            let p, q, a = j.Origin.Position, j.Origin.Orientation, j.Axis

            [ p.X
              p.Y
              p.Z
              q.W
              q.X
              q.Y
              q.Z
              a.X
              a.Y
              a.Z
              (match j.Kind with
               | Fixed -> 0.
               | Revolute _ -> 1.) ])
        |> List.toArray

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


        let nativeGrid chain (seed: float list) (tool: ToolAction) =
            let packed = pack chain
            let limits = Geometry.limits chain
            let p, q = tool.Pose.Position, tool.Pose.Orientation

            let request =
                [ p.X; p.Y; p.Z; q.W; q.X; q.Y; q.Z ]
                @ seed
                @ (List.map _.Lower limits)
                @ (List.map _.Upper limits)
                |> List.toArray

            let step = TaskSurfaceRetarget.pathReserve
            let levels = 1 + int (round (TaskSurfaceRetarget.maximumLift / step))
            let results = Array.zeroCreate (levels * 5 * 10)
            let gpuTimer = Stopwatch.StartNew()
            gpuCalls <- gpuCalls + 1

            let status =
                use slot = acquireSlot ()
                grid_run (packed, packed.Length / 11, request, levels, step, results)

            gpuSeconds <- gpuSeconds + gpuTimer.Elapsed.TotalSeconds

            if status <> 0 then
                invalidOp $"CUDA retarget kernel failed with {status}"

            seq {
                for i in 0 .. levels * 5 - 1 do
                    let o = i * 10

                    if
                        results[o] <= options.PositionTolerance
                        && results[o + 1] <= options.OrientationTolerance
                    then
                        let joints = results[o + 3 .. o + 9] |> Array.toList
                        let actual = Geometry.forward chain joints
                        let dz = float (i / 5) * step
                        let raised = Geometry.add p (Geometry.v 0. 0. dz)
                        let residual = Geometry.norm (Geometry.subtract actual.Position raised)
                        let degrees = angle actual.Orientation q * 180. / Math.PI

                        if
                            residual <= options.PositionTolerance
                            && degrees <= options.OrientationTolerance * 180. / Math.PI
                        then
                            yield
                                joints @ [ tool.Jaw ],
                                (Geometry.norm (Geometry.subtract actual.Position p) * 1000., degrees)
            }

        let clock = Stopwatch.StartNew()

        let withClearance _ (seed: float list) (target: DualToolAction) =
            if clock.Elapsed.TotalSeconds >= TaskSurfaceRetarget.ikBudgetSeconds then
                Error "GPU retarget budget expired"
            else
                let candidates chain offset (tool: ToolAction) =
                    seq {
                        if Environment.GetEnvironmentVariable "REPLAY_GRID" = "fallback" then
                            let p, q = tool.Pose.Position, tool.Pose.Orientation
                            let output = Array.zeroCreate 7
                            let side = if offset = 0 then "left_gripper" else "right_gripper"

                            let status =
                                primary (
                                    (Option.get scene).UrdfPath,
                                    side,
                                    List.toArray seed[offset .. offset + 6],
                                    [| p.X; p.Y; p.Z; q.W; q.X; q.Y; q.Z |],
                                    output
                                )

                            if status < 0 then
                                invalidOp "Rust primary IK could not load the recorded chain"

                            if status = 0 then
                                let joints = Array.toList output
                                let pose = Geometry.forward chain joints
                                let mm = Geometry.norm (Geometry.subtract pose.Position p) * 1000.
                                let deg = angle pose.Orientation q * 180. / Math.PI

                                if
                                    mm <= options.PositionTolerance * 1000.
                                    && deg <= options.OrientationTolerance * 180. / Math.PI
                                then
                                    yield joints @ [ tool.Jaw ], (mm, deg)

                        yield! nativeGrid chain seed[offset .. offset + 6] tool
                    }
                    |> Seq.takeWhile (fun _ -> clock.Elapsed.TotalSeconds < TaskSurfaceRetarget.ikBudgetSeconds)
                    |> Seq.filter (fun (q, _) ->
                        token.ThrowIfCancellationRequested()
                        let row = if offset = 0 then q @ seed[8..] else seed[..7] @ q
                        checkEdge seed row |> Result.isOk)
                    |> Seq.cache

                let ls = candidates left 0 target.Left
                let rs = candidates right 8 target.Right

                seq {
                    for l, le in ls do
                        for r, re in rs do
                            let row = l @ r

                            if checkEdge seed row |> Result.isOk then
                                yield row, (le, re)
                }
                |> Seq.tryHead
                |> function
                    | Some row -> Ok row
                    | None -> Error "No GPU retarget candidate passed FK and the full arm edge checks"

        let rec loop index (seed: float list) rows residuals remaining =
            token.ThrowIfCancellationRequested()

            match remaining with
            | [] -> List.rev rows, List.rev residuals, None
            | target :: tail ->
                match withClearance (index > 0) seed target with
                | Ok(row, errors) -> loop (index + 1) row (row :: rows) (errors :: residuals) tail
                | Error why -> List.rev rows, List.rev residuals, Some $"Cosmos row {index}: {why}"


        if shortCycle || maximumFraction <> 1. then
            invalidOp "Unsupported approach policy in grid experiment"

        match checkEdge state state with
        | Error why -> [], [], Some why, None
        | Ok() -> let rows, errors, why = loop 0 state [] [] targets in rows, errors, why, None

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
