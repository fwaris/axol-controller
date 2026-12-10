namespace Axol.Motion

open System
open System.Runtime.CompilerServices
open System.Runtime.InteropServices
open Microsoft.Win32.SafeHandles
open FsIK

module internal NativeIk =
    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern void private axol_ik_release(nativeint chain)

    type internal ChainHandle(address: nativeint) =
        inherit SafeHandleZeroOrMinusOneIsInvalid(true)
        do base.SetHandle address

        override this.ReleaseHandle() =
            axol_ik_release (this.DangerousGetHandle())
            true

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern nativeint private axol_ik_chain(
        [<MarshalAs(UnmanagedType.LPUTF8Str)>] string xml,
        [<MarshalAs(UnmanagedType.LPUTF8Str)>] string root,
        [<MarshalAs(UnmanagedType.LPUTF8Str)>] string tip,
        [<MarshalAs(UnmanagedType.LPUTF8Str)>] string names
    )

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_ik_solve(
        ChainHandle chain,
        float[] seed,
        unativeint count,
        float[] target,
        float[] options,
        int iterations,
        int local,
        float radius,
        [<Out>] float[] output
    )

    let private models = ConditionalWeakTable<Chain, ChainHandle>()

    let register xml root tip chain =
        let names = Geometry.names chain |> String.concat "\n"
        let handle = axol_ik_chain (xml, root, tip, names)

        if handle = 0n then
            invalidOp $"Rust IK rejected the {tip} chain or joint ordering"

        models.Add(chain, new ChainHandle(handle))
        chain

    let taskHandle chain =
        models.GetValue(chain, fun _ -> invalidOp "Missing native task chain")

    let private run radius (options: Options) chain (target: Pose) (seed: float list) =
        match models.TryGetValue chain with
        | false, _ ->
            match radius with
            | Some limit -> Solver.solveNear options limit chain target seed
            | None -> Solver.solve options chain target seed
        | true, handle ->
            let p, q = target.Position, target.Orientation
            let start = List.toArray seed
            let output = Array.zeroCreate (start.Length + 3)

            let status =
                axol_ik_solve (
                    handle,
                    start,
                    unativeint start.Length,
                    [| p.X; p.Y; p.Z; q.W; q.X; q.Y; q.Z |],
                    [| options.PositionTolerance
                       options.OrientationTolerance
                       options.MaxStep
                       options.OrientationWeight |],
                    options.MaxIterations,
                    (if radius.IsSome then 1 else 0),
                    Option.defaultValue 0. radius,
                    output
                )

            if status = -1 then
                Failed(InvalidInput "Invalid bounded IK request")
            else
                let result =
                    { Angles = Array.toList output[.. start.Length - 1]
                      PositionError = output[start.Length]
                      OrientationError = output[start.Length + 1]
                      Iterations = int output[start.Length + 2] }

                match status with
                | 0 -> Solved result
                | 1 -> Failed(NoConvergence result)
                | _ -> invalidOp "Unexpected Rust IK response"

    let solve options chain target seed = run None options chain target seed

    let solveNear options radius chain target seed =
        run (Some radius) options chain target seed

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Cancel = delegate of unit -> int

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Edge = delegate of nativeint * nativeint * nativeint -> int

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Wrist = delegate of int * nativeint * nativeint * nativeint -> int

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Diagnostic = delegate of nativeint * unativeint -> unit

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_plan_tool_chunk(
        ChainHandle left,
        ChainHandle right,
        float[] state,
        float[] anchor,
        float[] targets,
        float[] settings,
        int iterations,
        float[] lower,
        float[] upper,
        int scene,
        nativeint geometry,
        int shortCycle,
        float maximumFraction,
        float step,
        float lift,
        float budget,
        Edge check,
        Wrist fit,
        Cancel cancelled,
        Diagnostic diagnostic,
        [<Out>] float[] output,
        float& approach
    )

    let taskPrefix
        (options: Options)
        left
        right
        (initial: float list)
        (anchor: float array)
        (targets: float array)
        (limits: Limit list option)
        geometry
        shortCycle
        maximumFraction
        step
        lift
        budget
        check
        fit
        (token: Threading.CancellationToken)
        =
        if
            initial.Length <> 16
            || anchor.Length <> 16
            || targets.Length <> 512
            || limits |> Option.exists (fun xs -> xs.Length <> 14)
        then
            invalidArg "targets" "Invalid Cosmos task dimensions"

        let unpack count address =
            let values = Array.zeroCreate<float> count
            Marshal.Copy(address, values, 0, count)
            values

        let mutable failure = None
        let mutable message = None
        let mutable reason = 0n

        let boundary f =
            try
                f ()
            with ex ->
                failure <- Some(System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture ex)
                -1

        let edge =
            Edge(fun seed row why ->
                boundary (fun () ->
                    match check (unpack 16 seed |> List.ofArray) (unpack 16 row |> List.ofArray) with
                    | Ok() -> 1
                    | Error error ->
                        Marshal.FreeCoTaskMem(reason)
                        reason <- 0n
                        reason <- Marshal.StringToCoTaskMemUTF8(error)
                        Marshal.WriteIntPtr(why, reason)
                        0))

        let wrist =
            Wrist(fun side seed target output ->
                boundary (fun () ->
                    let p = unpack 7 target

                    let pose =
                        { Position = Geometry.v p[0] p[1] p[2]
                          Orientation =
                            { W = p[3]
                              X = p[4]
                              Y = p[5]
                              Z = p[6] } }

                    match fit side (unpack 16 seed |> List.ofArray) pose with
                    | Some(angles: float list) when angles.Length = 7 ->
                        Marshal.Copy(Array.ofList angles, 0, output, 7)
                        1
                    | None -> 0
                    | _ -> invalidOp "Invalid corrected task wrist"))

        let diagnostic =
            Diagnostic(fun p n -> message <- Some(Marshal.PtrToStringUTF8(p, int n)))

        let output = Array.zeroCreate<float> 640

        let bounds proj =
            limits
            |> Option.map (List.map proj >> Array.ofList)
            |> Option.defaultWith (fun () -> Array.zeroCreate 14)

        let mutable approach = 1.

        try
            let count =
                axol_plan_tool_chunk (
                    taskHandle left,
                    taskHandle right,
                    List.toArray initial,
                    anchor,
                    targets,
                    [| options.PositionTolerance
                       options.OrientationTolerance
                       options.MaxStep
                       options.OrientationWeight |],
                    options.MaxIterations,
                    bounds _.Lower,
                    bounds _.Upper,
                    (if limits.IsSome then 1 else 0),
                    geometry,
                    (if shortCycle then 1 else 0),
                    maximumFraction,
                    step,
                    lift,
                    budget,
                    edge,
                    wrist,
                    Cancel(fun () ->
                        if token.IsCancellationRequested || failure.IsSome then
                            1
                        else
                            0),
                    diagnostic,
                    output,
                    &approach
                )

            failure |> Option.iter (fun e -> e.Throw())
            token.ThrowIfCancellationRequested()

            if count < 0 || count > 32 then
                invalidOp "Invalid native task planning result"

            let rows = [ for i in 0 .. count - 1 -> Array.toList output[i * 20 .. i * 20 + 15] ]

            let errors =
                [ for i in 0 .. count - 1 do
                      let r = i * 20 + 16
                      yield ((output[r], output[r + 1]), (output[r + 2], output[r + 3])) ]

            rows, errors, message, (if approach < 1. then Some approach else None)
        finally
            Marshal.FreeCoTaskMem(reason)

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Measure = delegate of nativeint * nativeint -> int

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_fit_wrist(
        ChainHandle chain,
        float[] initial,
        float[] goal,
        float[] lower,
        float[] upper,
        float[] options,
        int iterations,
        float maximumLift,
        Measure measure,
        [<Out>] float[] output
    )

    let fitWrist
        (options: Options)
        chain
        (initial: float array)
        (target: Pose)
        (limits: Limit list)
        maximumLift
        measure
        (token: Threading.CancellationToken)
        =
        let handle = models.GetValue(chain, fun _ -> invalidOp "Missing native wrist chain")

        if initial.Length <> 7 || limits.Length <> 7 then
            invalidArg "initial" "Expected seven bounded joints"

        let p, q = target.Position, target.Orientation
        let goal = [| p.X; p.Y; p.Z; q.W; q.X; q.Y; q.Z |]
        let lower = limits |> List.map _.Lower |> List.toArray
        let upper = limits |> List.map _.Upper |> List.toArray
        let mutable failure = None

        let callback =
            Measure(fun address result ->
                try
                    token.ThrowIfCancellationRequested()
                    let joints = Array.zeroCreate<float> 7
                    Marshal.Copy(address, joints, 0, 7)
                    let (surface: float), (gap: float) = measure (Array.toList joints)
                    Marshal.Copy([| surface; gap |], 0, result, 2)
                    0
                with error ->
                    failure <- Some(System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture error)
                    -1)

        let output = Array.zeroCreate<float> 7

        let settings =
            [| options.PositionTolerance
               options.OrientationTolerance
               options.MaxStep
               options.OrientationWeight |]

        let status =
            axol_fit_wrist (
                handle,
                initial,
                goal,
                lower,
                upper,
                settings,
                options.MaxIterations,
                maximumLift,
                callback,
                output
            )

        match failure, status with
        | Some e, _ ->
            e.Throw()
            None
        | None, 0 -> Some(Array.toList output)
        | None, 1 -> None
        | _ -> invalidOp "Invalid bounded native wrist fit"

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_ik_forward(ChainHandle chain, float[] joints, unativeint count, [<Out>] float[] output)

    let forward chain joints : Pose =
        let handle =
            models.GetValue(chain, fun _ -> invalidOp "Workstation task requires a registered Rust IK chain")

        let values = List.toArray joints
        let pose = Array.zeroCreate<float> 7

        if axol_ik_forward (handle, values, unativeint values.Length, pose) <> 0 then
            invalidArg "joints" "Invalid forward kinematics configuration"

        { Position = Geometry.v pose[0] pose[1] pose[2]
          Orientation =
            { W = pose[3]
              X = pose[4]
              Y = pose[5]
              Z = pose[6] } }
