namespace Axol.Motion

open System
open System.Runtime.CompilerServices
open System.Runtime.InteropServices
open Microsoft.Win32.SafeHandles
open FsIK

module internal NativeIk =
    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern void private axol_ik_release(nativeint chain)

    type private ChainHandle(address: nativeint) =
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
