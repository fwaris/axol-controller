namespace Axol.Motion

open System
open System.Runtime.ExceptionServices
open System.Runtime.InteropServices
open System.Threading
open FsMotion

module internal NativeRoute =
    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Sample = delegate of nativeint -> int

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Edge = delegate of nativeint * nativeint -> int

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_route(
        float[] start,
        float[] goal,
        unativeint dof,
        unativeint nodes,
        float extension,
        Sample sample,
        Edge edge,
        [<Out>] float[] output
    )

    let plan
        (model: MotionModel)
        (options: PlannerOptions)
        (start: float list)
        (goal: float list)
        (token: CancellationToken)
        =
        use budget = CancellationTokenSource.CreateLinkedTokenSource(token)
        budget.CancelAfter(TimeSpan.FromSeconds options.MaxSeconds)

        let check () =
            token.ThrowIfCancellationRequested()

            if budget.IsCancellationRequested then
                invalidOp "Collision-aware route timed out"

        let config = MotionModel.configuration model

        for q in [ start; goal ] do
            check ()

            match model.Collision.Configuration(config q) with
            | Error reason -> invalidOp reason
            | Ok report when report.MinimumClearance <= options.Margin ->
                invalidOp "Route endpoint exceeds collision margin"
            | _ -> ()

        let random = Random(options.Seed)
        let n = start.Length
        let mutable failure: ExceptionDispatchInfo option = None

        let guarded f =
            try
                check ()
                f ()
            with error ->
                failure <- Some(ExceptionDispatchInfo.Capture error)
                -1

        let sample =
            Sample(fun dest ->
                guarded (fun () ->
                    let q =
                        if random.NextDouble() < options.GoalBias then
                            List.toArray goal
                        else
                            model.Limits
                            |> List.map (fun b -> b.Lower + random.NextDouble() * (b.Upper - b.Lower))
                            |> List.toArray

                    Marshal.Copy(q, 0, dest, n)
                    1))

        let read address =
            let q = Array.zeroCreate<float> n
            Marshal.Copy(address, q, 0, n)
            config (Array.toList q)

        let edge =
            Edge(fun a b ->
                guarded (fun () ->
                    match model.Collision.Edge (read a) (read b) budget.Token with
                    | Ok ClearEdge -> 1
                    | Ok InterruptedEdge ->
                        check ()
                        invalidOp "Interrupted route edge"
                    | Ok _ -> 0
                    | Error reason -> invalidOp reason))

        let storage = Array.zeroCreate ((options.MaxNodes + 1) * n)

        let count =
            axol_route (
                List.toArray start,
                List.toArray goal,
                unativeint n,
                unativeint options.MaxNodes,
                options.ExtensionRadians,
                sample,
                edge,
                storage
            )

        failure |> Option.iter _.Throw()
        check ()

        if count <= 0 then
            invalidOp "Collision-aware route search exhausted"

        List.init count (fun i -> List.init n (fun j -> storage[i * n + j]))
