namespace Axol.Motion

open System.Runtime.InteropServices
open FsIK
open FsMotion

module internal NativeCollision =
    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type private Point = { X: float; Y: float; Z: float }

    let private point (p: Vec3) = { X = p.X; Y = p.Y; Z = p.Z }

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern float private axol_capsule_distance(Point a, Point b, float first, Point c, Point d, float second)

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern float private axol_box_distance(Point a, Point b, float radius, Point half, float golden, int steps)

    let capsule (a: Capsule) (b: Capsule) =
        axol_capsule_distance (point a.A, point a.B, a.Radius, point b.A, point b.B, b.Radius)

    let box a b radius half golden steps =
        axol_box_distance (point a, point b, radius, point half, golden, steps)

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Height = delegate of nativeint -> float

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_surface_edge(
        float[] a,
        float[] b,
        unativeint n,
        float ha,
        float hb,
        float floor,
        float radius,
        uint32 depth,
        Height height
    )

    let certifySurface height floor radius maxDepth (a: float list) ha (b: float list) hb =
        if a.Length <> b.Length then
            invalidArg "path" "Surface edge dimensions differ"

        let mutable failure = None

        let callback =
            Height(fun address ->
                try
                    let q = Array.zeroCreate<float> a.Length
                    Marshal.Copy(address, q, 0, q.Length)
                    height (Array.toList q)
                with e ->
                    failure <- Some(System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture e)
                    System.Double.NaN)

        let result =
            axol_surface_edge (
                List.toArray a,
                List.toArray b,
                unativeint a.Length,
                ha,
                hb,
                floor,
                radius,
                maxDepth,
                callback
            )

        match failure, result with
        | Some error, _ -> error.Throw()
        | None, 0 -> ()
        | _ -> invalidOp "Cannot certify scene height clearance between trajectory samples"

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Clearance = delegate of int -> float

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private EdgeCheck = delegate of int -> int

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_certify_route(
        float[] rows,
        unativeint count,
        unativeint dof,
        float reach,
        float tolerance,
        Clearance clearance,
        EdgeCheck edge
    )

    let certifyPath (path: float list array) reach tolerance clearance edge =
        let mutable failure = None

        let protect fallback f =
            if failure.IsSome then
                fallback
            else
                try
                    f ()
                with e ->
                    failure <- Some(System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture e)
                    fallback

        let read = Clearance(fun i -> protect System.Double.NaN (fun () -> clearance i))
        let inspect = EdgeCheck(fun i -> protect -1 (fun () -> if edge i then 1 else 0))
        let dof = path[0].Length

        if dof = 0 || path |> Array.exists (fun row -> row.Length <> dof) then
            invalidArg "path" "Invalid collision path dimensions"

        let flat = path |> Array.collect List.toArray

        let code =
            axol_certify_route (flat, unativeint path.Length, unativeint dof, reach, tolerance, read, inspect)

        failure |> Option.iter _.Throw()

        if code < 0 then
            invalidOp "Invalid swept clearance result"

        if code = 0 then None else Some code
