namespace Axol.Motion

open System.Runtime.InteropServices
open FsIK
open FsMotion

module internal NativePairs =
    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type Point = { X: float; Y: float; Z: float }

    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type Shape =
        { Link: int
          A: Point
          B: Point
          Radius: float }

    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type BoxShape =
        { Link: int
          Offset: Point
          W: float
          X: float
          Y: float
          Z: float
          Half: Point }

    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type Rule =
        { First: int
          Second: int
          Floor: float }

    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type Violation =
        { Sample: int
          Rule: int
          Distance: float
          Required: float }


    let pack links (inputShapes: LinkShape list) (inputBoxes: SdkBodyBox list) (inputRules: CollisionPairRule list) =
        let indices =
            links |> Array.indexed |> Array.map (fun (i, s) -> s, i) |> Map.ofArray

        let point (p: Vec3) = { X = p.X; Y = p.Y; Z = p.Z }

        let shapes =
            inputShapes
            |> List.map (fun s ->
                { Link = indices[s.Link]
                  A = point s.Shape.A
                  B = point s.Shape.B
                  Radius = s.Shape.Radius })
            |> List.toArray

        let boxes =
            inputBoxes
            |> List.map (fun b ->
                let q = b.Pose.Orientation

                { Link = indices[b.Link]
                  Offset = point b.Pose.Position
                  W = q.W
                  X = q.X
                  Y = q.Y
                  Z = q.Z
                  Half = point b.HalfExtent })
            |> List.toArray

        let rules =
            inputRules
            |> List.map (fun r ->
                { First = r.First
                  Second = r.Second
                  Floor = r.MinimumDistance })
            |> List.toArray

        shapes, boxes, rules


    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_pair_distances(
        NativeFrames.Frame[] frames,
        unativeint count,
        Shape[] shapes,
        unativeint ns,
        BoxShape[] boxes,
        unativeint nb,
        Rule[] rules,
        unativeint nc,
        unativeint total,
        [<Out>] float[] distances
    )

    let evaluate
        (links: string array)
        (shapes: Shape array, boxes: BoxShape array, rules: Rule array)
        nc
        (frames: Map<string, Pose>)
        =
        let poses =
            links
            |> Array.map (fun link ->
                let f = frames[link]
                let p, q = f.Position, f.Orientation

                { NativeFrames.Frame.X = p.X
                  NativeFrames.Frame.Y = p.Y
                  NativeFrames.Frame.Z = p.Z
                  NativeFrames.Frame.W = q.W
                  NativeFrames.Frame.I = q.X
                  NativeFrames.Frame.J = q.Y
                  NativeFrames.Frame.K = q.Z })

        let output = Array.zeroCreate<float> rules.Length

        if
            axol_pair_distances (
                poses,
                unativeint poses.Length,
                shapes,
                unativeint shapes.Length,
                boxes,
                unativeint boxes.Length,
                rules,
                unativeint nc,
                unativeint rules.Length,
                output
            )
            <> 0
        then
            invalidOp "Invalid robot collision geometry or non-finite SDK pair distance"

        output

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Cancel = delegate of unit -> int

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_sdk_edge(
        NativeFrames.Mounted[] tree,
        unativeint count,
        Shape[] shapes,
        unativeint ns,
        BoxShape[] boxes,
        unativeint nb,
        Rule[] rules,
        unativeint nc,
        unativeint total,
        float[] a,
        float[] b,
        float reach,
        float uncertainty,
        Violation& output,
        Cancel cancelled
    )

    let edge robot names geometry boxGeometry capsuleRules boxRules (shapeNames: string list) reach uncertainty =
        let tree, links = NativeFrames.tree robot names
        let shapes, boxes, rules = pack links geometry boxGeometry (capsuleRules @ boxRules)
        let nc = capsuleRules.Length

        let pairs =
            rules
            |> Array.mapi (fun index rule ->
                shapeNames[rule.First],
                (if index < nc then
                     shapeNames[rule.Second]
                 else
                     boxGeometry[rule.Second].Name))

        let joints configuration =
            names |> List.map (fun name -> Map.find name configuration) |> List.toArray

        fun start finish (token: System.Threading.CancellationToken) ->
            let mutable hit = Unchecked.defaultof<Violation>

            let status =
                axol_sdk_edge (
                    tree,
                    unativeint tree.Length,
                    shapes,
                    unativeint shapes.Length,
                    boxes,
                    unativeint boxes.Length,
                    rules,
                    unativeint nc,
                    unativeint rules.Length,
                    joints start,
                    joints finish,
                    reach,
                    uncertainty,
                    &hit,
                    Cancel(fun () -> if token.IsCancellationRequested then 1 else 0)
                )

            match status with
            | 0 -> Ok ClearEdge
            | 1 ->
                let a, b = pairs[hit.Rule]

                Ok(
                    BlockedEdge(
                        Some
                            { First = a
                              Second = b
                              Clearance = hit.Distance }
                    )
                )
            | 2 -> Ok InterruptedEdge
            | 3 -> Ok UncertifiedEdge
            | _ -> Error "Invalid SDK collision distance or joint configuration"
