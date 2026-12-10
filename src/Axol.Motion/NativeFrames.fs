namespace Axol.Motion

open System.Runtime.InteropServices
open FsIK
open FsMotion

module internal NativeFrames =
    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type Frame =
        { X: float
          Y: float
          Z: float
          W: float
          I: float
          J: float
          K: float }

    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type Mounted =
        { Parent: int
          Slot: int
          Origin: Frame
          Ax: float
          Ay: float
          Az: float }

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_frames(
        Mounted[] joints,
        unativeint count,
        float[] angles,
        unativeint dof,
        [<Out>] Frame[] output
    )

    let tree robot names =
        let joints = Model.jointDefinitions robot |> List.toArray

        let root =
            Set.difference (joints |> Seq.map _.Parent |> Set.ofSeq) (joints |> Seq.map _.Child |> Set.ofSeq)
            |> Seq.exactlyOne

        let links = Array.append [| root |] (Array.map _.Child joints)
        let indices = links |> Array.mapi (fun i link -> link, i) |> Map.ofArray
        let slots = names |> List.mapi (fun i name -> name, i) |> Map.ofList

        let tree =
            joints
            |> Array.map (fun joint ->
                let p, q = joint.Origin.Position, joint.Origin.Orientation

                { Parent = indices[joint.Parent]
                  Slot = if joint.Bounds.IsSome then slots[joint.Name] else -1
                  Origin =
                    { X = p.X
                      Y = p.Y
                      Z = p.Z
                      W = q.W
                      I = q.X
                      J = q.Y
                      K = q.Z }
                  Ax = joint.Axis.X
                  Ay = joint.Axis.Y
                  Az = joint.Axis.Z })

        tree, links

    let private canonical =
        System.Runtime.CompilerServices.ConditionalWeakTable<float list -> Map<string, Pose>, obj>()

    let isCanonical provider =
        provider |> Option.exists (fun f -> canonical.TryGetValue(f) |> fst)

    let provider robot names =
        let tree, links = tree robot names

        let evaluate (angles: float list) =
            if angles.Length <> List.length names then
                invalidArg "angles" "Invalid joint count"

            let output = Array.zeroCreate<Frame> links.Length

            if
                axol_frames (tree, unativeint tree.Length, List.toArray angles, unativeint angles.Length, output)
                <> 0
            then
                invalidArg "angles" "Invalid forward kinematics configuration"

            Array.map2
                (fun name f ->
                    name,
                    { Position = Geometry.v f.X f.Y f.Z
                      Orientation = { W = f.W; X = f.I; Y = f.J; Z = f.K } })
                links
                output
            |> Map.ofArray

        canonical.Add(evaluate, obj ())
        evaluate

    [<Struct; StructLayout(LayoutKind.Sequential)>]
    type private Vertex = { X: float; Y: float; Z: float }

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_vertex_bounds(
        Frame frame,
        Vertex[] points,
        unativeint count,
        int heightOnly,
        [<Out>] float[] bounds
    )

    let private vertices =
        System.Runtime.CompilerServices.ConditionalWeakTable<Vec3 list, Vertex array>()

    let vertexBounds heightOnly (pose: Pose) (points: Vec3 list) =
        if points.IsEmpty then
            invalidArg "points" "Empty geometry"

        let packed =
            vertices.GetValue(
                points,
                fun vs -> vs |> List.map (fun v -> { Vertex.X = v.X; Y = v.Y; Z = v.Z }) |> List.toArray
            )

        let p, q = pose.Position, pose.Orientation

        let frame =
            { Frame.X = p.X
              Y = p.Y
              Z = p.Z
              W = q.W
              I = q.X
              J = q.Y
              K = q.Z }

        let bounds = Array.zeroCreate<float> 6

        if
            axol_vertex_bounds (frame, packed, unativeint packed.Length, (if heightOnly then 1 else 0), bounds)
            <> 0
        then
            invalidArg "points" "Invalid surface geometry or link pose"

        bounds
