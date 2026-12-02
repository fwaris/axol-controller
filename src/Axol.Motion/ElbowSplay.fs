namespace Axol.Motion

open System
open System.Threading
open FsIK

/// A reviewed, upward-only escape for an elbow just below the scene floor.
module ElbowSplay =
    let policy = "elbow_splay_v1"
    let private sides = [ "left", 0, 1.; "right", 7, -1. ]

    let private floor model =
        SurfaceClearance.minimum model
        |> Option.defaultWith (fun () -> invalidOp "Enable scene height clearance before splaying elbows")

    let private elbow (model: MotionModel) (frames: Map<string, Pose>) (side, _, sign) =
        sign * frames[side + "_e2"].Position.Y, SurfaceClearance.elbowHeight model frames side

    let private angle (a: Pose) (b: Pose) =
        let delta = Geometry.multiply (Geometry.conjugate a.Orientation) b.Orientation
        2. * acos (min 1. (abs delta.W))

    let private fixedHand (a: Pose) (b: Pose) =
        Geometry.norm (Geometry.subtract a.Position b.Position) <= 0.001
        && angle a b <= Math.PI / 180.

    let private entry model start =
        let initial = MotionModel.frames model start
        let minimum = floor model
        let heights = sides |> List.map (elbow model initial >> snd)
        let affected = heights |> List.map (fun h -> h < minimum)

        if heights |> List.exists (fun h -> h < minimum - 0.015) then
            invalidOp "Elbow is more than 15 mm below the floor; local recovery required"

        if not (List.contains true affected) then
            invalidOp "Both elbows already clear the scene floor"

        if snd (SurfaceClearance.lowestGripper model initial) < minimum then
            invalidOp "Elbow splay requires both grippers above the scene floor"

        initial, heights, affected

    let private mix t a b =
        List.map2 (fun x y -> x + (y - x) * t) a b

    let points model table start (token: CancellationToken) =
        let initial, _, affected = entry model start
        let geometryModel = { model with MinimumTipHeight = None }

        let options =
            { Solver.defaults with
                MaxIterations = 60 }

        let minimum = floor model

        let solveSide accepted ((side, offset, _) as arm) =
            let hand = initial[side + "_gripper"]
            let initialY, _ = elbow model initial arm
            let chain = if offset = 0 then model.Left else model.Right

            let rec search step (path: float list list) =
                token.ThrowIfCancellationRequested()
                let current = path.Head
                let y, z = elbow model (MotionModel.frames model current) arm

                if z >= minimum + 0.005 then
                    path
                elif step >= 8 then
                    invalidOp "No bounded outward elbow route clears this scene height"
                else
                    let seed = current |> List.skip offset |> List.take 7

                    let candidate =
                        [ for joint in 0..6 do
                              for change in [ -0.065; 0.065; -0.035; 0.035 ] do
                                  token.ThrowIfCancellationRequested()

                                  let angles =
                                      seed
                                      |> List.mapi (fun i value ->
                                          let limit = model.Limits[offset + i]

                                          Math.Clamp(
                                              value + (if i = joint then change else 0.),
                                              limit.Lower,
                                              limit.Upper
                                          ))

                                  match NativeIk.solveNear options 0.15 chain hand angles with
                                  | Failed _ -> ()
                                  | Solved solution ->
                                      let next =
                                          List.take offset current @ solution.Angles @ List.skip (offset + 7) current

                                      let ny, nz = elbow model (MotionModel.frames model next) arm

                                      if ny > y + 0.00001 && ny <= initialY + 0.06 && nz > z + 0.00001 then
                                          try
                                              let segment = [ for i in 0..12 -> mix (float i / 12.) current next ]

                                              MotionGeometry.checkPath geometryModel segment None None table token
                                              |> ignore

                                              yield next, nz
                                          with MotionGeometryRejected _ ->
                                              () ]
                        |> List.sortByDescending snd
                        |> List.tryHead

                    match candidate with
                    | Some(next, _) -> search (step + 1) (next :: path)
                    | None -> invalidOp "No collision-checked outward elbow route found"

            search 0 accepted

        List.zip sides affected
        |> List.fold (fun path (arm, needed) -> if needed then solveSide path arm else path) [ start ]
        |> List.rev

    let checkPath model (rows: float list list) (token: CancellationToken) =
        if rows.Length < 2 || rows.Length > 1441 then
            invalidArg "rows" "Elbow recovery requires a complete route of at most 12 seconds"

        let start = rows.Head
        let first, initial, affected = entry model start
        let minimum = floor model

        let lower =
            minimum
            :: List.map2 (fun h needed -> if needed then h - 0.000001 else minimum) initial affected

        let inspect q =
            token.ThrowIfCancellationRequested()
            let frames = MotionModel.frames model q

            for ((side, offset, _) as arm), needed in List.zip sides affected do
                if not (fixedHand first[side + "_gripper"] frames[side + "_gripper"]) then
                    invalidOp "Elbow splay moved a gripper beyond 1 mm or 1 degree"

                if
                    not needed
                    && List.take 7 (List.skip offset q) <> List.take 7 (List.skip offset start)
                then
                    invalidOp "Elbow splay moved an already-clear arm"

                let y, _ = elbow model frames arm
                let startY, _ = elbow model first arm

                if y < startY - 0.000001 || y > startY + 0.06 then
                    invalidOp "Elbow splay exceeded its outward bound"

            let heights =
                snd (SurfaceClearance.lowestGripper model frames)
                :: List.map (elbow model frames >> snd) sides

            if List.exists2 (fun h bound -> h < bound - 1e-9) heights lower then
                invalidOp "Elbow splay lowered a protected surface"

            heights

        let rec certify depth a ha b hb =
            let travel =
                model.SurfaceRadius * (List.map2 (fun x y -> abs (x - y)) a b |> List.sum) * 0.5

            if
                List.zip3 ha hb lower
                |> List.exists (fun (x, y, limit) -> min x y - travel < limit)
            then
                if depth >= 16 then
                    invalidOp "Cannot certify elbow splay interpolation"

                let mid = mix 0.5 a b
                let hm = inspect mid
                certify (depth + 1) a ha mid hm
                certify (depth + 1) mid hm b hb

        let _, final =
            rows.Tail
            |> List.fold
                (fun (previous, (ha: float list)) q ->
                    let hb = inspect q

                    for needed, (a, b) in List.zip affected (List.zip ha.Tail hb.Tail) do
                        if needed && b < a - 1e-7 then
                            invalidOp "Elbow splay must rise monotonically"

                    certify 0 previous ha q hb
                    q, hb)
                (start, inspect start)

        for needed, h in List.zip affected final.Tail do
            if needed && h < minimum + 0.005 - 1e-9 then
                invalidOp "Elbow splay destination lacks clearance above the floor"
