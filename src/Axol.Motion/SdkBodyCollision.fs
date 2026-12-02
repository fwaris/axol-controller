namespace Axol.Motion

open System
open System.Threading
open FsIK
open FsMotion

type SdkBodyBox =
    { Name: string
      Link: string
      Pose: Pose
      HalfExtent: Vec3 }

module internal SdkBodyCollision =
    // Match the SDK 0.2.37 signed box distance along the capsule axis.
    let private golden = 0.6180339887498949
    let private steps = 18

    let private boxLocalAxis (capsule: Capsule) (boxPose: Pose) =
        let inverse = Geometry.conjugate boxPose.Orientation
        let a = Geometry.rotate inverse (Geometry.subtract capsule.A boxPose.Position)
        let b = Geometry.rotate inverse (Geometry.subtract capsule.B boxPose.Position)
        struct (a, b)

    let private localDistance (a: Vec3) (b: Vec3) radius (half: Vec3) =
        let dx, dy, dz = b.X - a.X, b.Y - a.Y, b.Z - a.Z

        let sdf t =
            let x = abs (a.X + dx * t) - half.X
            let y = abs (a.Y + dy * t) - half.Y
            let z = abs (a.Z + dz * t) - half.Z
            let px, py, pz = max 0. x, max 0. y, max 0. z
            sqrt (px * px + py * py + pz * pz) + min 0. (max x (max y z))

        let mutable lo = 0.
        let mutable hi = 1.

        for _ in 1..steps do
            let left = hi - golden * (hi - lo)
            let right = lo + golden * (hi - lo)
            if sdf left <= sdf right then hi <- right else lo <- left

        min (sdf ((lo + hi) / 2.)) (min (sdf 0.) (sdf 1.)) - radius

    let distance useRust (capsule: Capsule) boxPose half =
        let struct (a, b) = boxLocalAxis capsule boxPose

        (if useRust then
             NativeCollision.box a b capsule.Radius half golden steps
         else
             localDistance a b capsule.Radius half)

    let distanceIfNear useRust (capsule: Capsule) boxPose half minimum =
        let struct (a, b) = boxLocalAxis capsule boxPose

        if
            abs capsule.Radius <= 16.
            && CollisionBounds.separated
                (CollisionBounds.segment a b)
                (CollisionBounds.centeredBox half)
                (capsule.Radius + minimum)
        then
            ValueNone
        else
            ValueSome(
                (if useRust then
                     NativeCollision.box a b capsule.Radius half golden steps
                 else
                     localDistance a b capsule.Radius half)
            )

    let searchError (capsule: Capsule) =
        Geometry.norm (Geometry.subtract capsule.A capsule.B) * (golden ** float steps)
        / 2.

    // The box SDF is 1-Lipschitz. Relative motion of the capsule endpoints
    // in the box frame is bounded by the combined revolute reach.
    let edge reach searchError names report start finish (token: CancellationToken) =
        let rec certify depth a b first last =
            if token.IsCancellationRequested then
                Ok InterruptedEdge
            elif first.MinimumClearance < 0. || last.MinimumClearance < 0. then
                let closest =
                    if first.MinimumClearance < last.MinimumClearance then
                        first
                    else
                        last

                Ok(BlockedEdge closest.Closest)
            else
                let travel =
                    names
                    |> List.sumBy (fun name -> abs (Map.find name a - Map.find name b))
                    |> (*) reach

                if min first.MinimumClearance last.MinimumClearance >= travel + searchError then
                    Ok ClearEdge
                elif depth = 20 then
                    Ok UncertifiedEdge
                else
                    let middle = Map.map (fun name value -> (value + Map.find name b) / 2.) a

                    report middle
                    |> Result.bind (fun sample ->
                        match certify (depth + 1) a middle first sample with
                        | Ok ClearEdge -> certify (depth + 1) middle b sample last
                        | other -> other)

        report start
        |> Result.bind (fun first -> report finish |> Result.bind (certify 0 start finish first))
