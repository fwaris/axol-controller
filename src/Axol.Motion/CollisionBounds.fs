namespace Axol.Motion

open System
open System.Runtime.Intrinsics
open FsIK

[<Struct>]
type internal CollisionBounds =
    { Lower: Vector256<double>
      Upper: Vector256<double>
      Eligible: bool }

module internal CollisionBounds =
    let enabled = Vector256.IsHardwareAccelerated

    // Robot-frame geometry is metre-scale. Anything outside this bounded
    // domain goes through the original scalar distance calculation.
    let private limit = Vector256.Create 16.

    let private point (p: Vec3) = Vector256.Create(p.X, p.Y, p.Z, 0.)

    let private bounded value =
        Vector256.LessThanOrEqualAll(Vector256.Abs value, limit)

    let segment a b =
        let a = point a
        let b = point b

        { Lower = Vector256.Min(a, b)
          Upper = Vector256.Max(a, b)
          Eligible = bounded a && bounded b }

    let centeredBox half =
        let upper = point half

        { Lower = Vector256.Negate upper
          Upper = upper
          Eligible = bounded upper && Vector256.GreaterThanOrEqualAll(upper, Vector256<double>.Zero) }

    // A gap on any one axis is a lower bound on distance between the
    // enclosed shapes. A positive gap also certifies an outside box SDF.
    let separated (first: CollisionBounds) (second: CollisionBounds) cutoff =
        first.Eligible
        && second.Eligible
        && abs cutoff <= 16.
        && (let margin = Vector256.Create(max 0. cutoff + 1e-9)

            Vector256.GreaterThanAny(Vector256.Subtract(first.Lower, second.Upper), margin)
            || Vector256.GreaterThanAny(Vector256.Subtract(second.Lower, first.Upper), margin))
