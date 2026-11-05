namespace Axol.Motion

open System
open System.Text.Json
open FsIK

/// Fixed robot-root voxel lattice. Only measured returns set bits. Unobserved space is unknown.
type PoseDepthGrid private (request: Guid, columns: uint64 array) =
    static member Cell = 0.04
    static member X0 = -0.20
    static member Y0 = -0.80
    static member Z0 = -0.40
    static member Nx = 35
    static member Ny = 40
    static member Nz = 48
    member _.Request = request

    member _.Points =
        [ for i in 0 .. columns.Length - 1 do
              for z in 0 .. PoseDepthGrid.Nz - 1 do
                  if columns[i] &&& (1UL <<< z) <> 0UL then
                      yield
                          [ PoseDepthGrid.X0 + (float (i / PoseDepthGrid.Ny) + 0.5) * PoseDepthGrid.Cell
                            PoseDepthGrid.Y0 + (float (i % PoseDepthGrid.Ny) + 0.5) * PoseDepthGrid.Cell
                            PoseDepthGrid.Z0 + (float z + 0.5) * PoseDepthGrid.Cell ] ]

    member _.ObservedCell(index: int) =
        if index < 0 || index >= columns.Length * PoseDepthGrid.Nz then
            invalidArg "index" "Invalid stereo cell"

        let column, z = index / PoseDepthGrid.Nz, index % PoseDepthGrid.Nz

        if columns[column] &&& (1UL <<< z) = 0UL then
            invalidArg "index" "Review cell was not observed"

        [ PoseDepthGrid.X0
          + (float (column / PoseDepthGrid.Ny) + 0.5) * PoseDepthGrid.Cell
          PoseDepthGrid.Y0
          + (float (column % PoseDepthGrid.Ny) + 0.5) * PoseDepthGrid.Cell
          PoseDepthGrid.Z0 + (float z + 0.5) * PoseDepthGrid.Cell ]

    member _.CheckBox(name: string, lo: Vec3, hi: Vec3, travel: float) =
        let margin = 0.010 + travel

        let first lower origin =
            max 0 (int (ceil ((lower - margin - origin) / PoseDepthGrid.Cell)) - 1)

        let last upper origin count =
            min (count - 1) (int (floor ((upper + margin - origin) / PoseDepthGrid.Cell)))

        let z0 = first lo.Z PoseDepthGrid.Z0
        let z1 = last hi.Z PoseDepthGrid.Z0 PoseDepthGrid.Nz

        if z0 <= z1 then
            let mask = ((1UL <<< (z1 + 1)) - 1UL) &&& (UInt64.MaxValue <<< z0)

            for x in first lo.X PoseDepthGrid.X0 .. last hi.X PoseDepthGrid.X0 PoseDepthGrid.Nx do
                for y in first lo.Y PoseDepthGrid.Y0 .. last hi.Y PoseDepthGrid.Y0 PoseDepthGrid.Ny do
                    let hits = columns[x * PoseDepthGrid.Ny + y] &&& mask

                    if hits <> 0UL then
                        let z = Numerics.BitOperations.TrailingZeroCount hits
                        invalidOp $"Depth return within clearance of {name} at voxel ({x}, {y}, {z})"

    static member Read(expected: Guid, data: JsonElement) =
        if
            expected = Guid.Empty
            || data.GetProperty("version").GetInt32() <> 1
            || data.GetProperty("request").GetGuid() <> expected
        then
            invalidArg "depth" "Set pose depth observation does not match this request"

        let bits = data.GetProperty("occupied").GetBytesFromBase64()

        if bits.Length <> PoseDepthGrid.Nx * PoseDepthGrid.Ny * 6 then
            invalidArg "depth" "Invalid Set pose depth grid size"

        let columns =
            Array.init (PoseDepthGrid.Nx * PoseDepthGrid.Ny) (fun i ->
                let mutable column = 0UL

                for j in 0..5 do
                    column <- column ||| (uint64 bits[6 * i + j] <<< (8 * j))

                column)

        if columns |> Array.filter ((<>) 0UL) |> Array.length < 4 then
            invalidArg "depth" "Insufficient observed depth cells for Table ready"

        PoseDepthGrid(expected, columns)
