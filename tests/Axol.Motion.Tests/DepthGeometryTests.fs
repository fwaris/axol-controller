namespace Axol.Motion.Tests

open System
open System.Threading
open Axol.Motion
open FsIK
open Xunit

module DepthGeometryTests =
    // Exposure-bound pose from the table-edge false positive, 2026-11-10.
    let measured =
        [ -0.43202364444732666
          -1.277505874633789
          -0.7039289474487305
          2.470158576965332
          0.048477888107299805
          0.8126137256622314
          -0.3318129777908325
          -0.3548973798751831
          0.9162585139274597
          1.2016315460205078
          -2.5226967334747314
          0.413560152053833
          -0.8393170237541199
          0.8872412443161011 ]

    let scene cells =
        let id = Guid.NewGuid()
        let bytes = Array.zeroCreate<byte> 8400

        for x, y, z in [ for x in 0..3 -> x, 0, 0 ] @ cells do
            let bit = (x * 40 + y) * 48 + z
            bytes[bit / 8] <- bytes[bit / 8] ||| (1uy <<< (bit % 8))

        PoseDepthGrid.Read(
            id,
            Fixture.element
                {| version = 1
                   request = id
                   occupied = Convert.ToBase64String bytes |}
        )

    let at (p: Vec3) =
        int (floor ((p.X + 0.20) / 0.04)), int (floor ((p.Y + 0.80) / 0.04)), int (floor ((p.Z + 0.40) / 0.04))

    let check grid =
        let model =
            { Fixture.model with
                DepthScene = Some(grid, MotionModel.depthSurfaces Fixture.model) }

        MotionGeometry.checkDepthSweep model [ measured; measured ] CancellationToken.None

    [<Fact>]
    let ``Depth excludes the empty legacy gripper box below the actual meshes`` () =
        let grid = scene [ 8, 23, 23 ]
        let pose = (MotionModel.frames Fixture.model measured)["left_gripper"]
        let box = Fixture.model.Envelope |> List.find (fun box -> box.Link = "left_gripper")

        let points =
            box.Corners
            |> List.map (fun v -> Geometry.add pose.Position (Geometry.rotate pose.Orientation v))

        let bounds (f: (Vec3 -> float) -> float) = Geometry.v (f _.X) (f _.Y) (f _.Z)
        let lo = bounds (fun axis -> points |> List.map axis |> List.min)
        let hi = bounds (fun axis -> points |> List.map axis |> List.max)

        Assert.Throws<InvalidOperationException>(fun () -> grid.CheckBox("legacy", lo, hi, 0.))
        |> ignore

        check grid

    [<Fact>]
    let ``Depth retains body and both finger travel extremes as obstacles`` () =
        let frames = MotionModel.frames Fixture.model measured

        for surface in Fixture.model.Surfaces do
            let pose = frames[surface.Link]

            for vertex in
                [ List.minBy (fun (p: Vec3) -> p.X) surface.Vertices
                  List.maxBy (fun (p: Vec3) -> p.X) surface.Vertices ] do
                let world = Geometry.add pose.Position (Geometry.rotate pose.Orientation vertex)
                let grid = scene [ at world ]
                Assert.Throws<InvalidOperationException>(fun () -> check grid) |> ignore
                Assert.Equal(5, grid.Points.Length)

    [<Fact>]
    let ``Missing mesh depth geometry fails closed`` () =
        let missing =
            { Fixture.model with
                Surfaces = Fixture.model.Surfaces |> List.filter (fun p -> p.Name <> "left_finger_2") }

        Assert.Throws<InvalidOperationException>(fun () -> MotionModel.depthSurfaces missing |> ignore)
        |> ignore
