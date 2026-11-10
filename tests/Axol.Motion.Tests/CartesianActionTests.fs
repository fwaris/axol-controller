namespace Axol.Motion.Tests

open System
open System.IO
open System.Text.Json
open Axol.Motion
open FsIK
open Xunit

module CartesianActionTests =
    let private binding model state rows =
        let anchor = CartesianActions.measured model state |> Result.defaultWith failwith

        JsonSerializer.SerializeToElement
            {| version = 1
               contract_id = String.replicate 64 "a"
               geometry_id = model.Id
               representation = CartesianActions.Contract
               observation_id = "recorded-test"
               capture_time_s = 123.
               anchor = CartesianActions.encode anchor
               actions =
                rows
                |> List.map (
                    CartesianActions.measured model
                    >> Result.defaultWith failwith
                    >> CartesianActions.relative anchor
                    >> CartesianActions.encode
                ) |}

    [<Fact>]
    let ``Table ready seeds IK without replacing the measured anchor or jaw state`` () =
        let ready = DefaultPose.target Fixture.model TableReady
        let target = ready[0..6] @ [ 0.2 ] @ ready[7..13] @ [ 0.8 ]
        let value = binding Fixture.model Fixture.native (List.replicate 32 target)

        let resolved =
            CartesianPlanner.resolve Fixture.model Fixture.native value Threading.CancellationToken.None

        for actual in resolved do
            List.iter2 (fun expected value -> Assert.InRange(abs (expected - value), 0., 1e-9)) target actual

        // The posture is only a solver seed: using it as observation state must fail.
        Assert.Throws<ArgumentException>(fun () ->
            CartesianPlanner.resolve Fixture.model target value Threading.CancellationToken.None
            |> ignore)
        |> ignore

    [<Fact>]
    let ``Final Cartesian corrections preserve raw tool targets and jaw order`` () =
        let rows = List.replicate 32 Fixture.native
        let value = binding Fixture.model Fixture.native rows
        CartesianPlanner.auditRows Fixture.model value rows
        CartesianPlanner.auditRows Fixture.model value (List.take 2 rows)

        for slot in [ 0; 7; 8; 15 ] do
            let changed =
                rows
                |> List.mapi (fun i row ->
                    if i = 1 then
                        row |> List.mapi (fun j v -> if j = slot then v + 0.1 else v)
                    else
                        row)

            Assert.Throws<InvalidOperationException>(fun () -> CartesianPlanner.auditRows Fixture.model value changed)
            |> ignore

    [<Fact>]
    let ``Cartesian executable routes reject unnegotiated continuity and changed observations`` () =
        let rows = List.replicate 32 Fixture.native
        let value = binding Fixture.model Fixture.native rows

        for property, item in
            [ "continuity_version", MotionResult.value 1
              "observation_id", MotionResult.value "late" ] do
            let action =
                MotionResult.objectOf
                    [ "kind", MotionResult.value "task_policy"
                      "cartesian", MotionResult.raw value
                      "actions", MotionResult.raw (value.GetProperty "actions")
                      "observation_id", MotionResult.value "recorded-test"
                      "cartesian_execution_version", MotionResult.value 1 ]

            action[property] <- item
            let input = MotionResult.objectOf [ "action", action ] |> MotionResult.element

            Assert.Throws<InvalidOperationException>(fun () ->
                CartesianPlanner.plan Fixture.model (input.GetRawText()) input Threading.CancellationToken.None
                |> ignore)
            |> ignore

    [<Fact>]
    let ``Partial approach holds measured jaws and audits cumulative lift from raw target`` () =
        let anchor =
            CartesianActions.measured Fixture.model Fixture.native
            |> Result.defaultWith failwith

        let desired =
            { anchor with
                Left =
                    { anchor.Left with
                        Jaw = 0.
                        Pose =
                            { anchor.Left.Pose with
                                Position = Geometry.add anchor.Left.Pose.Position (Geometry.v 0. 0. -0.3) } } }

        let relative = CartesianActions.relative anchor desired |> CartesianActions.encode

        let value =
            binding Fixture.model Fixture.native (List.replicate 32 Fixture.native)
            |> MotionResult.raw

        value["actions"] <- MotionResult.value (List.replicate 32 relative)
        let value = MotionResult.element value
        CartesianPlanner.auditApproach Fixture.model value 0.5 Fixture.native

        for fraction in [ 0.75; 0.3 ] do
            Assert.Throws<InvalidOperationException>(fun () ->
                CartesianPlanner.auditApproach Fixture.model value fraction Fixture.native)
            |> ignore

        let closed = Fixture.native |> List.mapi (fun i q -> if i = 7 then 0. else q)

        Assert.Throws<InvalidOperationException>(fun () ->
            CartesianPlanner.auditApproach Fixture.model value 0.5 closed)
        |> ignore

    [<Fact>]
    let ``A late unreachable target retains a contiguous solved prefix and held jaws`` () =
        let value =
            binding Fixture.model Fixture.native (List.replicate 32 Fixture.native)
            |> MotionResult.raw

        let actions = (value["actions"] |> Option.ofObj |> Option.get).AsArray()
        // The first two complete bimanual targets are reachable. No later target
        // may be skipped or allowed to change the held prefix's jaw state.
        for i in 2..31 do
            let row = actions[i] |> Option.ofObj |> Option.get
            row[0] <- MotionResult.value 100.
            row[9] <- MotionResult.value 0.

        let result =
            CartesianPlanner.resolveChunk
                Fixture.model
                Fixture.native
                (MotionResult.element value)
                Threading.CancellationToken.None

        Assert.Equal(2, result.AcceptedSteps)
        Assert.True(result.LimitedBy.IsSome)
        Assert.Equal(32, result.Rows.Length)
        Assert.All(result.Rows, fun row -> Assert.Equal<float list>(result.Rows.Head, row))
        Assert.Equal(Fixture.native[7], result.Rows[31][7])

        Assert.Throws<InvalidOperationException>(fun () ->
            CartesianPlanner.resolve
                Fixture.model
                Fixture.native
                (MotionResult.element value)
                Threading.CancellationToken.None
            |> ignore)
        |> ignore

        let first = actions[0] |> Option.ofObj |> Option.get
        first[0] <- MotionResult.value 100.

        Assert.Throws<InvalidOperationException>(fun () ->
            CartesianPlanner.resolveChunk
                Fixture.model
                Fixture.native
                (MotionResult.element value)
                Threading.CancellationToken.None
            |> ignore)
        |> ignore

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``Cartesian reference can change without changing action frames`` committed =
        let value = binding Fixture.model Fixture.native (List.replicate 32 Fixture.native)

        let result =
            CartesianPlanner.resolveWithReference
                (if committed then
                     CommittedPosture(Fixture.native[0..6] @ Fixture.native[8..14])
                 else
                     MeasuredPosture)
                { Fixture.model with TableReady = None }
                Fixture.native
                value
                Threading.CancellationToken.None

        Assert.Equal(32, result.Length)

        Assert.Throws<InvalidOperationException>(fun () ->
            CartesianPlanner.resolve
                { Fixture.model with TableReady = None }
                Fixture.native
                value
                Threading.CancellationToken.None
            |> ignore)
        |> ignore

    [<Fact>]
    let ``Cartesian IK preserves small recorded target changes and jaws`` () =
        let start = Fixture.native

        let targets =
            [ for i in 1..32 ->
                  start
                  |> List.mapi (fun j x ->
                      if j = 0 then x + float i * 0.0001
                      elif j = 7 then 0.25
                      else x) ]

        let resolved =
            CartesianPlanner.resolve
                Fixture.model
                start
                (binding Fixture.model start targets)
                Threading.CancellationToken.None

        Assert.Equal(32, resolved.Length)

        for desired, actual in List.zip targets resolved do
            let expected =
                CartesianActions.measured Fixture.model desired |> Result.defaultWith failwith

            let value =
                CartesianActions.measured Fixture.model actual |> Result.defaultWith failwith

            Assert.InRange(
                Geometry.norm (Geometry.subtract expected.Left.Pose.Position value.Left.Pose.Position),
                0.,
                0.001
            )

            Assert.Equal(0.25, actual[7])
            Assert.Equal(start[15], actual[15])

    [<Fact>]
    let ``Cartesian IK rejects changed anchors geometry and cancellation`` () =
        let value = binding Fixture.model Fixture.native (List.replicate 32 Fixture.native)
        let changed = Fixture.native |> List.mapi (fun i x -> if i = 1 then x + 0.1 else x)

        Assert.Throws<ArgumentException>(fun () ->
            CartesianPlanner.resolve Fixture.model changed value Threading.CancellationToken.None
            |> ignore)
        |> ignore

        Assert.Throws<ArgumentException>(fun () ->
            CartesianPlanner.resolve
                { Fixture.model with
                    Id = String.replicate 64 "b" }
                Fixture.native
                value
                Threading.CancellationToken.None
            |> ignore)
        |> ignore

        use source = new Threading.CancellationTokenSource()
        source.Cancel()

        Assert.ThrowsAny<OperationCanceledException>(fun () ->
            CartesianPlanner.resolve Fixture.model Fixture.native value source.Token
            |> ignore)
        |> ignore

    let private require =
        function
        | Ok value -> value
        | Error error -> failwith error

    let private close expected actual =
        Assert.InRange(abs (expected - actual), 0., 1e-10)

    [<Fact>]
    let ``FSharp conditioning matches the independent training FK`` () =
        use fixture =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "cartesian-fk-fixture.json")))

        for item in fixture.RootElement.EnumerateArray() do
            let native = item.GetProperty("native") |> MotionJson.numbers 16
            let expected = item.GetProperty("tools") |> MotionJson.numbers 20

            let actual =
                CartesianActions.measured Fixture.model native
                |> require
                |> CartesianActions.encode

            List.iter2 close expected actual

    [<Fact>]
    let ``Cartesian columns and side order are explicit`` () =
        // Left rotates +90 degrees around Z; right is identity. Different jaw states.
        let row =
            [ 1.
              2.
              3.
              0.
              1.
              0.
              -1.
              0.
              0.
              0.2
              4.
              5.
              6.
              1.
              0.
              0.
              0.
              1.
              0.
              0.8 ]

        let action = CartesianActions.decode row |> require
        let direction = Geometry.rotate action.Left.Pose.Orientation (Geometry.v 1. 0. 0.)
        close 0. direction.X
        close 1. direction.Y
        close 0.2 action.Left.Jaw
        close 0.8 action.Right.Jaw
        List.iter2 close row (CartesianActions.encode action)

    [<Fact>]
    let ``Measured anchor stays fixed across the whole chunk`` () =
        let anchor = CartesianActions.measured Fixture.model Fixture.native |> require

        let desired =
            { anchor with
                Left =
                    { anchor.Left with
                        Pose =
                            { anchor.Left.Pose with
                                Position = Geometry.add anchor.Left.Pose.Position (Geometry.v 0.03 -0.02 0.01) }
                        Jaw = 0.6 } }

        let relative = CartesianActions.relative anchor desired
        let restored = CartesianActions.absolute anchor relative
        List.iter2 close (CartesianActions.encode desired) (CartesianActions.encode restored)
        Assert.NotEqual(0.03, relative.Left.Pose.Position.X)
        close 0.6 relative.Left.Jaw
        close anchor.Right.Jaw relative.Right.Jaw

    [<Fact>]
    let ``Rotation decoding handles half turns and rejects parallel columns`` () =
        for columns in
            [ [ 1.; 0.; 0.; 0.; -1.; 0. ]
              [ -1.; 0.; 0.; 0.; 1.; 0. ]
              [ -1.; 0.; 0.; 0.; -1.; 0. ] ] do
            let tool = [ 0.; 0.; 0. ] @ columns @ [ 0.4 ]

            let result =
                CartesianActions.decode (tool @ tool) |> require |> CartesianActions.encode

            List.iter2 close (tool @ tool) result

        Assert.True(CartesianActions.decode (List.replicate 20 0.) |> Result.isError)
        Assert.True(CartesianActions.decode (List.replicate 16 0.) |> Result.isError)
        Assert.True(CartesianActions.decode (List.replicate 20 Double.NaN) |> Result.isError)

    [<Fact>]
    let ``RTC samples use committed FK and reject reordered time or geometry`` () =
        let anchor =
            { ObservationId = "observation-123"
              CapturedAt = 123L
              GeometryId = Fixture.model.Id
              Tools = CartesianActions.measured Fixture.model Fixture.native |> require }

        let samples = [ 0., Fixture.native; 1. / 15., Fixture.native ]

        let prefix =
            CartesianActions.committedPrefix Fixture.model anchor samples |> require

        let first = CartesianActions.decode prefix.Head |> require
        close 0. (Geometry.norm first.Left.Pose.Position)
        close 0. (Geometry.norm first.Right.Pose.Position)
        close Fixture.native[7] first.Left.Jaw
        close Fixture.native[15] first.Right.Jaw

        Assert.True(
            CartesianActions.committedPrefix Fixture.model anchor (List.rev samples)
            |> Result.isError
        )

        Assert.True(
            CartesianActions.committedPrefix Fixture.model { anchor with GeometryId = "other" } samples
            |> Result.isError
        )
