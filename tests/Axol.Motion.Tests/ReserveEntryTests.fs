namespace Axol.Motion.Tests

open System
open System.IO
open System.Text.Json.Nodes
open System.Threading
open Axol.Motion
open FsIK
open Xunit

module ReserveEntryTests =
    let private request () =
        JsonNode.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "reserve-entry-task-request.json")))
        |> nonNull

    let private execute (input: JsonNode) token =
        MotionPlanning.plan
            MotionPlanning.defaults
            (RaisedReadyTests.calibrated ())
            (input.ToJsonString())
            (Fixture.element {| |})
            ignore
            token
        |> Async.RunSynchronously

    let private replay = lazy (execute (request ()) CancellationToken.None)

    [<Fact>]
    let ``Recorded long first approach uses short cycle capacity instead of restarting below a millimetre`` () =
        let input =
            JsonNode.Parse(
                File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "short-cycle-progress-request.json"))
            )
            |> nonNull

        let model = RaisedReadyTests.calibrated ()
        let plan = execute input CancellationToken.None
        let rows = Fixture.rows "path" plan
        let tips = rows |> List.map (MotionGeometry.tips model)

        let travel =
            tips
            |> List.pairwise
            |> List.map (fun (a, b) -> List.map2 (fun x y -> Geometry.norm (Geometry.subtract x y)) a b)
            |> List.fold (List.map2 (+)) [ 0.; 0. ]

        // The retained receipt commanded only 0.16 / 0.52 mm. Both hands
        // must now make useful progress with the negotiated eight-second stop/caps.
        Assert.True(travel |> List.max > 0.001)
        Assert.All(travel, fun distance -> Assert.InRange(distance, 0., 0.030))
        Assert.InRange(plan.GetProperty("duration").GetDouble(), 2., 8.)
        SurfaceClearance.checkPathWithReserve 0.005 model rows CancellationToken.None

        MotionGeometry.checkPath model rows None None None CancellationToken.None
        |> ignore

        for name, limit in [ "velocity16", 0.05; "acceleration16", 0.1 ] do
            let values =
                plan.GetProperty(name).EnumerateArray()
                |> Seq.map (MotionJson.numbers 16)
                |> Seq.toList

            Assert.All(List.last values, fun value -> Assert.InRange(abs value, 0., 1e-10))

            for sample in values do
                for index in [ 0..6 ] @ [ 8..14 ] do
                    Assert.InRange(abs sample[index], 0., limit + 1e-6)

        let native =
            plan.GetProperty("path16").EnumerateArray()
            |> Seq.map (MotionJson.numbers 16)
            |> Seq.toList

        let hold = plan.GetProperty "endpoint_hold"
        Assert.Equal(2, hold.GetProperty("version").GetInt32())
        Assert.Equal(1.5, hold.GetProperty("seconds").GetDouble())
        let motionSeconds = hold.GetProperty("motion_seconds").GetDouble()
        Assert.Equal(plan.GetProperty("duration").GetDouble(), motionSeconds + 1.5)
        let boundary = int (Math.Round(motionSeconds * 120.))
        Assert.Equal(181, (native |> List.skip boundary).Length)
        Assert.All(native |> List.skip boundary, fun row -> Assert.Equal<float list>(List.last native, row))

        for key in [ "velocity16"; "acceleration16" ] do
            let tail =
                plan.GetProperty(key).EnumerateArray()
                |> Seq.skip boundary
                |> Seq.collect (MotionJson.numbers 16)

            Assert.All(tail, fun value -> Assert.Equal(0., value))

        Assert.All(
            native,
            fun row ->
                Assert.Equal(native.Head[7], row[7])
                Assert.Equal(native.Head[15], row[15])
        )

    [<Fact>]
    let ``Read-only sequential preview validates the same entry without exposing an executable plan`` () =
        let input = request ()
        let action = nonNull input["action"]
        action["kind"] <- JsonValue.Create "task_visualization"
        action["preview_strategy"] <- JsonValue.Create "observe_move_hold_v1"
        action.AsObject().Remove "execution_strategy" |> ignore
        action.AsObject().Remove "latency_budget" |> ignore
        let preview = execute input CancellationToken.None
        Assert.True(preview.GetProperty("visualization_only").GetBoolean())

        Assert.True(
            preview.GetProperty("cartesian_validation").GetProperty("accepted").GetBoolean(),
            preview.GetProperty("cartesian_validation").GetProperty("reason").GetString()
        )

        Assert.Equal("preview_only", preview.GetProperty("cartesian_ik").GetProperty("execution").GetString())
        Assert.Equal("measured", preview.GetProperty("cartesian_ik").GetProperty("ik_reference").GetString())
        Assert.Equal(8., preview.GetProperty("duration").GetDouble())
        Assert.True(preview.GetProperty("corrected_links").GetArrayLength() > 1)

        for field in [ "id"; "digest"; "path"; "path16"; "operator_token" ] do
            Assert.False(preview.TryGetProperty(field) |> fst)

    [<Fact>]
    let ``Recorded reserve deadlock becomes a bounded rising stopped model approach`` () =
        let model = RaisedReadyTests.calibrated ()
        let plan = replay.Value
        let rows = Fixture.rows "path" plan

        let lowest q =
            SurfaceClearance.partHeights model q |> List.min

        Assert.InRange(lowest rows.Head, 0.5842, 0.5844)
        Assert.True(lowest (List.last rows) >= 0.585)
        Assert.Equal(1, plan.GetProperty("reserve_entry_version").GetInt32())
        Assert.InRange(plan.GetProperty("duration").GetDouble(), 2., 8.)
        SurfaceClearance.checkPath model rows CancellationToken.None
        SurfaceClearance.checkReserveEntryPath 0.005 true model rows CancellationToken.None

        MotionGeometry.checkPath model rows None None None CancellationToken.None
        |> ignore

        let nativeRows (name: string) =
            plan.GetProperty(name).EnumerateArray()
            |> Seq.map (MotionJson.numbers 16)
            |> Seq.toList

        let native = nativeRows "path16"

        Assert.All(
            native,
            fun row ->
                Assert.Equal(native.Head[7], row[7])
                Assert.Equal(native.Head[15], row[15])
        )

        for name in [ "velocity16"; "acceleration16" ] do
            Assert.All(List.last (nativeRows name), fun value -> Assert.InRange(abs value, 0., 1e-10))

        let travel =
            rows
            |> List.map (MotionGeometry.tips model)
            |> List.pairwise
            |> List.map (fun (a, b) -> List.map2 (fun x y -> Geometry.norm (Geometry.subtract x y)) a b)
            |> List.fold (List.map2 (+)) [ 0.; 0. ]

        Assert.All(travel, fun distance -> Assert.InRange(distance, 0.001, 0.030))

    [<Fact>]
    let ``Missing support and an actual live floor violation still reject`` () =
        let missing = request ()
        (nonNull missing["action"]).AsObject().Remove "reserve_entry_version" |> ignore

        Assert.Throws<SurfaceReserveRejected>(fun () -> execute missing CancellationToken.None |> ignore)
        |> ignore

        let tooHigh = request ()
        (nonNull tooHigh["action"])["minimum_tip_height"] <- JsonValue.Create 0.580

        Assert.ThrowsAny<Exception>(fun () -> execute tooHigh CancellationToken.None |> ignore)
        |> ignore

    [<Fact>]
    let ``Reserve entry cannot stop early descend or ignore cancellation`` () =
        let model = RaisedReadyTests.calibrated ()
        let rows = Fixture.rows "path" replay.Value

        Assert.Throws<InvalidOperationException>(fun () ->
            SurfaceClearance.checkReserveEntryPath 0.005 true model [ rows.Head; rows.Head ] CancellationToken.None)
        |> ignore

        Assert.Throws<InvalidOperationException>(fun () ->
            SurfaceClearance.checkReserveEntryPath
                0.005
                true
                model
                [ rows.Head; List.last rows; rows.Head; List.last rows ]
                CancellationToken.None)
        |> ignore

        use cancelled = new CancellationTokenSource()
        cancelled.Cancel()

        Assert.Throws<OperationCanceledException>(fun () ->
            SurfaceClearance.checkReserveEntryPath 0.005 true model rows cancelled.Token)
        |> ignore

    [<Fact>]
    let ``Reserve entry checks interpolated surfaces not just its endpoints`` () =
        let original = RaisedReadyTests.calibrated ()
        let rows = Fixture.rows "path" replay.Value
        let start, finish = rows.Head, List.last rows

        let joint =
            List.map2 (fun a b -> abs (a - b)) start finish
            |> List.mapi (fun i d -> i, d)
            |> List.maxBy snd
            |> fst

        let provider (q: float list) =
            let phase = (q[joint] - start[joint]) / (finish[joint] - start[joint])

            MotionModel.frames original q
            |> Map.change
                "left_gripper"
                (Option.map (fun p ->
                    { p with
                        Position =
                            { p.Position with
                                Z = p.Position.Z - 0.02 * Math.Sin(Math.PI * phase) } }))

        let altered =
            { original with
                FrameProvider = Some provider }

        SurfaceClearance.checkPose altered start
        SurfaceClearance.checkPose altered finish

        Assert.ThrowsAny<Exception>(fun () ->
            SurfaceClearance.checkReserveEntryPath 0.005 true altered [ start; finish ] CancellationToken.None)
        |> ignore


module IkProgressTests =
    [<Fact>]
    let ``Recorded cup approach gains tool progress inside the unchanged short-cycle limits`` () =
        let model = RaisedReadyTests.calibrated ()

        let text =
            File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "ik-progress-cup-request.json"))

        let plan =
            MotionPlanning.plan MotionPlanning.defaults model text (Fixture.element {| |}) ignore CancellationToken.None
            |> Async.RunSynchronously

        let path = Fixture.rows "path" plan
        let tips = path |> List.map (MotionGeometry.tips model)

        let travel =
            tips
            |> List.pairwise
            |> List.map (fun (a, b) -> List.map2 (fun x y -> Geometry.norm (Geometry.subtract x y)) a b)
            |> List.fold (List.map2 (+)) [ 0.; 0. ]
        // The retained route commanded less than one millimetre at the right
        // hand. This exact request has a fully validated nearby alternative.
        Assert.InRange(travel[1], 0.002, 0.030)
        let first = MotionModel.frames model path.Head
        let last = MotionModel.frames model (List.last path)

        let rightTranslation =
            Geometry.norm (Geometry.subtract last["right_gripper"].Position first["right_gripper"].Position)
        // Tool-centre translation must improve too; wrist tilt alone is not progress.
        Assert.InRange(rightTranslation, 0.0015, 0.030)
        Assert.All(travel, fun value -> Assert.InRange(value, 0., 0.030))
        Assert.InRange(plan.GetProperty("duration").GetDouble(), 2., 8.)
        Assert.Equal(10., plan.GetProperty("cartesian_ik").GetProperty("ik_budget_seconds").GetDouble())
        Assert.Contains("Nearby IK", plan.GetProperty("surface_repair").GetProperty("limited_by").GetString())
        SurfaceClearance.checkPathWithReserve 0.005 model path CancellationToken.None

        MotionGeometry.checkPath model path None None None CancellationToken.None
        |> ignore

        let rows16 name =
            plan.GetProperty(name: string).EnumerateArray()
            |> Seq.map (MotionJson.numbers 16)
            |> Seq.toList

        let native = rows16 "path16"

        Assert.All(
            native,
            fun row ->
                Assert.Equal(native.Head[7], row[7])
                Assert.Equal(native.Head[15], row[15])
        )

        let hold = plan.GetProperty "endpoint_hold"
        let boundary = int (hold.GetProperty("motion_seconds").GetDouble() * 120. + 0.5)
        Assert.All(native |> List.skip boundary, fun row -> Assert.Equal<float list>(List.last native, row))

        for name, limit in [ "velocity16", 0.05; "acceleration16", 0.1 ] do
            for row in rows16 name do
                for joint in [ 0..6 ] @ [ 8..14 ] do
                    Assert.InRange(abs row[joint], 0., limit + 1e-6)

            Assert.All(List.last (rows16 name), fun value -> Assert.InRange(abs value, 0., 1e-10))

    [<Theory>]
    [<InlineData(0.)>]
    [<InlineData(-1.)>]
    [<InlineData(10.1)>]
    let ``Clearance retargeting cannot reset an exhausted or oversized IK allowance`` seconds =
        Assert.Throws<ArgumentException>(fun () ->
            TaskSurfaceRetarget.repairWithinBudget
                false
                true
                seconds
                Fixture.model
                Fixture.native
                (List.replicate 32 Fixture.native)
                CancellationToken.None
            |> ignore)
        |> ignore


module LargerCycleTests =
    [<Fact>]
    let ``Larger cup prefix gains hand progress with unchanged speeds and clearance`` () =
        let model = RaisedReadyTests.calibrated ()

        let text =
            File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "larger-cup-request.json"))

        let plan =
            MotionPlanning.plan MotionPlanning.defaults model text (Fixture.element {| |}) ignore CancellationToken.None
            |> Async.RunSynchronously

        let path = Fixture.rows "path" plan
        let first = MotionModel.frames model path.Head
        let last = MotionModel.frames model (List.last path)

        let distance side =
            Geometry.norm (Geometry.subtract last[side + "_gripper"].Position first[side + "_gripper"].Position)
        // Original four-second replay translated the right tool only 2.74 mm.
        Assert.InRange(distance "right", 0.004, 0.030)
        Assert.InRange(distance "left", 0.0025, 0.030)
        Assert.Equal(2, plan.GetProperty("sequential_cycle_version").GetInt32())
        Assert.InRange(plan.GetProperty("duration").GetDouble(), 4.001, 8.)
        let tips = path |> List.map (MotionGeometry.tips model)

        let travel =
            tips
            |> List.pairwise
            |> List.map (fun (a, b) -> List.map2 (fun x y -> Geometry.norm (Geometry.subtract x y)) a b)
            |> List.fold (List.map2 (+)) [ 0.; 0. ]

        Assert.All(travel, fun value -> Assert.InRange(value, 0., 0.030))
        SurfaceClearance.checkPathWithReserve 0.005 model path CancellationToken.None

        MotionGeometry.checkPath model path None None None CancellationToken.None
        |> ignore

        let native key =
            plan.GetProperty(key: string).EnumerateArray()
            |> Seq.map (MotionJson.numbers 16)
            |> Seq.toList

        let rows = native "path16"

        Assert.All(
            rows,
            fun row ->
                Assert.Equal(rows.Head[7], row[7])
                Assert.Equal(rows.Head[15], row[15])
        )

        for key, limit in [ "velocity16", 0.05; "acceleration16", 0.1 ] do
            let values = native key

            for row in values do
                for joint in [ 0..6 ] @ [ 8..14 ] do
                    Assert.InRange(abs row[joint], 0., limit + 1e-6)

            Assert.All(List.last values, fun value -> Assert.InRange(abs value, 0., 1e-10))

        let boundary =
            int (
                plan.GetProperty("endpoint_hold").GetProperty("motion_seconds").GetDouble()
                * 120.
                + 0.5
            )

        Assert.All(rows |> List.skip boundary, fun row -> Assert.Equal<float list>(List.last rows, row))

    [<Theory>]
    [<InlineData("short-cycle-progress-request.json", true)>]
    [<InlineData("reserve-entry-task-request.json", true)>]
    [<InlineData("coordinated-retarget-request.json", false)>]
    let ``Production Cartesian replay matches across numeric implementations`` file accepted =
        let load file =
            File.ReadAllText(Path.Combine(AppContext.BaseDirectory, file))

        use profile =
            System.Text.Json.JsonDocument.Parse(load "sdk-0237-motion-profile.json")

        let request = JsonNode.Parse(load file) |> nonNull |> _.ToJsonString()

        let run native =
            let model = MotionModel.loadWithIk native Fixture.cache profile.RootElement

            let result =
                try
                    MotionPlanning.plan
                        MotionPlanning.defaults
                        model
                        request
                        (Fixture.element {| |})
                        ignore
                        CancellationToken.None
                    |> Async.RunSynchronously
                    |> Ok
                with e ->
                    Error(MotionGeometry.errorText e)

            model, result

        let rows (key: string) (value: System.Text.Json.JsonElement) =
            value.GetProperty(key).EnumerateArray()
            |> Seq.map (MotionJson.numbers 16)
            |> Seq.toList

        match run false, run true with
        | (reference, Ok a), (native, Ok b) ->
            Assert.True accepted

            for key in [ "path16"; "velocity16"; "acceleration16" ] do
                let before, after = rows key a, rows key b
                Assert.Equal(before.Length, after.Length)
                List.iter2 (List.iter2 (fun x y -> Assert.InRange(abs (x - y), 0., 1e-7))) before after

            let clearance model q =
                let frames = MotionModel.frames model (TaskPlanner.arms q)

                MotionModel.collisionMeasurements model frames
                |> List.map (fun struct (_, _, d, floor) -> d - floor)
                |> List.min

            List.iter2
                (fun x y -> Assert.InRange(abs (clearance reference x - clearance native y), 0., 1e-8))
                (rows "path16" a)
                (rows "path16" b)
        | (_, Error a), (_, Error b) ->
            Assert.False accepted
            Assert.Contains("clearance", a)
            Assert.Equal(a, b)
        | _ -> failwith "Numeric implementations disagreed on acceptance"

    [<Fact>]
    let ``Rust-assisted plan refuses a blocked interval with clear endpoint samples`` () =
        let model = RaisedReadyTests.calibrated ()
        let first = model.TrainingReady
        let second = first |> List.mapi (fun i q -> if i = 0 then q + 0.01 else q)
        let mutable calls = 0

        let checker =
            { model.Collision with
                Configuration =
                    fun _ ->
                        Ok
                            { MinimumClearance = 1e-7
                              Closest = None }
                Edge =
                    fun a b _ ->
                        Assert.NotEqual(a[model.NativeJoints.Head], b[model.NativeJoints.Head])
                        calls <- calls + 1
                        Ok(FsMotion.BlockedEdge None) }

        let result =
            MotionGeometry.certifyCollisionPath
                { model with Collision = checker }
                [ first; second ]
                CancellationToken.None

        Assert.Equal(1, calls)
        Assert.Equal(1, result |> Option.get |> fst)
