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
        Assert.Equal(4., preview.GetProperty("duration").GetDouble())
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
        Assert.InRange(plan.GetProperty("duration").GetDouble(), 2., 4.)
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

        Assert.All(travel, fun distance -> Assert.InRange(distance, 0.001, 0.010))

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
