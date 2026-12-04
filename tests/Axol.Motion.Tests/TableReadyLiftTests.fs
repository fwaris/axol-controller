namespace Axol.Motion.Tests

open System
open System.IO
open System.Text.Json
open System.Threading
open Axol.Motion
open FsIK
open Xunit

module TableReadyLiftTests =
    let private read name =
        JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, name)))

    let private model () =
        use profile = read "sdk-0237-motion-profile.json"
        use calibration = read "training-ready-pose.json"
        let sdk = MotionModel.load Fixture.cache profile.RootElement

        let values (name: string) =
            calibration.RootElement.GetProperty(name).GetProperty(sdk.Id)

        { sdk with
            TableReadySplayed = Some(values "table_ready_splayed_by_model" |> MotionJson.numbers 14)
            FullArmTableLevels =
                calibration.RootElement.GetProperty("table_ready_full_arm_levels").GetProperty(sdk.Id).EnumerateObject()
                |> Seq.map (fun field ->
                    field.Name, (field.Value.EnumerateArray() |> Seq.map (MotionJson.numbers 14) |> Seq.toList))
                |> Map.ofSeq
            TableReadySplayedLevels =
                values "table_ready_splayed_levels_by_model"
                |> fun rows -> rows.EnumerateArray() |> Seq.map (MotionJson.numbers 14) |> Seq.toList }

    let private action (model: MotionModel) =
        Fixture.element
            {| kind = DefaultPose.profile TableReadySplayed
               model_id = model.Id
               request_id = "recorded-lift-first"
               carry_policy = "forward_fold_v1"
               default_pose_policy = DefaultPose.policy
               operator_direct = true
               table_ready_goal_height = 0.570
               pose_scene_override_policy = PoseSceneOverride.policy
               preparation_binding =
                {| carry_policy = "forward_fold_v1"
                   default_pose_policy = DefaultPose.policy
                   location = "unmodeled_scene" |} |}

    [<Theory>]
    [<InlineData(0)>]
    [<InlineData(1)>]
    let ``Recorded Table ready lifts before transfer and retains exact destination and guards`` index =
        use fixture = read "table-lift-first-starts.json"
        let model = model ()

        let start =
            (fixture.RootElement.GetProperty("starts").Item(index)).GetProperty "joints"
            |> MotionJson.numbers 14

        let action = action model
        let request = Fixture.json {| start = start; action = action |}

        let result =
            MotionPlanning.plan
                MotionPlanning.defaults
                model
                request
                (Fixture.element {| default_contact_threshold = 6. |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        let path = Fixture.rows "path" result
        let order = result.GetProperty("preparation_preview").GetProperty "motion_order"
        Assert.Equal(TableReadyLift.policy, order.GetProperty("policy").GetString())
        Assert.Equal<float list>(start, path.Head)
        Assert.Equal<float list>(DefaultPose.targetForAction model action TableReadySplayed, List.last path)
        Assert.Equal(6., result.GetProperty("rest_contact_threshold").GetDouble())
        Assert.Equal(PoseSceneOverride.policy, result.GetProperty("pose_scene_override_policy").GetString())

        let liftEnd =
            int (Math.Round(order.GetProperty("lift_end_seconds").GetDouble() * 120.))

        let initialFrames, liftedFrames =
            MotionModel.frames model start, MotionModel.frames model path[liftEnd]

        for side in [ "left"; "right" ] do
            let first, lifted =
                initialFrames[side + "_gripper"], liftedFrames[side + "_gripper"]

            Assert.True(lifted.Position.Z >= first.Position.Z + 0.019)

            for q in List.take (liftEnd + 1) path do
                let hand = (MotionModel.frames model q)[side + "_gripper"]
                Assert.InRange(abs (hand.Position.X - first.Position.X), 0., 0.001)

                Assert.True(
                    SurfaceClearance.elbowHeight model (MotionModel.frames model q) side
                    >= SurfaceClearance.elbowHeight model initialFrames side - 0.000001
                )

        TableReadyLift.checkPath model path liftEnd CancellationToken.None

        MotionGeometry.checkPath model path None None None CancellationToken.None
        |> ignore

    [<Fact>]
    let ``Retargeted lift raises the recorded low elbows before retracting the hands`` () =
        let model = model ()

        let start =
            [ -0.567778945
              -0.1224347949
              -0.0009922981262
              2.476677895
              0.0151143074
              0.4017645121
              -0.137260437
              0.5662449598
              0.08600327373
              -0.00435423851
              -2.387708187
              0.1406047344
              -0.854957521
              0.1055979729 ]

        let action = action model
        let request = Fixture.json {| start = start; action = action |}
        let stages = ResizeArray<string>()

        let result =
            MotionPlanning.plan
                MotionPlanning.defaults
                model
                request
                (Fixture.element {| default_contact_threshold = 6. |})
                (fun progress -> stages.Add progress.Stage)
                CancellationToken.None
            |> Async.RunSynchronously

        Assert.Contains("Checking retargeted elbow lifts", stages)
        let path = Fixture.rows "path" result
        let order = result.GetProperty("preparation_preview").GetProperty "motion_order"

        let liftEnd =
            int (Math.Round(order.GetProperty("lift_end_seconds").GetDouble() * 120.))

        Assert.Equal<float list>(start, path.Head)
        Assert.Equal<float list>(DefaultPose.targetForAction model action TableReadySplayed, List.last path)
        TableReadyLift.checkPath model path liftEnd CancellationToken.None

        for joints in List.skip liftEnd path do
            for height in TableReadyLift.heights model joints do
                Assert.True(height >= 0.580)

    [<Fact>]
    let ``Lift-first rejects the old lowered elbow route and respects cancellation`` () =
        use fixture = read "table-lift-first-starts.json"
        let model = model ()

        let start =
            (fixture.RootElement.GetProperty("starts").Item(0)).GetProperty "joints"
            |> MotionJson.numbers 14

        let goal = DefaultPose.targetForAction model (action model) TableReadySplayed
        let bad = fixture.RootElement.GetProperty "rejected_target" |> MotionJson.numbers 14

        Assert.Throws<InvalidOperationException>(fun () ->
            TableReadyLift.checkPath model [ start; bad; goal ] 1 CancellationToken.None)
        |> ignore

        use cancelled = new CancellationTokenSource()
        cancelled.Cancel()

        Assert.ThrowsAny<OperationCanceledException>(fun () ->
            TableReadyLift.points model start goal 0.02 0.02 cancelled.Token |> ignore)
        |> ignore


    [<Theory>]
    [<InlineData(false, true, 0.015)>]
    [<InlineData(false, false, 0.015)>]
    [<InlineData(false, false, 0.020)>]
    [<InlineData(true, true, 0.015)>]
    let ``Clear-scene override can raise recorded VR ready to splayed Table ready`` interrupted withHeight elbowSpeed =
        let model = model ()

        let start =
            [ -0.1643477678
              -0.1101631224
              -0.0002253055573
              0.3011405468
              -0.00214266777
              -0.0006921291351
              -0.1593859196
              0.1459403038
              0.08331882954
              -0.002820253372
              -0.3164801598
              0.0006310939789
              -0.002359628677
              0.1548082829 ]

        let start =
            if interrupted then
                [ -0.7487860918
                  -0.2512873411
                  -0.06235051155
                  2.025310516
                  -0.003676652908
                  0.001215219498
                  -0.1616748571
                  0.7591403127
                  0.2428505421
                  0.06352329254
                  -2.01457262
                  0.001014471054
                  -0.0008337497711
                  0.1574785709 ]
            else
                start

        let fields = MotionResult.raw (action model)

        if not withHeight then
            fields.AsObject().Remove("table_ready_goal_height") |> ignore

        let action = MotionResult.element fields
        let request = Fixture.json {| start = start; action = action |}

        let result =
            MotionPlanning.plan
                { MotionPlanning.defaults with
                    TableReadyElbowRadPerSec = elbowSpeed }
                model
                request
                (Fixture.element {| default_contact_threshold = 6. |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        let path = Fixture.rows "path" result
        let preview = result.GetProperty "preparation_preview"
        let bounds = preview.GetProperty "bounds"
        let limits = preview.GetProperty "limits"
        Assert.Equal<float list>(start, path.Head)
        Assert.Equal<float list>(DefaultPose.targetForAction model action TableReadySplayed, List.last path)
        Assert.Equal(6., result.GetProperty("rest_contact_threshold").GetDouble())
        Assert.Empty(preview.GetProperty("minimum_gripper_heights").EnumerateObject())
        Assert.Equal(bounds.GetProperty("forward").GetDouble() + 0.000001, limits.GetProperty("forward").GetDouble(), 9)
        Assert.Equal(0.98, limits.GetProperty("side").GetDouble())
        Assert.Equal(0.88, limits.GetProperty("rear").GetDouble())

        MotionGeometry.checkPath model path None None None CancellationToken.None
        |> ignore

        for a, b in List.pairwise path do
            for joint in [ 3; 10 ] do
                Assert.InRange(abs (b[joint] - a[joint]) * 120., 0., elbowSpeed + 0.000001)

        let maximum =
            if withHeight then 600.
            elif elbowSpeed = 0.020 then 220.
            else 300.

        Assert.InRange(result.GetProperty("duration").GetDouble(), 1., maximum)

    [<Fact>]
    let ``Previous scene override version cannot authorize expanded scene routing`` () =
        let model = model ()
        let old = MotionResult.raw (action model)
        old["pose_scene_override_policy"] <- MotionResult.value "set_pose_scene_override_v2"

        Assert.Throws<InvalidOperationException>(fun () ->
            PoseSceneOverride.enabled (MotionResult.element old) |> ignore)
        |> ignore
