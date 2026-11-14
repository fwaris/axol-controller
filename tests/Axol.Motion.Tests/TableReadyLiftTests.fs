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
