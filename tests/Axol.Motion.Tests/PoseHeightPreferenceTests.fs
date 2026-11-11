namespace Axol.Motion.Tests

open System
open System.Threading
open Axol.Motion
open Xunit

module PoseHeightPreferenceTests =
    let start =
        [ -0.4542659521
          -1.083460093
          -0.7165840864
          2.470541954
          -0.01211357117
          0.8438947201
          -0.2852729559
          -0.4856673479
          0.8886472583
          1.638809919
          -2.454818964
          0.7322402
          -1.32150209
          1.047842622 ]

    let private requestAt (start: float list) (model: MotionModel) =
        Fixture.json
            {| start = start
               action =
                {| kind = "preparation_default_table_splayed"
                   model_id = model.Id
                   request_id = "height-preference-regression"
                   operator_direct = true
                   table_ready_goal_height = 0.570
                   pose_scene_override_policy = PoseSceneOverride.policy
                   carry_policy = "forward_fold_v1"
                   default_pose_policy = DefaultPose.policy
                   preparation_binding =
                    {| carry_policy = "forward_fold_v1"
                       default_pose_policy = DefaultPose.policy
                       location = "unmodeled_scene" |} |} |}

    let private request model = requestAt start model

    let private run (model: MotionModel) token =
        MotionPlanning.plan
            MotionPlanning.defaults
            model
            (request model)
            (Fixture.element {| default_contact_threshold = 6. |})
            ignore
            token
        |> Async.RunSynchronously

    [<Fact>]
    let ``Explicit scene override prefers the complete non-lowering Table ready entry`` () =
        let model = RaisedReadyTests.calibrated ()
        let plan = run model CancellationToken.None
        let rows = Fixture.rows "path" plan
        let preview = plan.GetProperty "preparation_preview"

        let prefixEnd =
            preview.GetProperty("stages").EnumerateArray() |> Seq.head |> _.GetDouble()

        let count = int (Math.Round(prefixEnd * 120.)) + 1
        Assert.Equal(0.570, plan.GetProperty("preferred_scene_height").GetDouble())
        Assert.InRange(prefixEnd, 0.1, 10.)
        SurfaceRecovery.checkPathFor TableRetraction model (List.take count rows) CancellationToken.None
        SurfaceClearance.checkPath model (List.skip (count - 1) rows) CancellationToken.None

        MotionGeometry.checkPath { model with MinimumTipHeight = None } rows None None None CancellationToken.None
        |> ignore

        Assert.True((SurfaceClearance.partHeights model (List.last rows) |> List.min) >= 0.595)
        Assert.InRange(plan.GetProperty("duration").GetDouble(), 1., 90.)
        Assert.Equal(PoseSceneOverride.policy, plan.GetProperty("pose_scene_override_policy").GetString())
        Assert.Equal(PoseSceneOverride.policy, preview.GetProperty("pose_scene_override_policy").GetString())

        Assert.Equal(
            MotionResult.digest (request model) model.ProfileId [ rows ],
            plan.GetProperty("digest").GetString()
        )

        Assert.Equal(6., plan.GetProperty("rest_contact_threshold").GetDouble())

        for field in [ "minimum_tip_height"; "pose_retraction"; "surface_recovery_policy"; "path16" ] do
            Assert.False(plan.TryGetProperty(field) |> fst)

    [<Fact>]
    let ``Cancellation cannot fall back to another override route`` () =
        use cancel = new CancellationTokenSource()
        cancel.Cancel()

        Assert.ThrowsAny<OperationCanceledException>(fun () ->
            run (RaisedReadyTests.calibrated ()) cancel.Token |> ignore)
        |> ignore

    [<Fact>]
    let heightPreferredOverrideRetainsContactGuardAtClearStart () =
        let model = RaisedReadyTests.calibrated ()

        let measured =
            [ -0.5290465355
              -0.9285302758
              -0.7089142799
              2.570249319
              -0.1118206978
              0.8564833999
              -0.1376419067
              0.4857121706
              0.8456963897
              0.7126822472
              -2.581753969
              0.1642918587
              -0.8271098137
              0.1921929121 ]

        let plan =
            MotionPlanning.plan
                MotionPlanning.defaults
                model
                (requestAt measured model)
                (Fixture.element {| default_contact_threshold = 6. |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        Assert.Equal(0.570, plan.GetProperty("preferred_scene_height").GetDouble())
        Assert.False(plan.TryGetProperty("pose_retraction") |> fst)
        Assert.Equal(PoseSceneOverride.policy, plan.GetProperty("pose_scene_override_policy").GetString())
        Assert.Equal(6., plan.GetProperty("rest_contact_threshold").GetDouble())
