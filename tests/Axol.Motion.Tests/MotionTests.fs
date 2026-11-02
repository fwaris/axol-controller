namespace Axol.Motion.Tests

open System
open System.IO
open System.Net.Sockets
open System.Text
open System.Text.Json
open System.Threading
open Axol.Motion
open Xunit

module Fixture =
    let options =
        JsonSerializerOptions(PropertyNamingPolicy = JsonNamingPolicy.SnakeCaseLower)

    let json value =
        JsonSerializer.Serialize(value, options)

    let element value =
        JsonSerializer.SerializeToElement(value, options)

    let profile =
        JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-motion-profile.json")))

    let cache =
        Path.Combine(Path.GetTempPath(), "Axol.Motion.Tests", Guid.NewGuid().ToString("N"))

    let model = MotionModel.load cache profile.RootElement

    let held =
        [ -0.0262914896
          -0.03730008006
          0.7748074532
          -0.001049280167
          -0.1701111794
          0.06606602669
          -0.05753195286
          -0.02624666691
          0.0001015663147
          0.402438879
          -0.008921384811
          1.173726082
          -0.09505820274
          0.06134676933 ]

    let start, _ = MotionGeometry.normalize model "test" held
    let native = List.take 7 start @ [ 0.4 ] @ (List.skip 7 start) @ [ 0.7 ]

    let table =
        element
            {| height = 0.30
               near = 0.8
               far = 1.2
               left = 0.5
               right = -0.5 |}

    let request action =
        json {| start = held; action = action |}

    let runWith context action =
        MotionPlanning.plan MotionPlanning.defaults model (request action) context ignore CancellationToken.None
        |> Async.RunSynchronously

    let run action = runWith (element {| |}) action

    let rows (name: string) (value: JsonElement) =
        value.GetProperty(name).EnumerateArray()
        |> Seq.map (MotionJson.numbers 14)
        |> Seq.toList

    let exchange (host: AppPlanningHost) requestText (modelData: JsonElement) =
        task {
            use client = new TcpClient()
            do! client.ConnectAsync("127.0.0.1", host.Port)
            use stream = client.GetStream()

            let authentication =
                Array.append PlanningWire.magic (Encoding.ASCII.GetBytes host.Token)

            do! stream.WriteAsync(authentication.AsMemory())
            let ack = Array.zeroCreate<byte> 1
            do! stream.ReadExactlyAsync ack
            Assert.Equal(1uy, ack[0])

            let envelope =
                json
                    {| version = 1
                       model = modelData
                       request = requestText
                       context = element {| |}
                       simulate = false |}

            do! PlanningWire.write stream (Encoding.UTF8.GetBytes envelope) CancellationToken.None
            let! bytes = PlanningWire.read stream CancellationToken.None
            use result = JsonDocument.Parse(bytes.AsMemory())
            return result.RootElement.Clone()
        }

type MotionTests() =
    [<Fact>]
    member _.``Hardware profile binds the complete calibrated collision model``() =
        Assert.Equal(46, Fixture.model.Shapes.Length)
        Assert.Equal(144, Fixture.model.PairRules.Length)
        Assert.Equal(14, Fixture.model.NativeJoints.Length)
        Assert.False(Fixture.model.Simulation)
        Assert.Equal("left_s1_0", Fixture.model.NativeJoints.Head)
        Assert.Equal("right_w2_0", List.last Fixture.model.NativeJoints)

    [<Fact>]
    member _.``Changed model definitions cannot reuse a fingerprint``() =
        let definition =
            MotionJson.text (Fixture.profile.RootElement.GetProperty("definition")) + " "

        let tampered =
            Fixture.element
                {| version = 1
                   profile_id = Fixture.model.ProfileId
                   definition = definition |}

        Assert.ThrowsAny<ArgumentException>(fun () -> MotionModel.load Fixture.cache tampered |> ignore)
        |> ignore

    [<Fact>]
    member _.``Joint plans preserve the other thirteen joints for every sample``() =
        let result =
            Fixture.run
                {| kind = "joint"
                   side = "left"
                   joint = "wrist_3"
                   delta_rad = 0.005 |}

        let rows = Fixture.rows "path" result
        Assert.Equal("fsharp", result.GetProperty("planner").GetString())

        for row in rows do
            for index in 0..13 do
                if index <> 6 then
                    Assert.Equal(Fixture.start[index], row[index], 12)

        Assert.Equal(Fixture.start[6] + 0.005, (List.last rows)[6], 12)
        Assert.Equal(Fixture.model.ProfileId, result.GetProperty("collision_profile").GetString())

    [<Fact>]
    member _.``Saved plans retain their model identity and exact endpoint``() =
        let target = Fixture.start |> List.mapi (fun i q -> if i = 13 then q + 0.005 else q)

        let result =
            Fixture.run
                {| kind = "saved"
                   model_id = Fixture.model.Id
                   target = target |}

        Assert.Equal<float list>(target, MotionJson.numbers 14 (result.GetProperty "target"))

        Assert.ThrowsAny<ArgumentException>(fun () ->
            Fixture.run
                {| kind = "saved"
                   model_id = "obsolete"
                   target = target |}
            |> ignore)
        |> ignore

    [<Fact>]
    member _.``Hold has no motion and no reset authority``() =
        let result = Fixture.run {| kind = "hold" |}

        for row in Fixture.rows "path" result do
            Assert.Equal<float list>(Fixture.start, row)

        Assert.False(result.TryGetProperty("native_reset") |> fst)

    [<Fact>]
    member _.``Display only geometry preserves 33 native rows without executable authority``() =
        let unusual =
            Fixture.native
            |> List.mapi (fun i q ->
                if i = 7 then -0.25
                elif i = 15 then 1.25
                else q)

        let result =
            Fixture.run
                {| kind = "task_visualization"
                   state = unusual
                   actions = List.replicate 32 unusual |}

        Assert.True(result.GetProperty("visualization_only").GetBoolean())
        Assert.Equal(33, result.GetProperty("links").GetArrayLength())

        for key in [ "id"; "path"; "path16"; "digest" ] do
            Assert.False(result.TryGetProperty(key) |> fst)

    [<Fact>]
    member _.``Gripper and right arm execution bounds remain required``() =
        let invalid = Fixture.native |> List.mapi (fun i q -> if i = 7 then 1.1 else q)

        Assert.ThrowsAny<ArgumentException>(fun () ->
            Fixture.run
                {| kind = "task_policy"
                   state = invalid
                   actions = List.replicate 32 invalid
                   workspace = Fixture.table
                   run_id = "run"
                   latency_budget = 1.0 |}
            |> ignore)
        |> ignore

        let right = Fixture.native |> List.mapi (fun i q -> if i = 13 then q + 0.01 else q)

        Assert.ThrowsAny<ArgumentException>(fun () ->
            Fixture.run
                {| kind = "task_policy"
                   state = Fixture.native
                   actions = List.replicate 32 right
                   workspace = Fixture.table
                   run_id = "run"
                   latency_budget = 1.0 |}
            |> ignore)
        |> ignore

    [<Fact>]
    member _.``Task trajectories preserve native order endpoint and stopping reserve``() =
        let actions =
            [ for index in 1..32 ->
                  Fixture.native
                  |> List.mapi (fun i q -> if i = 6 then q + 0.0001 * float index else q) ]

        let result =
            Fixture.run
                {| kind = "task_policy"
                   state = Fixture.native
                   actions = actions
                   workspace = Fixture.table
                   run_id = "run"
                   observation_id = "obs"
                   latency_budget = 1.0 |}

        let rows =
            result.GetProperty("path16").EnumerateArray()
            |> Seq.map (MotionJson.numbers 16)
            |> Seq.toList

        Assert.Equal<float list>(Fixture.native, rows.Head)
        Assert.Equal<float list>(List.last actions, List.last rows)

        for row in rows do
            Assert.Equal(0.4, row[7], 12)
            Assert.Equal(0.7, row[15], 12)
            Assert.Equal(Fixture.native[13], row[13], 12)

        for row in result.GetProperty("velocity16").EnumerateArray() do
            let values = MotionJson.numbers 16 row
            Assert.True(values |> List.forall (fun value -> abs value <= 0.100001))

        Assert.Equal("run", result.GetProperty("run_id").GetString())
        Assert.Equal("obs", result.GetProperty("observation_id").GetString())

    [<Fact>]
    member _.``Return plans leave grippers unchanged``() =
        let target = Fixture.start |> List.mapi (fun i q -> if i = 6 then q + 0.003 else q)

        let result =
            Fixture.run
                {| kind = "task_return"
                   state = Fixture.native
                   target = target
                   workspace = Fixture.table
                   run_id = "run" |}

        Assert.True(result.GetProperty("returning").GetBoolean())
        let targetNative = MotionJson.numbers 16 (result.GetProperty "native_target")
        Assert.Equal(0.4, targetNative[7], 12)
        Assert.Equal(0.7, targetNative[15], 12)
        Assert.Equal<float list>(target, TaskPlanner.arms targetNative)

    [<Fact>]
    member _.``Reset retains the bound contact profile``() =
        let profile =
            Fixture.element
                {| frequency = 120
                   teleop_max_vel = 0.4
                   teleop_max_accel = 0.8
                   reset_torque_threshold = 6.0
                   reset_gravity_comp_kd = 0.1 |}

        let context =
            Fixture.element
                {| rest_target = Fixture.start
                   rest_contact_threshold = 6.0
                   native_reset = true
                   reset_profile = profile |}

        let result = Fixture.runWith context {| kind = "rest" |}
        Assert.True(result.GetProperty("native_reset").GetBoolean())
        Assert.Equal(6., result.GetProperty("rest_contact_threshold").GetDouble())
        Assert.Equal(profile.GetRawText(), result.GetProperty("reset_profile").GetRawText())

    [<Fact>]
    member _.``Cancelled preparation never produces a route``() =
        use cancellation = new CancellationTokenSource()
        cancellation.Cancel()

        let action =
            Fixture.element
                {| kind = "preparation_raise"
                   carry_policy = "forward_fold_v1"
                   model_id = Fixture.model.Id
                   request_id = "cancelled"
                   preparation_binding =
                    {| arm_epoch = 1
                       carry_policy = "forward_fold_v1" |} |}

        Assert.ThrowsAny<OperationCanceledException>(fun () ->
            MotionPlanning.plan
                MotionPlanning.defaults
                Fixture.model
                (Fixture.request action)
                (Fixture.element {| |})
                ignore
                cancellation.Token
            |> Async.RunSynchronously
            |> ignore)
        |> ignore

    [<Fact>]
    member _.``Cached forward kinematics returns the same immutable frames``() =
        let cached = MotionModel.withFrameCache Fixture.model
        Assert.True(MotionModel.frames Fixture.model Fixture.start = MotionModel.frames cached Fixture.start)
        Assert.Same(MotionModel.frames cached Fixture.start, MotionModel.frames cached Fixture.start)

    [<Fact>]
    member _.``Authenticated compressed transport performs a complete planning round trip``() =
        task {
            use host = new AppPlanningHost(cacheRoot = Fixture.cache)
            use client = new TcpClient()
            do! client.ConnectAsync("127.0.0.1", host.Port)
            use stream = client.GetStream()

            let authentication =
                Array.append PlanningWire.magic (Encoding.ASCII.GetBytes host.Token)

            do! stream.WriteAsync authentication
            let ack = Array.zeroCreate<byte> 1
            do! stream.ReadExactlyAsync ack
            Assert.Equal(1uy, ack[0])
            let request = Fixture.request {| kind = "hold" |}

            let envelope =
                Fixture.json
                    {| version = 1
                       model = Fixture.profile.RootElement
                       request = request
                       context = Fixture.element {| |}
                       simulate = false |}

            do! PlanningWire.write stream (Encoding.UTF8.GetBytes envelope) CancellationToken.None
            let! bytes = PlanningWire.read stream CancellationToken.None
            use document = JsonDocument.Parse(bytes.AsMemory())
            let result = document.RootElement
            Assert.True(result.GetProperty("ok").GetBoolean(), result.GetRawText())
            Assert.Equal("fsharp", result.GetProperty("plan").GetProperty("planner").GetString())
        }

    [<Fact>]
    member _.``Transport rejects a wrong authentication token``() =
        task {
            use host = new AppPlanningHost(cacheRoot = Fixture.cache)
            use client = new TcpClient()
            do! client.ConnectAsync("127.0.0.1", host.Port)
            use stream = client.GetStream()

            let authentication =
                Array.append PlanningWire.magic (Encoding.ASCII.GetBytes(String.replicate 64 "z"))

            do! stream.WriteAsync authentication
            let ack = Array.zeroCreate<byte> 1
            let! count = stream.ReadAsync ack
            Assert.True(count = 0 || ack[0] <> 1uy)
        }

    [<Fact>]
    member _.``Policy prefixes retain observation binding and reject a changed measured pose``() =
        let actions =
            List.replicate 32 (Fixture.native |> List.mapi (fun i q -> if i = 6 then q + 0.003 else q))

        let action =
            Fixture.element
                {| kind = "policy"
                   state = Fixture.native
                   actions = actions
                   workspace = Fixture.table
                   observation_id = "observed"
                   task = "Pick up the object" |}

        let result = Fixture.run action
        Assert.True(result.GetProperty("policy").GetBoolean())
        Assert.Equal("observed", result.GetProperty("observation_id").GetString())
        Assert.Equal(61, result.GetProperty("path16").GetArrayLength())
        let moved = Fixture.held |> List.mapi (fun i q -> if i = 0 then q + 0.1 else q)
        let stale = Fixture.json {| start = moved; action = action |}

        Assert.ThrowsAny<InvalidOperationException>(fun () ->
            MotionPlanning.plan
                MotionPlanning.defaults
                Fixture.model
                stale
                (Fixture.element {| |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously
            |> ignore)
        |> ignore

    [<Fact>]
    member _.``Continuous task joins preserve position velocity acceleration and playback clock``() =
        let predictions amount =
            [ for step in 1..32 ->
                  Fixture.native
                  |> List.mapi (fun i q -> if i = 6 then q + amount * float step else q) ]

        let original =
            Fixture.run
                {| kind = "task_policy"
                   state = Fixture.native
                   actions = predictions 0.0001
                   workspace = Fixture.table
                   run_id = "run"
                   latency_budget = 1.0 |}

        let at (name: string) =
            MotionJson.numbers 16 (original.GetProperty(name)[120])

        let splice =
            {| q = at "path16"
               v = at "velocity16"
               a = at "acceleration16"
               elapsed = 1.0
               blend = 1.0
               start_at = 42.0 |}

        let result =
            Fixture.run
                {| kind = "task_policy"
                   state = Fixture.native
                   actions = predictions 0.0002
                   workspace = Fixture.table
                   run_id = "run"
                   latency_budget = 1.0
                   splice = splice |}

        Assert.Equal(42., result.GetProperty("start_at").GetDouble())

        for name, expected in [ "path16", splice.q; "velocity16", splice.v; "acceleration16", splice.a ] do
            let actual = MotionJson.numbers 16 (result.GetProperty(name)[0])
            List.iter2 (fun (a: float) (b: float) -> Assert.Equal(a, b, 12)) expected actual

    [<Fact>]
    member _.``Cached profiles still authenticate the supplied definition``() =
        task {
            use host = new AppPlanningHost(cacheRoot = Fixture.cache)
            let request = Fixture.request {| kind = "hold" |}
            let! first = Fixture.exchange host request Fixture.profile.RootElement
            Assert.True(first.GetProperty("ok").GetBoolean())

            let changed =
                Fixture.element
                    {| version = 1
                       profile_id = Fixture.model.ProfileId
                       definition = MotionJson.text (Fixture.profile.RootElement.GetProperty "definition") + " " |}

            let! rejected = Fixture.exchange host request changed
            Assert.False(rejected.GetProperty("ok").GetBoolean())
            Assert.Contains("fingerprint", MotionJson.text (rejected.GetProperty "error"))

            let unsupported =
                Fixture.element
                    {| version = 2
                       profile_id = Fixture.model.ProfileId
                       definition = MotionJson.text (Fixture.profile.RootElement.GetProperty "definition") |}

            let! versionRejected = Fixture.exchange host request unsupported
            Assert.False(versionRejected.GetProperty("ok").GetBoolean())
            Assert.Contains("version", MotionJson.text (versionRejected.GetProperty "error"))
        }

    [<Fact>]
    member _.``Disconnect cancels preparation and releases the service for the next request``() =
        task {
            use host = new AppPlanningHost(cacheRoot = Fixture.cache)

            let started =
                System.Threading.Tasks.TaskCompletionSource<unit>(
                    System.Threading.Tasks.TaskCreationOptions.RunContinuationsAsynchronously
                )

            host.Progress.Add(fun value ->
                if value.Progress.Stage.StartsWith("Calculating measured", StringComparison.Ordinal) then
                    started.TrySetResult() |> ignore)

            use client = new TcpClient()
            do! client.ConnectAsync("127.0.0.1", host.Port)
            use stream = client.GetStream()

            let authentication =
                Array.append PlanningWire.magic (Encoding.ASCII.GetBytes host.Token)

            do! stream.WriteAsync(authentication.AsMemory())
            let ack = Array.zeroCreate<byte> 1
            do! stream.ReadExactlyAsync ack

            let request =
                Fixture.request
                    {| kind = "preparation_raise"
                       carry_policy = "forward_fold_v1"
                       model_id = Fixture.model.Id
                       request_id = "disconnect"
                       preparation_binding =
                        {| arm_epoch = 1
                           carry_policy = "forward_fold_v1" |} |}

            let envelope =
                Fixture.json
                    {| version = 1
                       model = Fixture.profile.RootElement
                       request = request
                       context = Fixture.element {| |}
                       simulate = false |}

            do! PlanningWire.write stream (Encoding.UTF8.GetBytes envelope) CancellationToken.None
            do! started.Task.WaitAsync(TimeSpan.FromSeconds 8.)
            client.Dispose()

            let! result =
                (Fixture.exchange host (Fixture.request {| kind = "hold" |}) Fixture.profile.RootElement)
                    .WaitAsync(TimeSpan.FromSeconds 5.)

            Assert.True(result.GetProperty("ok").GetBoolean(), result.GetRawText())
        }


type ForwardCarryTests() =
    let model = Fixture.model

    let pair left =
        let q = left |> List.map (fun value -> value * Math.PI / 180.)
        q @ List.map (~-) q

    [<Fact>]
    member _.``Every old rear fold is rejected by the front carry contract``() =
        for a in [ -75.; -60.; -45. ] do
            for b in [ -70.; -55. ] do
                for c in [ -120.; -90. ] do
                    for d in [ 100.; 120.; 140. ] do
                        Assert.True(CarryPolicy.validate model (pair [ a; b; c; d; 0.; 0.; 0. ]) |> Result.isError)

    [<Fact>]
    member _.``Forward candidates satisfy independent geometry and finger axis checks``() =
        let candidates = CarryPolicy.candidates model
        Assert.NotEmpty candidates

        for q in candidates do
            MotionGeometry.check model q None None None |> ignore
            let frames = MotionModel.frames model q
            let boxes = MotionGeometry.boxesFromFrames model frames |> Map.ofList

            for side, sign in [ "left", 1.; "right", -1. ] do
                Assert.True(
                    boxes[side + "_gripper"]
                    |> List.forall (fun p -> p.X >= 0.079999 && sign * p.Y >= 0.)
                )

                let tip =
                    MotionGeometry.tipsFromFrames frames
                    |> List.item (if side = "left" then 0 else 1)

                let palm = frames[side + "_gripper"].Position
                Assert.True((tip.X - palm.X) / 0.145 >= Math.Sqrt(0.5) - 1e-8)
                Assert.True(frames[side + "_w0"].Position.X - frames[side + "_e2"].Position.X >= 0.02)

        let known = pair [ -45.; -40.; 30.; 140.; 0.; 0.; 0. ]
        Assert.Equal(Ok(), CarryPolicy.validate model known)

        Assert.True(
            CarryPolicy.validate model ((List.skip 7 known) @ (List.take 7 known))
            |> Result.isError
        )

    [<Fact>]
    member _.``Ranking trades at most fifty millimetres for a narrower fold``() =
        let route forward width rear seconds =
            ({ Forward = forward
               Width = width
               Rear = rear
               Left = width / 2.
               Right = width / 2.
               MinimumZ = 0. }
            : SweepBounds),
            seconds

        let shortest = route 0.30 1.6 0.5 20.
        let tucked = route 0.34 1.0 0.4 30.
        let tooFar = route 0.351 0.8 0.2 10.
        let ranked = CarryPolicy.rank fst snd [ tooFar; shortest; tucked ]
        Assert.Equal(tucked, List.head ranked)
        Assert.Equal(tooFar, List.last ranked)
        let narrower = route 0.34 1.0001 0.8 50.
        let quicker = route 0.34 1.0002 0.2 10.
        Assert.Equal(narrower, CarryPolicy.rank fst snd [ quicker; narrower ] |> List.head)


    [<Fact>]
    member _.``Missing forward policy is rejected before route search``() =
        let error =
            Assert.ThrowsAny<ArgumentException>(fun () ->
                Fixture.run
                    {| kind = "preparation_raise"
                       model_id = model.Id |}
                |> ignore)

        Assert.Contains("Forward-fold", error.Message)

    [<Fact>]
    member _.``Interrupted rear pose reaches front carry with frozen hardware geometry``() =
        let start =
            [ -1.022214293
              -0.7847215533
              -0.9972985983
              1.385266066
              -0.0351228714
              -0.04189145565
              -0.09072041512
              1.013777494
              0.8065804839
              1.274111032
              -1.44432354
              0.2690739632
              0.03502500057
              -0.01838159561 ]

        let request =
            Fixture.json
                {| start = start
                   action =
                    {| kind = "preparation_raise"
                       carry_policy = "forward_fold_v1"
                       model_id = model.Id
                       request_id = "interrupted"
                       preparation_binding =
                        {| arm_epoch = 1
                           carry_policy = "forward_fold_v1" |} |} |}

        let result =
            MotionPlanning.plan
                MotionPlanning.defaults
                model
                request
                (Fixture.element {| |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        let target = MotionJson.numbers 14 (result.GetProperty "target")
        Assert.Equal(Ok(), CarryPolicy.validate model target)
        Assert.Equal<float list>(start, MotionJson.numbers 14 (result.GetProperty "start"))
        Assert.True(result.GetProperty("duration").GetDouble() <= 600.)
        let reference = MotionGeometry.references model start start

        for row in result.GetProperty("path").EnumerateArray() do
            MotionGeometry.check model (MotionJson.numbers 14 row) (Some reference) None None
            |> ignore


    [<Fact>]
    member _.``Model led task geometry is optional but authority and native bounds remain required``() =
        let actions =
            [ for index in 1..32 ->
                  Fixture.native
                  |> List.mapi (fun i q -> if i = 6 then q + float index * 0.0001 else q) ]

        let action mode supervised workspace predictions =
            {| kind = "task_policy"
               state = Fixture.native
               actions = predictions
               workspace = workspace
               table_mode = mode
               supervised = supervised
               run_id = "model-led-run"
               latency_budget = 1.0 |}

        let absent = JsonSerializer.SerializeToElement(null: obj | null)
        let result = Fixture.run (action "model_led" true absent actions)
        Assert.Equal("model_led", result.GetProperty("table_mode").GetString())
        Assert.False(result.TryGetProperty("workspace") |> fst)
        let first = result.GetProperty("path16").EnumerateArray() |> Seq.head
        Assert.Equal(16, first.GetArrayLength())

        for mode, supervised in [ "measured", true; "model_led", false; "unknown", true ] do
            Assert.ThrowsAny<ArgumentException>(fun () -> Fixture.run (action mode supervised absent actions) |> ignore)
            |> ignore

        let invalid = actions |> List.map (List.mapi (fun i q -> if i = 7 then 1.1 else q))

        Assert.ThrowsAny<ArgumentException>(fun () -> Fixture.run (action "model_led" true absent invalid) |> ignore)
        |> ignore

        let obstacle =
            Fixture.element
                {| height = 1.5
                   near = -0.5
                   far = 2.
                   right = -2.
                   left = 2. |}

        let rejected =
            Assert.Throws<MotionGeometryRejected>(fun () ->
                Fixture.run (action "measured" true obstacle actions) |> ignore)

        match (rejected :> exn) with
        | MotionGeometryRejected(TableIntersection _) -> ()
        | _ -> failwith "Expected a table intersection rejection"

        let reference = Fixture.run (action "model_led" true obstacle actions)
        Assert.Equal(obstacle.GetRawText(), reference.GetProperty("workspace").GetRawText())

type DefaultPoseTests() =
    [<Fact>]
    member _.``Both fixed defaults validate and routes minimize forward corridor``() =
        let model = Fixture.model
        let vr = DefaultPose.target model VrReady
        Assert.Equal(18., vr[3] * 180. / Math.PI, 8)
        Assert.Equal(-5., vr[1] * 180. / Math.PI, 8)
        Assert.Equal<float list>(model.TrainingReady, DefaultPose.target model TableReady)

        let interrupted =
            [ -1.022214293
              -0.7847215533
              -0.9972985983
              1.385266066
              -0.0351228714
              -0.04189145565
              -0.09072041512
              1.013777494
              0.8065804839
              1.274111032
              -1.44432354
              0.2690739632
              0.03502500057
              -0.01838159561 ]

        for start, pose in
            [ List.replicate 14 0., VrReady
              vr, TableReady
              model.TrainingReady, VrReady
              interrupted, TableReady ] do
            let request =
                Fixture.json
                    {| start = start
                       action =
                        {| kind = DefaultPose.profile pose
                           model_id = model.Id
                           request_id = "defaults"
                           carry_policy = "forward_fold_v1"
                           default_pose_policy = DefaultPose.policy
                           preparation_binding =
                            {| carry_policy = "forward_fold_v1"
                               default_pose_policy = DefaultPose.policy
                               location = "away_from_table" |} |} |}

            let plan =
                MotionPlanning.plan
                    MotionPlanning.defaults
                    model
                    request
                    (Fixture.element {| default_contact_threshold = 6. |})
                    ignore
                    CancellationToken.None
                |> Async.RunSynchronously

            let target = MotionJson.numbers 14 (plan.GetProperty "target")
            Assert.Equal<float list>(DefaultPose.target model pose, target)

            let maximum =
                max (MotionGeometry.bounds model start).Forward (MotionGeometry.bounds model target).Forward
                + 0.02

            Assert.True(
                plan.GetProperty("preparation_preview").GetProperty("bounds").GetProperty("forward").GetDouble()
                <= maximum + 1e-7
            )

            for row in plan.GetProperty("path").EnumerateArray() do
                MotionGeometry.check model (MotionJson.numbers 14 row) None None None |> ignore

            Assert.False(plan.TryGetProperty("native_reset") |> fst)
