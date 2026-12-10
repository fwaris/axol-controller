namespace Axol.Motion.Tests

open System
open System.IO
open System.Net.Sockets
open System.Text
open System.Text.Json
open System.Threading
open Axol.Motion
open Xunit

// These planners deliberately use wall-clock search budgets. Running many
// numerical searches concurrently tests machine contention, not route feasibility.
[<assembly: CollectionBehavior(DisableTestParallelization = true)>]
do ()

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

    /// Reuse the separately recorded higher Table-ready start; keep prediction rows intact.
    let fromRaisedTaskStart (request: JsonElement) =
        use source =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "retarget-task-request.json")))

        let start = source.RootElement.GetProperty "start" |> MotionJson.numbers 14

        let state =
            request.GetProperty("action").GetProperty("state") |> MotionJson.numbers 16

        let state = List.take 7 start @ [ state[7] ] @ List.skip 7 start @ [ state[15] ]

        let action =
            request.GetProperty("action").EnumerateObject()
            |> Seq.map (fun p ->
                p.Name,
                if p.Name = "state" then
                    MotionResult.value state
                else
                    MotionResult.raw p.Value)
            |> Seq.toList
            |> MotionResult.objectOf
            |> MotionResult.element

        MotionResult.objectOf [ "start", MotionResult.value start; "action", MotionResult.raw action ]
        |> MotionResult.element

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

module CollisionBroadPhaseTests =
    [<Fact>]
    let ``SIMD body clearance preserves scalar decisions and first failing pair`` () =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        let boxModel = MotionModel.load Fixture.cache profile.RootElement
        let random = Random 801

        for model in [ Fixture.model; boxModel ] do
            let poses =
                [ yield Fixture.start
                  yield model.TrainingReady
                  yield DefaultPose.target model VrReady
                  yield DefaultPose.target model TableReady

                  for _ in 1..128 do
                      yield
                          model.Limits
                          |> List.map (fun limit -> limit.Lower + random.NextDouble() * (limit.Upper - limit.Lower)) ]

            for q in poses do
                let frames = MotionModel.frames model q

                let expected =
                    MotionModel.collisionMeasurements model frames
                    |> List.tryPick (fun struct (first, second, separation, minimum) ->
                        if separation < minimum then
                            Some(SdkClearance(first, second, separation, minimum))
                        else
                            None)

                let actual =
                    try
                        MotionGeometry.collisionAtFrames model frames
                        None
                    with MotionGeometryRejected error ->
                        Some error

                Assert.Equal<GeometryFailure option>(expected, actual)

    [<Fact>]
    let ``SIMD cross arm clearance preserves the exact boundary`` () =
        let model =
            { Fixture.model with
                PairRules = []
                BoxRules = []
                Envelope = Fixture.model.Envelope |> List.filter (fun item -> item.Link = "base") }

        let held = MotionModel.frames model Fixture.start

        for separation in [ 0.1 - 1e-10; 0.1; 0.1 + 1e-10; 0.3 ] do
            let frames =
                held
                |> Map.map (fun name pose ->
                    if name.StartsWith("left_", StringComparison.Ordinal) then
                        { FsIK.Geometry.identity with
                            Position = FsIK.Geometry.v 0. 0. 1. }
                    elif name.StartsWith("right_", StringComparison.Ordinal) then
                        { FsIK.Geometry.identity with
                            Position = FsIK.Geometry.v 0. separation 1. }
                    else
                        pose)

            let actual =
                try
                    MotionGeometry.checkFrames model frames None None None |> ignore
                    None
                with MotionGeometryRejected error ->
                    Some error

            if separation < 0.1 then
                match actual with
                | Some(CrossArmClearance distance) -> Assert.Equal(separation, distance, 14)
                | _ -> failwithf "Expected the cross-arm rejection, got %A" actual
            else
                Assert.Equal<GeometryFailure option>(None, actual)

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
    member _.NativePreflightChecksJointRequestIntegrity() =
        let action =
            {| kind = "joint"
               side = "left"
               joint = "shoulder_1"
               delta_rad = 0.001 |}

        let request = Fixture.request action
        let plan = Fixture.run action

        let check value =
            WorkstationPreflight.desktop Fixture.model request (Fixture.element {| |}) value CancellationToken.None

        Assert.Equal(plan.GetRawText(), (check plan).GetRawText())
        let changed = System.Text.Json.Nodes.JsonNode.Parse(plan.GetRawText()) |> nonNull
        changed["digest"] <- System.Text.Json.Nodes.JsonValue.Create("changed")

        let ex =
            Assert.Throws<InvalidOperationException>(fun () ->
                check (JsonSerializer.SerializeToElement changed) |> ignore)

        Assert.Contains("integrity", ex.Message)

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

        let invalid = actions |> List.map (List.mapi (fun i q -> if i = 0 then 100. else q))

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
    member _.``SDK 0.2.37 box profile validates the raised Table ready route``() =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        let model = MotionModel.load Fixture.cache profile.RootElement
        Assert.Equal(22, model.Shapes.Length)
        Assert.Equal(7, model.BoxShapes.Length)
        Assert.Equal(126, model.BoxRules.Length)

        use history =
            JsonDocument.Parse(
                File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "table-ready-asymmetric-starts.json"))
            )

        let previous =
            history.RootElement.GetProperty(Fixture.model.Id).GetProperty("table")
            |> MotionJson.numbers 14

        let error =
            Assert.Throws<MotionGeometryRejected>(fun () ->
                MotionGeometry.collisionAtFrames model (MotionModel.frames model previous))

        Assert.Contains("right_e1", MotionGeometry.errorText error)
        Assert.Contains("s1", MotionGeometry.errorText error)

        let target = DefaultPose.target model TableReady
        let start = DefaultPose.target model VrReady
        let recorded = MotionModel.frames model model.TrainingReady
        let raised = MotionModel.frames model target
        let rise = FsIK.Geometry.v 0. 0. 0.1016

        for name in [ "right_gripper" ] do
            let expected = FsIK.Geometry.add recorded[name].Position rise
            Assert.InRange(FsIK.Geometry.norm (FsIK.Geometry.subtract raised[name].Position expected), 0., 0.000001)

            for axis in [ FsIK.Geometry.v 1. 0. 0.; FsIK.Geometry.v 0. 1. 0.; FsIK.Geometry.v 0. 0. 1. ] do
                let a = FsIK.Geometry.rotate recorded[name].Orientation axis
                let b = FsIK.Geometry.rotate raised[name].Orientation axis
                Assert.InRange(FsIK.Geometry.norm (FsIK.Geometry.subtract a b), 0., 0.00001)

        let report =
            model.Collision.Configuration(MotionModel.configuration model target)
            |> function
                | Ok value -> value
                | Error reason -> failwith reason

        Assert.True(report.MinimumClearance >= 0.008)

        let request =
            Fixture.json
                {| start = start
                   action =
                    {| kind = DefaultPose.profile TableReady
                       model_id = model.Id
                       request_id = "sdk-0237-table-ready"
                       carry_policy = "forward_fold_v1"
                       default_pose_policy = DefaultPose.policy
                       preparation_binding =
                        {| carry_policy = "forward_fold_v1"
                           default_pose_policy = DefaultPose.policy
                           location = "away_from_table" |} |} |}

        let result =
            MotionPlanning.plan
                MotionPlanning.defaults
                model
                request
                (Fixture.element {| |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        Assert.Equal<float list>(target, MotionJson.numbers 14 (result.GetProperty "target"))
        Assert.Equal(model.ProfileId, MotionJson.text (result.GetProperty "collision_profile"))

    [<Fact>]
    member _.``SDK splayed Table ready can be planned from VR ready at the original motion limits``() =
        let read name =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, name)))

        use profile = read "sdk-0237-motion-profile.json"
        use calibration = read "training-ready-pose.json"
        let sdk = MotionModel.load Fixture.cache profile.RootElement

        let target =
            calibration.RootElement.GetProperty("table_ready_splayed_by_model").GetProperty(sdk.Id)
            |> MotionJson.numbers 14

        let model =
            { sdk with
                VrTableRoute = Some(calibration.RootElement.GetProperty("vr_table_routes").GetProperty(sdk.Id))
                TableReadySplayed = Some target }

        let start = DefaultPose.target model VrReady


        let forward =
            DefaultPose.transferRoute model start TableReadySplayed target |> Option.get

        let reverse = DefaultPose.transferRoute model target VrReady start |> Option.get
        Assert.Equal<float list list>(List.rev forward, reverse)
        Assert.Equal(4, forward.Length)

        let settled =
            start
            |> List.mapi (fun joint value -> if joint = 0 then value + 0.02 else value)

        Assert.Equal<float list list>(
            settled :: forward,
            DefaultPose.transferRoute model settled TableReadySplayed target |> Option.get
        )

        let request =
            Fixture.json
                {| start = start
                   action =
                    {| kind = DefaultPose.profile TableReadySplayed
                       model_id = model.Id
                       request_id = "sdk-splayed-from-vr"
                       carry_policy = "forward_fold_v1"
                       default_pose_policy = DefaultPose.policy
                       preparation_binding =
                        {| carry_policy = "forward_fold_v1"
                           default_pose_policy = DefaultPose.policy
                           location = "away_from_table" |} |} |}

        let result =
            MotionPlanning.plan
                MotionPlanning.defaults
                model
                request
                (Fixture.element {| |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        Assert.Equal<float list>(target, MotionJson.numbers 14 (result.GetProperty "target"))

        let stages =
            result.GetProperty("preparation_preview").GetProperty("stages").EnumerateArray()

        let durations = 0. :: (stages |> Seq.map MotionJson.number |> Seq.toList)
        Assert.True(durations.Length >= forward.Length)
        Assert.InRange(List.last durations, 0., 600.)

        for previous, current in List.pairwise durations do
            Assert.InRange(current - previous, 0., 150. + 1e-9)

    [<Fact>]
    member _.``High tabletop splayed preset clears the normal floor after the reviewed entry``() =
        let read name =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, name)))

        use profile = read "sdk-0237-motion-profile.json"
        use calibration = read "training-ready-pose.json"
        let sdk = MotionModel.load Fixture.cache profile.RootElement

        let wide =
            calibration.RootElement.GetProperty("table_ready_splayed_by_model").GetProperty(sdk.Id)
            |> MotionJson.numbers 14

        let levels =
            calibration.RootElement
                .GetProperty("table_ready_splayed_levels_by_model")
                .GetProperty(sdk.Id)
                .EnumerateArray()
            |> Seq.map (MotionJson.numbers 14)
            |> Seq.toList

        let model =
            { sdk with
                TableReadySplayed = Some wide
                FullArmTableLevels =
                    calibration.RootElement
                        .GetProperty("table_ready_full_arm_levels")
                        .GetProperty(sdk.Id)
                        .EnumerateObject()
                    |> Seq.map (fun field ->
                        field.Name, (field.Value.EnumerateArray() |> Seq.map (MotionJson.numbers 14) |> Seq.toList))
                    |> Map.ofSeq
                TableReadySplayedLevels = levels }

        let request =
            Fixture.json
                {| start = wide
                   action =
                    {| kind = DefaultPose.profile TableReadySplayed
                       model_id = model.Id
                       request_id = "sdk-higher-table-splayed"
                       carry_policy = "forward_fold_v1"
                       default_pose_policy = DefaultPose.policy
                       operator_direct = true
                       table_ready_goal_height = 0.55
                       minimum_tip_height = 0.542
                       tip_height_version = SurfacePolicy.Version
                       gripper_surface_margin = SurfacePolicy.Margin
                       gripper_surface_geometry = SurfacePolicy.GeometryId
                       preparation_binding =
                        {| carry_policy = "forward_fold_v1"
                           default_pose_policy = DefaultPose.policy
                           location = "unmodeled_scene" |} |} |}

        let result =
            MotionPlanning.plan
                MotionPlanning.defaults
                model
                request
                (Fixture.element {| |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        let path = Fixture.rows "path" result
        Assert.Equal<float list>(wide, path.Head)
        let target = List.last path
        let calibrated = model.FullArmTableLevels[DefaultPose.profile TableReadySplayed]
        Assert.Contains(target, calibrated)

        let floor q =
            snd (SurfaceClearance.fullArmLowest model (MotionModel.frames model q))

        Assert.True(floor wide < 0.575)
        Assert.True(floor target >= 0.575)
        Assert.Equal<float list>(calibrated |> List.find (fun q -> floor q >= 0.575), target)

        SurfaceClearance.checkPath
            { model with
                MinimumTipHeight = Some 0.542 }
            path
            CancellationToken.None

    [<Fact>]
    member _.``VR ready beside a measured table and below a global floor are distinct cases``() =
        let model = Fixture.model

        let request nearEdge (minimum: float option) =
            Fixture.json
                {| start = model.TrainingReady
                   action =
                    {| kind = DefaultPose.profile VrReady
                       model_id = model.Id
                       request_id = "vr-table-clearance"
                       carry_policy = "forward_fold_v1"
                       default_pose_policy = DefaultPose.policy
                       workspace =
                        {| height = 0.451
                           near = nearEdge
                           far = 1.2
                           right = -0.5
                           left = 0.5 |}
                       minimum_tip_height = minimum
                       tip_height_version = SurfacePolicy.Version
                       gripper_surface_margin = SurfacePolicy.Margin
                       gripper_surface_geometry = SurfacePolicy.GeometryId
                       preparation_binding =
                        {| carry_policy = "forward_fold_v1"
                           default_pose_policy = DefaultPose.policy
                           location = "at_table" |} |} |}

        let plan nearEdge minimum =
            MotionPlanning.plan
                MotionPlanning.defaults
                model
                (request nearEdge minimum)
                (Fixture.element {| default_contact_threshold = 6. |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        let beside = plan 0.55 None
        Assert.Equal<float list>(DefaultPose.target model VrReady, MotionJson.numbers 14 (beside.GetProperty "target"))

        let floor =
            Assert.Throws<InvalidOperationException>(fun () -> plan 0.55 (Some 0.451) |> ignore)

        Assert.Contains("VR ready destination", floor.Message)
        Assert.Contains("0.4610 m", floor.Message)

        let obstacle =
            Assert.Throws<MotionGeometryRejected>(fun () -> plan 0.0 None |> ignore)

        Assert.Contains("tabletop", MotionGeometry.errorText obstacle)

    [<Fact>]
    member _.``Both fixed defaults validate and routes minimize forward corridor``() =
        let model = Fixture.model
        let vr = DefaultPose.target model VrReady
        Assert.Equal(18., vr[3] * 180. / Math.PI, 8)
        Assert.Equal(-5., vr[1] * 180. / Math.PI, 8)
        let table = DefaultPose.target model TableReady
        let recordedFrames = MotionModel.frames model model.TrainingReady
        let raisedFrames = MotionModel.frames model table
        let rise = FsIK.Geometry.v 0. 0. 0.0254

        for name in [ "right_gripper" ] do
            let original = recordedFrames[name]
            let raised = raisedFrames[name]
            let expected = FsIK.Geometry.add original.Position rise
            Assert.InRange(FsIK.Geometry.norm (FsIK.Geometry.subtract raised.Position expected), 0., 0.000001)

            for axis in [ FsIK.Geometry.v 1. 0. 0.; FsIK.Geometry.v 0. 1. 0.; FsIK.Geometry.v 0. 0. 1. ] do
                let a = FsIK.Geometry.rotate original.Orientation axis
                let b = FsIK.Geometry.rotate raised.Orientation axis
                Assert.InRange(FsIK.Geometry.norm (FsIK.Geometry.subtract a b), 0., 0.00001)

        let originalHeights = SurfaceRecovery.heights model model.TrainingReady
        let raisedHeights = SurfaceRecovery.heights model table
        Assert.Equal(0.0254, raisedHeights[1] - originalHeights[1], 6)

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
              table, VrReady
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

    [<Theory>]
    [<InlineData(1.0, 1.3359375, 1.0)>]
    [<InlineData(0.0, -0.3359375, 0.0)>]
    member _.``Model gripper saturation preserves raw values and strict native trajectory bounds``
        (startGrip, rawGrip, endpoint)
        =
        let start =
            Fixture.native
            |> List.mapi (fun index q ->
                if index = 7 then startGrip
                elif index = 15 then 1.
                else q)

        let actions =
            [ for step in 1..32 ->
                  start
                  |> List.mapi (fun index q ->
                      if index = 7 then rawGrip
                      elif index = 15 then 1.1953125
                      elif index = 6 then q + float step * 0.0001
                      else q) ]

        let action =
            Fixture.element
                {| kind = "task_policy"
                   state = start
                   actions = actions
                   workspace = Fixture.table
                   run_id = "run"
                   observation_id = "obs"
                   latency_budget = 1. |}

        let before = action.GetRawText()

        let result =
            MotionPlanning.plan
                MotionPlanning.defaults
                Fixture.model
                (Fixture.request action)
                (Fixture.element {| |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        Assert.Equal(before, action.GetRawText())
        Assert.Equal(rawGrip, actions.Head[7])
        Assert.Equal("unit_interval_v1", result.GetProperty("gripper_target_policy").GetString())

        for row in result.GetProperty("path16").EnumerateArray() do
            let values = MotionJson.numbers 16 row
            Assert.Equal(endpoint, values[7], 10)
            Assert.Equal(1., values[15], 10)
            Assert.True(values[7] >= 0. && values[7] <= 1.)

        for row in result.GetProperty("velocity16").EnumerateArray() do
            Assert.True(MotionJson.numbers 16 row |> List.forall (fun value -> abs value <= 0.100001))

    [<Fact>]
    member _.``Gripper conversion cannot repair measured state or enable right arm predictions``() =
        let make state actions =
            Fixture.run
                {| kind = "task_policy"
                   state = state
                   actions = actions
                   workspace = Fixture.table
                   run_id = "run"
                   latency_budget = 1. |}
            |> ignore

        let actions =
            [ for step in 1..32 ->
                  Fixture.native
                  |> List.mapi (fun i q -> if i = 6 then q + float step * 0.0001 else q) ]

        let invalidState = Fixture.native |> List.mapi (fun i q -> if i = 7 then 1.1 else q)

        Assert.ThrowsAny<ArgumentException>(fun () -> make invalidState actions)
        |> ignore

        let rightMoves =
            actions |> List.map (List.mapi (fun i q -> if i = 14 then q + 0.01 else q))

        let error =
            Assert.ThrowsAny<ArgumentException>(fun () -> make Fixture.native rightMoves)

        Assert.Contains("right arm", error.Message)

        let invalidJoint =
            actions |> List.map (List.mapi (fun i q -> if i = 0 then 100. else q))

        Assert.ThrowsAny<ArgumentException>(fun () -> make Fixture.native invalidJoint)
        |> ignore

    [<Fact>]
    member _.``Explicit task intent supports both arms and bounded grippers while legacy stays parked``() =
        let start =
            Fixture.native
            |> List.mapi (fun index q -> if index = 7 || index = 15 then 1. else q)

        let actions =
            [ for step in 1..32 ->
                  start
                  |> List.mapi (fun index q ->
                      if index = 7 then 1.3359375 - 0.5359375 * float step / 32.
                      elif index = 15 then 1.1953125
                      elif index = 6 then q + 0.0001 * float step
                      elif index = 14 then q - 0.0001 * float step
                      else q) ]

        let result =
            Fixture.run
                {| kind = "task_policy"
                   state = start
                   actions = actions
                   workspace = Fixture.table
                   run_id = "run"
                   latency_budget = 1.
                   operator_direct = true
                   operator_token = "9f11c31b-537f-4d66-b7b1-b7c2a3f4b334" |}

        let path =
            result.GetProperty("path16").EnumerateArray()
            |> Seq.map (MotionJson.numbers 16)
            |> Seq.toList

        Assert.Equal(0.8, (List.last path)[7], 10)
        Assert.Equal(1., (List.last path)[15], 10)
        Assert.Equal((List.last actions)[14], (List.last path)[14], 10)
        Assert.Equal((List.last actions)[6], (List.last path)[6], 10)

        for row in path do
            Assert.InRange(row[7], 0., 1.)
            Assert.InRange(row[15], 0., 1.)

    [<Fact>]
    member _.``Full chunk retiming tries the exact 24 second boundary``() =
        let actions =
            [ for step in 1..32 ->
                  Fixture.native
                  |> List.mapi (fun i q -> if i = 6 then q + 0.42 * float step / 32. else q) ]

        let result =
            Fixture.run
                {| kind = "task_policy"
                   state = Fixture.native
                   actions = actions
                   workspace = Fixture.table
                   run_id = "run"
                   latency_budget = 1. |}

        Assert.Equal(24., result.GetProperty("duration").GetDouble(), 10)

    [<Fact>]
    member _.``Long explicit chunks fall back to a stopped six second prefix of the first meaningful action``() =
        let actions =
            [ for step in 0..31 ->
                  Fixture.native
                  |> List.mapi (fun i q ->
                      if step < 3 then q
                      elif i = 6 then q + (if step % 2 = 1 then 0.6 else -0.6)
                      elif i = 14 then q - (if step % 2 = 1 then 0.6 else -0.6)
                      elif i = 7 then 1.3359375
                      else q) ]

        let result =
            Fixture.run
                {| kind = "task_policy"
                   state = Fixture.native
                   actions = actions
                   workspace = Fixture.table
                   run_id = "run"
                   latency_budget = 1.
                   operator_direct = true
                   operator_token = "9f11c31b-537f-4d66-b7b1-b7c2a3f4b334"
                   task_execution_policy = "bounded_prefix_v1" |}

        let prefix = result.GetProperty("task_prefix")
        Assert.Equal(3, prefix.GetProperty("step").GetInt32())
        let scale = prefix.GetProperty("scale").GetDouble()
        Assert.InRange(scale, 1e-6, 1.)
        Assert.Equal(6., result.GetProperty("duration").GetDouble())
        Assert.True(result.GetProperty("fresh_after_hold").GetBoolean())

        let path =
            result.GetProperty("path16").EnumerateArray()
            |> Seq.map (MotionJson.numbers 16)
            |> Seq.toList

        Assert.Equal(721, path.Length)
        Assert.Equal(Fixture.native[6] + 0.6 * scale, (List.last path)[6], 10)
        Assert.Equal(Fixture.native[14] - 0.6 * scale, (List.last path)[14], 10)

        for name in [ "velocity16"; "acceleration16" ] do
            let rows =
                result.GetProperty(name).EnumerateArray()
                |> Seq.map (MotionJson.numbers 16)
                |> Seq.toList

            Assert.All(rows.Head @ List.last rows, fun value -> Assert.InRange(abs value, 0., 1e-10))

    [<Fact>]
    member _.``Bounded task policy preserves complete chunks that already fit``() =
        let actions =
            [ for step in 1..32 ->
                  Fixture.native
                  |> List.mapi (fun i q -> if i = 6 then q + 0.0001 * float step else q) ]

        let result =
            Fixture.run
                {| kind = "task_policy"
                   state = Fixture.native
                   actions = actions
                   workspace = Fixture.table
                   run_id = "run"
                   latency_budget = 1.
                   operator_direct = true
                   operator_token = "9f11c31b-537f-4d66-b7b1-b7c2a3f4b334"
                   task_execution_policy = "bounded_prefix_v1" |}

        Assert.False(fst (result.TryGetProperty "task_prefix"))
        Assert.True(result.GetProperty("fresh_after_hold").GetBoolean())
        Assert.Equal((List.last actions)[6], (MotionJson.numbers 16 (result.GetProperty("native_target")))[6], 10)

    [<Fact>]
    member _.``Legacy chunks cannot silently opt into short execution``() =
        let actions =
            [ for step in 0..31 ->
                  Fixture.native
                  |> List.mapi (fun i q ->
                      if i = 6 then
                          q + (if step % 2 = 0 then 0.6 else -0.6)
                      else
                          q) ]

        let error =
            Assert.ThrowsAny<InvalidOperationException>(fun () ->
                Fixture.run
                    {| kind = "task_policy"
                       state = Fixture.native
                       actions = actions
                       workspace = Fixture.table
                       run_id = "run"
                       latency_budget = 1. |}
                |> ignore)

        Assert.Contains("24 seconds", error.Message)

    member private _.BoundedPrediction(actions: float list list) =
        Fixture.run
            {| kind = "task_policy"
               state = Fixture.native
               actions = actions
               workspace = Fixture.table
               run_id = "run"
               latency_budget = 1.
               operator_direct = true
               operator_token = "9f11c31b-537f-4d66-b7b1-b7c2a3f4b334"
               task_execution_policy = "bounded_prefix_v1" |}

    [<Fact>]
    member this.``Unused out of range elbow tail selects a legal early prefix without changing raw actions``() =
        let actions =
            [ for step in 0..31 ->
                  Fixture.native
                  |> List.mapi (fun index q ->
                      if step >= 30 && index = 11 then
                          (if step = 30 then -2.625 else -2.640625)
                      elif index = 6 then
                          q + 0.0001 * float (step + 1)
                      else
                          q) ]

        let result = this.BoundedPrediction actions
        Assert.Equal(6., result.GetProperty("duration").GetDouble())
        Assert.Equal(0, result.GetProperty("task_prefix").GetProperty("step").GetInt32())

        for row in result.GetProperty("path16").EnumerateArray() do
            let arms = MotionJson.numbers 16 row |> TaskPlanner.arms

            List.zip Fixture.model.Limits arms
            |> List.iter (fun (limit, value) -> Assert.InRange(value, limit.Lower, limit.Upper))

        Assert.Equal(-2.625, actions[30][11])
        Assert.Equal(-2.640625, actions[31][11])

    [<Fact>]
    member this.``The original first meaningful joint target must be legal even if scaling could hide it``() =
        let invalid =
            Fixture.native |> List.mapi (fun index q -> if index = 11 then -2.640625 else q)

        let error =
            Assert.ThrowsAny<ArgumentException>(fun () -> this.BoundedPrediction(List.replicate 32 invalid) |> ignore)

        Assert.Contains("right_e1_0", error.Message)
        Assert.Contains("-2.640625", error.Message)
        Assert.Contains("allowed", error.Message)
        Assert.Contains("actions[0]", error.Message)

    [<Fact>]
    member _.``Complete legacy predictions still reject illegal future targets with joint details``() =
        let actions =
            [ for step in 0..31 ->
                  Fixture.native
                  |> List.mapi (fun index q ->
                      if step = 31 && index = 11 then -2.640625
                      elif index = 6 then q + 0.0001
                      else q) ]

        let error =
            Assert.ThrowsAny<ArgumentException>(fun () ->
                Fixture.run
                    {| kind = "task_policy"
                       state = Fixture.native
                       actions = actions
                       workspace = Fixture.table
                       run_id = "run"
                       latency_budget = 1. |}
                |> ignore)

        Assert.Contains("right_e1_0", error.Message)
        Assert.Contains("actions[31]", error.Message)


    member private _.ProjectedPrediction(state: float list, actions: float list list, policy: string) =
        Fixture.run
            {| kind = "task_policy"
               state = state
               actions = actions
               workspace = Fixture.table
               run_id = "run"
               latency_budget = 1.
               operator_direct = true
               operator_token = "9f11c31b-537f-4d66-b7b1-b7c2a3f4b334"
               task_execution_policy = "bounded_prefix_v1"
               joint_target_policy = policy |}

    [<Theory>]
    [<InlineData(3, true)>]
    [<InlineData(3, false)>]
    [<InlineData(11, true)>]
    [<InlineData(11, false)>]
    member this.``Model targets at exactly ten percent beyond either elbow limit clamp to the native limit``
        (slot: int, lower: bool)
        =
        let limit = Fixture.model.Limits[if slot < 7 then slot else slot - 1]
        let bound = if lower then limit.Lower else limit.Upper
        let raw = bound + (if lower then -0.1 else 0.1) * (limit.Upper - limit.Lower)

        let row =
            Fixture.native
            |> List.mapi (fun i q ->
                if i = slot then raw
                elif i = 6 then q + 0.0001
                else q)

        let actions = List.replicate 32 row

        let result =
            this.ProjectedPrediction(Fixture.native, actions, "range_margin_10pct_v1")

        Assert.Equal(32, result.GetProperty("joint_correction_count").GetInt32())
        Assert.Equal("range_margin_10pct_v1", result.GetProperty("joint_target_policy").GetString())

        let scale =
            match result.TryGetProperty "task_prefix" with
            | true, value -> value.GetProperty("scale").GetDouble()
            | _ -> 1.

        let target = MotionJson.numbers 16 (result.GetProperty("native_target"))
        Assert.Equal(bound, Fixture.native[slot] + (target[slot] - Fixture.native[slot]) / scale, 9)
        Assert.Equal(raw, actions[0][slot])

        for sample in result.GetProperty("path16").EnumerateArray() do
            List.zip Fixture.model.Limits (MotionJson.numbers 16 sample |> TaskPlanner.arms)
            |> List.iter (fun (limit, q) -> Assert.InRange(q, limit.Lower, limit.Upper))

    [<Fact>]
    member this.``Exceeding the ten percent allowance in the unused tail rejects the complete prediction``() =
        let limit = Fixture.model.Limits[10]
        let raw = limit.Lower - 0.1 * (limit.Upper - limit.Lower) - 1e-6

        let actions =
            [ for step in 0..31 ->
                  Fixture.native
                  |> List.mapi (fun i q ->
                      if i = 11 && step = 31 then raw
                      elif i = 6 then q + 0.6
                      else q) ]

        let error =
            Assert.ThrowsAny<ArgumentException>(fun () ->
                this.ProjectedPrediction(Fixture.native, actions, "range_margin_10pct_v1")
                |> ignore)

        Assert.Contains("step 31", error.Message)
        Assert.Contains("right_e1_0", error.Message)
        Assert.Contains("correction allowance", error.Message)

    [<Fact>]
    member this.``In range predictions are unchanged and unknown correction policies fail closed``() =
        let actions =
            [ for step in 1..32 ->
                  Fixture.native
                  |> List.mapi (fun i q -> if i = 6 then q + 0.0001 * float step else q) ]

        let result =
            this.ProjectedPrediction(Fixture.native, actions, "range_margin_10pct_v1")

        Assert.Equal(0, result.GetProperty("joint_correction_count").GetInt32())
        Assert.Equal<float list>(List.last actions, MotionJson.numbers 16 (result.GetProperty("native_target")))

        Assert.ThrowsAny<ArgumentException>(fun () ->
            this.ProjectedPrediction(Fixture.native, actions, "unknown") |> ignore)
        |> ignore

    [<Fact>]
    member this.``The model correction policy never corrects measured state``() =
        let invalid =
            Fixture.native
            |> List.mapi (fun i q -> if i = 11 then Fixture.model.Limits[10].Upper + 0.001 else q)

        let error =
            Assert.ThrowsAny<ArgumentException>(fun () ->
                this.ProjectedPrediction(invalid, List.replicate 32 invalid, "range_margin_10pct_v1")
                |> ignore)

        Assert.Contains("state", error.Message)


    [<Theory>]
    [<InlineData(0., false)>]
    [<InlineData(22., true)>]
    member _.``Observation lifetime limits full chunks while keeping raw actions and speed limits``
        (age: float, prefix: bool)
        =
        let actions =
            [ for step in 1..32 ->
                  Fixture.native
                  |> List.mapi (fun i q -> if i = 6 then q + 0.0001 * float step else q) ]

        let budget =
            {| version = 1
               age_seconds = age
               force_prefix = false |}

        let result =
            Fixture.run
                {| kind = "task_policy"
                   state = Fixture.native
                   actions = actions
                   workspace = Fixture.table
                   run_id = "run"
                   latency_budget = 7.
                   operator_direct = true
                   operator_token = "9f11c31b-537f-4d66-b7b1-b7c2a3f4b334"
                   task_execution_policy = "bounded_prefix_v1"
                   joint_target_policy = "range_margin_10pct_v1"
                   observation_budget = budget |}

        Assert.Equal(prefix, fst (result.TryGetProperty "task_prefix"))
        Assert.Equal(age, result.GetProperty("observation_budget").GetProperty("age_seconds").GetDouble())
        Assert.Equal((if prefix then 6. else 16.), result.GetProperty("duration").GetDouble())
        Assert.Equal(Fixture.native[6] + 0.0032, (List.last actions)[6], 12)


module ContinuousTrajectoryTests =
    [<Fact>]
    let ``Smoothing preserves endpoints and grippers and reduces oscillation`` () =
        let rows =
            [ for step in 0..31 ->
                  [ for joint in 0..15 ->
                        if joint = 6 then
                            float step * 0.001 + (if step % 2 = 0 then 0.01 else -0.01)
                        elif joint = 7 then
                            float step / 31.
                        else
                            0. ] ]

        let smoothed, weight =
            TaskTrajectory.smooth
                (fun before after -> List.forall2 (fun a b -> abs (a - b) <= 2. * Math.PI / 180.) before after)
                rows

        Assert.True(weight > 0.)
        Assert.Equal<float list>(rows.Head, smoothed.Head)
        Assert.Equal<float list>(List.last rows, List.last smoothed)

        Assert.Equal<float list>(
            List.map (fun (row: float list) -> row[7]) rows,
            List.map (fun (row: float list) -> row[7]) smoothed
        )

        let roughness (values: float list list) =
            values
            |> List.map (fun row -> row[6])
            |> List.pairwise
            |> List.map (fun (a, b) -> b - a)
            |> List.pairwise
            |> List.sumBy (fun (a, b) -> (b - a) * (b - a))

        Assert.True(roughness smoothed < roughness rows)
        Assert.Equal<float list list>(rows, TaskTrajectory.smooth (fun _ _ -> false) rows |> fst)

    [<Fact>]
    let ``A moving join matches every boundary derivative and retains a complete stop`` () =
        let rows =
            [ for step in 0..32 -> [ for joint in 0..15 -> if joint = 6 then float step * 0.001 else 0. ] ]

        let reference = TaskTrajectory.reference rows (List.replicate 32 0.2)
        let initial = reference.Evaluate 0.5

        let join: TaskTrajectory.Join =
            { Initial = initial
              Offset = 1.
              Blend = 1. }

        let samples =
            TaskTrajectory.sample reference (Some join) 5. System.Threading.CancellationToken.None

        Assert.Equal<float list>(initial.Position, samples.Head.Position)
        Assert.Equal<float list>(initial.Velocity, samples.Head.Velocity)
        Assert.Equal<float list>(initial.Acceleration, samples.Head.Acceleration)
        let wanted = reference.Evaluate 2.

        for a, b in List.zip samples[120].Position wanted.Position do
            Assert.Equal(a, b, 12)

        for a, b in List.zip samples[120].Velocity wanted.Velocity do
            Assert.Equal(a, b, 12)

        for a, b in List.zip samples[120].Acceleration wanted.Acceleration do
            Assert.Equal(a, b, 12)

        for value in (List.last samples).Velocity @ (List.last samples).Acceleration do
            Assert.Equal(0., value, 12)

module ReadyPoseTimingTests =
    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``ready poses retain their route while allowing twice the controller tracking time`` vr =
        let start =
            [ -0.6778405309
              -0.4786967635
              0.1861507893
              2.065576792
              0.05001187325
              -0.3165539503
              -0.1544268131
              0.7817662358
              0.1722884774
              -0.04049181938
              -2.239297628
              0.01827168465
              0.0933907032
              -0.1679199934 ]

        let target = DefaultPose.target Fixture.model (if vr then VrReady else TableReady)
        let points = [ start; target ]
        let normal = BasicPlanner.timing Fixture.model points 600. CancellationToken.None

        let slower =
            BasicPlanner.tableReadyTiming Fixture.model points 600. CancellationToken.None

        Assert.True(slower.Duration >= normal.Duration * 1.99)
        Assert.Equal<float list>(start, slower.Positions.Head)
        Assert.Equal<float list>(target, List.last slower.Positions)
        Assert.True(slower.Duration <= 600.)

        for a, b in List.pairwise slower.Positions do
            Assert.True(List.map2 (fun x y -> abs (y - x) * 120.) a b |> List.max <= 0.05001)

            let tips =
                List.zip (MotionGeometry.tips Fixture.model a) (MotionGeometry.tips Fixture.model b)

            for a, b in tips do
                let distance = sqrt ((b.X - a.X) ** 2. + (b.Y - a.Y) ** 2. + (b.Z - a.Z) ** 2.)
                Assert.True(distance * 120. <= 0.01001)

        for rows in List.windowed 3 slower.Positions do
            let accelerations =
                List.map3 (fun a b c -> abs (c - 2. * b + a) * 120. * 120.) rows[0] rows[1] rows[2]

            Assert.True(List.max accelerations <= 0.0501)


module FingertipFloorTests =
    let measured =
        [ -0.6794567108
          -0.4794419408
          0.1808161736
          2.066818714
          0.04991650581
          -0.3234204054
          -0.1464158297
          0.7824311256
          0.1520181894
          -0.03717541695
          -2.235766649
          0.02111840248
          0.08995747566
          -0.1858494282 ]

    [<Fact>]
    let ``All four physical finger centers are authenticated with the model`` () =
        Assert.Equal(4, Fixture.model.FingerTips.Length)

        let outside =
            Fixture.model.FingerTips |> List.find (fun tip -> tip.Name = "left_finger_2")

        Assert.Equal(0.07124605958572196, outside.Open.X, 12)
        Assert.Equal(-0.14962252261964826, outside.Open.Z, 12)

    [<Fact>]
    let ``Open jaw center can violate the floor while the legacy central tip is above it`` () =
        let frames = MotionModel.frames Fixture.model measured
        Assert.True((MotionGeometry.tips Fixture.model measured).Head.Z > 0.46)

        MotionGeometry.checkTipHeight
            { Fixture.model with
                MinimumTipHeight = Some 0.43 }
            frames

        let error =
            Assert.Throws<SurfaceRejected>(fun () ->
                MotionGeometry.checkTipHeight
                    { Fixture.model with
                        MinimumTipHeight = Some 0.46 }
                    frames)

        match error :> exn with
        | SurfaceRejected { Part = name
                            Height = height
                            Minimum = minimum } ->
            Assert.Equal("left_finger_1", name)
            Assert.Equal(0.4448758070622042, height, 9)
            Assert.Equal(0.47, minimum, 9)
        | _ -> failwith "Expected specific fingertip rejection"

    [<Fact>]
    let ``Every path sample is checked and requests retain the exact floor`` () =
        let frames = MotionModel.frames Fixture.model measured

        let evaluate (q: float list) =
            frames
            |> Map.map (fun name pose ->
                if name = "left_gripper" && q[6] = 1. then
                    { pose with
                        Position =
                            { pose.Position with
                                Z = pose.Position.Z - 0.1 } }
                else
                    pose)

        let constrained =
            { Fixture.model with
                MinimumTipHeight = Some 0.43
                FrameProvider = Some evaluate }

        let middle =
            measured |> List.mapi (fun index value -> if index = 6 then 1. else value)

        Assert.Throws<SurfaceRejected>(fun () ->
            MotionResult.create constrained "bound request" [ measured; middle; measured ] [] []
            |> ignore)
        |> ignore

        let accepted =
            MotionResult.create constrained "bound request" [ measured; measured ] [] []

        Assert.Equal(0.43, accepted.GetProperty("minimum_tip_height").GetDouble())
        Assert.Equal(SurfacePolicy.Version, accepted.GetProperty("tip_height_version").GetInt32())

    [<Fact>]
    let ``Scene height rejects an elbow dip between clear endpoints`` () =
        let frames = MotionModel.frames Fixture.model measured

        let at x =
            measured |> List.mapi (fun i q -> if i = 6 then x else q)

        let model =
            { Fixture.model with
                MinimumTipHeight = Some 0.43
                FrameProvider =
                    Some(fun q ->
                        frames
                        |> Map.change
                            "left_e2"
                            (Option.map (fun pose ->
                                { pose with
                                    Position =
                                        { pose.Position with
                                            Z = 0.35 + 0.6 * abs q[6] } }))) }

        SurfaceClearance.checkPose model (at -0.5)
        SurfaceClearance.checkPose model (at 0.5)

        let failure =
            Assert.Throws<SurfaceRejected>(fun () ->
                SurfaceClearance.checkPath model [ at -0.5; at 0.5 ] CancellationToken.None)

        match failure :> exn with
        | SurfaceRejected failure -> Assert.Equal("left_elbow", failure.Part)
        | _ -> failwith "Expected elbow clearance rejection"

    [<Fact>]
    let ``Missing jaw geometry cannot silently disable an active height floor`` () =
        let old =
            { Fixture.model with
                Surfaces = []
                MinimumTipHeight = Some 0.51 }

        Assert.Throws<InvalidOperationException>(fun () ->
            MotionGeometry.checkTipHeight old (MotionModel.frames old measured))
        |> ignore

        MotionGeometry.checkTipHeight { old with MinimumTipHeight = None } (MotionModel.frames old measured)

    [<Fact>]
    let ``Starting below the chosen table floor rejects movement without altering the pose`` () =
        let request =
            Fixture.json
                {| start = measured
                   action =
                    {| kind = "hold"
                       minimum_tip_height = 0.51
                       tip_height_version = SurfacePolicy.Version
                       gripper_surface_margin = SurfacePolicy.Margin
                       gripper_surface_geometry = SurfacePolicy.GeometryId |} |}

        Assert.Throws<SurfaceRejected>(fun () ->
            MotionPlanning.plan
                MotionPlanning.defaults
                Fixture.model
                request
                (Fixture.element {| |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously
            |> ignore)
        |> ignore

    let retained =
        use document =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "preview-actions.json")))

        document.RootElement.EnumerateArray()
        |> Seq.map (MotionJson.numbers 16)
        |> Seq.toList

    [<Fact>]
    let ``SDK surface hull flags retained step 18 and bounded IK preserves jaws and horizontal pose`` () =
        let model =
            { Fixture.model with
                MinimumTipHeight = Some 0.451 }

        let part, low =
            SurfaceClearance.lowest model (MotionModel.frames model (TaskPlanner.arms retained[18]))

        Assert.Equal("left_finger_1", part)
        Assert.Equal(0.43685513568327866, low, 9)
        let repaired, count = SurfaceClearance.repair model retained CancellationToken.None
        Assert.Equal(32, count)

        for original, corrected in List.zip retained repaired do
            Assert.Equal(original[7], corrected[7])
            Assert.Equal(original[15], corrected[15])
            SurfaceClearance.checkPose model (TaskPlanner.arms corrected)

            let before, after =
                MotionModel.frames model (TaskPlanner.arms original),
                MotionModel.frames model (TaskPlanner.arms corrected)

            for side in [ "left"; "right" ] do
                let a, b = before[side + "_gripper"], after[side + "_gripper"]
                let delta = FsIK.Geometry.subtract b.Position a.Position
                Assert.True(sqrt (delta.X ** 2. + delta.Y ** 2.) <= 0.001)
                Assert.InRange(delta.Z, -0.0001, 0.030)

                let relative =
                    FsIK.Geometry.multiply (FsIK.Geometry.conjugate a.Orientation) b.Orientation

                Assert.True(2. * acos (min 1. (abs relative.W)) <= Math.PI / 180.)

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``Surface proof checks between samples and honors cancellation`` useRust =
        let frames = MotionModel.frames Fixture.model measured

        let provider (q: float list) =
            frames
            |> Map.map (fun name pose ->
                if name = "left_gripper" then
                    { pose with
                        Position =
                            { pose.Position with
                                Z = pose.Position.Z + q[6] * q[6] } }
                else
                    pose)

        let model =
            { Fixture.model with
                RustNumerics = useRust
                MinimumTipHeight = Some 0.451
                FrameProvider = Some provider }

        let a = measured |> List.mapi (fun i q -> if i = 6 then -0.2 else q)
        let b = measured |> List.mapi (fun i q -> if i = 6 then 0.2 else q)
        SurfaceClearance.checkPose model a
        SurfaceClearance.checkPose model b

        Assert.Throws<SurfaceRejected>(fun () -> SurfaceClearance.checkPath model [ a; b ] CancellationToken.None)
        |> ignore

        use cancelled = new CancellationTokenSource()
        cancelled.Cancel()

        Assert.Throws<OperationCanceledException>(fun () -> SurfaceClearance.checkPath model [ a; b ] cancelled.Token)
        |> ignore

    [<Fact>]
    let ``Excessive lift retains only the ordered safe prefix and an unsafe start cannot move`` () =
        let model =
            { Fixture.model with
                MinimumTipHeight = Some 0.47 }

        let rows = [ retained[10]; retained[18] ]
        let repaired, count = SurfaceClearance.repair model rows CancellationToken.None
        Assert.Equal(1, count)
        Assert.Equal<float list>(rows.Head, repaired.Head)
        Assert.Equal<float list>(repaired.Head, repaired[1])

        Assert.Throws<SurfaceRejected>(fun () ->
            SurfaceClearance.checkPath
                model
                [ TaskPlanner.arms retained[18]; TaskPlanner.arms retained[10] ]
                CancellationToken.None)
        |> ignore

    [<Fact>]
    let ``Height preview audits raw data even when no corrected route is possible`` () =
        let model =
            { Fixture.model with
                MinimumTipHeight = Some 0.451 }

        let action =
            Fixture.element
                {| kind = "task_visualization"
                   state = retained[18]
                   actions = retained |}

        let result =
            SurfacePreview.create model (Fixture.element {| action = action |}) CancellationToken.None

        let audit = result.GetProperty "surface_audit"
        Assert.Equal(-1, audit.GetProperty("first_step").GetInt32())
        Assert.Equal(0.461, audit.GetProperty("minimum").GetDouble(), 9)
        Assert.Equal(33, result.GetProperty("links").GetArrayLength())
        Assert.Contains("No corrected route", audit.GetProperty("status").GetString())


module CollisionPrefixTests =
    let requestText =
        File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "clearance-prefix-request.json"))

    let plan text =
        MotionPlanning.plan
            MotionPlanning.defaults
            Fixture.model
            text
            (Fixture.element {| |})
            ignore
            CancellationToken.None
        |> Async.RunSynchronously

    let constrained =
        { Fixture.model with
            MinimumTipHeight = Some 0.451 }

    [<Fact>]
    let ``Recorded body clearance rejection retains a complete safe stopping prefix`` () =
        let result = plan requestText
        let seconds = result.GetProperty("duration").GetDouble()
        Assert.InRange(seconds, 2., 11.99)
        let prefix = result.GetProperty "geometry_prefix"
        Assert.Equal(seconds, prefix.GetProperty("accepted_seconds").GetDouble())
        Assert.Contains("base / right_fingers", prefix.GetProperty("reason").GetString())
        let rows = Fixture.rows "path" result

        MotionGeometry.checkPath constrained rows None None None CancellationToken.None
        |> ignore

        SurfaceClearance.checkPath constrained rows CancellationToken.None

        for field in [ "velocity16"; "acceleration16" ] do
            let values = result.GetProperty field

            for value in MotionJson.numbers 16 values[values.GetArrayLength() - 1] do
                Assert.Equal(0., value, 10)

        Assert.Equal(
            requestText,
            File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "clearance-prefix-request.json"))
        )

    [<Fact>]
    let ``Invalid measured body clearance cannot be bypassed by shortening a route`` () =
        use request = JsonDocument.Parse requestText

        let actions =
            request.RootElement.GetProperty("action").GetProperty("actions").EnumerateArray()
            |> Seq.map (MotionJson.numbers 16)
            |> Seq.toList

        let bad =
            actions
            |> List.find (fun native ->
                let q = TaskPlanner.arms native

                let legal =
                    List.forall2
                        (fun value (limit: FsIK.Limit) -> value >= limit.Lower && value <= limit.Upper)
                        q
                        Fixture.model.Limits

                let _, height =
                    SurfaceClearance.lowest Fixture.model (MotionModel.frames Fixture.model q)

                legal
                && height >= 0.461
                && (try
                        MotionGeometry.collisionAtFrames Fixture.model (MotionModel.frames Fixture.model q)
                        false
                    with MotionGeometryRejected(SdkClearance _) ->
                        true))

        let value =
            System.Text.Json.Nodes.JsonNode.Parse requestText |> Option.ofObj |> Option.get

        let action = value["action"] |> Option.ofObj |> Option.get
        value["start"] <- JsonSerializer.SerializeToNode(TaskPlanner.arms bad)

        action["state"] <-
            JsonSerializer.SerializeToNode(
                bad
                |> List.mapi (fun i q -> if i = 7 || i = 15 then Math.Clamp(q, 0., 1.) else q)
            )

        Assert.Throws<MotionGeometryRejected>(fun () -> plan (value.ToJsonString()) |> ignore)
        |> ignore

    [<Fact>]
    let ``Geometry limited moving successor retains its parent boundary derivatives`` () =
        let parent = plan requestText

        let at (field: string) =
            MotionJson.numbers 16 (parent.GetProperty(field)[60])

        let value =
            System.Text.Json.Nodes.JsonNode.Parse requestText |> Option.ofObj |> Option.get

        let action = value["action"] |> Option.ofObj |> Option.get

        action["splice"] <-
            JsonSerializer.SerializeToNode(
                {| q = at "path16"
                   v = at "velocity16"
                   a = at "acceleration16"
                   elapsed = 1.
                   blend = 1.
                   handoff_delay = 1.
                   start_at = 123.
                   parent_plan_id = "00000000-0000-0000-0000-000000000004" |}
            )

        let joined = plan (value.ToJsonString())
        Assert.True(fst (joined.TryGetProperty "geometry_prefix"))

        for field in [ "path16"; "velocity16"; "acceleration16" ] do
            for expected, actual in List.zip (at field) (MotionJson.numbers 16 (joined.GetProperty(field)[0])) do
                Assert.Equal(expected, actual, 10)

        MotionGeometry.checkPath constrained (Fixture.rows "path" joined) None None None CancellationToken.None
        |> ignore


module RaisedPoseRouteTests =
    let model =
        { Fixture.model with
            MinimumTipHeight = Some 0.451 }

    let low = FingertipFloorTests.measured

    let native q =
        List.take 7 q @ [ 0.4 ] @ (q |> List.skip 7) @ [ 0.7 ]

    let safe =
        let lifted, count =
            SurfaceClearance.repair
                { model with
                    MinimumTipHeight = Some 0.455 }
                [ native low ]
                CancellationToken.None

        Assert.Equal(1, count)
        TaskPlanner.arms lifted.Head

    [<Fact>]
    let ``Upward detour repairs low interior poses while preserving exact endpoints`` () =
        let original = [ safe; low; safe ]

        let adjusted, count, lift =
            SurfaceClearance.raiseRoute model original CancellationToken.None

        Assert.True(count > 0)
        Assert.InRange(lift, 0.001, 0.030)
        Assert.Equal<float list>(safe, adjusted.Head)
        Assert.Equal<float list>(safe, List.last adjusted)
        Assert.Equal<float list>(low, original[1])
        SurfaceClearance.checkPath model adjusted CancellationToken.None
        let middle = adjusted[1]
        let a, b = MotionModel.frames model low, MotionModel.frames model middle

        for side in [ "left"; "right" ] do
            let before, after = a[side + "_gripper"], b[side + "_gripper"]
            let delta = FsIK.Geometry.subtract after.Position before.Position
            Assert.True(sqrt (delta.X * delta.X + delta.Y * delta.Y) <= 0.001)
            Assert.InRange(delta.Z, -1e-9, 0.030)

    [<Fact>]
    let ``Height adjustment cannot change an unsafe start or requested destination`` () =
        Assert.Throws<SurfaceRejected>(fun () ->
            SurfaceClearance.raiseRoute model [ low; safe ] CancellationToken.None |> ignore)
        |> ignore

        Assert.Throws<SurfaceRejected>(fun () ->
            SurfaceClearance.raiseRoute model [ safe; low ] CancellationToken.None |> ignore)
        |> ignore

        use cancelled = new CancellationTokenSource()
        cancelled.Cancel()

        Assert.Throws<OperationCanceledException>(fun () ->
            SurfaceClearance.raiseRoute model [ safe; low; safe ] cancelled.Token |> ignore)
        |> ignore

        let off, count, lift =
            SurfaceClearance.raiseRoute
                { model with MinimumTipHeight = None }
                [ safe; low; safe ]
                CancellationToken.None

        Assert.Equal<float list list>([ safe; low; safe ], off)
        Assert.Equal(0, count)
        Assert.Equal(0., lift)

    [<Fact>]
    let ``Table ready search repairs or skips low candidates without aborting the whole batch`` () =
        use previous = JsonDocument.Parse(CollisionPrefixTests.requestText)
        let start = MotionJson.numbers 14 (previous.RootElement.GetProperty "start")

        let action =
            Fixture.element
                {| kind = "preparation_default_table"
                   model_id = model.Id
                   request_id = "raised-route"
                   carry_policy = "forward_fold_v1"
                   default_pose_policy = "compact_defaults_v1"
                   operator_direct = true
                   minimum_tip_height = 0.451
                   tip_height_version = SurfacePolicy.Version
                   gripper_surface_margin = SurfacePolicy.Margin
                   gripper_surface_geometry = SurfacePolicy.GeometryId
                   preparation_binding =
                    {| carry_policy = "forward_fold_v1"
                       default_pose_policy = "compact_defaults_v1"
                       location = "unmodeled_scene" |} |}

        let request = Fixture.json {| start = start; action = action |}

        let result =
            MotionPlanning.plan
                { MotionPlanning.defaults with
                    MaxSearchSeconds = 30. }
                model
                request
                (Fixture.element {| |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        let rows = Fixture.rows "path" result
        Assert.Equal<float list>(DefaultPose.target model TableReady, List.last rows)
        SurfaceClearance.checkPath model rows CancellationToken.None

        MotionGeometry.checkPath model rows None None None CancellationToken.None
        |> ignore

    [<Fact>]
    let ``Parallel surface rejection errors are readable`` () =
        let failure =
            SurfaceRejected
                { Part = "left_finger_1"
                  Height = 0.4584
                  Minimum = 0.461 }

        let error = AggregateException(AggregateException(failure))
        let text = MotionGeometry.errorText error
        Assert.Contains("left_finger_1", text)
        Assert.Contains("0.4610", text)
        Assert.DoesNotContain("One or more errors", text)


    [<Fact>]
    let ``Adaptive detour fixes an interior dip even when the original waypoints are clear`` () =
        let start = safe |> List.mapi (fun i q -> if i = 4 then -2. else q)
        let finish = safe |> List.mapi (fun i q -> if i = 4 then 1.6 else q)

        let controlled =
            { model with
                MinimumTipHeight = Some 0.414 }

        SurfaceClearance.checkPose controlled start
        SurfaceClearance.checkPose controlled finish

        Assert.Throws<SurfaceRejected>(fun () ->
            SurfaceClearance.checkPath controlled [ start; finish ] CancellationToken.None)
        |> ignore

        let adjusted, count, lift =
            SurfaceClearance.raiseRoute controlled [ start; finish ] CancellationToken.None

        Assert.True(adjusted.Length > 2)
        Assert.True(count > 0)
        Assert.InRange(lift, 0.001, 0.030)
        Assert.Equal<float list>(start, adjusted.Head)
        Assert.Equal<float list>(finish, List.last adjusted)
        SurfaceClearance.checkPath controlled adjusted CancellationToken.None

        Assert.Throws<InvalidOperationException>(fun () ->
            SurfaceClearance.raiseRoute model [ start; finish ] CancellationToken.None
            |> ignore)
        |> ignore


module SurfaceRecoveryTests =
    let start =
        [ -0.1804543734
          -0.5473414063
          -0.04701113701
          1.921001196
          0.2206647396
          -0.3192242384
          -0.4218411446
          0.7813827395
          0.2324963212
          0.2106940746
          -2.124634266
          0.001014471054
          0.2421661615
          0.06783187389 ]

    let model =
        { Fixture.model with
            MinimumTipHeight = Some 0.451 }

    let route () =
        let goal = SurfaceRecovery.target model start CancellationToken.None
        BasicPlanner.tableReadyTiming model [ start; goal ] 10. CancellationToken.None

    [<Fact>]
    let ``Reported start remains rejected for ordinary movement`` () =
        Assert.InRange(SurfaceRecovery.heights model start |> List.min, 0.45755, 0.45757)

        Assert.Throws<SurfaceRejected>(fun () -> SurfaceClearance.checkPose model start)
        |> ignore

    [<Fact>]
    let ``Explicit recovery lifts only the affected arm and certifies the full path`` () =
        let timed = route ()
        SurfaceRecovery.checkPath model timed.Positions CancellationToken.None

        MotionGeometry.checkPath
            { model with MinimumTipHeight = None }
            timed.Positions
            None
            None
            None
            CancellationToken.None
        |> ignore

        Assert.InRange(timed.Duration, 1., 10.)
        Assert.All(timed.Positions, fun q -> Assert.Equal<float list>(List.take 7 start, List.take 7 q))

        Assert.True(
            SurfaceRecovery.heights model (List.last timed.Positions)
            |> List.forall (fun h -> h >= 0.462)
        )

    [<Fact>]
    let ``Recovery rejects disabled guard, already-clear and below-table starts`` () =
        let goal = List.last (route ()).Positions

        for changed, pose in
            [ { model with MinimumTipHeight = None }, start
              model, goal
              { model with
                  MinimumTipHeight = Some 0.457 },
              start ] do
            Assert.Throws<InvalidOperationException>(fun () -> SurfaceRecovery.entry changed pose |> ignore)
            |> ignore

    [<Fact>]
    let ``Recovery cannot lower a hand, move the clear arm, or use an incomplete route`` () =
        let path = (route ()).Positions

        let bad =
            path
            |> List.mapi (fun i q ->
                if i = path.Length / 2 then
                    q |> List.mapi (fun j v -> if j = 0 then v + 0.001 else v)
                else
                    q)

        Assert.Throws<InvalidOperationException>(fun () -> SurfaceRecovery.checkPath model bad CancellationToken.None)
        |> ignore

        Assert.Throws<InvalidOperationException>(fun () ->
            SurfaceRecovery.checkPath model (List.rev path) CancellationToken.None)
        |> ignore

        Assert.Throws<InvalidOperationException>(fun () ->
            SurfaceRecovery.checkPath model [ start; start ] CancellationToken.None)
        |> ignore

        Assert.Throws<ArgumentException>(fun () -> SurfaceRecovery.checkPath model [ start ] CancellationToken.None)
        |> ignore

    [<Fact>]
    let ``Recovery cancellation is respected without producing a route`` () =
        use cts = new CancellationTokenSource()
        cts.Cancel()

        Assert.Throws<OperationCanceledException>(fun () -> SurfaceRecovery.target model start cts.Token |> ignore)
        |> ignore


module PoseRetractionTests =
    let start =
        [ -0.1812212467
          -0.5599966049
          -0.04509353638
          1.912564516
          0.225266695
          -0.3112132549
          -0.4016228914
          0.7802322507
          0.2305788994
          0.2106940746
          -2.103158951
          0.001014471054
          0.2383514643
          0.07546138763 ]

    let model =
        { Fixture.model with
            MinimumTipHeight = Some 0.451 }

    let request policy =
        Fixture.json
            {| start = start
               action =
                {| kind = "preparation_default_table"
                   model_id = model.Id
                   request_id = "retraction"
                   carry_policy = "forward_fold_v1"
                   default_pose_policy = DefaultPose.policy
                   pose_retraction_policy = policy
                   operator_direct = true
                   minimum_tip_height = 0.451
                   tip_height_version = SurfacePolicy.Version
                   gripper_surface_margin = SurfacePolicy.Margin
                   gripper_surface_geometry = SurfacePolicy.GeometryId
                   preparation_binding =
                    {| carry_policy = "forward_fold_v1"
                       default_pose_policy = DefaultPose.policy
                       location = "unmodeled_scene" |} |} |}

    let plan text token =
        MotionPlanning.plan
            MotionPlanning.defaults
            model
            text
            (Fixture.element {| default_contact_threshold = 6. |})
            ignore
            token
        |> Async.RunSynchronously

    [<Fact>]
    let ``Lift-first route preserves the original start and exact recorded destination`` () =
        let text = request SurfaceRecovery.retractionPolicy
        let result = plan text CancellationToken.None
        let rows = Fixture.rows "path" result
        use doc = JsonDocument.Parse text

        PoseRetraction.checkPath
            model
            (doc.RootElement.GetProperty "action")
            (result.GetProperty "pose_retraction")
            rows
            CancellationToken.None

        Assert.Equal<float list>(start, rows.Head)
        Assert.Equal<float list>(DefaultPose.target model TableReady, List.last rows)

        let n =
            result.GetProperty("pose_retraction").GetProperty("prefix_samples").GetInt32()

        Assert.All(List.take n rows, fun q -> Assert.Equal<float list>(List.take 7 start, List.take 7 q))
        SurfaceClearance.checkPath model (List.skip (n - 1) rows) CancellationToken.None

        MotionGeometry.checkPath { model with MinimumTipHeight = None } rows None None None CancellationToken.None
        |> ignore

    [<Fact>]
    let ``Lift-first entry is bounded and cancellation does not produce a plan`` () =
        Assert.Throws<InvalidOperationException>(fun () ->
            SurfaceRecovery.entryFor
                TableRetraction
                { model with
                    MinimumTipHeight = Some 0.454 }
                start
            |> ignore)
        |> ignore

        Assert.Throws<InvalidOperationException>(fun () -> plan (request "old") CancellationToken.None |> ignore)
        |> ignore

        use cts = new CancellationTokenSource()
        cts.Cancel()

        Assert.Throws<OperationCanceledException>(fun () ->
            plan (request SurfaceRecovery.retractionPolicy) cts.Token |> ignore)
        |> ignore


    [<Fact>]
    let ``Latest low start reports measured side and limit without approving recovery`` () =
        let measured =
            [ -0.1804671288
              -0.5560619235
              -0.04450583458
              1.909564734
              0.2281146049
              -0.3070169687
              -0.3959008455
              0.7785913944
              0.230034411
              0.2111847401
              -2.09352231
              0.001221656799
              0.2372069359
              0.08232796192 ]

        let error =
            Assert.Throws<InvalidOperationException>(fun () ->
                SurfaceRecovery.entryFor TableRetraction model measured |> ignore)

        Assert.Contains("right gripper 0.4437 m", error.Message)
        Assert.Contains("starting limit 0.4460 m", error.Message)
        Assert.Contains("supervised recovery required", error.Message)

module PoseDepthTests =
    [<Fact>]
    let ``Stereo volumes preserve missing depth and pad swept links`` () =
        let id = Guid.NewGuid()
        let bytes = Array.zeroCreate<byte> 8400

        for x in 0..3 do
            bytes[6 * (x * 40 + 20) + 2] <- 16uy

        let wire =
            Fixture.element
                {| version = 1
                   request = id
                   occupied = Convert.ToBase64String bytes |}

        let grid = PoseDepthGrid.Read(id, wire)
        Assert.Equal(4, grid.Points.Length)
        let occupied = FsIK.Geometry.v (-0.18) 0.02 0.42
        let below = FsIK.Geometry.v (-0.18) 0.02 0.35
        grid.CheckBox("finger", below, below, 0.)

        let reject p travel =
            Assert.Throws<InvalidOperationException>(fun () -> grid.CheckBox("finger", p, p, travel))

        Assert.Contains("voxel (0, 20, 20)", (reject occupied 0.).Message)
        Assert.Contains("finger", (reject below 0.05).Message)

        Assert.Throws<ArgumentException>(fun () -> PoseDepthGrid.Read(Guid.NewGuid(), wire) |> ignore)
        |> ignore


module RaisedReadyTests =
    let capturedStart =
        [ -0.4534989595413208
          -0.7498239874839783
          0.05844855308532715
          2.2895348072052
          0.30771708488464355
          0.03287768363952637
          -0.4012414216995239
          0.7020003795623779
          0.4530029296875
          0.31308579444885254
          -2.5292160511016846
          0.06956982612609863
          -0.2636704444885254
          0.1654895544052124 ]

    // Mirror the captured right arm to match the new symmetric destination.
    let start = (List.skip 7 capturedStart |> List.map (~-)) @ List.skip 7 capturedStart

    let calibrated () =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        use calibration =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "training-ready-pose.json")))

        let sdk =
            MotionModel.load (Path.Combine(Fixture.cache, Guid.NewGuid().ToString("N"))) profile.RootElement

        { sdk with
            MinimumTipHeight = Some 0.570
            TableReadySplayed =
                Some(
                    calibration.RootElement.GetProperty("table_ready_splayed_by_model").GetProperty(sdk.Id)
                    |> MotionJson.numbers 14
                )
            FullArmTableLevels =
                calibration.RootElement.GetProperty("table_ready_full_arm_levels").GetProperty(sdk.Id).EnumerateObject()
                |> Seq.map (fun field ->
                    field.Name, (field.Value.EnumerateArray() |> Seq.map (MotionJson.numbers 14) |> Seq.toList))
                |> Map.ofSeq
            TableReadySplayedLevels =
                calibration.RootElement
                    .GetProperty("table_ready_splayed_levels_by_model")
                    .GetProperty(sdk.Id)
                    .EnumerateArray()
                |> Seq.map (MotionJson.numbers 14)
                |> Seq.toList }

    let action model =
        Fixture.element
            {| kind = DefaultPose.profile TableReadySplayed
               raised_ready_policy = RaisedReady.policy
               table_ready_goal_height = 0.570
               model_id = model.Id
               request_id = "raised-ready-regression"
               carry_policy = "forward_fold_v1"
               default_pose_policy = DefaultPose.policy
               operator_direct = true
               minimum_tip_height = 0.570
               tip_height_version = SurfacePolicy.Version
               gripper_surface_margin = SurfacePolicy.Margin
               gripper_surface_geometry = SurfacePolicy.GeometryId
               preparation_binding =
                {| carry_policy = "forward_fold_v1"
                   default_pose_policy = DefaultPose.policy
                   location = "unmodeled_scene" |} |}

    [<Fact>]
    let ``Reviewed raised ready rises from a mirrored posture to full clearance`` () =
        let model = calibrated ()
        let requested = action model
        let request = Fixture.json {| start = start; action = requested |}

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
        Assert.Equal<float list>(start, path.Head)
        Assert.Equal<float list>(DefaultPose.targetForAction model requested TableReadySplayed, List.last path)
        Assert.Equal(RaisedReady.policy, result.GetProperty("raised_ready_policy").GetString())
        Assert.InRange(result.GetProperty("duration").GetDouble(), 10., 60.)
        Assert.False(result.TryGetProperty("path16") |> fst)
        let heights = path |> List.map (RaisedReady.heights model)
        Assert.InRange((List.head heights)[2], 0.555, 0.558)
        Assert.InRange((List.last heights)[2], 0.598, 0.601)
        Assert.All(List.last heights, fun h -> Assert.True(h >= 0.588))

        for a, b in List.pairwise heights do
            Assert.All(List.map2 (-) b a, fun rise -> Assert.True(rise >= -1e-7))

        MotionGeometry.checkPath { model with MinimumTipHeight = None } path None None None CancellationToken.None
        |> ignore

        Assert.ThrowsAny<Exception>(fun () -> SurfaceClearance.checkPath model path CancellationToken.None)
        |> ignore

    [<Fact>]
    let ``Raised ready rejects lowering edited goals stale height and cancellation`` () =
        let model = calibrated ()
        let requested = action model
        let goal = DefaultPose.targetForAction model requested TableReadySplayed

        let path =
            (BasicPlanner.tableReadyTiming model [ start; goal ] 60. CancellationToken.None).Positions

        RaisedReady.checkPath model requested path CancellationToken.None
        let down = List.map2 (fun a b -> a - (b - a) * 0.1) start goal

        for invalid in [ start :: down :: List.tail path; List.rev path; path @ [ start ] ] do
            Assert.ThrowsAny<Exception>(fun () -> RaisedReady.checkPath model requested invalid CancellationToken.None)
            |> ignore

        Assert.ThrowsAny<Exception>(fun () ->
            RaisedReady.entry
                { model with
                    MinimumTipHeight = Some 0.62 }
                start
            |> ignore)
        |> ignore

        Assert.ThrowsAny<Exception>(fun () ->
            RaisedReady.checkPath
                { model with
                    MinimumTipHeight = Some 0.569 }
                requested
                path
                CancellationToken.None)
        |> ignore

        use cancelled = new CancellationTokenSource()
        cancelled.Cancel()

        Assert.Throws<OperationCanceledException>(fun () -> RaisedReady.checkPath model requested path cancelled.Token)
        |> ignore


module TaskSurfaceRetargetTests =
    let replay marker token =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        let model =
            MotionModel.load (Path.Combine(Fixture.cache, Guid.NewGuid().ToString("N"))) profile.RootElement

        let text =
            File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "retarget-task-request.json"))

        let text = text.Replace(TaskSurfaceRetarget.policy, marker)

        let plan =
            MotionPlanning.plan MotionPlanning.defaults model text (Fixture.element {| |}) ignore token
            |> Async.RunSynchronously

        model, plan

    [<Fact>]
    let ``Retained blocked task produces a guarded elbows-up approach with jaws held`` () =
        let model, plan = replay TaskSurfaceRetarget.policy CancellationToken.None
        let path = Fixture.rows "path" plan

        let guarded =
            { model with
                MinimumTipHeight = Some 0.57 }

        SurfaceClearance.checkPathWithReserve TaskSurfaceRetarget.pathReserve guarded path CancellationToken.None

        MotionGeometry.checkPath guarded path None None None CancellationToken.None
        |> ignore

        Assert.InRange(plan.GetProperty("duration").GetDouble(), 2., 24.)
        let repair = plan.GetProperty("surface_repair")
        Assert.Equal(TaskSurfaceRetarget.policy, repair.GetProperty("policy").GetString())
        Assert.Equal(1, repair.GetProperty("accepted_steps").GetInt32())
        Assert.InRange(repair.GetProperty("approach_scale").GetDouble(), 0.0625, 0.75)

        let native =
            plan.GetProperty("path16").EnumerateArray()
            |> Seq.map (MotionJson.numbers 16)
            |> Seq.toList

        Assert.All(
            native,
            fun row ->
                Assert.Equal(1., row[7])
                Assert.Equal(1., row[15])
        )

        Assert.True(List.map2 (fun a b -> abs (a - b)) path.Head (List.last path) |> List.max > Math.PI / 360.)
        Assert.All(path, fun q -> Assert.True(snd (SurfaceClearance.lowest model (MotionModel.frames model q)) >= 0.58))

        Assert.All(
            repair.GetProperty("approach_lifts").EnumerateArray(),
            fun lift -> Assert.InRange(lift.GetDouble(), 0., 0.15)
        )

    [<Fact>]
    let ``Extended retargeting requires matching policy and supports cancellation`` () =
        Assert.ThrowsAny<Exception>(fun () -> replay "unsupported" CancellationToken.None |> ignore)
        |> ignore

        use cancelled = new CancellationTokenSource()
        cancelled.Cancel()

        Assert.Throws<OperationCanceledException>(fun () -> replay TaskSurfaceRetarget.policy cancelled.Token |> ignore)
        |> ignore


    [<Fact>]
    let ``Read-only preview shows the retargeted route without returning executable authority`` () =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        use original =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "retarget-task-request.json")))

        let model =
            MotionModel.load (Path.Combine(Fixture.cache, Guid.NewGuid().ToString("N"))) profile.RootElement

        let action =
            [ for property in original.RootElement.GetProperty("action").EnumerateObject() do
                  if property.Name <> "kind" then
                      yield property.Name, MotionResult.raw property.Value ]
            @ [ "kind", MotionResult.value "task_visualization" ]
            |> MotionResult.objectOf
            |> MotionResult.element

        let input =
            MotionResult.objectOf [ "action", MotionResult.raw action ]
            |> MotionResult.element

        let result =
            MotionPlanning.plan
                MotionPlanning.defaults
                model
                (input.GetRawText())
                (Fixture.element {| |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        Assert.True(result.GetProperty("visualization_only").GetBoolean())
        Assert.Equal(33, result.GetProperty("links").GetArrayLength())
        Assert.True(result.GetProperty("corrected_links").GetArrayLength() > 1)

        for forbidden in [ "path"; "path16"; "digest"; "id" ] do
            Assert.False(result.TryGetProperty(forbidden) |> fst)

        Assert.Contains("elbows-up", result.GetProperty("surface_audit").GetProperty("status").GetString())

    [<Fact>]
    let ``Follow-up prediction projects the hands minimally before lifting elbows`` () =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        use request =
            JsonDocument.Parse(
                File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "retarget-followup-request.json"))
            )

        let original =
            MotionModel.load (Path.Combine(Fixture.cache, Guid.NewGuid().ToString("N"))) profile.RootElement

        let model =
            { original with
                MinimumTipHeight = Some 0.57 }

        let result =
            MotionPlanning.plan
                MotionPlanning.defaults
                original
                ((Fixture.fromRaisedTaskStart request.RootElement).GetRawText())
                (Fixture.element {| |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        let repair = result.GetProperty("surface_repair")

        let completeTarget =
            repair.GetProperty("approach_scale").ValueKind = JsonValueKind.Null

        if not completeTarget then
            Assert.InRange(repair.GetProperty("approach_scale").GetDouble(), 0.01, 0.99)

        let raw =
            request.RootElement.GetProperty("action").GetProperty("actions")[0]
            |> MotionJson.numbers 16

        let projected = repair.GetProperty("rows")[0] |> MotionJson.numbers 16
        let before = MotionModel.frames model (TaskPlanner.arms raw)
        let after = MotionModel.frames model (TaskPlanner.arms projected)

        for side in [ "left"; "right" ] do
            let hand = side + "_gripper"

            let lowest =
                model.Surfaces
                |> List.filter (fun part -> part.Link = hand)
                |> List.collect _.Vertices
                |> List.map (fun point ->
                    (FsIK.Geometry.add before[hand].Position (FsIK.Geometry.rotate before[hand].Orientation point)).Z)
                |> List.min

            let lift = max 0. (0.58 + TaskSurfaceRetarget.reserve - lowest)
            let delta = FsIK.Geometry.subtract after[hand].Position before[hand].Position

            if completeTarget then
                Assert.InRange(abs (delta.Z - lift), 0., 0.001)
                Assert.InRange(sqrt (delta.X * delta.X + delta.Y * delta.Y), 0., 0.001)

            Assert.True(SurfaceClearance.elbowHeight model after side >= 0.587 - 1e-9)

            let rotation =
                FsIK.Geometry.multiply (FsIK.Geometry.conjugate before[hand].Orientation) after[hand].Orientation

            if completeTarget then
                Assert.InRange(2. * acos (min 1. (abs rotation.W)), 0., Math.PI / 180.)

        if completeTarget then
            Assert.InRange(after["right_gripper"].Position.Z - before["right_gripper"].Position.Z, 0.170, 0.173)

        SurfaceClearance.checkPathWithReserve
            TaskSurfaceRetarget.pathReserve
            model
            (Fixture.rows "path" result)
            CancellationToken.None

        Assert.Equal(0.2, repair.GetProperty("maximum_lift").GetDouble())
        Assert.False(String.IsNullOrWhiteSpace(repair.GetProperty("limited_by").GetString()))

    [<Fact>]
    let ``Already clear hands and elbows retain the complete native prediction`` () =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        use request =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "retarget-task-request.json")))

        let original =
            MotionModel.load (Path.Combine(Fixture.cache, Guid.NewGuid().ToString("N"))) profile.RootElement

        let model =
            { original with
                MinimumTipHeight = Some 0.57 }

        let start =
            request.RootElement.GetProperty("action").GetProperty("state")
            |> MotionJson.numbers 16

        let rows =
            [ for i in 0..31 ->
                  start
                  |> List.mapi (fun joint q ->
                      if joint = 7 then float i / 31.
                      elif joint = 15 then 1. - float i / 31.
                      else q) ]

        let repaired = TaskSurfaceRetarget.repair model start rows CancellationToken.None
        Assert.Equal<float list list>(rows, repaired.Rows)
        Assert.Equal(32, repaired.AcceptedSteps)
        Assert.Equal(None, repaired.LimitedBy)

module TableOverrideReplayTests =
    [<Fact>]
    let ``Captured low hand has a complete reduced-margin route to the full-arm-clear table pose`` () =
        let model = RaisedReadyTests.calibrated ()

        let request =
            File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "table-override-request.json"))

        let result =
            MotionPlanning.plan
                MotionPlanning.defaults
                model
                request
                (Fixture.element {| default_contact_threshold = 6. |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        Assert.False(result.TryGetProperty("pose_retraction") |> fst)
        Assert.False(result.TryGetProperty("raised_ready_policy") |> fst)
        let path = Fixture.rows "path" result

        SurfaceClearance.checkPath
            { model with
                MinimumTipHeight = Some 0.562 }
            path
            CancellationToken.None

        SurfaceClearance.checkPose model (List.last path)
        Assert.InRange(result.GetProperty("duration").GetDouble(), 2., 75.)

        Assert.True(
            snd (SurfaceClearance.fullArmLowest model (MotionModel.frames model (List.last path)))
            >= 0.595
        )

        use document = JsonDocument.Parse request

        let expected =
            DefaultPose.targetForAction model (document.RootElement.GetProperty "action") TableReadySplayed

        Assert.Equal<float list>(expected, List.last path)


module CoordinatedRetargetTests =
    [<Fact>]
    let ``Additional bounded wrist lift admits the retained elbow constrained target`` () =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        use request =
            JsonDocument.Parse(
                File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "coordinated-retarget-request.json"))
            )

        let original =
            MotionModel.load (Path.Combine(Fixture.cache, Guid.NewGuid().ToString("N"))) profile.RootElement

        let model =
            { original with
                MinimumTipHeight = Some 0.57 }

        let result =
            MotionPlanning.plan
                MotionPlanning.defaults
                original
                ((Fixture.fromRaisedTaskStart request.RootElement).GetRawText())
                (Fixture.element {| |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        let repair = result.GetProperty("surface_repair")

        let fraction =
            if repair.GetProperty("approach_scale").ValueKind = JsonValueKind.Null then
                1.
            else
                repair.GetProperty("approach_scale").GetDouble()

        Assert.InRange(fraction, 0.015625, 1.)

        let raw =
            MotionJson.numbers 16 (request.RootElement.GetProperty("action").GetProperty("actions")[0])

        let q = MotionJson.numbers 16 (repair.GetProperty("rows")[0])
        let before = MotionModel.frames model (TaskPlanner.arms raw)
        let after = MotionModel.frames model (TaskPlanner.arms q)
        let handLifts = MotionJson.numbers 2 (repair.GetProperty("hand_lifts")[0])
        // The right wrist needs extra lift for its elbow beyond the minimum finger lift,
        // with the same horizontal pose and orientation.
        if fraction = 1. then
            Assert.InRange(handLifts[1], 0.100, 0.150)

        let start =
            Fixture.fromRaisedTaskStart request.RootElement
            |> fun r -> r.GetProperty("start") |> MotionJson.numbers 14

        let initial = MotionModel.frames model start

        for index, side in List.indexed [ "left"; "right" ] do
            let name = side + "_gripper"
            let origin, target = initial[name], before[name]
            let qa, qb = origin.Orientation, target.Orientation

            let sign =
                if qa.W * qb.W + qa.X * qb.X + qa.Y * qb.Y + qa.Z * qb.Z < 0. then
                    -1.
                else
                    1.

            let mix a b =
                (1. - fraction) * a + fraction * sign * b

            let w, x, y, z = mix qa.W qb.W, mix qa.X qb.X, mix qa.Y qb.Y, mix qa.Z qb.Z
            let norm = sqrt (w * w + x * x + y * y + z * z)

            let expected: FsIK.Pose =
                { Position =
                    FsIK.Geometry.add
                        origin.Position
                        (FsIK.Geometry.scale fraction (FsIK.Geometry.subtract target.Position origin.Position))
                  Orientation =
                    { W = w / norm
                      X = x / norm
                      Y = y / norm
                      Z = z / norm } }

            let delta = FsIK.Geometry.subtract after[name].Position expected.Position
            Assert.InRange(abs (delta.Z - handLifts[index]), 0., 0.001)
            Assert.InRange(sqrt (delta.X * delta.X + delta.Y * delta.Y), 0., 0.001)
            Assert.InRange(delta.Z, -1e-9, 0.200 + 1e-9)

            let rotation =
                FsIK.Geometry.multiply (FsIK.Geometry.conjugate expected.Orientation) after[name].Orientation

            Assert.InRange(2. * acos (min 1. (abs rotation.W)), 0., Math.PI / 180.)
            Assert.True(SurfaceClearance.elbowHeight model after side >= 0.587)

        let path = Fixture.rows "path" result
        SurfaceClearance.checkPathWithReserve TaskSurfaceRetarget.pathReserve model path CancellationToken.None

        MotionGeometry.checkPath model path None None None CancellationToken.None
        |> ignore

        Assert.True(snd (SurfaceClearance.lowest model after) >= 0.58)

    [<Fact>]
    let ``Continuous windows reserve delivery at both immediate and delayed starts`` () =
        Assert.Equal(6.25, TaskPlanner.continuousWindow 20. 0. 2. 0.75 24., 9)
        Assert.Equal(16.25, TaskPlanner.continuousWindow 2. 10. 5. 0.75 24., 9)
        Assert.Equal(13.25, TaskPlanner.continuousWindow 2. 10. 13. 0.75 24., 9)


module TaskPathReserveTests =
    [<Fact>]
    let ``A previously accepted near-floor start now requires reserve without lowering the live limit`` () =
        let model = RaisedReadyTests.calibrated ()

        use request =
            JsonDocument.Parse(
                File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "retarget-followup-request.json"))
            )

        let start = request.RootElement.GetProperty "start" |> MotionJson.numbers 14
        SurfaceClearance.checkPose model start

        let failure =
            Assert.Throws<SurfaceReserveRejected>(fun () ->
                MotionPlanning.plan
                    MotionPlanning.defaults
                    model
                    (request.RootElement.GetRawText())
                    (Fixture.element {| |})
                    ignore
                    CancellationToken.None
                |> Async.RunSynchronously
                |> ignore)

        Assert.Contains("5 mm execution reserve", MotionGeometry.errorText failure)
        Assert.Contains("0.5850 m", MotionGeometry.errorText failure)
        Assert.Equal(Some 0.57, model.MinimumTipHeight)

    [<Fact>]
    let ``The full task path retains reserve under the captured holding discrepancy`` () =
        let original, plan =
            TaskSurfaceRetargetTests.replay TaskSurfaceRetarget.policy CancellationToken.None

        let model =
            { original with
                MinimumTipHeight = Some 0.57 }

        let path = Fixture.rows "path" plan
        SurfaceClearance.checkPathWithReserve 0.005 model path CancellationToken.None

        let drift =
            [ -0.0019174814
              -0.0011504889
              0.
              0.
              0.
              -0.0003814697
              -0.0007629394
              0.0011504889
              0.0007669926
              -0.0007669926
              0.
              0.
              0.
              -0.0011444092 ]

        let disturbed = path |> List.map (List.map2 (+) drift)
        SurfaceClearance.checkPath model disturbed CancellationToken.None
        Assert.Equal(0.005, plan.GetProperty("surface_repair").GetProperty("trajectory_reserve").GetDouble())

    [<Fact>]
    let ``The planning reserve is certified between endpoints while the ordinary guard stays unchanged`` () =
        let original = RaisedReadyTests.calibrated ()

        use request =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "retarget-task-request.json")))

        let start = request.RootElement.GetProperty "start" |> MotionJson.numbers 14
        let frames = MotionModel.frames original start
        let low = snd (SurfaceClearance.lowestGripper original frames)

        let movedFrames (q: float list) =
            frames
            |> Map.change
                "left_gripper"
                (Option.map (fun p ->
                    { p with
                        Position =
                            { p.Position with
                                Z = p.Position.Z + 0.583 + 0.004 * abs q[6] - low } }))

        let model =
            { original with
                FrameProvider = Some movedFrames }

        let at x =
            start |> List.mapi (fun i q -> if i = 6 then x else q)

        SurfaceClearance.checkPath model [ at -1.; at 1. ] CancellationToken.None
        SurfaceClearance.checkPoseWithReserve 0.005 model (at -1.)
        SurfaceClearance.checkPoseWithReserve 0.005 model (at 1.)

        Assert.Throws<SurfaceReserveRejected>(fun () ->
            SurfaceClearance.checkPathWithReserve 0.005 model [ at -1.; at 1. ] CancellationToken.None)
        |> ignore


module TaskApproachTests =
    [<Fact>]
    let ``Near reserve measured posture can execute consecutive clear approaches instead of boundary prefixes`` () =
        let model = RaisedReadyTests.calibrated ()

        let raw =
            File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "near-reserve-task-request.json"))

        let first = System.Text.Json.Nodes.JsonNode.Parse(raw) |> nonNull

        let initial =
            JsonSerializer.SerializeToElement first
            |> fun r -> MotionJson.numbers 14 (r.GetProperty "start")

        let frames = MotionModel.frames model initial
        Assert.InRange(SurfaceClearance.elbowHeight model frames "right", 0.5859, 0.5860)
        let mutable input = raw

        for _ in 1..2 do
            let plan =
                MotionPlanning.plan
                    MotionPlanning.defaults
                    model
                    input
                    (Fixture.element {| |})
                    ignore
                    CancellationToken.None
                |> Async.RunSynchronously

            let path = Fixture.rows "path" plan
            Assert.True(plan.GetProperty("duration").GetDouble() >= 10.)
            Assert.False(plan.TryGetProperty("geometry_prefix") |> fst)
            SurfaceClearance.checkPathWithReserve 0.005 model path CancellationToken.None

            MotionGeometry.checkPath model path None None None CancellationToken.None
            |> ignore

            for name in [ "velocity16"; "acceleration16" ] do
                let samples = plan.GetProperty(name)

                Assert.All(
                    MotionJson.numbers 16 samples[samples.GetArrayLength() - 1],
                    fun value -> Assert.InRange(abs value, 0., 1e-10)
                )

            let next = System.Text.Json.Nodes.JsonNode.Parse(input) |> nonNull
            next["start"] <- JsonSerializer.SerializeToNode(List.last path)

            (nonNull next["action"])["state"] <-
                System.Text.Json.Nodes.JsonNode.Parse(plan.GetProperty("native_target").GetRawText())

            input <- next.ToJsonString()

    [<Fact>]
    let ``Reserve errors expose the deficit without blaming a clear starting posture`` () =
        let error =
            { Part = "right_elbow"
              Height = 0.584987
              Minimum = 0.585 }

        let text = SurfaceClearance.describeReserve error 0.005
        Assert.Contains("0.584987 m", text)
        Assert.Contains("0.013 mm", text)
        Assert.DoesNotContain("Raise to Table ready", text)


module FineTaskApproachTests =
    [<Fact>]
    let ``Live rejected prediction has a fine clear approach and independently clear successors`` () =
        let model = RaisedReadyTests.calibrated ()

        let request =
            System.Text.Json.Nodes.JsonNode.Parse(
                File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "live-clearance-task-request.json"))
            )
            |> nonNull

        for index in 0..2 do
            let plan =
                MotionPlanning.plan
                    MotionPlanning.defaults
                    model
                    (request.ToJsonString())
                    (Fixture.element {| |})
                    ignore
                    CancellationToken.None
                |> Async.RunSynchronously

            let path = Fixture.rows "path" plan
            Assert.True(plan.GetProperty("duration").GetDouble() >= 2.)

            if index = 0 then
                Assert.InRange(
                    plan.GetProperty("surface_repair").GetProperty("approach_scale").GetDouble(),
                    0.015625,
                    0.03125
                )

            SurfaceClearance.checkPathWithReserve 0.005 model path CancellationToken.None

            MotionGeometry.checkPath model path None None None CancellationToken.None
            |> ignore

            for name in [ "velocity16"; "acceleration16" ] do
                let samples = plan.GetProperty(name)

                Assert.All(
                    MotionJson.numbers 16 samples[samples.GetArrayLength() - 1],
                    fun value -> Assert.InRange(abs value, 0., 1e-10)
                )

            request["start"] <- JsonSerializer.SerializeToNode(List.last path)

            (nonNull request["action"])["state"] <-
                System.Text.Json.Nodes.JsonNode.Parse(plan.GetProperty("native_target").GetRawText())

    [<Fact>]
    let ``Older task approach policy cannot silently accept finer motion`` () =
        let model = RaisedReadyTests.calibrated ()

        let raw =
            File
                .ReadAllText(Path.Combine(AppContext.BaseDirectory, "live-clearance-task-request.json"))
                .Replace(TaskSurfaceRetarget.policy, "cartesian_table_retarget_v4")

        let error =
            Assert.Throws<InvalidOperationException>(fun () ->
                MotionPlanning.plan
                    MotionPlanning.defaults
                    model
                    raw
                    (Fixture.element {| |})
                    ignore
                    CancellationToken.None
                |> Async.RunSynchronously
                |> ignore)

        Assert.Contains("Matching elbows-up", error.Message)


type PoseSceneOverrideTests() =
    [<Fact>]
    member _.``Scene override is scoped to explicit default poses without estimated scene constraints``() =
        let action =
            Fixture.element
                {| kind = "preparation_default_table"
                   operator_direct = true
                   pose_scene_override_policy = PoseSceneOverride.policy |}

        Assert.True(PoseSceneOverride.enabled action)

        for raw in
            [ "{\"kind\":\"task_policy\",\"operator_direct\":true,\"pose_scene_override_policy\":\"set_pose_scene_override_v3\"}"
              "{\"kind\":\"preparation_default_table\",\"operator_direct\":false,\"pose_scene_override_policy\":\"set_pose_scene_override_v3\"}"
              "{\"kind\":\"preparation_default_table\",\"operator_direct\":true,\"minimum_tip_height\":0.58,\"pose_scene_override_policy\":\"set_pose_scene_override_v3\"}" ] do
            use document = JsonDocument.Parse raw

            Assert.Throws<InvalidOperationException>(fun () -> PoseSceneOverride.enabled document.RootElement |> ignore)
            |> ignore

    [<Fact>]
    member _.``Both override pose routes keep exact destinations and contact protection``() =
        use calibration =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "training-ready-pose.json")))

        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        let sdk = MotionModel.load Fixture.cache profile.RootElement

        let splayed =
            calibration.RootElement.GetProperty("table_ready_splayed_by_model").GetProperty(sdk.Id)
            |> MotionJson.numbers 14

        let model =
            { sdk with
                TableReadySplayed = Some splayed }

        for target, start in
            [ VrReady, DefaultPose.target model TableReady
              TableReady, DefaultPose.target model VrReady
              TableReadySplayed, DefaultPose.target model TableReady ] do
            let request =
                Fixture.json
                    {| start = start
                       action =
                        {| kind = DefaultPose.profile target
                           model_id = model.Id
                           request_id = "override-fixture"
                           operator_direct = true
                           pose_scene_override_policy = PoseSceneOverride.policy
                           carry_policy = "forward_fold_v1"
                           default_pose_policy = DefaultPose.policy
                           preparation_binding =
                            {| carry_policy = "forward_fold_v1"
                               default_pose_policy = DefaultPose.policy
                               location = "unmodeled_scene" |} |} |}

            let result =
                MotionPlanning.plan
                    MotionPlanning.defaults
                    model
                    request
                    (Fixture.element {| default_contact_threshold = 6. |})
                    ignore
                    CancellationToken.None
                |> Async.RunSynchronously

            Assert.Equal<float list>(
                DefaultPose.target model target,
                MotionJson.numbers 14 (result.GetProperty "target")
            )

            Assert.Equal(6., result.GetProperty("rest_contact_threshold").GetDouble())
            Assert.Equal(PoseSceneOverride.policy, result.GetProperty("pose_scene_override_policy").GetString())

            Assert.Equal(
                PoseSceneOverride.policy,
                result.GetProperty("preparation_preview").GetProperty("pose_scene_override_policy").GetString()
            )


type MirroredTableReadyTests() =
    [<Fact>]
    member _.``Table ready mirrors unchanged right hand including all splayed levels``() =
        use history =
            JsonDocument.Parse(
                File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "table-ready-asymmetric-starts.json"))
            )

        let mirror (p: FsIK.Vec3) = FsIK.Geometry.v p.X -p.Y p.Z

        for file in [ "sdk-motion-profile.json"; "sdk-0237-motion-profile.json" ] do
            use profile =
                JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, file)))

            let model = MotionModel.load Fixture.cache profile.RootElement

            for name, pose in [ "table", TableReady; "splayed", TableReadySplayed ] do
                let original =
                    history.RootElement.GetProperty(model.Id).GetProperty(name)
                    |> MotionJson.numbers 14

                Assert.Equal<float list>(original |> List.skip 7, DefaultPose.target model pose |> List.skip 7)

            for q in
                [ DefaultPose.target model TableReady
                  DefaultPose.target model TableReadySplayed ]
                @ model.TableReadySplayedLevels do
                Assert.Equal<float list>(q |> List.skip 7 |> List.map (~-), q |> List.take 7)
                let frames = MotionModel.frames model q
                MotionGeometry.collisionAtFrames model frames
                let left, right = frames["left_gripper"], frames["right_gripper"]

                Assert.InRange(
                    FsIK.Geometry.norm (FsIK.Geometry.subtract left.Position (mirror right.Position)),
                    0.,
                    1e-6
                )
                // These SDK link frames mirror local X; local -Z is finger direction.
                for axis, sign in
                    [ FsIK.Geometry.v 1. 0. 0., -1.
                      FsIK.Geometry.v 0. 1. 0., 1.
                      FsIK.Geometry.v 0. 0. -1., 1. ] do
                    let expected = FsIK.Geometry.rotate right.Orientation axis |> mirror
                    let actual = FsIK.Geometry.rotate left.Orientation axis

                    let expected =
                        FsIK.Geometry.v (sign * expected.X) (sign * expected.Y) (sign * expected.Z)

                    Assert.InRange(FsIK.Geometry.norm (FsIK.Geometry.subtract actual expected), 0., 1e-5)

    [<Fact>]
    member _.``Previous asymmetric Table ready has a complete checked route to the mirrored preset``() =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        use history =
            JsonDocument.Parse(
                File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "table-ready-asymmetric-starts.json"))
            )

        let model = MotionModel.load Fixture.cache profile.RootElement

        for name, pose in [ "table", TableReady; "splayed", TableReadySplayed ] do
            let start =
                history.RootElement.GetProperty(model.Id).GetProperty(name)
                |> MotionJson.numbers 14

            let request =
                Fixture.json
                    {| start = start
                       action =
                        {| kind = DefaultPose.profile pose
                           model_id = model.Id
                           request_id = "mirror-transition"
                           operator_direct = true
                           pose_scene_override_policy = PoseSceneOverride.policy
                           carry_policy = "forward_fold_v1"
                           default_pose_policy = DefaultPose.policy
                           preparation_binding =
                            {| carry_policy = "forward_fold_v1"
                               default_pose_policy = DefaultPose.policy
                               location = "unmodeled_scene" |} |} |}

            let result =
                MotionPlanning.plan
                    MotionPlanning.defaults
                    model
                    request
                    (Fixture.element {| default_contact_threshold = 6. |})
                    ignore
                    CancellationToken.None
                |> Async.RunSynchronously

            Assert.Equal<float list>(DefaultPose.target model pose, MotionJson.numbers 14 (result.GetProperty "target"))
            Assert.Equal<float list>(start, Fixture.rows "path" result |> List.head)


type SplayedTaskEntryTests() =
    [<Fact>]
    member _.``Override preserves height selected splay and task paths retain their floor``() =
        let guarded = RaisedReadyTests.calibrated ()
        let model = { guarded with MinimumTipHeight = None }

        let poseAction =
            Fixture.element
                {| model_id = model.Id
                   kind = DefaultPose.profile TableReadySplayed
                   operator_direct = true
                   table_ready_goal_height = 0.570
                   pose_scene_override_policy = PoseSceneOverride.policy
                   default_pose_policy = DefaultPose.policy
                   preparation_binding =
                    {| carry_policy = "forward_fold_v1"
                       default_pose_policy = DefaultPose.policy
                       location = "unmodeled_scene" |}
                   request_id = "splayed-task-entry"
                   carry_policy = "forward_fold_v1" |}

        Assert.True(PoseSceneOverride.enabled poseAction)
        let high = DefaultPose.targetForAction model poseAction TableReadySplayed
        Assert.Contains(high, model.FullArmTableLevels[DefaultPose.profile TableReadySplayed])

        Assert.True(
            snd (SurfaceClearance.fullArmLowest model (MotionModel.frames model high))
            >= 0.595
        )

        use source =
            JsonDocument.Parse(
                File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "splayed-task-entry-request.json"))
            )

        let low = source.RootElement.GetProperty("start") |> MotionJson.numbers 14

        Assert.ThrowsAny<Exception>(fun () -> SurfaceClearance.checkPose guarded low |> ignore)
        |> ignore

        let pose =
            MotionPlanning.plan
                MotionPlanning.defaults
                model
                (Fixture.json {| start = low; action = poseAction |})
                (Fixture.element {| default_contact_threshold = 6. |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        Assert.Equal<float list>(high, pose.GetProperty("target") |> MotionJson.numbers 14)
        Assert.False(pose.TryGetProperty("path16") |> fst)

        let request =
            System.Text.Json.Nodes.JsonNode.Parse(source.RootElement.GetRawText())
            |> nonNull

        let action = request["action"] |> nonNull
        let mutable start = high

        for _ in 1..3 do
            request["start"] <- JsonSerializer.SerializeToNode start
            action["state"] <- JsonSerializer.SerializeToNode(List.take 7 start @ [ 1. ] @ List.skip 7 start @ [ 1. ])

            let plan =
                MotionPlanning.plan
                    MotionPlanning.defaults
                    guarded
                    (request.ToJsonString())
                    (Fixture.element {| |})
                    ignore
                    CancellationToken.None
                |> Async.RunSynchronously

            let path = Fixture.rows "path" plan

            SurfaceClearance.checkPathWithReserve TaskSurfaceRetarget.pathReserve guarded path CancellationToken.None
            |> ignore

            Assert.True((List.map2 (fun a b -> abs (a - b)) start (List.last path) |> List.max) > 0.001)

            Assert.Equal(
                TaskSurfaceRetarget.policy,
                plan.GetProperty("surface_repair").GetProperty("policy").GetString()
            )

            start <- List.last path

    [<Fact>]
    member _.``Unbound height and older scene override cannot choose a high target``() =
        let model =
            { RaisedReadyTests.calibrated () with
                MinimumTipHeight = None }

        for marker in [ None; Some "set_pose_scene_override_v1" ] do
            let action =
                Fixture.element
                    {| kind = DefaultPose.profile TableReadySplayed
                       operator_direct = true
                       table_ready_goal_height = 0.57
                       pose_scene_override_policy = marker |}

            Assert.ThrowsAny<Exception>(fun () -> DefaultPose.targetForAction model action TableReadySplayed |> ignore)
            |> ignore

module WorkstationClearanceTests =
    [<Fact>]
    let reportedRightElbowBelowReserveRejectsMeasuredStart () =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        let sdk = MotionModel.loadWithIk true Fixture.cache profile.RootElement

        let model =
            { sdk with
                MinimumTipHeight = Some 0.570 }

        let measured =
            [ -0.5509054661
              -0.8533661962
              -0.7077639103
              2.586739302
              -0.1421165466
              0.8522871733
              -0.1204754114
              0.542468667
              0.8380267024
              0.7073132992
              -2.591341257
              0.1408989429
              -0.8572463393
              0.1113200188 ]

        let native = measured[..6] @ [ 0.5 ] @ measured[7..] @ [ 0.5 ]

        let anchor =
            CartesianActions.measured model native
            |> Result.defaultWith failwith
            |> CartesianActions.encode

        let hand = [ 0.; 0.; 0.; 1.; 0.; 0.; 0.; 1.; 0.; 0.5 ]

        let binding =
            Fixture.element
                {| geometry_id = model.Id
                   anchor = anchor
                   actions = List.replicate 32 (hand @ hand) |}

        let rows, _, error =
            CartesianPlanner.solveJointPrefix model native binding CancellationToken.None

        Assert.Empty rows
        Assert.Contains("Measured task start", Option.get error)
        Assert.Contains("right_e1", Option.get error)

    [<Fact>]
    let substitutedEdgeGuardRemainsAuthoritativeForCosmos () =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        use capture =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sequential-elbow-target.json")))

        let sdk = MotionModel.loadWithIk true Fixture.cache profile.RootElement

        let model =
            { sdk with
                MinimumTipHeight = Some 0.570
                Collision =
                    { sdk.Collision with
                        Edge = fun _ _ _ -> Error "custom edge veto" } }

        let state = MotionJson.numbers 16 (capture.RootElement.GetProperty "state")
        let first = MotionJson.numbers 20 (capture.RootElement.GetProperty "first")

        let anchor =
            CartesianActions.measured model state
            |> Result.defaultWith failwith
            |> CartesianActions.encode

        let binding =
            Fixture.element
                {| geometry_id = model.Id
                   anchor = anchor
                   actions = List.replicate 32 first |}

        let rows, _, failure, _ =
            CartesianPlanner.solveJointChunk true model state binding CancellationToken.None

        Assert.Empty rows
        Assert.Equal(Some "Measured task start: custom edge veto", failure)

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let retargetRecordedSequentialElbowApproach projectJaws =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        use capture =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sequential-elbow-target.json")))

        let model =
            { MotionModel.loadWithIk true Fixture.cache profile.RootElement with
                MinimumTipHeight = Some 0.570 }

        let state = MotionJson.numbers 16 (capture.RootElement.GetProperty "state")
        let first = MotionJson.numbers 20 (capture.RootElement.GetProperty "first")

        let first =
            if projectJaws then
                first |> List.updateAt 9 -0.125 |> List.updateAt 19 1.21875
            else
                first

        let anchor =
            CartesianActions.measured model state
            |> Result.defaultWith failwith
            |> CartesianActions.encode

        let binding =
            Fixture.element
                {| geometry_id = model.Id
                   anchor = anchor
                   actions = List.replicate 32 first |}

        let rows, _, error, fraction =
            CartesianPlanner.solveJointChunk true model state binding CancellationToken.None

        Assert.True(error.IsNone)
        Assert.Equal(Some 0.125, fraction)
        let row = Assert.Single rows
        Assert.Equal(state[7], row[7])
        Assert.Equal(state[15], row[15])
        let arms (r: float list) = r[..6] @ r[8..14]

        SurfaceClearance.checkFullArmPath
            { model with
                MinimumTipHeight = Some 0.575 }
            [ arms state; arms row ]
            CancellationToken.None

        let measured s =
            CartesianActions.measured model s |> Result.defaultWith failwith

        let target =
            CartesianActions.decode first
            |> Result.defaultWith failwith
            |> CartesianActions.absolute (measured state)

        let rec follow remaining current =
            Assert.True(remaining > 0, "Partial approaches stalled before reaching the recorded target")
            let pose = measured current
            let relative = CartesianActions.relative pose target |> CartesianActions.encode

            let next =
                Fixture.element
                    {| geometry_id = model.Id
                       anchor = CartesianActions.encode pose
                       actions = List.replicate 32 relative |}

            let rows, _, error, partial =
                CartesianPlanner.solveJointChunk true model current next CancellationToken.None

            Assert.True(not rows.IsEmpty, string error)
            let endpoint = rows.Head

            SurfaceClearance.checkFullArmPath
                { model with
                    MinimumTipHeight = Some 0.575 }
                [ arms current; arms endpoint ]
                CancellationToken.None

            if partial.IsSome then
                Assert.Equal(current[7], endpoint[7])
                Assert.Equal(current[15], endpoint[15])
                follow (remaining - 1) endpoint
            else
                Assert.Equal(Math.Clamp(target.Left.Jaw, 0., 1.), endpoint[7])
                Assert.Equal(Math.Clamp(target.Right.Jaw, 0., 1.), endpoint[15])
                let actual = measured endpoint

                for hand, goal in [ actual.Left, target.Left; actual.Right, target.Right ] do
                    let dp = FsIK.Geometry.subtract hand.Pose.Position goal.Pose.Position
                    Assert.InRange(sqrt (dp.X * dp.X + dp.Y * dp.Y), 0., 0.001)
                    Assert.InRange(dp.Z, -0.001, TaskSurfaceRetarget.maximumLift)

        follow 32 row

    [<Fact>]
    let malformedFinalTargetRejectsTheChunkBeforeApprovingAnApproach () =
        use profile =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sdk-0237-motion-profile.json")))

        use capture =
            JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "sequential-elbow-target.json")))

        let model = MotionModel.loadWithIk true Fixture.cache profile.RootElement
        let state = MotionJson.numbers 16 (capture.RootElement.GetProperty "state")
        let first = MotionJson.numbers 20 (capture.RootElement.GetProperty "first")
        let anchor = CartesianActions.measured model state |> Result.defaultWith failwith

        let binding =
            Fixture.element
                {| geometry_id = model.Id
                   anchor = CartesianActions.encode anchor
                   actions = List.replicate 31 first @ [ List.replicate 20 0. ] |}

        let error =
            Assert.Throws<InvalidOperationException>(fun () ->
                CartesianPlanner.solveJointChunk true model state binding CancellationToken.None
                |> ignore)

        Assert.Contains("Cosmos row 31: Degenerate rotation column", error.Message)
