namespace Axol.Client.Tests

open System
open System.Diagnostics
open System.IO
open System.Net
open System.Net.Http
open System.Net.Sockets
open System.Text
open System.Text.Json
open System.Threading
open System.Threading.Tasks
open Axol.Client
open Xunit

module ArmFixtures =
    let pose = ArmPose.ofValues (List.replicate 14 0.0)

    let telemetry () : ArmTelemetry =
        { Generation = Guid.NewGuid()
          Epoch = 1L
          Phase = ReadOnlyArms
          Enabled = false
          ModeActive = false
          Measured = pose
          Target = pose
          CapturedAt = Stopwatch.GetTimestamp()
          ModelId = String.replicate 64 "a"
          Simulation = true
          Plan = None
          Fault = None
          Reason = "Read only"
          LowestParts = None
          MaxErrorRadians = 0.0 }

    let request () =
        { Text = "raise the left hand 5 cm"
          RobotHost = "simulation:axol"
          Telemetry = telemetry ()
          SavedPoses = []
          History = []
          Images = [] }

    let reply age =
        JsonSerializer.SerializeToUtf8Bytes
            {| version = 1
               kind = "hello"
               remote_authority = {| version = 1; budget_ms = 500 |}
               sequence = 0L
               ok = true
               error = Unchecked.defaultof<obj>
               status =
                {| generation = Guid.NewGuid()
                   epoch = 1
                   phase = "readonly"
                   enabled = false
                   mode_active = false
                   measured = List.replicate 14 0.0
                   target = List.replicate 14 0.0
                   age_ms = age
                   error_rad = 0.0
                   model_id = String.replicate 64 "a"
                   joint_names =
                    [ for side in [ "left"; "right" ] do
                          for name in ArmPose.jointNames do
                              $"{side}_{name}" ]
                   simulation = true
                   plan = Unchecked.defaultof<obj>
                   fault = Unchecked.defaultof<obj>
                   reason = "read only" |} |}

    let freePort () =
        use listener = new TcpListener(IPAddress.Loopback, 0)
        listener.Start()
        (listener.LocalEndpoint :?> IPEndPoint).Port

module MathNetProtocolTests =
    [<Fact>]
    let ``idle guard edits accompany task start and leave Stop independent`` () =
        let settings =
            { ConnectionSettings.defaults with
                LiveTrackingTenths = 15
                EndpointJointToleranceDegrees = 0.35
                TableReadyElbowRadPerSec = 0.025 }

        let encode command =
            ArmProtocol.encodeWithGuards
                (Some settings)
                None
                None
                (ArmFixtures.telemetry ())
                1L
                ArmAuthority.empty
                command

        use start = JsonDocument.Parse(encode (TaskCommand("task_begin", "{}")))
        Assert.Equal("guarded_task_begin", start.RootElement.GetProperty("kind").GetString())
        Assert.Equal(15, start.RootElement.GetProperty("tracking_tenths").GetInt32())
        Assert.Equal(0.35, start.RootElement.GetProperty("endpoint_degrees").GetDouble())
        Assert.Equal(0.025, start.RootElement.GetProperty("elbow_speed").GetDouble())

        use stop = JsonDocument.Parse(encode StopArmMovement)
        Assert.Equal("stop", stop.RootElement.GetProperty("kind").GetString())
        Assert.False(stop.RootElement.TryGetProperty("elbow_speed") |> fst)

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``FsIK optional audit has no movement authority`` extra =
        let status = ArmFixtures.telemetry ()
        let checks = if extra then FullChecks else RequiredChecks

        let command =
            PlanMathNetTranslationWithChecks(LeftArm, { Forward = 0.; Left = 0.; Up = 0.01 }, checks)

        use document =
            JsonDocument.Parse(ArmProtocol.encode status 1L ArmAuthority.empty command)

        Assert.Equal(extra, document.RootElement.GetProperty("extra_checks").GetBoolean())
        Assert.Equal("plan", document.RootElement.GetProperty("kind").GetString())
        Assert.False(fst (document.RootElement.TryGetProperty "can_move"))

    [<Fact>]
    let ``MathNet command retains typed direction epoch and generation without movement authority`` () =
        let status = ArmFixtures.telemetry ()
        let delta = { Forward = 0.; Left = 0.; Up = 0.01 }

        use document =
            JsonDocument.Parse(ArmProtocol.encode status 2L ArmAuthority.empty (PlanMathNetTranslation(LeftArm, delta)))

        let value = document.RootElement
        Assert.Equal("plan", value.GetProperty("kind").GetString())
        Assert.Equal("mathnet", value.GetProperty("planner").GetString())
        Assert.Equal(status.Generation.ToString(), value.GetProperty("generation").GetString())
        Assert.Equal(status.Epoch, value.GetProperty("epoch").GetInt64())
        Assert.False(fst (value.TryGetProperty "can_move"))
        Assert.Equal("left", value.GetProperty("action").GetProperty("side").GetString())

        let actualDelta =
            value.GetProperty("action").GetProperty("delta").EnumerateArray() |> Seq.toList

        Assert.Equal(0.01, actualDelta[2].GetDouble())

type ArmSimulator() =
    let planningHost = new Axol.Motion.AppPlanningHost()
    let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../.."))

    let prefix =
        Path.Combine(Path.GetTempPath(), "axol-arms-" + Guid.NewGuid().ToString("N"))

    let start file port =
        let info = ProcessStartInfo(Path.Combine(root, ".venv/Scripts/python.exe"))
        info.UseShellExecute <- false
        info.CreateNoWindow <- true
        info.RedirectStandardOutput <- true
        info.RedirectStandardError <- true
        info.Environment["AXOL_CONTROLLER_INTERLOCK"] <- prefix
        info.Environment["AXOL_APP_PLANNER_PORT"] <- string planningHost.Port
        info.Environment["AXOL_APP_PLANNER_TOKEN"] <- planningHost.Token

        for arg in [ Path.Combine(root, "robot", file); "--simulate"; "--port"; string port ] do
            info.ArgumentList.Add arg

        let child = Process.Start info |> Option.ofObj |> Option.get

        let ready =
            child.StandardOutput.ReadLineAsync().WaitAsync(TimeSpan.FromSeconds 8.0).GetAwaiter().GetResult()

        if String.IsNullOrWhiteSpace ready then
            failwith "Arm simulator failed before readiness."

        child

    let basePort = ArmFixtures.freePort ()
    let armPort = ArmFixtures.freePort ()
    let baseProcess = start "adapter.py" basePort
    let armProcess = start "arm_server.py" armPort

    member _.Access: ArmAccess =
        { Endpoint = Uri $"ws://127.0.0.1:{armPort}/arms"
          TaskEndpoint = Uri $"ws://127.0.0.1:{armPort}/task-plan"
          Token = "simulation" }

    member _.TerminateArms() =
        if not armProcess.HasExited then
            armProcess.Kill true

    interface IDisposable with
        member _.Dispose() =
            for child in [ armProcess; baseProcess ] do
                if not child.HasExited then
                    child.Kill true

                child.WaitForExit()
                child.Dispose()

            (planningHost :> IDisposable).Dispose()

            for suffix in [ ".arms"; ".base"; ".base.new" ] do
                if File.Exists(prefix + suffix) then
                    File.Delete(prefix + suffix)

type ArmLatencyProxy(access: ArmAccess, replyDelay: float, authorityDelay: float, ?statusReplyDelay: float) =
    let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../.."))
    let port = ArmFixtures.freePort ()
    let info = ProcessStartInfo(Path.Combine(root, ".venv/Scripts/python.exe"))

    do
        info.UseShellExecute <- false
        info.CreateNoWindow <- true
        info.RedirectStandardOutput <- true
        info.RedirectStandardError <- true

        for argument in
            [ Path.Combine(root, "robot/tests/arm_latency_proxy.py")
              "--port"
              string port
              "--upstream"
              string access.Endpoint.Port
              "--reply-delay"
              string replyDelay
              "--authority-delay"
              string authorityDelay ] do
            info.ArgumentList.Add argument

        statusReplyDelay
        |> Option.iter (fun delay ->
            info.ArgumentList.Add "--status-reply-delay"
            info.ArgumentList.Add(delay.ToString(System.Globalization.CultureInfo.InvariantCulture)))

    let child = Process.Start info |> Option.ofObj |> Option.get

    do
        child.BeginErrorReadLine()

        let ready =
            child.StandardOutput.ReadLineAsync().WaitAsync(TimeSpan.FromSeconds 8.).GetAwaiter().GetResult()

        if String.IsNullOrWhiteSpace ready then
            failwith "Delayed arm proxy did not start"

    member _.Access =
        { access with
            Endpoint = Uri $"ws://127.0.0.1:{port}/arms" }

    interface IDisposable with
        member _.Dispose() =
            if not child.HasExited then
                child.Kill true

            child.WaitForExit()
            child.Dispose()

module ArmTests =
    [<Theory>]
    [<InlineData("raise left hand 2 inches")>]
    [<InlineData("raise left hand by 2 inches")>]
    let ``literal proposal succeeds without calling an unavailable model server`` text =
        task {
            let handler =
                { new HttpMessageHandler() with
                    override _.SendAsync(_, _) =
                        failwith "Literal commands must not call the model server" }

            use http = new HttpClient(handler)
            let client = CosmosArmChat(http) :> IArmChat

            let! result =
                client.ProposeAsync(
                    ArmChatSettings.defaults,
                    { ArmFixtures.request () with
                        Text = text },
                    CancellationToken.None
                )

            match result with
            | Ok(SuggestArmAction(TranslateHand(LeftArm, delta), _)) -> Assert.Equal(0.0508, delta.Up)
            | other -> failwithf "Unexpected result %A" other
        }

    [<Fact>]
    let ``literal hand requests create exact review-only proposals and reject excessive travel`` () =
        match ArmChat.explicitProposal "raise left hand 2 inches" with
        | Some(SuggestArmAction(TranslateHand(LeftArm, delta), explanation)) ->
            Assert.Equal(0.0508, delta.Up)
            Assert.Equal(0.0, delta.Forward)
            Assert.Equal(0.0, delta.Left)
            Assert.Contains("locally", explanation)
        | value -> failwithf "Unexpected literal proposal %A" value

        match ArmChat.explicitProposal "Please lower the right hand by 1 cm down." with
        | Some(SuggestArmAction(TranslateHand(RightArm, delta), _)) -> Assert.Equal(-0.01, delta.Up)
        | _ -> failwith "Expected right-hand downward proposal"

        for text in [ "raise left hand 12 inches"; "raise left hand 0 cm" ] do
            match ArmChat.explicitProposal text with
            | Some(RejectArmRequest _) -> ()
            | _ -> failwith "Excessive or zero travel must not use model inference"

        for text in
            [ "do not raise left hand 2 inches"
              "do not raise left hand by 2 inches"
              "raise left hand by 2 inches and drive forward"
              "raise left hand by 2 inches down"
              "raise left hand 2 inches and drive forward"
              "raise left hand 2 inches down"
              "raise left hand 10 cm; keep left hand stationary"
              "raise left hand 10 cm; keep right hand stationary and drive forward"
              "raise hand 2 inches"
              "raise left hand toward the cup"
              "raise left hand 2/3 inches" ] do
            Assert.True(ArmChat.explicitProposal text |> Option.isNone)

    [<Theory>]
    [<InlineData("raise left hand 10 cm; keep right hand stationery", true)>]
    [<InlineData("raise left hand 10 cm, keep the right hand stationary.", true)>]
    [<InlineData("raise right hand 10 cm and keep left hand still", false)>]
    let ``explicit lift with a fixed opposite hand has no forward component`` text left =
        match ArmChat.explicitProposal text with
        | Some(SuggestArmAction(TranslateHand(side, delta), _)) ->
            Assert.Equal((if left then LeftArm else RightArm), side)
            Assert.Equal(0.1, delta.Up)
            Assert.Equal(0.0, delta.Forward)
            Assert.Equal(0.0, delta.Left)
        | value -> failwithf "Unexpected fixed-hand proposal %A" value

    [<Fact>]
    let ``inch requests retain exact distance without granting action authority`` () =
        let request =
            { ArmFixtures.request () with
                Text = "Raise the left hand 2 inches straight up, preserving its orientation. Keep the right arm fixed." }

        Assert.Contains("0.0508 metres", ArmChat.operatorText request.Text)
        Assert.Equal("lower the right hand 0.0127 metres", ArmChat.operatorText "lower the right hand 0.5 inch")
        Assert.Equal("a pose named 2 in the catalog", ArmChat.operatorText "a pose named 2 in the catalog")

        for text in
            [ "raise the left hand 2/3 inches"
              "raise the left hand 2 / 3 inches"
              "raise the left hand 1,000 inches" ] do
            Assert.Equal(text, ArmChat.operatorText text)

        use constrained = JsonDocument.Parse(ArmChat.schemaForRequest request)

        let numbers =
            constrained.RootElement
                .GetProperty("properties")
                .GetProperty("delta_m")
                .GetProperty("anyOf")
                .[0].GetProperty("items")
                .GetProperty("enum")
                .EnumerateArray()
            |> Seq.map _.GetDouble()
            |> Seq.toList

        Assert.Equal<float list>([ 0.0; 0.0508; -0.0508 ], numbers)

        Assert.Equal(
            ArmChat.schema,
            ArmChat.schemaForRequest
                { request with
                    Text = "Raise the left hand 2 inches and the right hand 1 inch" }
        )

        Assert.Equal(
            ArmChat.schema,
            ArmChat.schemaForRequest
                { request with
                    Text = "Do not raise the left hand 2 inches" }
        )

    [<Fact>]
    let ``joint actions encode the named joint and bounded radian step`` () =
        for side in [ LeftArm; RightArm ] do
            for joint in ArmJoint.all do
                let delta = -System.Math.PI / 180.0
                let action = AdjustJoint(side, joint, delta)
                Assert.Equal(Ok(), ArmAction.validate "axol" "model" action)

                use document =
                    JsonDocument.Parse(
                        ArmProtocol.encode (ArmFixtures.telemetry ()) 1L ArmAuthority.empty (PlanArmAction action)
                    )

                let value = document.RootElement.GetProperty "action"
                Assert.Equal("joint", value.GetProperty("kind").GetString())
                Assert.Equal((if side = LeftArm then "left" else "right"), value.GetProperty("side").GetString())
                Assert.Equal(ArmJoint.name joint, value.GetProperty("joint").GetString())
                Assert.Equal(delta, value.GetProperty("delta_rad").GetDouble())

        for delta in
            [ 0.0
              System.Double.NaN
              System.Double.PositiveInfinity
              5.001 * System.Math.PI / 180.0 ] do
            Assert.True(
                ArmAction.validate "axol" "model" (AdjustJoint(LeftArm, Elbow, delta))
                |> Result.isError
            )

    [<Fact>]
    let ``startup refusal preserves the SDK error when joint telemetry is unavailable`` () =
        let reply =
            System.Text.Json.Nodes.JsonNode.Parse(ArmFixtures.reply 0.0)
            |> Option.ofObj
            |> Option.get

        let status = reply["status"] |> Option.ofObj |> Option.get
        reply["ok"] <- System.Text.Json.Nodes.JsonValue.Create false
        reply["error"] <- System.Text.Json.Nodes.JsonValue.Create "SDK startup failed; inspect the arm controller"
        status["measured"] <- System.Text.Json.Nodes.JsonArray()
        status["target"] <- System.Text.Json.Nodes.JsonArray()

        match ArmProtocol.decode (Encoding.UTF8.GetBytes(reply.ToJsonString())) with
        | Error error ->
            Assert.Contains("SDK startup failed", error)
            Assert.DoesNotContain("Fourteen joint", error)
        | Ok _ -> failwith "A refused handshake must not create arm telemetry or authority"

    [<Fact>]
    let ``moving VR ready telemetry recognizes the Jetson planner`` () =
        let reply =
            System.Text.Json.Nodes.JsonNode.Parse(ArmFixtures.reply 0.0)
            |> Option.ofObj
            |> Option.get

        let status = reply["status"] |> Option.ofObj |> Option.get
        status["phase"] <- System.Text.Json.Nodes.JsonValue.Create "moving"
        status["enabled"] <- System.Text.Json.Nodes.JsonValue.Create true
        let joints = List.replicate 14 0.
        let tips = List.replicate 2 [ 0.; 0.; 0. ]

        status["plan"] <-
            JsonSerializer.SerializeToNode
                {| id = Guid.NewGuid()
                   epoch = 1
                   planner = "axol_jetson"
                   preparation_profile = "preparation_default_vr"
                   model_id = String.replicate 64 "a"
                   start = joints
                   target = joints
                   duration = 210.
                   tip_start = tips
                   tip_target = tips |}

        let decode () =
            ArmProtocol.decode (Encoding.UTF8.GetBytes(reply.ToJsonString()))

        match decode () with
        | Ok result ->
            Assert.Equal(MovingArms, result.Status.Phase)
            Assert.Equal(AxolJetsonPlanner, result.Status.Plan.Value.Planner)
        | Error reason -> failwith reason

        let plan = status["plan"] |> Option.ofObj |> Option.get
        plan["planner"] <- System.Text.Json.Nodes.JsonValue.Create "unrecognized"
        Assert.True(decode () |> Result.isError)

    [<Fact>]
    let ``protocol checks joint ordering and remote telemetry age`` () =
        let valid = ArmProtocol.decode (ArmFixtures.reply 0.0)
        Assert.True(Result.isOk valid)
        Assert.True(ArmProtocol.decode (ArmFixtures.reply -1.0) |> Result.isError)

        let altered =
            Encoding.UTF8.GetString(ArmFixtures.reply 0.0).Replace("left_shoulder_1", "left_wrist_3")
            |> Encoding.UTF8.GetBytes

        Assert.True(ArmProtocol.decode altered |> Result.isError)

    [<Fact>]
    let ``optional lowest part telemetry preserves both arms`` () =
        let reply =
            System.Text.Json.Nodes.JsonNode.Parse(ArmFixtures.reply 0.0)
            |> Option.ofObj
            |> Option.get

        let status = reply["status"] |> Option.ofObj |> Option.get

        let decode () =
            match ArmProtocol.decode (Encoding.UTF8.GetBytes(reply.ToJsonString())) with
            | Ok result -> result.Status.LowestParts
            | Error reason -> failwith reason

        Assert.True((decode ()).IsNone)

        status["lowest_arm_parts"] <-
            System.Text.Json.Nodes.JsonNode.Parse
                """{"left":{"part":"left_finger_1","height_m":0.584},"right":{"part":"right_elbow","height_m":0.612}}"""

        match decode () with
        | Some(left, right) ->
            Assert.Equal("left_finger_1", left.Part)
            Assert.Equal(0.612, right.HeightMetres)
        | None -> failwith "Expected both heights"

    [<Theory>]
    [<InlineData(100, 80., true)>]
    [<InlineData(100, 113.3, false)>]
    [<InlineData(500, 113.3, true)>]
    [<InlineData(500, 499., true)>]
    [<InlineData(500, 501., false)>]
    [<InlineData(1000, 650., true)>]
    [<InlineData(1000, 1001., false)>]
    let ``ongoing arm input uses the configured remote budget while Start stays fresh`` budget age expected =
        let now = Stopwatch.GetTimestamp()

        let input =
            { CanMove = true
              CapturedAt = now - int64 (age * float Stopwatch.Frequency / 1000.) }

        let timeout = RemoteLinkTimeout.require budget
        Assert.Equal(expected, ArmAuthority.freshForRemoteLink timeout now input)
        Assert.Equal(age <= 100., ArmAuthority.fresh now input)
        Assert.False(ArmAuthority.freshForRemoteLink timeout now { input with CanMove = false })
        Assert.False(ArmAuthority.freshForRemoteLink timeout now { input with CapturedAt = now + 1L })
        Assert.False(ArmAuthority.freshForRemoteLink timeout now ArmAuthority.empty)

    [<Fact>]
    let ``expired UI authority is never serialized as fresh`` () =
        let authority =
            { CanMove = true
              CapturedAt = Stopwatch.GetTimestamp() - Stopwatch.Frequency }

        use parsed =
            JsonDocument.Parse(ArmProtocol.encode (ArmFixtures.telemetry ()) 1L authority ArmPulse)

        Assert.False(parsed.RootElement.GetProperty("can_move").GetBoolean())
        Assert.True(parsed.RootElement.GetProperty("age_ms").GetDouble() >= 1000.0)

    [<Fact>]
    let ``Cosmos validates constrained actions and clarification`` () =
        let request = ArmFixtures.request ()

        let content =
            """{"status":"ready","explanation":"Raise left hand 5 cm","action":"translate","side":"left","pose_id":null,"delta_m":[0,0,0.05]}"""

        match ArmChat.parse request content with
        | Ok(SuggestArmAction(TranslateHand(LeftArm, delta), _)) -> Assert.Equal(0.05, delta.Up)
        | value -> failwithf "Unexpected proposal: %A" value

        for invalid in
            [ content.Replace("0.05", "0.11")
              content.Replace("left", "both")
              content.Replace("translate", "grasp") ] do
            Assert.True(ArmChat.parse request invalid |> Result.isError)

        let clarify =
            """{"status":"needs_clarification","explanation":"Which hand and how far?","action":null,"side":null,"pose_id":null,"delta_m":null}"""

        Assert.Equal(Ok(ClarifyArmRequest "Which hand and how far?"), ArmChat.parse request clarify)

        Assert.True(
            ArmChat.parse request (clarify.Replace("\"side\":null", "\"side\":\"left\""))
            |> Result.isError
        )

    [<Fact>]
    let ``saved pose is bound to robot identity and persists`` () =
        let request = ArmFixtures.request ()

        let pose =
            { Id = Guid.NewGuid()
              Name = "rest"
              RobotHost = request.RobotHost
              ModelId = request.Telemetry.ModelId
              Pose = request.Telemetry.Measured }

        Assert.True(ArmAction.validate "axol" pose.ModelId (MoveToSavedPose pose) |> Result.isError)

        let directory =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString())

        try
            let workspace = ArmWorkspace(Path.Combine(directory, "poses.json"))

            let state =
                { Chat = ArmChatSettings.defaults
                  Poses = [ pose ] }

            workspace.Save state
            Assert.Equal(state, workspace.Load())
        finally
            if Directory.Exists directory then
                Directory.Delete(directory, true)

    [<Fact>]
    let ``HTTP sends text-only intent prompt and schema and returns only a proposal`` () =
        task {
            let handler =
                { new HttpMessageHandler() with
                    override _.SendAsync(message, token) =
                        task {
                            let! body = (message.Content |> Option.ofObj |> Option.get).ReadAsStringAsync token
                            use document = JsonDocument.Parse body

                            Assert.Equal(
                                "json_schema",
                                document.RootElement.GetProperty("response_format").GetProperty("type").GetString()
                            )

                            Assert.DoesNotContain("data:image/jpeg;base64,", body)
                            Assert.Contains("You do not execute movement or assess reachability", body)

                            Assert.Contains(
                                "0.0508 metres",
                                document.RootElement
                                    .GetProperty("messages")
                                    .[1].GetProperty("content")
                                    .[0].GetProperty("text")
                                    .GetString()
                            )

                            Assert.False(
                                document.RootElement
                                    .GetProperty("chat_template_kwargs")
                                    .GetProperty("enable_thinking")
                                    .GetBoolean()
                            )

                            Assert.Equal(
                                "/v1/chat/completions",
                                (message.RequestUri |> Option.ofObj |> Option.get).AbsolutePath
                            )

                            let content =
                                """{"status":"ready","explanation":"Hold measured pose","action":"hold","side":null,"pose_id":null,"delta_m":null}"""

                            let response = new HttpResponseMessage(HttpStatusCode.OK)

                            response.Content <-
                                new StringContent(
                                    JsonSerializer.Serialize
                                        {| choices = [| {| message = {| content = content |} |} |] |}
                                )

                            return response
                        } }

            use http = new HttpClient(handler)
            let chat = CosmosArmChat(http) :> IArmChat

            let! result =
                chat.ProposeAsync(
                    ArmChatSettings.defaults,
                    { ArmFixtures.request () with
                        Text = "Raise the left hand 2 inches, preserving its orientation"
                        Images = [ [| 0xffuy; 0xd8uy; 0xffuy; 0xd9uy |] ] },
                    CancellationToken.None
                )

            Assert.Equal(Ok(SuggestArmAction(HoldCurrent, "Hold measured pose")), result)
        }

    let private until (runtime: ArmRuntime) feed predicate =
        task {
            let deadline = DateTime.UtcNow.AddSeconds 10.0

            while not (predicate runtime.Snapshot) && DateTime.UtcNow < deadline do
                if feed then
                    runtime.CaptureAuthority
                        { CanMove = true
                          CapturedAt = Stopwatch.GetTimestamp() }

                do! Task.Delay 20

            Assert.True(predicate runtime.Snapshot, sprintf "Arm condition timed out: %A" runtime.Snapshot)
        }

    let private phase value (snapshot: ArmSnapshot) =
        snapshot.Telemetry |> Option.exists (fun telemetry -> telemetry.Phase = value)


    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``reviewed translation completes with fresh authority and concurrent base publication`` mathNet =
        task {
            use simulator = new ArmSimulator()
            let runtime = ArmRuntime()

            try
                runtime.Connect(simulator.Access, true)
                do! until runtime false (phase ReadOnlyArms)
                runtime.Submit EnableArmJoints
                do! until runtime false (phase HoldingArms)
                let initial = runtime.Snapshot.Telemetry.Value.Measured
                let delta = { Forward = 0.; Left = 0.; Up = 0.01 }

                runtime.Submit(
                    if mathNet then
                        PlanMathNetTranslation(LeftArm, delta)
                    else
                        PlanArmAction(TranslateHand(LeftArm, delta))
                )

                do! until runtime false (phase ReadyArmPlan)
                let plan = runtime.Snapshot.Telemetry.Value.Plan.Value

                runtime.CaptureAuthority
                    { CanMove = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                runtime.Submit(StartArmPlan plan.Id)
                do! until runtime true (phase MovingArms)
                let deadline = DateTime.UtcNow + plan.Duration + TimeSpan.FromSeconds 5.

                while phase MovingArms runtime.Snapshot && DateTime.UtcNow < deadline do
                    runtime.CaptureAuthority
                        { CanMove = true
                          CapturedAt = Stopwatch.GetTimestamp() }

                    do! Task.Delay 10

                let finished = runtime.Snapshot.Telemetry.Value
                Assert.Equal(HoldingArms, finished.Phase)
                Assert.StartsWith("Target reached; holding", finished.Reason)
                Assert.Equal<float list>(initial.Right, finished.Measured.Right)

                for actual, target in List.zip finished.Measured.Left plan.Target.Left do
                    Assert.True(abs (actual - target) < 0.002)
            finally
                runtime.DisconnectAsync().GetAwaiter().GetResult()
        }

    [<Theory>]
    [<InlineData(true, 0.01)>]
    [<InlineData(true, 0.0508)>]
    [<InlineData(false, 0.01)>]
    [<InlineData(false, 0.0508)>]
    let ``FsIK controller previews both hand translations without moving`` isLeft distance =
        task {
            use simulator = new ArmSimulator()
            let runtime = ArmRuntime()

            try
                runtime.Connect(simulator.Access, true)
                do! until runtime false (phase ReadOnlyArms)
                Assert.False runtime.Snapshot.Telemetry.Value.Enabled
                runtime.Submit EnableArmJoints
                do! until runtime false (phase HoldingArms)
                let initial = runtime.Snapshot.Telemetry.Value
                let side = if isLeft then LeftArm else RightArm

                runtime.Submit(
                    PlanMathNetTranslation(
                        side,
                        { Forward = 0.
                          Left = 0.
                          Up = distance }
                    )
                )

                do! until runtime false (phase ReadyArmPlan)
                let ready = runtime.Snapshot.Telemetry.Value
                let plan = ready.Plan.Value
                Assert.Equal(AppFSharpPlanner, plan.Planner)
                Assert.Equal(initial.Measured, ready.Measured)
                Assert.Equal(initial.Measured, ready.Target)
                Assert.Equal(initial.Measured, plan.Start)
                let index = if isLeft then 0 else 1
                let startTip = plan.TipStart[index]
                let targetTip = plan.TipTarget[index]
                Assert.True(abs (targetTip.Up - startTip.Up - distance) < 1e-5)
                Assert.True(abs (targetTip.Forward - startTip.Forward) < 1e-5)
                Assert.True(abs (targetTip.Left - startTip.Left) < 1e-5)

                Assert.Equal<float list>(
                    (if isLeft then
                         initial.Measured.Right
                     else
                         initial.Measured.Left),
                    (if isLeft then plan.Target.Right else plan.Target.Left)
                )

                Assert.True(plan.Duration > TimeSpan.Zero && plan.Duration <= TimeSpan.FromSeconds 150.)
                do! Task.Delay 200
                Assert.True(phase ReadyArmPlan runtime.Snapshot)
                Assert.Equal(initial.Measured, runtime.Snapshot.Telemetry.Value.Measured)
                runtime.Stop()
                do! until runtime false (phase HoldingArms)
                Assert.True runtime.Snapshot.Telemetry.Value.Plan.IsNone

                runtime.CaptureAuthority
                    { CanMove = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                runtime.Submit(StartArmPlan plan.Id)
                do! Task.Delay 150
                Assert.Equal(initial.Measured, runtime.Snapshot.Telemetry.Value.Measured)
                Assert.True(phase HoldingArms runtime.Snapshot)
            finally
                runtime.DisconnectAsync().GetAwaiter().GetResult()
        }

    [<Fact>]
    let ``App F# runtime produces a labeled preview without moving and Stop invalidates it`` () =
        task {
            use simulator = new ArmSimulator()
            let runtime = ArmRuntime()

            try
                runtime.Connect(simulator.Access, true)
                do! until runtime false (phase ReadOnlyArms)
                runtime.Submit EnableArmJoints
                do! until runtime false (phase HoldingArms)
                let initial = runtime.Snapshot.Telemetry.Value
                runtime.Submit(PlanMathNetTranslation(LeftArm, { Forward = 0.; Left = 0.; Up = 0.01 }))
                do! until runtime false (phase ReadyArmPlan)
                let ready = runtime.Snapshot.Telemetry.Value
                Assert.Equal(AppFSharpPlanner, ready.Plan.Value.Planner)
                Assert.Equal(initial.Measured, ready.Measured)
                runtime.Stop()
                do! until runtime false (phase HoldingArms)
                let stopped = runtime.Snapshot.Telemetry.Value
                Assert.True(stopped.Plan.IsNone)
                Assert.True(stopped.Epoch > ready.Epoch)
                runtime.Submit(StartArmPlan ready.Plan.Value.Id)
                do! Task.Delay 150
                Assert.Equal(initial.Measured, runtime.Snapshot.Telemetry.Value.Measured)
                Assert.True(phase HoldingArms runtime.Snapshot)
            finally
                runtime.DisconnectAsync().GetAwaiter().GetResult()
        }

    [<Fact>]
    let ``runtime plans without moving cancels stale UI reconnects read only and detects loss`` () =
        task {
            use simulator = new ArmSimulator()
            let runtime = ArmRuntime()

            let statusTransitions =
                System.Collections.Concurrent.ConcurrentQueue<ArmTelemetry>()

            runtime.StatusChanged.Add statusTransitions.Enqueue

            try
                runtime.Connect(simulator.Access, true)
                do! until runtime false (phase ReadOnlyArms)
                let initial = runtime.Snapshot.Telemetry.Value
                Assert.False initial.Enabled
                runtime.Submit EnableArmJoints
                do! until runtime false (phase HoldingArms)

                let! accepted =
                    runtime.TrySubmitAsync(
                        PlanArmAction(
                            TranslateHand(
                                LeftArm,
                                { Forward = 0.0
                                  Left = 0.0
                                  Up = 0.0508 }
                            )
                        )
                    )
                    |> Async.StartAsTask

                Assert.Equal(Ok(), accepted)
                do! until runtime false (phase ReadyArmPlan)
                let ready = runtime.Snapshot.Telemetry.Value
                Assert.Equal(initial.Measured, ready.Measured)
                Assert.Contains(statusTransitions.ToArray(), fun value -> value.Phase = PlanningArms)
                Assert.Contains(statusTransitions.ToArray(), fun value -> value.Phase = ReadyArmPlan)

                runtime.CaptureAuthority
                    { CanMove = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                runtime.Submit(StartArmPlan ready.Plan.Value.Id)
                do! until runtime true (phase MovingArms)
                do! until runtime false (phase HoldingArms)
                Assert.True runtime.Snapshot.Telemetry.Value.Enabled
                Assert.True runtime.Snapshot.Telemetry.Value.Plan.IsNone
                runtime.Submit(StartArmPlan ready.Plan.Value.Id)
                do! Task.Delay 200
                Assert.True(phase HoldingArms runtime.Snapshot)
                do! runtime.DisconnectAsync()
                runtime.Connect(simulator.Access, true)
                do! until runtime false (phase ReadOnlyArms)
                Assert.NotEqual(initial.Generation, runtime.Snapshot.Telemetry.Value.Generation)
                Assert.False runtime.Snapshot.ModeActive
                simulator.TerminateArms()

                do!
                    until runtime false (function
                        | ArmsOffline _ -> true
                        | _ -> false)
            finally
                runtime.DisconnectAsync().GetAwaiter().GetResult()
        }

    [<Fact>]
    let ``plan submission reports disconnected transport rather than silently dropping`` () =
        task {
            let runtime = ArmRuntime()
            let! result = runtime.TrySubmitAsync(PlanArmAction HoldCurrent) |> Async.StartAsTask
            Assert.True(Result.isError result)
            Assert.True(runtime.Snapshot.Telemetry.IsNone)
        }


    [<Theory>]
    [<InlineData(0.35, 0.0, false)>]
    [<InlineData(0.35, 0.14, false)>]
    [<InlineData(0.35, 0.14, true)>]
    let ``independent authority survives delayed control replies and remote heartbeat latency``
        replyDelay
        authorityDelay
        stopDuringMotion
        =
        task {
            use simulator = new ArmSimulator()
            use proxy = new ArmLatencyProxy(simulator.Access, replyDelay, authorityDelay)
            let runtime = ArmRuntime()

            try
                runtime.Connect(proxy.Access, true)
                do! until runtime false (phase ReadOnlyArms)
                runtime.Submit EnableArmJoints
                do! until runtime false (phase HoldingArms)
                runtime.Submit(PlanArmAction(TranslateHand(LeftArm, { Forward = 0.; Left = 0.; Up = 0.0508 })))
                do! until runtime false (phase ReadyArmPlan)
                let plan = runtime.Snapshot.Telemetry.Value.Plan.Value
                Assert.True(plan.Duration.TotalSeconds > 1.5)

                runtime.CaptureAuthority
                    { CanMove = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                runtime.Submit(StartArmPlan plan.Id)
                do! until runtime true (phase MovingArms)
                let watch = Stopwatch.StartNew()

                while watch.Elapsed.TotalSeconds < 1.0 do
                    runtime.CaptureAuthority
                        { CanMove = true
                          CapturedAt = Stopwatch.GetTimestamp() }

                    Assert.True(phase MovingArms runtime.Snapshot, sprintf "%A" runtime.Snapshot)
                    do! Task.Delay 10

                if stopDuringMotion then
                    runtime.SuspendMovement()
                    // A subsequent fresh sample cannot cancel the explicit revoke.
                    runtime.CaptureAuthority
                        { CanMove = true
                          CapturedAt = Stopwatch.GetTimestamp() }

                    do! until runtime true (phase HoldingArms)
                    Assert.True(runtime.Snapshot.Telemetry.Value.Plan.IsNone)
                else
                    do! until runtime true (phase HoldingArms)
                    Assert.StartsWith("Target reached; holding", runtime.Snapshot.Telemetry.Value.Reason)
            finally
                runtime.DisconnectAsync().GetAwaiter().GetResult()
        }

    [<Theory>]
    [<InlineData(true)>]
    [<InlineData(false)>]
    let ``delayed moving status keeps the channel while independent authority still expires`` keepInput =
        task {
            use simulator = new ArmSimulator()
            use proxy = new ArmLatencyProxy(simulator.Access, 0., 0., statusReplyDelay = 1.1)
            let runtime = ArmRuntime()

            try
                runtime.Connect(proxy.Access, true)
                do! until runtime false (phase ReadOnlyArms)
                runtime.Submit EnableArmJoints
                do! until runtime false (phase HoldingArms)
                runtime.Submit(PlanArmAction(TranslateHand(LeftArm, { Forward = 0.; Left = 0.; Up = 0.0508 })))
                do! until runtime false (phase ReadyArmPlan)
                let plan = runtime.Snapshot.Telemetry.Value.Plan.Value

                runtime.CaptureAuthority
                    { CanMove = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                runtime.Submit(StartArmPlan plan.Id)
                do! until runtime true (phase MovingArms)
                let watch = Stopwatch.StartNew()

                while watch.Elapsed.TotalSeconds < 1.4 do
                    if keepInput then
                        runtime.CaptureAuthority
                            { CanMove = true
                              CapturedAt = Stopwatch.GetTimestamp() }

                    Assert.True(runtime.Snapshot.Telemetry.IsSome, sprintf "%A" runtime.Snapshot)
                    do! Task.Delay 10

                do! until runtime keepInput (phase HoldingArms)
                let status = runtime.Snapshot.Telemetry.Value

                if keepInput then
                    Assert.StartsWith("Target reached; holding", status.Reason)
                else
                    Assert.False(status.Reason.StartsWith("Target reached"), "Lost authority must stop early")
                    Assert.True(status.Plan.IsNone)

                    runtime.CaptureAuthority
                        { CanMove = true
                          CapturedAt = Stopwatch.GetTimestamp() }

                    do! Task.Delay 150
                    Assert.True(phase HoldingArms runtime.Snapshot, "Fresh input cannot resume expired motion")
            finally
                runtime.DisconnectAsync().GetAwaiter().GetResult()
        }

    [<Fact>]
    let ``arm heartbeat tolerates input jitter but expires from the original capture`` () =
        task {
            use simulator = new ArmSimulator()
            let runtime = ArmRuntime()

            try
                runtime.Connect(simulator.Access, true)
                do! until runtime false (phase ReadOnlyArms)
                runtime.Submit EnableArmJoints
                do! until runtime false (phase HoldingArms)
                runtime.Submit(PlanArmAction(TranslateHand(LeftArm, { Forward = 0.; Left = 0.; Up = 0.0508 })))
                do! until runtime false (phase ReadyArmPlan)
                let plan = runtime.Snapshot.Telemetry.Value.Plan.Value

                runtime.CaptureAuthority
                    { CanMove = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                runtime.Submit(StartArmPlan plan.Id)
                do! until runtime true (phase MovingArms)
                let capturedAt = Stopwatch.GetTimestamp()

                runtime.CaptureAuthority
                    { CanMove = true
                      CapturedAt = capturedAt }

                do! Task.Delay 300
                Assert.True(phase MovingArms runtime.Snapshot, sprintf "%A" runtime.Snapshot)
                // Continue sending heartbeats, but never publish a new input sample.
                do! until runtime false (phase HoldingArms)
                Assert.True(Stopwatch.GetElapsedTime(capturedAt).TotalMilliseconds < 1000.)
                Assert.True(runtime.Snapshot.Telemetry.Value.Plan.IsNone)

                runtime.CaptureAuthority
                    { CanMove = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                do! Task.Delay 150
                Assert.True(phase HoldingArms runtime.Snapshot, "Fresh input cannot resume expired motion")
            finally
                runtime.DisconnectAsync().GetAwaiter().GetResult()
        }

    [<Theory>]
    [<InlineData(true, false)>]
    [<InlineData(false, false)>]
    [<InlineData(true, true)>]
    let ``fresh input and snapshot reads bypass delayed arm status processing`` keepInput requestStop =
        task {
            use simulator = new ArmSimulator()
            let runtime = ArmRuntime()
            use entered = new ManualResetEventSlim(false)
            use release = new ManualResetEventSlim(false)

            runtime.StatusChanged.Add(fun status ->
                if status.Phase = MovingArms && not entered.IsSet then
                    entered.Set()
                    release.Wait(TimeSpan.FromSeconds 3.) |> ignore)

            let feed () =
                runtime.CaptureAuthority
                    { CanMove = true
                      CapturedAt = Stopwatch.GetTimestamp() }

            try
                runtime.Connect(simulator.Access, true)
                do! until runtime false (phase ReadOnlyArms)
                runtime.Submit EnableArmJoints
                do! until runtime false (phase HoldingArms)
                runtime.Submit(PlanArmAction(TranslateHand(LeftArm, { Forward = 0.; Left = 0.; Up = 0.03 })))
                do! until runtime false (phase ReadyArmPlan)
                let plan = runtime.Snapshot.Telemetry.Value.Plan.Value
                feed ()
                runtime.Submit(StartArmPlan plan.Id)
                let waiting = Stopwatch.StartNew()

                while not entered.IsSet && waiting.Elapsed < TimeSpan.FromSeconds 3. do
                    feed ()
                    do! Task.Delay 10

                Assert.True(entered.IsSet, "Moving receipt did not arrive")

                let read =
                    Task.Factory.StartNew(
                        (fun () -> runtime.Snapshot),
                        CancellationToken.None,
                        TaskCreationOptions.LongRunning,
                        TaskScheduler.Default
                    )

                for index in 1..40 do
                    if keepInput then
                        feed ()

                    if requestStop && index = 10 then
                        runtime.Stop()

                    do! Task.Delay 10

                let responsive = read.IsCompleted
                release.Set()
                let! _ = read.WaitAsync(TimeSpan.FromSeconds 2.)

                for _ in 1..20 do
                    feed ()
                    do! Task.Delay 10

                let status = runtime.Snapshot.Telemetry.Value

                if keepInput && not requestStop then
                    Assert.True(
                        status.Phase = MovingArms,
                        $"Fresh heartbeat stopped during delayed status: {status.Reason}"
                    )
                else
                    Assert.Equal(HoldingArms, status.Phase)
                    Assert.True(status.Plan.IsNone, "Fresh input must not resume an expired plan")

                Assert.True(responsive, "UI snapshot read waited for arm-command/status processing")
            finally
                release.Set()
                runtime.DisconnectAsync().GetAwaiter().GetResult()
        }

module ArmTimeoutTests =
    [<Theory>]
    [<InlineData(1.0, false, false)>]
    [<InlineData(4.0, true, false)>]
    [<InlineData(1.0, true, true)>]
    let ``stationary reply tolerates startup delay but timeout closes without reconnect``
        (delay: float)
        timedOut
        (moving: bool)
        =
        task {
            let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../.."))
            let info = ProcessStartInfo(Path.Combine(root, ".venv/Scripts/python.exe"))
            info.UseShellExecute <- false
            info.CreateNoWindow <- true
            info.RedirectStandardOutput <- true
            info.RedirectStandardError <- true
            info.ArgumentList.Add "-c"

            info.ArgumentList.Add
                """
import asyncio,json,os,base64,time
from websockets.asyncio.server import serve
template=json.loads(base64.b64decode(os.environ['AXOL_TEST_HELLO']))
async def peer(socket):
    if socket.request.path=='/authority':
        hello=json.loads(await socket.recv())
        common=dict(version=1,generation=template['status']['generation'])
        await socket.send(json.dumps(dict(common,kind='authority_hello',budget_ms=500,server_time=time.monotonic())))
        async for raw in socket:
            request=json.loads(raw)
            await socket.send(json.dumps(dict(common,kind='authority_ack',sequence=request['sequence'],server_time=time.monotonic())))
        return
    await socket.recv()
    await socket.send(json.dumps(template))
    first=True
    async for raw in socket:
        request=json.loads(raw)
        if first: await asyncio.sleep(float(os.environ['AXOL_TEST_DELAY'])); first=False
        reply=dict(template,kind='ack',sequence=request['sequence'])
        await socket.send(json.dumps(reply))
async def main():
    async with serve(peer,'127.0.0.1',0) as server:
        print(server.sockets[0].getsockname()[1],flush=True)
        await asyncio.Future()
asyncio.run(main())
"""

            let hello = Encoding.UTF8.GetString(ArmFixtures.reply 0.)

            info.Environment["AXOL_TEST_HELLO"] <-
                Convert.ToBase64String(
                    Encoding.UTF8.GetBytes(
                        if moving then
                            hello.Replace("readonly", "moving")
                        else
                            hello
                    )
                )

            info.Environment["AXOL_TEST_DELAY"] <- delay.ToString(System.Globalization.CultureInfo.InvariantCulture)
            use server = Process.Start info |> Option.ofObj |> Option.get

            let port =
                server.StandardOutput.ReadLineAsync().WaitAsync(TimeSpan.FromSeconds 5.).GetAwaiter().GetResult()
                |> int

            let runtime = ArmRuntime()

            try
                runtime.Connect(
                    { Endpoint = Uri $"ws://127.0.0.1:{port}/arms"
                      TaskEndpoint = Uri $"ws://127.0.0.1:{port}/task-plan"
                      Token = "simulation" },
                    true
                )

                if timedOut then
                    let deadline = DateTime.UtcNow.AddSeconds 7.

                    while not (
                              match runtime.Snapshot with
                              | ArmsOffline reason -> reason.Contains "timed out"
                              | _ -> false
                          )
                          && DateTime.UtcNow < deadline do
                        do! Task.Delay 20

                    match runtime.Snapshot with
                    | ArmsOffline reason ->
                        Assert.Contains((if moving then "750 ms" else "3000 ms"), reason)
                        Assert.Contains("Arm", reason)
                    | other -> failwithf "Expected acknowledgement timeout: %A" other
                else
                    do! Task.Delay 1600
                    Assert.True(runtime.Snapshot.Telemetry.IsSome, sprintf "%A" runtime.Snapshot)
                    Assert.False(runtime.Snapshot.Telemetry.Value.Enabled)

                do! Task.Delay 100
            finally
                runtime.DisconnectAsync().GetAwaiter().GetResult()

                if not server.HasExited then
                    server.Kill true

                server.WaitForExit()
        }


    [<Theory>]
    [<InlineData("task_pulse", 1.1, true)>]
    [<InlineData("task_pulse", 3.3, false)>]
    [<InlineData("status", 1.1, true)>]
    [<InlineData("status", 3.3, false)>]
    [<InlineData("pulse", 1.1, false)>]
    [<InlineData("task_execute", 1.1, false)>]
    let ``task monitoring tolerates delayed replies without extending motion command budgets``
        (kind: string)
        (delay: float)
        succeeds
        =
        task {
            let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../.."))
            let info = ProcessStartInfo(Path.Combine(root, ".venv/Scripts/python.exe"))
            info.UseShellExecute <- false
            info.CreateNoWindow <- true
            info.RedirectStandardOutput <- true
            info.RedirectStandardError <- true
            info.ArgumentList.Add "-c"

            info.ArgumentList.Add
                """
import asyncio,json,os,base64,time
from websockets.asyncio.server import serve
template=json.loads(base64.b64decode(os.environ['AXOL_TEST_HELLO']))
authority_packets=0
async def peer(socket):
    global authority_packets
    if socket.request.path=='/authority':
        await socket.recv()
        common=dict(version=1,generation=template['status']['generation'])
        await socket.send(json.dumps(dict(common,kind='authority_hello',budget_ms=500,server_time=time.monotonic())))
        async for raw in socket:
            request=json.loads(raw)
            authority_packets+=int(request.get('can_move') is True and 'authority_id' in request)
            await socket.send(json.dumps(dict(common,kind='authority_ack',sequence=request['sequence'],server_time=time.monotonic())))
        return
    await socket.recv()
    await socket.send(json.dumps(template))
    async for raw in socket:
        request=json.loads(raw)
        if request['kind']=='start':template['status']['phase']='moving'
        if template['status']['phase']=='moving' and request['kind']==os.environ['AXOL_TEST_KIND']:
            before=authority_packets
            await asyncio.sleep(float(os.environ['AXOL_TEST_DELAY']))
            template['status']['reason']='Independent packets during reply wait: '+str(authority_packets-before)
        await socket.send(json.dumps(dict(template,kind='ack',sequence=request['sequence'])))
async def main():
    async with serve(peer,'127.0.0.1',0) as server:
        print(server.sockets[0].getsockname()[1],flush=True)
        await asyncio.Future()
asyncio.run(main())
"""

            info.Environment["AXOL_TEST_HELLO"] <- Convert.ToBase64String(ArmFixtures.reply 0.)
            info.Environment["AXOL_TEST_KIND"] <- kind
            info.Environment["AXOL_TEST_DELAY"] <- delay.ToString(System.Globalization.CultureInfo.InvariantCulture)
            use server = Process.Start info |> Option.ofObj |> Option.get
            let! portText = server.StandardOutput.ReadLineAsync().WaitAsync(TimeSpan.FromSeconds 5.)
            let port = int portText
            let replies = System.Collections.Concurrent.ConcurrentQueue<ArmAcknowledgement>()
            let runtime = ArmRuntime(acknowledged = replies.Enqueue)
            use inputLifetime = new CancellationTokenSource()

            let input =
                task {
                    try
                        while not inputLifetime.IsCancellationRequested do
                            runtime.CaptureAuthority
                                { CanMove = true
                                  CapturedAt = Stopwatch.GetTimestamp() }

                            do! Task.Delay(10, inputLifetime.Token)
                    with :? OperationCanceledException ->
                        ()
                }

            let waitFor predicate =
                task {
                    let watch = Stopwatch.StartNew()

                    while not (predicate ()) && watch.Elapsed.TotalSeconds < 7. do
                        do! Task.Delay 10

                    Assert.True(predicate (), sprintf "%A" runtime.Snapshot)
                }

            try
                runtime.Connect(
                    { Endpoint = Uri $"ws://127.0.0.1:{port}/arms"
                      TaskEndpoint = Uri $"ws://127.0.0.1:{port}/task-plan"
                      Token = "simulation" },
                    true
                )

                do! waitFor (fun () -> runtime.Snapshot.Telemetry.IsSome)
                let generation = runtime.Snapshot.Telemetry.Value.Generation
                runtime.Submit(StartArmPlan(Guid.NewGuid()))
                do! waitFor (fun () -> runtime.Snapshot.Telemetry |> Option.exists (fun s -> s.Phase = MovingArms))

                let command =
                    match kind with
                    | "status" -> ArmStatus
                    | "pulse" -> ArmPulse
                    | name -> TaskCommand(name, "{}")

                runtime.Submit command

                if succeeds then
                    do!
                        waitFor (fun () ->
                            replies.ToArray()
                            |> Array.exists (fun r -> r.Command = kind && r.RoundtripMilliseconds >= 1000.))

                    let delayed =
                        replies.ToArray()
                        |> Array.find (fun r -> r.Command = kind && r.RoundtripMilliseconds >= 1000.)

                    Assert.Equal(3000., delayed.BudgetMilliseconds)

                    do!
                        waitFor (fun () ->
                            runtime.Snapshot.Telemetry
                            |> Option.exists (fun s -> s.Reason.StartsWith("Independent packets")))

                    let status = runtime.Snapshot.Telemetry.Value
                    Assert.Equal(generation, status.Generation)

                    Assert.True(
                        int (status.Reason.Split(':').[1]) >= 10,
                        "Authority sender was blocked by the control reply"
                    )
                else
                    do!
                        waitFor (fun () ->
                            match runtime.Snapshot with
                            | ArmsOffline reason -> reason.Contains("timed out")
                            | _ -> false)

                    match runtime.Snapshot with
                    | ArmsOffline reason ->
                        Assert.Contains(
                            (if kind = "task_pulse" || kind = "status" then
                                 "3000 ms"
                             else
                                 "750 ms"),
                            reason
                        )
                    | other -> failwithf "Expected bounded timeout: %A" other

                    do! Task.Delay 150

                    Assert.True(
                        runtime.Snapshot.Telemetry.IsNone,
                        "A late reply must not reconnect or restore authority"
                    )
            finally
                inputLifetime.Cancel()
                input.GetAwaiter().GetResult()
                runtime.DisconnectAsync().GetAwaiter().GetResult()

                if not server.HasExited then
                    server.Kill true

                server.WaitForExit()
        }


module PlanningFocusTests =
    [<Theory>]
    [<InlineData("planning")>]
    [<InlineData("ready")>]
    [<InlineData("holding")>]
    let ``idle focus loss retains planning and previews but operator Stop still wins`` (phaseName: string) =
        task {
            let phase =
                match phaseName with
                | "planning" -> PlanningArms
                | "ready" -> ReadyArmPlan
                | _ -> HoldingArms

            let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../.."))
            let log = Path.GetTempFileName()

            let readLog () =
                use stream =
                    new FileStream(log, FileMode.Open, FileAccess.Read, FileShare.ReadWrite)

                use reader = new StreamReader(stream)
                reader.ReadToEnd().Replace("\r", "").Split('\n', StringSplitOptions.RemoveEmptyEntries)

            let info = ProcessStartInfo(Path.Combine(root, ".venv/Scripts/python.exe"))
            info.UseShellExecute <- false
            info.CreateNoWindow <- true
            info.RedirectStandardOutput <- true
            info.RedirectStandardError <- true
            info.ArgumentList.Add "-c"

            info.ArgumentList.Add
                """
import asyncio,json,os,base64,time
from websockets.asyncio.server import serve
template=json.loads(base64.b64decode(os.environ['AXOL_TEST_HELLO']))
template['status'].update(phase=os.environ['AXOL_TEST_PHASE'],enabled=True,mode_active=True)
async def peer(socket):
    if socket.request.path=='/authority':
        hello=json.loads(await socket.recv())
        common=dict(version=1,generation=template['status']['generation'])
        await socket.send(json.dumps(dict(common,kind='authority_hello',budget_ms=500,server_time=time.monotonic())))
        async for raw in socket:
            request=json.loads(raw)
            await socket.send(json.dumps(dict(common,kind='authority_ack',sequence=request['sequence'],server_time=time.monotonic())))
        return
    await socket.recv()
    await socket.send(json.dumps(template))
    async for raw in socket:
        request=json.loads(raw)
        with open(os.environ['AXOL_TEST_LOG'],'a') as log: log.write(request['kind']+'\n')
        if request['kind']=='stop': template['status'].update(phase='holding',epoch=2)
        await socket.send(json.dumps(dict(template,kind='ack',sequence=request['sequence'])))
async def main():
    async with serve(peer,'127.0.0.1',0) as server:
        print(server.sockets[0].getsockname()[1],flush=True)
        await asyncio.Future()
asyncio.run(main())
"""

            info.Environment["AXOL_TEST_HELLO"] <- Convert.ToBase64String(ArmFixtures.reply 0.)
            info.Environment["AXOL_TEST_LOG"] <- log
            info.Environment["AXOL_TEST_PHASE"] <- phaseName
            use server = Process.Start info |> Option.ofObj |> Option.get

            let port =
                server.StandardOutput.ReadLineAsync().WaitAsync(TimeSpan.FromSeconds 5.).GetAwaiter().GetResult()
                |> int

            let runtime = ArmRuntime()

            let waitFor phase =
                task {
                    let deadline = DateTime.UtcNow.AddSeconds 5.

                    while not (runtime.Snapshot.Telemetry |> Option.exists (fun t -> t.Phase = phase))
                          && DateTime.UtcNow < deadline do
                        do! Task.Delay 20

                    Assert.True(
                        runtime.Snapshot.Telemetry |> Option.exists (fun value -> value.Phase = phase),
                        sprintf "%A" runtime.Snapshot
                    )
                }

            try
                runtime.Connect(
                    { Endpoint = Uri $"ws://127.0.0.1:{port}/arms"
                      TaskEndpoint = Uri $"ws://127.0.0.1:{port}/task-plan"
                      Token = "simulation" },
                    true
                )

                do! waitFor phase
                runtime.SuspendMovement()
                do! Task.Delay 200
                do! waitFor phase
                Assert.DoesNotContain("stop", readLog ())

                runtime.CaptureAuthority
                    { CanMove = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                runtime.Submit(
                    TaskCommand(
                        "task_begin",
                        JsonSerializer.Serialize
                            {| run_id = Guid.NewGuid()
                               max_seconds = 5 |}
                    )
                )

                do! Task.Delay 400
                Assert.Contains("task_begin", readLog ())
                Assert.DoesNotContain("task_pulse", readLog ())
                runtime.Stop()
                runtime.SuspendMovement()
                let stopDeadline = DateTime.UtcNow.AddSeconds 5.

                while not (readLog () |> Array.contains "stop") && DateTime.UtcNow < stopDeadline do
                    do! Task.Delay 20

                Assert.Contains("stop", readLog ())
                do! waitFor HoldingArms
            finally
                runtime.DisconnectAsync().GetAwaiter().GetResult()

                if not server.HasExited then
                    server.Kill true

                server.WaitForExit()
                File.Delete log
        }

module PolicyProtocolTests =
    [<Fact>]
    let policyPreparationCarriesNoMovementAuthority () =
        let commands =
            [ InitializePolicy
              ObservePolicy """[{"slot":"overhead"}]"""
              ReviewPolicy(
                  System.Guid.NewGuid(),
                  "Move a cup",
                  List.replicate 16 0.,
                  List.replicate 32 (List.replicate 16 0.),
                  { Height = 0.7
                    Near = 1.2
                    Far = 1.8
                    Right = -0.5
                    Left = 0.5 }
              )
              ConfirmPolicyPreview(System.Guid.NewGuid(), String.replicate 64 "a") ]

        for command in commands do
            use document =
                JsonDocument.Parse(
                    ArmProtocol.encode (ArmFixtures.telemetry ()) 1L ArmAuthority.empty (PolicyCommand command)
                )

            Assert.False(fst (document.RootElement.TryGetProperty "can_move"))

    [<Fact>]
    let policyStartBindsDigestAndSceneButEmptyAuthorityCannotMove () =
        let id = System.Guid.NewGuid()

        use document =
            JsonDocument.Parse(
                ArmProtocol.encode
                    (ArmFixtures.telemetry ())
                    1L
                    ArmAuthority.empty
                    (PolicyCommand(ExecutePolicySegment(id, String.replicate 64 "a")))
            )

        let value = document.RootElement
        Assert.Equal("start", value.GetProperty("kind").GetString())
        Assert.Equal(string id, value.GetProperty("plan_id").GetString())
        Assert.Equal(String.replicate 64 "a", value.GetProperty("digest").GetString())
        Assert.True(value.GetProperty("scene_clear").GetBoolean())
        Assert.False(value.GetProperty("can_move").GetBoolean())


    [<Theory>]
    [<InlineData("lease_renewal")>]
    [<InlineData("authority_id")>]
    [<InlineData("authority_epoch")>]
    [<InlineData("authority_deadline")>]
    let ``task payload cannot override remote authority fields`` field =
        Assert.Throws<System.ArgumentException>(fun () ->
            ArmProtocol.encode
                (ArmFixtures.telemetry ())
                1L
                ArmAuthority.empty
                (TaskCommand("task_pulse", sprintf "{\"%s\":null}" field))
            |> ignore)
        |> ignore


module FingertipFloorProtocolTests =
    [<Fact>]
    let ``Manual operator plans preserve height without granting movement authority`` () =
        let token = Guid.NewGuid()

        let command =
            PlanOperatorAction
                { Action = AdjustJoint(LeftArm, Wrist3, 0.01)
                  Workspace = None
                  MinimumTipHeight = Some 0.51
                  Token = token
                  Planner = SdkPlanner
                  Checks = FullChecks }

        use document =
            JsonDocument.Parse(ArmProtocol.encode (ArmFixtures.telemetry ()) 1L ArmAuthority.empty command)

        let wire = document.RootElement
        Assert.Equal(0.51, wire.GetProperty("minimum_tip_height").GetDouble())
        Assert.Equal(Axol.Motion.SurfacePolicy.Version, wire.GetProperty("tip_height_version").GetInt32())
        Assert.Equal("model_led", wire.GetProperty("table_mode").GetString())
        Assert.Equal(string token, wire.GetProperty("operator_token").GetString())
        Assert.False(fst (wire.TryGetProperty "can_move"))

module PoseHeartbeatTests =
    open Axol.LiveKit

    [<Theory>]
    [<InlineData("tmows")>]
    [<InlineData("lkws")>]
    let ``native heartbeat covers UI stalls only for the accepted pose`` scheme =
        task {
            let generation = Guid.NewGuid()
            let messages = Event<Guid * StreamMessage>()
            let failures = Event<string>()
            let packets = Collections.Concurrent.ConcurrentQueue<int64 * JsonElement>()

            let now () =
                float (Stopwatch.GetTimestamp()) / float Stopwatch.Frequency

            let send path stream _ message lossy (_: CancellationToken) =
                Assert.Equal("/authority", path)

                let reply data =
                    messages.Trigger(stream, StreamData(JsonSerializer.SerializeToUtf8Bytes data, false))

                match message with
                | StreamData(bytes, false) ->
                    use doc = JsonDocument.Parse(ReadOnlyMemory<byte>(bytes))
                    let root = doc.RootElement

                    if root.GetProperty("kind").GetString() = "authority_hello" then
                        Assert.False(lossy)

                        reply
                            {| kind = "authority_hello"
                               version = 1
                               generation = generation
                               budget_ms = 500
                               server_time = now () |}
                    else
                        Assert.False(lossy)
                        packets.Enqueue(Stopwatch.GetTimestamp(), root.Clone())

                        reply
                            {| kind = "authority_ack"
                               version = 1
                               generation = generation
                               outcome =
                                match root.TryGetProperty "can_move" with
                                | true, v when v.GetBoolean() -> "renewed"
                                | true, _ -> "revoked"
                                | _ -> "clock"
                               sequence = root.GetProperty("sequence").GetInt64()
                               server_time = now () |}
                | _ -> ()

                Task.CompletedTask

            let link =
                { Messages = messages.Publish
                  Failed = failures.Publish
                  StartAsync = fun _ -> Task.CompletedTask
                  StopAsync = fun () -> Task.CompletedTask
                  Send = send }

            let binding =
                { Session = Guid.NewGuid()
                  RobotIdentity = "robot"
                  DesktopIdentity = "desktop"
                  Server = Uri "http://localhost"
                  RoomPrefix = "offline" }

            let session =
                RealtimeSession(binding, Map.ofList [ Control, link ], None, 0, scheme = scheme)

            do! session.StartAsync(CancellationToken.None)

            let access =
                { Endpoint = session.Endpoint "/arms"
                  TaskEndpoint = session.Endpoint "/task-plan"
                  Token = "test" }

            let remote = ArmRemoteAuthority(access)

            let input () =
                { CanMove = true
                  CapturedAt = Stopwatch.GetTimestamp() }

            let beginGrant request =
                let current = input ()
                remote.Capture current

                remote.TryBegin(1L, current, ?poseRequest = request)
                |> Result.defaultWith failwith

            let waitPacket id predicate =
                task {
                    let limit = Stopwatch.StartNew()
                    let mutable result = None

                    while result.IsNone && limit.Elapsed < TimeSpan.FromSeconds 3. do
                        match packets.TryDequeue() with
                        | true, (at, p) when
                            (p.TryGetProperty "authority_id" |> fst)
                            && p.GetProperty("authority_id").GetGuid() = id
                            && predicate at p
                            ->
                            result <- Some p
                        | true, _ -> ()
                        | _ -> do! Task.Delay 5

                    return result |> Option.defaultWith (fun () -> failwith "Expected authority packet")
                }

            try
                do! remote.StartAsync(generation, CancellationToken.None)
                let request = Guid.NewGuid()
                let pose = beginGrant (Some request)
                let start = Stopwatch.GetTimestamp()
                do! Task.Delay 2100 // No UI capture for over four negotiated timeout windows.

                let standalone =
                    packets.ToArray()
                    |> Array.filter (fun (_, p) -> p.TryGetProperty("authority_id") |> fst)

                Assert.InRange(standalone.Length, 2, 30)

                let! fresh =
                    waitPacket pose.Id (fun at p ->
                        Stopwatch.GetElapsedTime(start, at).TotalSeconds >= 2.
                        && p.GetProperty("can_move").GetBoolean())

                Assert.True(fresh.GetProperty("authority_deadline").GetDouble() > now ())
                let plan = Guid.NewGuid()

                let receipt =
                    JsonSerializer.Serialize
                        {| kind = "task_operator"
                           stage = "pose_preview"
                           request_id = request
                           execute = true
                           preview = {| id = plan |} |}

                let status =
                    { ArmFixtures.telemetry () with
                        Generation = generation
                        Phase = PlanningArms
                        Enabled = true }

                let obs raw =
                    { Kind = "ack"
                      Sequence = 1L
                      Accepted = true
                      Error = None
                      Status = status
                      Policy = Some raw
                      ControlClock = None
                      RenewedControl = false
                      RemoteAuthorityVersion = None }

                remote.Observe(obs receipt)
                Assert.True(remote.HasPoseGrant(generation, 1L))

                let preview =
                    { Id = plan
                      Epoch = 1L
                      ModelId = status.ModelId
                      Planner = AppFSharpPlanner
                      Start = status.Measured
                      Target = status.Measured
                      Duration = TimeSpan.FromSeconds 5.
                      TipStart = []
                      ElapsedSeconds = None
                      TipTarget = [] }

                let moving =
                    { (obs receipt) with
                        Policy = None
                        Status =
                            { status with
                                Phase = MovingArms
                                Plan = Some preview } }

                let feedback =
                    { moving with
                        ControlClock = Some(now ())
                        RenewedControl = true }

                remote.ControlFeedback(feedback, None)
                let renewal = remote.ControlRenewal()
                Assert.True(renewal.IsSome)
                remote.ControlFeedback(feedback, renewal)
                let confirmedAt = Stopwatch.GetTimestamp()
                Assert.True(remote.ControlRenewal().IsNone)
                // Healthy status replies used to suppress the independent sender indefinitely.
                for _ in 1..10 do
                    do! Task.Delay 80
                    let candidate = remote.ControlRenewal()

                    remote.ControlFeedback(
                        { feedback with
                            ControlClock = Some(now ()) },
                        candidate
                    )

                let independent =
                    packets.ToArray()
                    |> Array.filter (fun (at, packet) ->
                        at > confirmedAt
                        && (packet.TryGetProperty("authority_id") |> fst)
                        && packet.GetProperty("authority_id").GetGuid() = pose.Id
                        && packet.GetProperty("can_move").GetBoolean())

                Assert.True(independent.Length >= 2, "Dedicated renewals stopped during status traffic")
                remote.Observe moving
                Assert.True(remote.HasPoseGrant(generation, 1L))


                remote.Observe(
                    obs (
                        JsonSerializer.Serialize
                            {| kind = "task_operator"
                               stage = "pose_complete"
                               plan_id = plan |}
                    )
                )

                let denied _ (p: JsonElement) =
                    not (p.GetProperty("can_move").GetBoolean())

                let! _ = waitPacket pose.Id denied
                let changed = beginGrant (Some(Guid.NewGuid()))
                remote.Observe moving
                let! _ = waitPacket changed.Id denied
                let returned = beginGrant (Some(Guid.NewGuid()))
                remote.Observe { moving with Status = status }

                remote.Observe
                    { moving with
                        Status = { status with Phase = HoldingArms } }

                let! _ = waitPacket returned.Id denied
                let manual = beginGrant None
                let! _ = waitPacket manual.Id denied
                let another = beginGrant (Some(Guid.NewGuid()))
                remote.Revoke()
                let! _ = waitPacket another.Id denied
                Assert.False(remote.HasPoseGrant(generation, 1L))

                let lost =
                    TaskCompletionSource<string>(TaskCreationOptions.RunContinuationsAsynchronously)

                use sub = remote.Failed.Subscribe(fun reason -> lost.TrySetResult(reason) |> ignore)
                let _ = beginGrant (Some(Guid.NewGuid()))
                failures.Trigger("offline link disconnected")
                let! reason = lost.Task.WaitAsync(TimeSpan.FromSeconds 3.)
                Assert.Contains("channel ended", reason)
                Assert.False(remote.HasPoseGrant(generation, 1L))
            finally
                remote.StopAsync().GetAwaiter().GetResult()
                session.StopAsync().GetAwaiter().GetResult()
        }
