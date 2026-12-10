namespace Axol.Client.Tests

open System
open System.IO
open System.Net
open System.Net.Http
open System.Runtime.InteropServices
open System.Text.Json
open System.Threading
open System.Threading.Tasks
open Axol.Client
open SkiaSharp
open Xunit

module DesktopTaskBudgetTests =
    [<Fact>]
    let ``Desktop transfer allowance remains bounded and supports older adapters`` () =
        use legacy = JsonDocument.Parse "{}"
        Assert.Equal(12., TaskPlanningBudget.seconds legacy.RootElement)

        for value in [ 0.25; 12.; 20. ] do
            let response =
                JsonSerializer.SerializeToElement {| planning_budget_seconds = value |}

            Assert.Equal(value, TaskPlanningBudget.seconds response)

        for value in [ 0.; -1.; 20.001 ] do
            let response =
                JsonSerializer.SerializeToElement {| planning_budget_seconds = value |}

            Assert.Throws<InvalidOperationException>(fun () -> TaskPlanningBudget.seconds response |> ignore)
            |> ignore

    [<Fact>]
    let ``Inference consumes an already offered planning allowance`` () =
        let offer = JsonSerializer.SerializeToElement {| planning_budget_seconds = 5. |}
        Assert.Equal(5., TaskPlanningBudget.remaining offer 0.)
        Assert.Equal(3.5, TaskPlanningBudget.remaining offer 1.5)

        for age in [ 5.; 5.5 ] do
            Assert.Throws<InvalidOperationException>(fun () -> TaskPlanningBudget.remaining offer age |> ignore)
            |> ignore

module PolicyFixtures =
    let png width height (pixel: int -> int -> int -> byte) =
        use bitmap =
            new SKBitmap(SKImageInfo(width, height, SKColorType.Rgba8888, SKAlphaType.Opaque))

        let bytes =
            Array.init (width * height * 4) (fun index ->
                if index % 4 = 3 then
                    255uy
                else
                    pixel ((index / 4) % width) (index / 4 / width) (index % 4))

        Marshal.Copy(bytes, 0, bitmap.GetPixels(), bytes.Length)
        use image = SKImage.FromBitmap bitmap
        use encoded = image.Encode(SKEncodedImageFormat.Png, 100)
        encoded.ToArray()

    let views case =
        PolicyImages.viewNames
        |> List.mapi (fun camera name ->
            let bytes =
                png 960 600 (fun x y c ->
                    let x = x + (camera % 2) * 960
                    let y = y + (camera / 2) * 600

                    match case with
                    | 0 -> byte ((x * (3 + c) + y * (7 - c) + (x / 960 + 2 * (y / 600)) * 53 + 17 * c) % 256)
                    | 1 -> byte (((x / 2 + y / 3 + c * 11) % 2) * 255)
                    | _ -> byte (((uint32 ((y * 1920 + x) * 3 + c) * 1664525u + 1013904223u) >>> 24)))

            name, Convert.ToBase64String bytes)
        |> Map.ofList

    let rgb bytes =
        use bitmap = SKBitmap.Decode(bytes: byte array)
        let colors = bitmap.Pixels
        colors |> Array.collect (fun color -> [| color.Red; color.Green; color.Blue |])

    type Handler(reply: HttpRequestMessage -> CancellationToken -> Task<HttpResponseMessage>) =
        inherit HttpMessageHandler()
        override _.SendAsync(request, token) = reply request token

    let response status value =
        new HttpResponseMessage(status, Content = new StringContent(value))

    let models = """{"data":[{"id":"axol-local-v1-iter_000001000"}]}"""

    let job state values =
        JsonSerializer.Serialize
            {| id = "video_fixture"
               model = PolicyEndpoint.servedModel
               status = state
               action = values |}

    let state = [ 0..15 ] |> List.map (fun i -> float i / 100.)

    let values =
        [ 0..31 ]
        |> List.map (fun row -> [ 0..15 ] |> List.map (fun channel -> float (row * 16 + channel) / 100.))

    let prepared: PolicyImages.Prepared =
        { Png = ReadOnlyMemory(png 320 192 (fun _ _ _ -> 19uy))
          Prompt = "fixture" }

module PolicyTests =
    [<Theory>]
    [<InlineData(0)>]
    [<InlineData(1)>]
    [<InlineData(2)>]
    let ``native preprocessing matches pinned PyTorch within one RGB level`` case =
        let actual =
            PolicyImages.prepare "Test native camera order." (PolicyFixtures.views case) CancellationToken.None

        let expected =
            File.ReadAllBytes(Path.Combine(__SOURCE_DIRECTORY__, "Assets/PolicyImages", $"case-{case}.png"))

        let expectedRgb = PolicyFixtures.rgb expected
        let actualRgb = PolicyFixtures.rgb (actual.Png.ToArray())
        // Scalar .NET and SIMD PyTorch float accumulation can round opposite
        // ways at half-byte boundaries; require a strict one-level RGB bound.
        let errors = Array.map2 (fun a b -> abs (int a - int b)) expectedRgb actualRgb
        Assert.InRange(Array.max errors, 0, 1)

        if case <> 1 then
            Assert.InRange(errors |> Array.filter ((<>) 0) |> Array.length, 0, 10)

        use provenance =
            JsonDocument.Parse(
                File.ReadAllText(Path.Combine(__SOURCE_DIRECTORY__, "Assets/PolicyImages/provenance.json"))
            )

        Assert.Equal(
            File.ReadAllText(Path.Combine(__SOURCE_DIRECTORY__, "Assets/PolicyImages/prompt.txt")),
            actual.Prompt
        )

        use prompt = JsonDocument.Parse actual.Prompt
        Assert.True(JsonElement.DeepEquals(provenance.RootElement.GetProperty("prompt"), prompt.RootElement))

    [<Fact>]
    let ``preprocessing rejects missing wrong-sized and cancelled inputs`` () =
        Assert.Throws<ArgumentException>(fun () ->
            PolicyImages.prepare "task" Map.empty CancellationToken.None |> ignore)
        |> ignore

        let views =
            PolicyImages.viewNames
            |> List.map (fun name -> name, Convert.ToBase64String(PolicyFixtures.png 32 32 (fun _ _ _ -> 0uy)))
            |> Map.ofList

        Assert.Throws<ArgumentException>(fun () -> PolicyImages.prepare "task" views CancellationToken.None |> ignore)
        |> ignore

        use cancelled = new CancellationTokenSource()
        cancelled.Cancel()

        Assert.Throws<OperationCanceledException>(fun () -> PolicyImages.prepare "task" views cancelled.Token |> ignore)
        |> ignore

    [<Fact>]
    let ``direct client submits native state prompt and image and polls its bound job`` () =
        task {
            let mutable posts = 0
            let mutable polls = 0

            use handler =
                new PolicyFixtures.Handler(fun request _ ->
                    task {
                        match
                            request.Method.Method, (request.RequestUri |> Option.ofObj |> Option.get).AbsolutePath
                        with
                        | "GET", "/v1/models" -> return PolicyFixtures.response HttpStatusCode.OK PolicyFixtures.models
                        | "POST", "/v1/videos" ->
                            posts <- posts + 1

                            let form =
                                (request.Content |> Option.ofObj |> Option.get) :?> MultipartFormDataContent

                            let! parts =
                                form
                                |> Seq.map (fun part ->
                                    task {
                                        let! raw = part.ReadAsStringAsync()

                                        return
                                            ((part.Headers.ContentDisposition |> Option.ofObj |> Option.get).Name
                                             |> Option.ofObj
                                             |> Option.get)
                                                .Trim('"'),
                                            raw
                                    })
                                |> Task.WhenAll

                            let fields = Map.ofArray parts
                            Assert.Equal(PolicyEndpoint.servedModel, fields["model"])
                            Assert.Equal("fixture", fields["prompt"])
                            Assert.Equal("33", fields["num_frames"])
                            use extra = JsonDocument.Parse fields["extra_params"]
                            Assert.Equal(16, extra.RootElement.GetProperty("num_inference_steps").GetInt32())
                            Assert.Equal(33, extra.RootElement.GetProperty("domain_id").GetInt32())

                            Assert.Equal<float list>(
                                PolicyFixtures.state,
                                extra.RootElement.GetProperty("axol_state").EnumerateArray()
                                |> Seq.map _.GetDouble()
                                |> Seq.toList
                            )

                            return PolicyFixtures.response HttpStatusCode.OK (PolicyFixtures.job "queued" [])
                        | "GET", "/v1/videos/video_fixture" ->
                            polls <- polls + 1

                            return
                                PolicyFixtures.response
                                    HttpStatusCode.OK
                                    (PolicyFixtures.job "completed" PolicyFixtures.values)
                        | _ -> return failwith "Unexpected endpoint"
                    })

            use http = new HttpClient(handler)

            let! actions =
                PolicyVllm.predictWithSettings
                    { BackendSettings.defaults with
                        MotionModelId = PolicyEndpoint.servedModel }
                    http
                    "http://127.0.0.1:8009"
                    PolicyFixtures.state
                    PolicyFixtures.prepared
                    CancellationToken.None

            Assert.Equal<float list list>(PolicyFixtures.values, actions)
            Assert.Equal(1, posts)
            Assert.Equal(1, polls)
        }

    [<Theory>]
    [<InlineData("shape")>]
    [<InlineData("identity")>]
    [<InlineData("failed")>]
    [<InlineData("oversized")>]
    let ``invalid outputs and changed job identities are rejected`` failure =
        task {
            use handler =
                new PolicyFixtures.Handler(fun request _ ->
                    task {
                        if (request.RequestUri |> Option.ofObj |> Option.get).AbsolutePath = "/v1/models" then
                            return PolicyFixtures.response HttpStatusCode.OK PolicyFixtures.models
                        else
                            let raw =
                                match failure with
                                | "shape" -> PolicyFixtures.job "completed" [ [ 0. ] ]
                                | "identity" ->
                                    (PolicyFixtures.job "completed" PolicyFixtures.values)
                                        .Replace("video_fixture", "another_job")
                                        .Replace(PolicyEndpoint.servedModel, "other-model")
                                | "oversized" -> String.replicate 262145 "x"
                                | _ -> PolicyFixtures.job "failed" []

                            return PolicyFixtures.response HttpStatusCode.OK raw
                    })

            use http = new HttpClient(handler)

            let! failed =
                task {
                    try
                        let! _ =
                            PolicyVllm.predictWithSettings
                                { BackendSettings.defaults with
                                    MotionModelId = PolicyEndpoint.servedModel }
                                http
                                "http://127.0.0.1:8009"
                                PolicyFixtures.state
                                PolicyFixtures.prepared
                                CancellationToken.None

                        return false
                    with _ ->
                        return true
                }

            Assert.True failed
        }

    [<Fact>]
    let ``probe rejects generic model and cancellation interrupts polling`` () =
        task {
            use wrong =
                new PolicyFixtures.Handler(fun request _ ->
                    Task.FromResult(
                        PolicyFixtures.response
                            HttpStatusCode.OK
                            (if (request.RequestUri |> Option.ofObj |> Option.get).AbsolutePath = "/health" then
                                 ""
                             else
                                 """{"data":[{"id":"nvidia/Cosmos3-Edge"}]}""")
                    ))

            use wrongHttp = new HttpClient(wrong)
            let! rejected = PolicyVllm.probeWithClient wrongHttp "http://127.0.0.1:8000" CancellationToken.None
            Assert.True(Result.isError rejected)

            use handler =
                new PolicyFixtures.Handler(fun request _ ->
                    Task.FromResult(
                        PolicyFixtures.response
                            HttpStatusCode.OK
                            (if (request.RequestUri |> Option.ofObj |> Option.get).AbsolutePath = "/v1/models" then
                                 PolicyFixtures.models
                             else
                                 PolicyFixtures.job "queued" [])
                    ))

            use http = new HttpClient(handler)
            use budget = new CancellationTokenSource(150)

            let! cancelled =
                task {
                    try
                        let! _ =
                            PolicyVllm.predictWithSettings
                                { BackendSettings.defaults with
                                    MotionModelId = PolicyEndpoint.servedModel }
                                http
                                "http://127.0.0.1:8009"
                                PolicyFixtures.state
                                PolicyFixtures.prepared
                                budget.Token

                        return false
                    with :? OperationCanceledException ->
                        return true
                }

            Assert.True cancelled
        }

    [<Fact>]
    let ``retired gateway endpoint migration preserves custom services`` () =
        Assert.Equal("http://127.0.0.1:8009", PolicyEndpoint.migrate "http://127.0.0.1:8011")
        Assert.Equal("http://localhost:8009", PolicyEndpoint.migrate "http://localhost:8011/")
        Assert.Equal("http://localhost:9123", PolicyEndpoint.migrate "http://localhost:9123")
        Assert.Equal("http://localhost:8011/custom", PolicyEndpoint.migrate "http://localhost:8011/custom")

    [<Fact>]
    let ``decoded BGRA mosaic preserves native view order and RGB preprocessing`` () =
        let views = PolicyFixtures.views 0
        let pixels = Array.zeroCreate<byte> (1920 * 1200 * 4)

        for index, name in PolicyImages.viewNames |> List.indexed do
            use image = SKBitmap.Decode(Convert.FromBase64String views[name])

            for row in 0..599 do
                for column in 0..959 do
                    let color = image.GetPixel(column, row)
                    let offset = (((index / 2) * 600 + row) * 1920 + (index % 2) * 960 + column) * 4
                    pixels[offset] <- color.Blue
                    pixels[offset + 1] <- color.Green
                    pixels[offset + 2] <- color.Red
                    pixels[offset + 3] <- 255uy

        let original = PolicyImages.prepare "fixture" views CancellationToken.None
        let decoded = PolicyImages.prepareBgra "fixture" pixels CancellationToken.None
        Assert.Equal<byte>(original.Png.ToArray(), decoded.Png.ToArray())
        Assert.Equal(original.Prompt, decoded.Prompt)


module VersionedPolicyTests =
    open Axol.Motion

    let contract () =
        let geometry = "9451ddfb18721f2027b77430fcbc8935d4928d989e2faba21741cf7fed792664"

        let stats =
            {| mean = List.replicate 20 0.
               scale = List.replicate 20 1. |}

        JsonSerializer.SerializeToElement
            {| version = 1
               model = "axol-cartesian-v1-175117af4038-iter-1000"
               execution = "preview_only"
               contract =
                {| contract_id = "175117af4038" + String.replicate 52 "a"
                   representation = "axol_cartesian_tools_v1"
                   raw_action_dim = 20
                   action_chunk_size = 32
                   fps = 15.
                   domain_id = 33
                   tool_frames = [ "left_gripper"; "right_gripper" ]
                   root_frame = "root"
                   gripper = "0_closed_1_open"
                   position_unit = "metre"
                   image_preprocessing = "native_mosaic_bicubic_307x192_reflect_320x192_v1"
                   action_start_offset_seconds = 0.
                   action_frame = "observation_tool_anchored"
                   state_frame = "robot_root_absolute"
                   rotation = "rot6d_columns"
                   geometry = {| model_id = geometry |}
                   normalization = {| state = stats; action = stats |} |} |}

    [<Fact>]
    let ``Cartesian preview contract and measured FK are bound to the robot geometry`` () =
        let contract = contract () |> PolicyContract.parse
        Assert.Equal(AnchoredToolActions, contract.Representation)
        let tools = PolicyContract.toolState contract.GeometryId (List.replicate 16 0.)
        Assert.Equal(20, tools.Length)

        Assert.Throws<InvalidOperationException>(fun () ->
            PolicyContract.toolState (String.replicate 64 "b") (List.replicate 16 0.)
            |> ignore)
        |> ignore

        let observed =
            JsonSerializer.SerializeToElement
                {| id = "capture"
                   seen = 3.
                   model_id = contract.GeometryId |}

        Assert.Equal(("capture", 3.), PolicyContract.binding contract observed)

        let sdk =
            JsonSerializer.SerializeToElement
                {| id = "capture"
                   seen = 3.
                   model_id = "9372aebf549b8b54e6bdc24646a9b972f0b09507fcde9be1dc86be4dd26e1a0a" |}

        Assert.Equal(("capture", 3.), PolicyContract.binding contract sdk)

        let unknown =
            JsonSerializer.SerializeToElement
                {| id = "capture"
                   seen = 3.
                   model_id = String.replicate 64 "b" |}

        Assert.Throws<InvalidOperationException>(fun () -> PolicyContract.binding contract unknown |> ignore)
        |> ignore

    [<Fact>]
    let ``another checkpoint with the same action contract cannot become the motion model`` () =
        task {
            let other = (contract ()).GetRawText().Replace("iter-1000", "iter-2000")

            use handler =
                new PolicyFixtures.Handler(fun request _ ->
                    let path = (request.RequestUri |> nonNull).AbsolutePath
                    Assert.Equal(HttpMethod.Get, request.Method)
                    let body = if path = "/v1/axol/contract" then other else "{}"
                    Task.FromResult(PolicyFixtures.response HttpStatusCode.OK body))

            use http = new HttpClient(handler)

            let! result =
                PolicyVllm.readinessFor
                    BackendSettings.defaults.MotionModelId
                    http
                    "http://127.0.0.1:8010"
                    CancellationToken.None

            match result with
            | ServiceUnavailable reason ->
                Assert.Contains("iter-2000", reason)
                Assert.Contains(BackendSettings.defaults.MotionModelId, reason)
            | _ -> failwith "Unexpected checkpoint accepted"
        }

    [<Fact>]
    let ``Healthy Blaze model is available exclusively for preview`` () =
        task {
            use handler =
                new PolicyFixtures.Handler(fun request _ ->
                    let status, body =
                        match (request.RequestUri |> nonNull).AbsolutePath with
                        | "/health" -> HttpStatusCode.OK, ""
                        | "/v1/axol/contract" -> HttpStatusCode.OK, (contract ()).GetRawText()
                        | "/v1/models" ->
                            HttpStatusCode.OK, """{"data":[{"id":"axol-cartesian-v1-175117af4038-iter-1000"}]}"""
                        | _ -> HttpStatusCode.BadRequest, """{"error":"unknown endpoint"}"""

                    Task.FromResult(PolicyFixtures.response status body))

            use http = new HttpClient(handler)
            let! result = PolicyVllm.probeWithClient http PolicyEndpoint.blazeUrl CancellationToken.None
            Assert.True(Result.isError result)

            match result with
            | Error reason -> Assert.Contains("Preview only", reason)
            | Ok() -> failwith "Preview-only model cannot authorize execution"

            let! readiness = PolicyVllm.readinessWithClient http PolicyEndpoint.blazeUrl CancellationToken.None

            match readiness with
            | ServicePreviewOnly reason -> Assert.Contains("Cartesian", reason)
            | other -> failwithf "Expected preview-only readiness, got %A" other
        }

    [<Theory>]
    [<InlineData("single_chunk_v1", false)>]
    [<InlineData("continuous_v1", true)>]
    let ``Execution contract negotiates its supported task modes`` execution continuous =
        task {
            let value = (contract ()).GetRawText().Replace("preview_only", execution)
            use doc = JsonDocument.Parse value

            Assert.Equal(
                (if continuous then ContinuousChunks else SingleChunk),
                (PolicyContract.parse doc.RootElement).Execution
            )

            use handler =
                new PolicyFixtures.Handler(fun request _ ->
                    Task.FromResult(
                        PolicyFixtures.response
                            HttpStatusCode.OK
                            (if
                                 (request.RequestUri |> Option.ofObj |> Option.get).AbsolutePath = "/v1/axol/contract"
                             then
                                 value
                             else
                                 """{"data":[{"id":"axol-cartesian-v1-175117af4038-iter-1000"}]}""")
                    ))

            use http = new HttpClient(handler)
            let! readiness = PolicyVllm.readinessWithClient http "http://127.0.0.1:8010" CancellationToken.None

            Assert.Equal(
                (if continuous then
                     ServiceCartesianContinuous
                 else
                     ServiceSingleChunk),
                readiness
            )
        }

    [<Fact>]
    let ``Original joint server remains executable without experimental contract endpoint`` () =
        task {
            use handler =
                new PolicyFixtures.Handler(fun request _ ->
                    Task.FromResult(
                        if (request.RequestUri |> Option.ofObj |> Option.get).AbsolutePath = "/v1/axol/contract" then
                            PolicyFixtures.response HttpStatusCode.NotFound "{}"
                        else
                            PolicyFixtures.response HttpStatusCode.OK PolicyFixtures.models
                    ))

            use http = new HttpClient(handler)

            let! result =
                PolicyVllm.readinessFor PolicyEndpoint.servedModel http "http://127.0.0.1:8009" CancellationToken.None

            Assert.Equal(ServiceReady, result)
        }

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``Cartesian preview and continuous inference retain twenty channels and fixed anchors`` execute =
        task {
            use document =
                JsonDocument.Parse(
                    (contract ())
                        .GetRawText()
                        .Replace("preview_only", if execute then "continuous_v1" else "preview_only")
                )

            let contract = document.RootElement.Clone()
            let parsed = PolicyContract.parse contract

            let observation =
                JsonSerializer.SerializeToElement
                    {| id = "capture"
                       seen = 3.
                       model_id = parsed.GeometryId
                       cartesian_preview_version = 1
                       desktop_plan_version = 1
                       cartesian_execution_version = 1
                       cartesian_continuity_version = 1
                       continuity_version = 1
                       execution_intent = "continuous" |}

            let mutable posts = 0

            use handler =
                new PolicyFixtures.Handler(fun request token ->
                    task {
                        let path = (request.RequestUri |> Option.ofObj |> Option.get).AbsolutePath

                        let reply =
                            match path with
                            | "/v1/axol/contract" -> contract.GetRawText()
                            | "/v1/models" -> JsonSerializer.Serialize {| data = [ {| id = parsed.ServedModel |} ] |}
                            | "/v1/videos" ->
                                posts <- posts + 1

                                JsonSerializer.Serialize
                                    {| id = "preview"
                                       model = parsed.ServedModel
                                       status = "completed"
                                       action =
                                        {| shape = [ 1; 32; 20 ]
                                           data = List.replicate 32 (List.replicate 20 0.1) |} |}
                            | _ -> failwith path

                        if path = "/v1/videos" then
                            let! body = (request.Content |> Option.ofObj |> Option.get).ReadAsStringAsync token
                            Assert.Contains("axol_contract_id", body)
                            Assert.Contains("axol_capture_time_s", body)
                            Assert.Contains("relative to each observed tool frame", body)

                        return PolicyFixtures.response HttpStatusCode.OK reply
                    })

            use http = new HttpClient(handler)

            let prepared =
                { PolicyFixtures.prepared with
                    Prompt = "Actions: left seven absolute joints and gripper, then right seven joints and gripper." }

            let! result =
                (if execute then
                     PolicyVllm.predictTask
                 else
                     PolicyVllm.predictPreview)
                    http
                    "http://127.0.0.1:8010"
                    observation
                    (List.replicate 16 0.)
                    prepared
                    CancellationToken.None

            Assert.Equal(1, posts)
            Assert.Equal(20, result.InputState.Length)
            Assert.Equal(32, result.Actions.Length)
            Assert.True(result.Cartesian.IsSome)
            Assert.Equal("capture", result.Cartesian.Value.GetProperty("observation_id").GetString())
        }

    [<Fact>]
    let ``RTC serializes committed native samples relative to the new exposure and rejects another parent`` () =
        let policy =
            { PolicyContract.parse (contract ()) with
                Execution = ContinuousChunks
                SupportsCartesianRtc = true }

        let zero = List.replicate 16 0.
        let anchor = PolicyContract.toolState policy.GeometryId zero
        let moved = zero |> List.mapi (fun i x -> if i = 2 then 0.12 else x)
        let samples = [ zero; moved; moved ]

        let observed parent =
            JsonSerializer.SerializeToElement
                {| id = "o"
                   seen = 3.
                   model_id = policy.GeometryId
                   run_id = "run"
                   generation = "g"
                   parent_plan_id = parent
                   committed_reference =
                    {| observation_id = "o"
                       run_id = "run"
                       generation = "g"
                       parent_plan_id = "accepted"
                       capture_time_s = 3.
                       start_at = 3.1
                       committed_steps = 2
                       samples = samples |} |}

        let legacy =
            { policy with
                SupportsCartesianRtc = false }

        Assert.True((PolicyContract.successorReference legacy (observed "accepted") anchor).IsNone)

        let wire =
            PolicyContract.successorReference policy (observed "accepted") anchor
            |> Option.get

        use doc = JsonDocument.Parse((nonNull wire).ToJsonString())

        let rows =
            doc.RootElement.GetProperty("reference").EnumerateArray()
            |> Seq.map (MotionJson.numbers 20)
            |> Seq.toArray

        Assert.Equal(3, rows.Length)
        Assert.True(rows[0][..2] |> List.forall (fun x -> abs x < 1e-10))

        let decode xs =
            CartesianActions.decode xs |> Result.defaultWith invalidOp

        let restored =
            CartesianActions.absolute (decode anchor) (decode rows[1])
            |> CartesianActions.encode

        Assert.True(
            List.map2 (fun x y -> abs (x - y)) restored (PolicyContract.toolState policy.GeometryId moved)
            |> List.max < 1e-9
        )

        Assert.Throws<InvalidOperationException>(fun () ->
            PolicyContract.successorReference policy (observed "stopped") anchor |> ignore)
        |> ignore

module PredictionDiagnosticsTests =
    [<Fact>]
    let ``Cartesian replay preserves measured inputs and excludes authority fields`` () =
        let folder =
            System.IO.Path.Combine(
                System.IO.Path.GetTempPath(),
                "Axol.CartesianReplay",
                System.Guid.NewGuid().ToString("N")
            )

        try
            let state = List.replicate 16 0.123456789123456
            let actions = List.replicate 32 (List.replicate 20 0.987654321987654)

            let binding =
                System.Text.Json.JsonSerializer.SerializeToElement
                    {| version = 1
                       contract_id = "175117af4038" + String.replicate 52 "a"
                       geometry_id = String.replicate 64 "b"
                       representation = "axol_cartesian_tools_v1"
                       observation_id = "capture-123"
                       capture_time_s = 456.
                       anchor = List.replicate 20 0.25
                       actions = actions
                       operator_token = "must-not-be-recorded" |}

            for _ in 1..12 do
                Axol.Client.PredictionDiagnostics.saveCartesian folder state binding

            let files = System.IO.Directory.GetFiles(folder, "cartesian-*.json")
            Assert.Equal(8, files.Length)

            for file in files do
                let text = System.IO.File.ReadAllText file
                Assert.DoesNotContain("operator_token", text)
                Assert.DoesNotContain("must-not-be-recorded", text)
                use doc = System.Text.Json.JsonDocument.Parse text
                let savedState = doc.RootElement.GetProperty "state"
                let savedActions = doc.RootElement.GetProperty("cartesian").GetProperty "actions"
                let savedRow = savedActions[0]
                Assert.Equal(state.Head, savedState[0].GetDouble())
                Assert.Equal(actions.Head.Head, savedRow[0].GetDouble())
                Assert.True(System.IO.FileInfo(file).Length <= 65536L)
        finally
            if System.IO.Directory.Exists folder then
                System.IO.Directory.Delete(folder, true)

    [<Fact>]
    let ``Numeric replay records rotate without losing exact values`` () =
        let folder =
            System.IO.Path.Combine(
                System.IO.Path.GetTempPath(),
                "Axol.Predictions",
                System.Guid.NewGuid().ToString("N")
            )

        try
            for i in 1..12 do
                let state = List.replicate 16 (float i / 13.)
                Axol.Client.PredictionDiagnostics.save folder state (List.replicate 32 state)

            let files = System.IO.Directory.GetFiles(folder, "prediction-*.json")
            Assert.Equal(8, files.Length)
            Assert.Empty(System.IO.Directory.GetFiles(folder, "*.tmp"))

            let values =
                files
                |> Array.map (fun path ->
                    use doc = System.Text.Json.JsonDocument.Parse(System.IO.File.ReadAllBytes path)
                    Assert.Equal(32, doc.RootElement.GetProperty("actions").GetArrayLength())
                    Assert.True(System.IO.FileInfo(path).Length <= 65536L)
                    let state = doc.RootElement.GetProperty("state")
                    state[0].GetDouble())

            Assert.Contains(12. / 13., values)
            Assert.DoesNotContain(1. / 13., values)

            Assert.Throws<System.ArgumentException>(fun () -> Axol.Client.PredictionDiagnostics.save folder [] [])
            |> ignore
        finally
            if System.IO.Directory.Exists folder then
                System.IO.Directory.Delete(folder, true)

module RustPolicySettingsTests =
    [<Fact>]
    let ``desktop sends controller sampling settings through the Rust worker`` () =
        task {
            use reservation = new System.Net.Sockets.TcpListener(IPAddress.Loopback, 0)
            reservation.Start()
            let port = (reservation.LocalEndpoint :?> IPEndPoint).Port
            reservation.Stop()
            let endpoint = $"http://127.0.0.1:{port}"
            use server = new HttpListener()
            server.Prefixes.Add(endpoint + "/")
            server.Start()
            use budget = new CancellationTokenSource(TimeSpan.FromSeconds 15.)

            let settings =
                { BackendSettings.defaults with
                    MotionModelId = PolicyEndpoint.servedModel
                    InferenceSteps = 9
                    Seed = 79
                    FlowShift = 3.5
                    GuidanceScale = 1.25
                    PollIntervalMs = 7 }

            let serve =
                task {
                    for _ in 1..3 do
                        let! context = server.GetContextAsync().WaitAsync(budget.Token)
                        let response = context.Response

                        let! json =
                            task {
                                match context.Request.RawUrl with
                                | "/v1/axol/contract" ->
                                    response.StatusCode <- 404
                                    return "{}"
                                | "/v1/models" ->
                                    return
                                        JsonSerializer.Serialize {| data = [ {| id = PolicyEndpoint.servedModel |} ] |}
                                | "/v1/videos" ->
                                    use reader = new StreamReader(context.Request.InputStream)
                                    let! body = reader.ReadToEndAsync(budget.Token)

                                    for field in
                                        [ "\"num_inference_steps\":9"
                                          "\"guidance_scale\":1.25"
                                          "\"flow_shift\":3.5"
                                          "\"seed\":79" ] do
                                        Assert.Contains(field, body)

                                    return
                                        JsonSerializer.Serialize
                                            {| id = "sample"
                                               model = PolicyEndpoint.servedModel
                                               status = "completed"
                                               action = PolicyFixtures.values |}
                                | path -> return failwithf "Unexpected model route %s" path
                            }

                        let bytes = System.Text.Encoding.UTF8.GetBytes json
                        response.ContentLength64 <- int64 bytes.Length
                        do! response.OutputStream.WriteAsync(bytes, budget.Token)
                        response.Close()
                }

            use http = new HttpClient()
            use observation = JsonDocument.Parse "{}"

            let request =
                PolicyVllm.predictDesktop
                    settings
                    false
                    http
                    endpoint
                    observation.RootElement
                    PolicyFixtures.state
                    PolicyFixtures.prepared
                    budget.Token

            do! Task.WhenAll([| serve :> Task; request :> Task |])
            let! result = request
            Assert.Equal<float list list>(PolicyFixtures.values, result.Actions)
        }
