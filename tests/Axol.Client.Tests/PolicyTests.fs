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
    let ``native F# preprocessing matches pinned PyTorch within one RGB level`` case =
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
                PolicyVllm.predictWithClient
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
                            PolicyVllm.predictWithClient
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
                            PolicyVllm.predictWithClient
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


module PredictionDiagnosticsTests =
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
