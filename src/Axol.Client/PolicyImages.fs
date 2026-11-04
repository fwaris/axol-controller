namespace Axol.Client

open System
open System.IO
open System.Runtime.InteropServices
open System.Threading
open System.Text.Json
open SkiaSharp

/// Training-compatible, CPU-only camera preparation. No UI or motor resources.
module PolicyImages =
    let viewNames = [ "head_left"; "head_right"; "left_wrist"; "right_wrist" ]

    type Prepared =
        { Png: ReadOnlyMemory<byte>
          Prompt: string }

    type private Filter = { Start: int; Weights: float32 array }

    // Keys bicubic, antialias=true, align_corners=false. Float32 coefficient
    // construction matches torchvision's tensor path. Scalar/SIMD half-byte
    // rounding is independently bounded to one RGB level by pinned oracles.
    // Reference: pytorch v2.13.0, UpSampleKernel.cpp (HelperInterpBase/Cubic).
    let private cubic distance =
        let x = abs distance

        if x < 1.f then ((1.5f * x - 2.5f) * x) * x + 1.f
        elif x < 2.f then ((-0.5f * x + 2.5f) * x - 4.f) * x + 2.f
        else 0.f

    let private filters inputSize outputSize =
        let scale = float32 inputSize / float32 outputSize
        let support = 2.f * max 1.f scale
        let inverse = float32 (1. / float (max 1.f scale))

        let ranges =
            Array.init outputSize (fun i ->
                let center = scale * (float32 i + 0.5f)
                let first = max 0 (int (center - support + 0.5f))
                let last = min inputSize (int (center + support + 0.5f))

                let raw =
                    Array.init (last - first) (fun k ->
                        cubic (float32 ((float (float32 (first + k) - center) + 0.5) * float inverse)))

                let total = Array.sum raw
                first, Array.map (fun weight -> weight / total) raw)

        ranges
        |> Array.map (fun (first, weights) -> { Start = first; Weights = weights })

    let private horizontal = filters 1920 307
    let private vertical = filters 1200 192

    let private pixel value =
        byte (MathF.Round(max 0.f (min 255.f value), MidpointRounding.ToEven))

    let private decode (encoded: string) =
        if String.IsNullOrWhiteSpace encoded || encoded.Length > 5_600_000 then
            invalidArg "images" "Oversized camera PNG"

        let bytes = Convert.FromBase64String encoded
        use stream = new SKMemoryStream(bytes)
        use codec = SKCodec.Create(stream)

        if
            isNull codec
            || codec.EncodedFormat <> SKEncodedImageFormat.Png
            || codec.Info.Width <> 960
            || codec.Info.Height <> 600
        then
            invalidArg "images" "Four native 960×600 PNG views required"

        use bitmap =
            new SKBitmap(SKImageInfo(960, 600, SKColorType.Rgba8888, SKAlphaType.Unpremul))

        if codec.GetPixels(bitmap.Info, bitmap.GetPixels()) <> SKCodecResult.Success then
            invalidArg "images" "Invalid camera PNG"

        let rgba = Array.zeroCreate<byte> (bitmap.RowBytes * 600)
        Marshal.Copy(bitmap.GetPixels(), rgba, 0, rgba.Length)
        rgba, bitmap.RowBytes

    let private prepareMosaic (instruction: string) (mosaic: byte array) (cancellation: CancellationToken) : Prepared =
        if String.IsNullOrWhiteSpace instruction || instruction.Trim().Length > 1000 then
            invalidArg "instruction" "Provide a task instruction of at most 1000 characters"

        let xFilters = horizontal
        let temporary = Array.zeroCreate<float32> (307 * 1200 * 3)

        for y in 0..1199 do
            cancellation.ThrowIfCancellationRequested()

            for x in 0..306 do
                let filter = xFilters[x]

                for channel in 0..2 do
                    let mutable sum = 0.f

                    for k in 0 .. filter.Weights.Length - 1 do
                        sum <-
                            MathF.FusedMultiplyAdd(
                                float32 mosaic[(y * 1920 + filter.Start + k) * 3 + channel],
                                filter.Weights[k],
                                sum
                            )

                    temporary[(y * 307 + x) * 3 + channel] <- sum

        let yFilters = vertical
        let output = Array.zeroCreate<byte> (320 * 192 * 4)

        for y in 0..191 do
            cancellation.ThrowIfCancellationRequested()
            let filter = yFilters[y]

            for x in 0..319 do
                // Torch reflection padding: 307 -> 320, without repeating edge.
                let sourceX = if x < 307 then x else 612 - x

                for channel in 0..2 do
                    let mutable sum = 0.f

                    for k in 0 .. filter.Weights.Length - 1 do
                        sum <-
                            MathF.FusedMultiplyAdd(
                                temporary[((filter.Start + k) * 307 + sourceX) * 3 + channel],
                                filter.Weights[k],
                                sum
                            )

                    output[(y * 320 + x) * 4 + channel] <- pixel sum

                output[(y * 320 + x) * 4 + 3] <- 255uy

        use bitmap =
            new SKBitmap(SKImageInfo(320, 192, SKColorType.Rgba8888, SKAlphaType.Opaque))

        Marshal.Copy(output, 0, bitmap.GetPixels(), output.Length)
        use picture = SKImage.FromBitmap bitmap
        use png = picture.Encode(SKEncodedImageFormat.Png, 100)

        let caption =
            "Axol dual-arm robot: "
            + instruction.Trim()
            + " View: overhead stereo left/right above left/right wrist cameras. Actions: left seven absolute joints and gripper, then right seven joints and gripper."

        let quote (value: string) =
            let result = Text.StringBuilder()
            result.Append(char 34) |> ignore

            for character in value do
                let code = int character

                if code = 34 || code = 92 then
                    result.Append(char 92).Append(character) |> ignore
                elif code = 8 || code = 12 || code = 10 || code = 13 || code = 9 then
                    let escape =
                        match code with
                        | 8 -> 'b'
                        | 12 -> 'f'
                        | 10 -> 'n'
                        | 13 -> 'r'
                        | _ -> 't'

                    result.Append(char 92).Append(escape) |> ignore
                elif code < 32 || code >= 127 then
                    result.Append(char 92).Append('u').Append(code.ToString("x4")) |> ignore
                else
                    result.Append(character) |> ignore

            result.Append(char 34).ToString()
        // Keep Python json.dumps property order, whitespace and ASCII escaping:
        // the prompt is model text, so JSON semantic equality is insufficient.
        let prompt =
            "{\"cinematography\": {\"framing\": \"This video contains concatenated views from multiple camera perspectives.\"}, "
            + "\"actions\": [{\"time\": \"0:00-0:02\", \"description\": "
            + quote caption
            + ", \"idle_frame\": \"0 out of 33.\"}], \"duration\": \"2s\", \"fps\": 15.0, "
            + "\"resolution\": {\"H\": 192, \"W\": 320}, \"aspect_ratio\": \"16,9\"}"

        { Png = ReadOnlyMemory(png.ToArray())
          Prompt = prompt }

    let prepare (instruction: string) (images: Map<string, string>) (cancellation: CancellationToken) : Prepared =
        if (images |> Map.keys |> Set.ofSeq) <> Set.ofList viewNames then
            invalidArg "images" "Four distinct policy views required"

        cancellation.ThrowIfCancellationRequested()
        let mosaic = Array.zeroCreate<byte> (1920 * 1200 * 3)

        for index, name in List.indexed viewNames do
            cancellation.ThrowIfCancellationRequested()
            let rgba, stride = decode images[name]

            for y in 0..599 do
                let destination = ((y + (index / 2) * 600) * 1920 + (index % 2) * 960) * 3

                for x in 0..959 do
                    for channel in 0..2 do
                        mosaic[destination + x * 3 + channel] <- rgba[y * stride + x * 4 + channel]

        prepareMosaic instruction mosaic cancellation

    let prepareBgra (instruction: string) (bgra: byte array) (cancellation: CancellationToken) : Prepared =
        if bgra.Length <> 1920 * 1200 * 4 then
            invalidArg "bgra" "Native four-view mosaic required"

        let rgb = Array.zeroCreate<byte> (1920 * 1200 * 3)

        for pixel in 0 .. 1920 * 1200 - 1 do
            rgb[pixel * 3] <- bgra[pixel * 4 + 2]
            rgb[pixel * 3 + 1] <- bgra[pixel * 4 + 1]
            rgb[pixel * 3 + 2] <- bgra[pixel * 4]

        prepareMosaic instruction rgb cancellation
