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

    [<UnmanagedFunctionPointer(CallingConvention.Cdecl)>]
    type private Cancelled = delegate of unit -> int

    [<DllImport("axol_camera", CallingConvention = CallingConvention.Cdecl)>]
    extern int private axol_prepare_camera(
        byte[] input,
        unativeint inputLength,
        int bgra,
        [<Out>] byte[] output,
        unativeint outputLength,
        Cancelled cancelled
    )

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

    let private prepareMosaic
        bgra
        (instruction: string)
        (mosaic: byte array)
        (cancellation: CancellationToken)
        : Prepared =
        if String.IsNullOrWhiteSpace instruction || instruction.Trim().Length > 2012 then
            invalidArg "instruction" "Provide a task instruction of at most 2012 characters"

        let output = Array.zeroCreate<byte> (320 * 192 * 4)

        let cancelled =
            Cancelled(fun () -> if cancellation.IsCancellationRequested then 1 else 0)

        let status =
            axol_prepare_camera (
                mosaic,
                unativeint mosaic.Length,
                (if bgra then 1 else 0),
                output,
                unativeint output.Length,
                cancelled
            )

        cancellation.ThrowIfCancellationRequested()

        if status <> 0 then
            invalidOp "Rust policy camera preparation failed"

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

        prepareMosaic false instruction mosaic cancellation

    let prepareBgra (instruction: string) (bgra: byte array) (cancellation: CancellationToken) : Prepared =
        if bgra.Length <> 1920 * 1200 * 4 then
            invalidArg "bgra" "Native four-view mosaic required"

        prepareMosaic true instruction bgra cancellation
