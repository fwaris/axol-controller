namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Text.Json
open System.Threading
open System.Threading.Tasks
open SkiaSharp

/// Pixel leases are owned by the video service, never the Elmish model.
module internal StreamFrames =
    type Frame =
        { Id: Guid
          Metadata: string
          Pixels: byte array
          Received: int64
          Age: float
          Sequence: int64 }

    type Buffer =
        { Latest: Frame option
          Selected: int64
          Exposure: float option
          Leases: Frame list }

    let private gate = obj ()
    let mutable private buffers: Map<string, Buffer> = Map.empty
    let private key (access: CameraAccess) = string access.Endpoint + access.Token

    let register access =
        lock gate (fun () ->
            buffers <-
                Map.add
                    (key access)
                    { Latest = None
                      Selected = 0L
                      Exposure = None
                      Leases = [] }
                    buffers)

    let remove access =
        lock gate (fun () -> buffers <- Map.remove (key access) buffers)

    let contains access =
        lock gate (fun () -> Map.containsKey (key access) buffers)

    let publish access metadata pixels age sequence =
        lock gate (fun () ->
            match Map.tryFind (key access) buffers with
            | Some buffer ->
                let frame =
                    { Id = Guid.NewGuid()
                      Metadata = metadata
                      Pixels = pixels
                      Received = Stopwatch.GetTimestamp()
                      Age = age
                      Sequence = sequence }

                buffers <- Map.add (key access) { buffer with Latest = Some frame } buffers
            | None -> ())

    let capture access simulation (token: CancellationToken) =
        task {
            let began = Stopwatch.GetTimestamp()
            let mutable selected = None

            while selected.IsNone && Stopwatch.GetElapsedTime(began).TotalSeconds < 8. do
                token.ThrowIfCancellationRequested()

                selected <-
                    lock gate (fun () ->
                        match Map.tryFind (key access) buffers with
                        | Some({ Latest = Some frame } as buffer) when
                            frame.Sequence > buffer.Selected
                            && frame.Age + Stopwatch.GetElapsedTime(frame.Received).TotalSeconds <= 0.9
                            ->
                            use document = JsonDocument.Parse frame.Metadata
                            let root = document.RootElement
                            let cameras = root.GetProperty("cameras").EnumerateArray() |> Seq.toList

                            let times =
                                cameras
                                |> List.collect (fun c ->
                                    [ c.GetProperty("seen").GetDouble(); c.GetProperty("latest_seen").GetDouble() ])

                            let live =
                                root.GetProperty("feeds").EnumerateArray()
                                |> Seq.forall (fun f -> f.GetProperty("status").GetString() = "live")

                            if
                                cameras.Length <> 3
                                || not live
                                || List.max times - List.min times > 0.15
                                || (buffer.Exposure |> Option.exists (fun previous -> List.min times <= previous))
                            then
                                None
                            else
                                buffers <-
                                    Map.add
                                        (key access)
                                        { buffer with
                                            Selected = frame.Sequence
                                            Exposure = Some(List.min times)
                                            Leases = frame :: (buffer.Leases |> List.truncate 2) }
                                        buffers

                                Some(
                                    JsonSerializer.Serialize
                                        {| version = 2
                                           local_frame_id = string frame.Id
                                           cameras = root.GetProperty("cameras").Clone()
                                           simulation = simulation |}
                                )
                        | _ -> None)

                if selected.IsNone then
                    do! Task.Delay(20, token)

            return
                selected
                |> Option.defaultWith (fun () -> invalidOp "Waiting for a fresh synchronized camera stream")
        }

    let resolve raw =
        use document = JsonDocument.Parse(raw: string)

        match document.RootElement.TryGetProperty "local_frame_id" with
        | true, identity ->
            let id = Guid.Parse(identity.GetString() |> Option.ofObj |> Option.defaultValue "")

            lock gate (fun () ->
                buffers
                |> Map.toSeq
                |> Seq.collect (fun (_, b) -> b.Leases)
                |> Seq.tryFind (fun f -> f.Id = id)
                |> Option.map _.Pixels
                |> Option.defaultWith (fun () -> invalidOp "Stream observation lease expired"))
            |> Some
        | _ -> None

    let crop (pixels: byte array) index =
        let output = Array.zeroCreate<byte> (960 * 600 * 4)
        let x, y = (index % 2) * 960, (index / 2) * 600

        for row in 0..599 do
            Array.Copy(pixels, ((y + row) * 1920 + x) * 4, output, row * 960 * 4, 960 * 4)

        output

    let images raw =
        resolve raw
        |> Option.map (fun pixels ->
            [ "head_left"; "head_right"; "left_wrist"; "right_wrist" ]
            |> List.mapi (fun index name ->
                let rgba = crop pixels index

                use bitmap =
                    new SKBitmap(SKImageInfo(960, 600, SKColorType.Bgra8888, SKAlphaType.Opaque))

                System.Runtime.InteropServices.Marshal.Copy(rgba, 0, bitmap.GetPixels(), rgba.Length)
                use image = SKImage.FromBitmap bitmap
                use png = image.Encode(SKEncodedImageFormat.Png, 100)
                name, Convert.ToBase64String(png.ToArray())))


    /// Explicit diagnostics only, off the decode/UI threads and never per inference.
    let exportInspection (directory: string) (metadata: string) (pixels: byte array) =
        use document = JsonDocument.Parse metadata
        let root = document.RootElement

        let directory =
            Path.Combine(
                directory,
                root.GetProperty("generation").GetGuid().ToString("N")
                + "-"
                + string (root.GetProperty("frame_id").GetInt64())
            )

        Directory.CreateDirectory directory |> ignore

        for index, name in [ 0, "head_left"; 1, "head_right"; 2, "left_wrist"; 3, "right_wrist" ] do
            let rgba = crop pixels index

            use bitmap =
                new SKBitmap(SKImageInfo(960, 600, SKColorType.Bgra8888, SKAlphaType.Opaque))

            System.Runtime.InteropServices.Marshal.Copy(rgba, 0, bitmap.GetPixels(), rgba.Length)
            use image = SKImage.FromBitmap bitmap
            use png = image.Encode(SKEncodedImageFormat.Png, 100)
            File.WriteAllBytes(Path.Combine(directory, name + ".png"), png.ToArray())

        File.WriteAllText(Path.Combine(directory, "frame.json"), metadata)
