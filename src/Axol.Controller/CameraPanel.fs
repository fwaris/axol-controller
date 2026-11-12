namespace Axol.Controller

open System
open System.Buffers
open System.Diagnostics
open System.IO
open System.Runtime.InteropServices
open System.Threading
open System.Threading.Tasks
open Avalonia
open Avalonia.Controls
open Avalonia.Media
open Avalonia.Media.Imaging
open Avalonia.Platform
open Avalonia.Threading
open Axol.Client

type private CameraClearReason =
    | SessionReplaced
    | FrameExpired
    | FeedUnavailable of CameraCondition
    | StreamUnavailable of VideoState

type private DecodedCameraFrame =
    { Frame: CameraFrame
      Pixels: byte array
      Length: int }

type private CameraTileLayout =
    | HeadAboveWrists
    | HeadBesideWrists
    | CamerasInRow

type CameraPresentationView =
    { Slot: string
      Sequence: int64
      AgeMilliseconds: float }

type CameraPresentationStatistics =
    { PresentedFrames: int64
      BlankTransitions: int64
      MaxPresentationGapMilliseconds: float
      Views: CameraPresentationView list }

/// Framework boundary: images update outside Elmish, with one pending decoded frame per camera.
type CameraPanel(video: VideoRuntime, ?diagnostic: CameraPresentationStatistics -> unit) as this =
    inherit Grid(RowDefinitions = RowDefinitions("Auto,Auto,*,Auto,Auto"))
    let timer = DispatcherTimer(Interval = TimeSpan.FromMilliseconds 100.0)

    let heading =
        TextBlock(
            Text = "LIVE CAMERAS",
            FontSize = 16.0,
            Foreground = SolidColorBrush(Color.Parse "#55D6BE"),
            Margin = Thickness(0., 0., 0., 6.)
        )

    let summary =
        SelectableTextBlock(
            Text = "Connect to view cameras. Wheels stay disarmed.",
            TextWrapping = TextWrapping.Wrap,
            Margin = Thickness(0., 0., 0., 6.)
        )

    let cameraGrid = Grid()
    let mutable tileLayout: CameraTileLayout option = None

    let tiles =
        CameraSlot.all
        |> List.map (fun slot ->
            let image = Image(Stretch = Stretch.Uniform, ClipToBounds = true)

            let title = TextBlock(Text = CameraSlot.label slot, FontSize = 12.0)

            let status =
                SelectableTextBlock(Text = "OFFLINE", FontSize = 12.0, TextWrapping = TextWrapping.Wrap)

            let stack = Grid(RowDefinitions = RowDefinitions("Auto,*,Auto"))
            Grid.SetRow(image, 1)
            Grid.SetRow(status, 2)
            title.Margin <- Thickness(0., 0., 0., 4.)
            status.Margin <- Thickness(0., 4., 0., 0.)
            stack.Children.Add title
            stack.Children.Add image
            stack.Children.Add status

            let border =
                Border(
                    Child = stack,
                    Padding = Thickness 6.0,
                    Margin = Thickness 3.0,
                    CornerRadius = CornerRadius 10.0,
                    Background = SolidColorBrush(Color.Parse "#141E2C")
                )

            slot, (image, status, border))
        |> Map.ofList

    let targetPicked = Event<NavigationTarget>()
    let selectionImage = Image(MaxHeight = 200., Stretch = Stretch.Uniform)

    let selectionText =
        TextBlock(Text = "Selected navigation observation", TextWrapping = TextWrapping.Wrap)

    let mutable selected: NavigationTarget option = None
    let mutable selectionBitmap: Bitmap option = None
    let mutable presented: Map<CameraSlot, CameraFrame> = Map.empty
    let decodedGate = obj ()
    let mutable decodedFrames: Map<CameraSlot, DecodedCameraFrame> = Map.empty
    let decoderCancellation = new CancellationTokenSource()
    let decoderToken = decoderCancellation.Token
    let mutable shown: Map<CameraSlot, Guid * int64 * WriteableBitmap> = Map.empty
    let mutable state = VideoStopped
    let mutable stopped = false
    let diagnostics = Environment.GetEnvironmentVariable "AXOL_VIDEO_DIAGNOSTICS" = "1"
    let mutable presentedFrames = 0L
    let mutable blankTransitions = 0L
    let mutable lastPresentation = Map.empty<CameraSlot, int64>
    let mutable maxPresentationGap = 0.
    let mutable lastDiagnostic = Stopwatch.GetTimestamp()
    let mutable lastHealthDiagnostic = Stopwatch.GetTimestamp()
    let mutable lastCounterRefresh = 0L
    let mutable displayedCounters: Map<CameraSlot, int64> = Map.empty

    let diagnosticPath =
        Environment.GetEnvironmentVariable "AXOL_VIDEO_DIAGNOSTICS_PATH" |> Option.ofObj

    let arrangeTiles () =
        let ratio = cameraGrid.Bounds.Width / max 1. cameraGrid.Bounds.Height

        let layout =
            if ratio >= 3.2 then CamerasInRow
            elif ratio >= 1.6 then HeadBesideWrists
            else HeadAboveWrists

        if tileLayout <> Some layout then
            tileLayout <- Some layout

            let columns, rows =
                match layout with
                | HeadAboveWrists -> "*,*", "2*,*"
                | HeadBesideWrists -> "2*,*", "*,*"
                | CamerasInRow -> "*,*,*", "*"

            cameraGrid.ColumnDefinitions <- ColumnDefinitions columns
            cameraGrid.RowDefinitions <- RowDefinitions rows

            for slot in CameraSlot.all do
                let _, _, border = tiles[slot]

                let row, column, rowSpan, columnSpan =
                    match layout, slot with
                    | HeadAboveWrists, Head -> 0, 0, 1, 2
                    | HeadAboveWrists, LeftWrist -> 1, 0, 1, 1
                    | HeadAboveWrists, RightWrist -> 1, 1, 1, 1
                    | HeadBesideWrists, Head -> 0, 0, 2, 1
                    | HeadBesideWrists, LeftWrist -> 0, 1, 1, 1
                    | HeadBesideWrists, RightWrist -> 1, 1, 1, 1
                    | CamerasInRow, Head -> 0, 0, 1, 1
                    | CamerasInRow, LeftWrist -> 0, 1, 1, 1
                    | CamerasInRow, RightWrist -> 0, 2, 1, 1

                Grid.SetRow(border, row)
                Grid.SetColumn(border, column)
                Grid.SetRowSpan(border, rowSpan)
                Grid.SetColumnSpan(border, columnSpan)

    let clear slot reason =
        let image, _, _ = tiles[slot]

        if diagnostics && not (isNull image.Source) then
            let age =
                shown
                |> Map.tryFind slot
                |> Option.map (fun (_, at, _) -> Stopwatch.GetElapsedTime(at).TotalMilliseconds)
                |> Option.defaultValue -1.

            eprintfn "Camera %A cleared: %A; age %.0fms" slot reason age

        if not (isNull image.Source) then
            blankTransitions <- blankTransitions + 1L

        image.Source <- null
        presented <- Map.remove slot presented
        displayedCounters <- Map.remove slot displayedCounters

        shown
        |> Map.tryFind slot
        |> Option.iter (fun (_, _, bitmap) -> bitmap.Dispose())

        shown <- Map.remove slot shown

    let presentState () =
        if Stopwatch.GetElapsedTime(lastCounterRefresh).TotalSeconds >= 1. then
            displayedCounters <- presented |> Map.map (fun _ frame -> frame.Sequence)
            lastCounterRefresh <- Stopwatch.GetTimestamp()

        summary.Text <-
            match state with
            | VideoStopped -> "Connect to view cameras. Wheels stay disarmed."
            | VideoConnecting -> "Connecting camera previews…"
            | VideoFailed error -> "Video unavailable: " + error
            | VideoStreaming _ -> "Live cameras · continuous stream · head shows one stereo eye"

        for slot in CameraSlot.all do
            let _, status, _ = tiles[slot]

            match state with
            | VideoStreaming feeds ->
                match Map.tryFind slot feeds with
                | Some feed ->
                    let fresh =
                        shown
                        |> Map.tryFind slot
                        |> Option.exists (fun (_, timestamp, _) ->
                            Stopwatch.GetElapsedTime(timestamp).TotalMilliseconds < 900.0)

                    let condition =
                        match feed.Condition with
                        | LiveCamera when fresh -> "LIVE"
                        | LiveCamera
                        | StaleCamera ->
                            "STALE · "
                            + (shown
                               |> Map.tryFind slot
                               |> Option.map (fun (_, stamp, _) ->
                                   $"{Stopwatch.GetElapsedTime(stamp).TotalSeconds:F1} s")
                               |> Option.defaultValue "waiting")
                        | OpeningCamera -> "OPENING"
                        | UnassignedCamera -> "UNASSIGNED"
                        | DisabledCamera -> "DISABLED"
                        | CameraFault _ -> "FAULT"

                    let counter =
                        displayedCounters
                        |> Map.tryFind slot
                        |> Option.map (fun sequence -> $" · frame {sequence}")
                        |> Option.defaultValue ""

                    status.Text <- $"{condition} · {feed.Serial}\n{feed.Detail}{counter}"

                    if feed.Condition = UnassignedCamera || feed.Condition = DisabledCamera then
                        clear slot (FeedUnavailable feed.Condition)

                | None ->
                    status.Text <- "WAITING"
                    clear slot (StreamUnavailable state)
            | _ ->
                status.Text <- "OFFLINE"
                clear slot (StreamUnavailable state)

    let release (decoded: DecodedCameraFrame) =
        ArrayPool<byte>.Shared.Return(decoded.Pixels, clearArray = true)

    let decode frame =
        match frame.Bgra with
        | Some source ->
            let pixels = ArrayPool<byte>.Shared.Rent source.Length
            Array.Copy(source, pixels, source.Length)

            Some
                { Frame = frame
                  Pixels = pixels
                  Length = source.Length }
        | None ->
            try
                use stream = new MemoryStream(frame.Jpeg, false)
                use bitmap = new Bitmap(stream)

                if bitmap.PixelSize <> PixelSize(frame.Width, frame.Height) then
                    None
                else
                    let stride = frame.Width * 4
                    let length = stride * frame.Height
                    let pixels = ArrayPool<byte>.Shared.Rent length

                    try
                        let pinned = GCHandle.Alloc(pixels, GCHandleType.Pinned)

                        try
                            use buffer =
                                new LockedFramebuffer(
                                    pinned.AddrOfPinnedObject(),
                                    bitmap.PixelSize,
                                    stride,
                                    Vector(96., 96.),
                                    PixelFormat.Bgra8888,
                                    Action ignore
                                )

                            bitmap.CopyPixels(buffer, AlphaFormat.Opaque)

                            Some
                                { Frame = frame
                                  Pixels = pixels
                                  Length = length }
                        finally
                            pinned.Free()
                    with _ ->
                        ArrayPool<byte>.Shared.Return(pixels, clearArray = true)
                        None
            with _ ->
                None

    // The decoder never posts frames to the UI dispatcher. It independently
    // replaces one pending pixel buffer per camera, even while the UI is busy.
    let decoder =
        Task.Run(
            Func<Task>(fun () ->
                task {
                    try
                        while not decoderToken.IsCancellationRequested do
                            for _, frame in video.TakeFrames() |> Map.toList do
                                if VideoProtocol.isFresh frame then
                                    match decode frame with
                                    | None -> ()
                                    | Some decoded ->
                                        lock decodedGate (fun () ->
                                            if decoderToken.IsCancellationRequested then
                                                release decoded
                                            else
                                                decodedFrames |> Map.tryFind frame.Slot |> Option.iter release
                                                decodedFrames <- Map.add frame.Slot decoded decodedFrames)

                            do! Task.Delay(30, decoderToken)
                    with :? OperationCanceledException when decoderToken.IsCancellationRequested ->
                        ()
                }
                :> Task)
        )

    let refreshFrames () =
        let generation, current = video.Snapshot
        state <- if stopped then VideoStopped else current

        let images =
            lock decodedGate (fun () ->
                let latest = decodedFrames |> Map.toList |> List.map snd
                decodedFrames <- Map.empty
                latest)

        try
            for slot, (session, _, _) in Map.toList shown do
                if generation <> Some session then
                    clear slot SessionReplaced

            for decoded in images do
                let frame = decoded.Frame

                if not stopped && generation = Some frame.Session && VideoProtocol.isFresh frame then
                    let image, _, _ = tiles[frame.Slot]

                    let bitmap =
                        match Map.tryFind frame.Slot shown with
                        | Some(_, _, current) when current.PixelSize = PixelSize(frame.Width, frame.Height) -> current
                        | previous ->
                            let next =
                                new WriteableBitmap(
                                    PixelSize(frame.Width, frame.Height),
                                    Vector(96., 96.),
                                    PixelFormat.Bgra8888,
                                    AlphaFormat.Opaque
                                )

                            image.Source <- next
                            previous |> Option.iter (fun (_, _, old) -> old.Dispose())
                            next

                    let stride = frame.Width * 4

                    do
                        use buffer = bitmap.Lock()

                        if buffer.RowBytes = stride then
                            Marshal.Copy(decoded.Pixels, 0, buffer.Address, decoded.Length)
                        else
                            for row in 0 .. frame.Height - 1 do
                                Marshal.Copy(
                                    decoded.Pixels,
                                    row * stride,
                                    IntPtr.Add(buffer.Address, row * buffer.RowBytes),
                                    stride
                                )

                    image.InvalidateVisual()
                    let stamp = Stopwatch.GetTimestamp()

                    lastPresentation
                    |> Map.tryFind frame.Slot
                    |> Option.iter (fun previous ->
                        maxPresentationGap <-
                            max maxPresentationGap (Stopwatch.GetElapsedTime(previous, stamp).TotalMilliseconds))

                    lastPresentation <- Map.add frame.Slot stamp lastPresentation
                    presentedFrames <- presentedFrames + 1L

                    if Stopwatch.GetElapsedTime(lastDiagnostic).TotalSeconds >= 1. then
                        diagnosticPath
                        |> Option.iter (fun path ->
                            File.WriteAllText(
                                path + ".display.json",
                                Text.Json.JsonSerializer.Serialize
                                    {| presented = presentedFrames
                                       blank_transitions = blankTransitions
                                       max_gap_ms = maxPresentationGap |}
                            ))

                        lastDiagnostic <- stamp

                    presented <- Map.add frame.Slot frame presented
                    shown <- Map.add frame.Slot (frame.Session, frame.ReceivedAt, bitmap) shown

            // Apply fresh decoded frames before deciding whether a displayed
            // image expired. A delayed UI tick must not flash an old frame clear.
            presentState ()

            if Stopwatch.GetElapsedTime(lastHealthDiagnostic).TotalSeconds >= 5. then
                diagnostic
                |> Option.iter (fun report ->
                    report
                        { PresentedFrames = presentedFrames
                          BlankTransitions = blankTransitions
                          MaxPresentationGapMilliseconds = maxPresentationGap
                          Views =
                            presented
                            |> Map.toList
                            |> List.map (fun (slot, frame) ->
                                { Slot = CameraSlot.label slot
                                  Sequence = frame.Sequence
                                  AgeMilliseconds = Stopwatch.GetElapsedTime(frame.ReceivedAt).TotalMilliseconds }) })

                lastHealthDiagnostic <- Stopwatch.GetTimestamp()
        finally
            images |> List.iter release

    do
        Grid.SetRow(summary, 1)
        Grid.SetRow(cameraGrid, 2)
        Grid.SetRow(selectionText, 3)
        Grid.SetRow(selectionImage, 4)
        this.Children.Add heading
        this.Children.Add summary

        for slot in CameraSlot.all do
            let _, _, border = tiles[slot]
            cameraGrid.Children.Add border

        arrangeTiles ()

        cameraGrid.PropertyChanged.Add(fun change ->
            if change.Property.Name = "Bounds" then
                arrangeTiles ())

        this.Children.Add cameraGrid
        selectionText.IsVisible <- false
        selectionImage.IsVisible <- false

        this.Children.Add selectionText
        this.Children.Add selectionImage
        let left, _, _ = tiles[LeftWrist]

        left.PointerPressed.Add(fun event ->
            match Map.tryFind LeftWrist presented with
            | Some frame when Navigation.frameFresh frame ->
                let point = event.GetPosition left

                let scale =
                    min (left.Bounds.Width / float frame.Width) (left.Bounds.Height / float frame.Height)

                let width, height = float frame.Width * scale, float frame.Height * scale
                let x = (point.X - (left.Bounds.Width - width) / 2.) / width
                let y = (point.Y - (left.Bounds.Height - height) / 2.) / height

                if x >= 0. && x <= 1. && y >= 0. && y <= 1. then
                    targetPicked.Trigger
                        { Frame =
                            { frame with
                                Jpeg = Array.copy frame.Jpeg }
                          X = x
                          Y = y }
            | _ -> ())

        timer.Tick.Add(fun _ -> refreshFrames ())
        timer.Start()

    member _.TargetPicked = targetPicked.Publish

    member _.ShowSelection(target: NavigationTarget option) =
        if selected <> target then
            selected <- target
            selectionText.IsVisible <- target.IsSome
            selectionImage.IsVisible <- target.IsSome
            selectionImage.Source <- null
            selectionBitmap |> Option.iter _.Dispose()
            selectionBitmap <- None

            match target with
            | Some value ->
                use stream = new MemoryStream(value.Frame.Jpeg, false)
                let bitmap = new Bitmap(stream)
                selectionBitmap <- Some bitmap
                selectionImage.Source <- bitmap

                selectionText.Text <-
                    sprintf "Frozen navigation frame %d · target (%.3f, %.3f)" value.Frame.Sequence value.X value.Y
            | None -> selectionText.Text <- "No selected navigation observation"

    member _.RefreshFrames() = refreshFrames ()

    member _.PresentedFrameCount: int64 = presentedFrames

    member _.Update value =
        if not stopped && state <> value then
            state <- value
            presentState ()

    member _.Stop() =
        if not stopped then
            stopped <- true
            timer.Stop()
            decoderCancellation.Cancel()

            lock decodedGate (fun () ->
                decodedFrames |> Map.iter (fun _ frame -> release frame)
                decodedFrames <- Map.empty)

            decoder.ContinueWith(fun (finished: Task) ->
                finished.Exception
                |> Option.ofObj
                |> Option.iter (fun error -> eprintfn "Camera decoder failed: %s" error.Message)

                decoderCancellation.Dispose())
            |> ignore

            this.ShowSelection None
            state <- VideoStopped
            presentState ()
