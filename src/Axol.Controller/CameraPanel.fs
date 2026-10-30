namespace Axol.Controller

open System
open System.Diagnostics
open System.IO
open System.Threading.Tasks
open Avalonia
open Avalonia.Controls
open Avalonia.Media
open Avalonia.Media.Imaging
open Avalonia.Threading
open Axol.Client

/// Framework boundary: images update outside Elmish, with one pending decode batch.
type CameraPanel(video: VideoRuntime) as this =
    inherit StackPanel(Spacing = 6.0, Margin = Thickness(0.0))
    let timer = DispatcherTimer(Interval = TimeSpan.FromMilliseconds 100.0)

    let heading =
        TextBlock(Text = "LIVE CAMERAS", FontSize = 16.0, Foreground = SolidColorBrush(Color.Parse "#55D6BE"))

    let summary =
        SelectableTextBlock(Text = "Connect to view cameras. Wheels stay disarmed.", TextWrapping = TextWrapping.Wrap)

    let tiles =
        CameraSlot.all
        |> List.map (fun slot ->
            let image =
                Image(Height = (if slot = Head then 130.0 else 85.0), Stretch = Stretch.Uniform)

            let title = TextBlock(Text = CameraSlot.label slot, FontSize = 12.0)

            let status =
                SelectableTextBlock(Text = "OFFLINE", FontSize = 12.0, TextWrapping = TextWrapping.Wrap)

            let stack = StackPanel(Spacing = 6.0)
            stack.Children.Add title
            stack.Children.Add image
            stack.Children.Add status

            let border =
                Border(
                    Child = stack,
                    Padding = Thickness 6.0,
                    CornerRadius = CornerRadius 10.0,
                    Background = SolidColorBrush(Color.Parse "#141E2C")
                )

            slot, (image, status, border))
        |> Map.ofList

    let targetPicked = Event<NavigationTarget>()
    let selectionImage = Image(Height = 200., Stretch = Stretch.Uniform)

    let selectionText =
        TextBlock(Text = "Selected navigation observation", TextWrapping = TextWrapping.Wrap)

    let mutable selected: NavigationTarget option = None
    let mutable selectionBitmap: Bitmap option = None
    let mutable presented: Map<CameraSlot, CameraFrame> = Map.empty
    let mutable decoding: Task option = None
    let mutable shown: Map<CameraSlot, Guid * int64 * Bitmap> = Map.empty
    let mutable state = VideoStopped

    let clear slot =
        let image, _, _ = tiles[slot]
        image.Source <- null
        presented <- Map.remove slot presented

        shown
        |> Map.tryFind slot
        |> Option.iter (fun (_, _, bitmap) -> bitmap.Dispose())

        shown <- Map.remove slot shown

    let presentState () =
        summary.Text <-
            match state with
            | VideoStopped -> "Connect to view cameras. Wheels stay disarmed."
            | VideoConnecting -> "Connecting camera previews…"
            | VideoFailed error -> "Video unavailable: " + error
            | VideoStreaming _ -> "Live previews · up to 5 fps per camera · head shows one stereo eye"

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
                        | StaleCamera -> "WAITING FOR FRESH VIDEO"
                        | OpeningCamera -> "OPENING"
                        | UnassignedCamera -> "UNASSIGNED"
                        | DisabledCamera -> "DISABLED"
                        | CameraFault _ -> "FAULT"

                    status.Text <- $"{condition} · {feed.Serial}\n{feed.Detail}"

                    if feed.Condition <> LiveCamera || not fresh then
                        clear slot
                | None ->
                    status.Text <- "WAITING"
                    clear slot
            | _ ->
                status.Text <- "OFFLINE"
                clear slot

    let refreshFrames () =
        presentState ()

        if decoding |> Option.forall _.IsCompleted then
            let frames =
                video.TakeFrames()
                |> Map.toList
                |> List.map snd
                |> List.filter VideoProtocol.isFresh

            if not frames.IsEmpty then
                let pending =
                    TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously)

                decoding <- Some pending.Task

                Task.Run(
                    Action(fun () ->
                        let images =
                            frames
                            |> List.choose (fun frame ->
                                try
                                    use stream = new MemoryStream(frame.Jpeg, false)
                                    let bitmap = new Bitmap(stream)

                                    if
                                        bitmap.PixelSize.Width <> frame.Width
                                        || bitmap.PixelSize.Height <> frame.Height
                                    then
                                        bitmap.Dispose()
                                        None
                                    else
                                        Some(frame, bitmap)
                                with _ ->
                                    None)

                        Dispatcher.UIThread.Post(
                            Action(fun () ->
                                try
                                    let generation, _ = video.Snapshot

                                    for frame, bitmap in images do
                                        if generation = Some frame.Session && VideoProtocol.isFresh frame then
                                            clear frame.Slot
                                            let image, _, _ = tiles[frame.Slot]
                                            image.Source <- bitmap
                                            presented <- Map.add frame.Slot frame presented

                                            shown <-
                                                Map.add frame.Slot (frame.Session, frame.ReceivedAt, bitmap) shown
                                        else
                                            bitmap.Dispose()

                                    presentState ()
                                finally
                                    pending.TrySetResult() |> ignore)
                        ))
                )
                |> ignore

    do
        this.Children.Add heading
        this.Children.Add summary

        let grid =
            Grid(ColumnDefinitions = ColumnDefinitions("*,*"), RowDefinitions = RowDefinitions("Auto,Auto"))

        for slot in CameraSlot.all do
            let _, _, border = tiles[slot]
            Grid.SetRow(border, if slot = Head then 0 else 1)
            Grid.SetColumn(border, if slot = RightWrist then 1 else 0)

            if slot = Head then
                Grid.SetColumnSpan(border, 2)

            grid.Children.Add border

        this.Children.Add grid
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

    member _.Update value =
        if state <> value then
            state <- value
            presentState ()

    member _.Stop() =
        timer.Stop()
        this.ShowSelection None
        state <- VideoStopped
        presentState ()
