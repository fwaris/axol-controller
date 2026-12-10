namespace Axol.Controller

open System
open System.Globalization
open Avalonia
open Avalonia.Controls
open Avalonia.Layout
open Axol.Client

module BackendSettingsWindow =
    type CloseChoice =
        | SaveChanges
        | DiscardChanges
        | CancelClose

    let confirmChanges (owner: Window) allowDiscard =
        let dialog =
            Window(
                Title = "Unsaved settings",
                SizeToContent = SizeToContent.WidthAndHeight,
                WindowStartupLocation = WindowStartupLocation.CenterOwner,
                CanResize = false
            )

        let body = StackPanel(Margin = Thickness(20.), Spacing = 16.)
        body.Children.Add(TextBlock(Text = "Save your settings changes before leaving?"))
        let actions = StackPanel(Orientation = Orientation.Horizontal, Spacing = 8.)
        let mutable choice = CancelClose

        let add caption result =
            let button = Button(Content = caption)

            button.Click.Add(fun _ ->
                choice <- result
                dialog.Close())

            actions.Children.Add button

        add "Save" SaveChanges

        if allowDiscard then
            add "Discard" DiscardChanges

        add "Cancel" CancelClose
        body.Children.Add actions
        dialog.Content <- body

        task {
            do! dialog.ShowDialog(owner)
            return choice
        }

    let private showForm (window: Window) (fields: StackPanel) (status: TextBlock) caption persist =
        let rec values (panel: Panel) =
            [ for child in panel.Children do
                  match child with
                  | :? Panel as nested -> yield! values nested
                  | :? TextBox as box -> yield box.Text
                  | :? ComboBox as box -> yield string box.SelectedIndex
                  | :? CheckBox as box -> yield string box.IsChecked
                  | _ -> () ]

        let initial = values fields
        let mutable closing = false
        let mutable prompting = false

        let close () =
            closing <- true
            window.Close()

        let save () =
            try
                persist ()
                close ()
            with error ->
                status.Text <- error.Message

        let button =
            Button(Content = caption, HorizontalAlignment = HorizontalAlignment.Left)

        button.Click.Add(fun _ -> save ())
        let header = StackPanel(Margin = Thickness(16., 12., 16., 0.), Spacing = 4.)
        header.Children.Add button
        header.Children.Add status
        let layout = DockPanel()
        DockPanel.SetDock(header, Dock.Top)
        layout.Children.Add header
        layout.Children.Add(ScrollViewer(Content = fields))
        window.Content <- layout

        window.Closing.Add(fun args ->
            if not closing && values fields <> initial then
                args.Cancel <- true

                if not prompting then
                    prompting <- true

                    Avalonia.Threading.Dispatcher.UIThread.Post(
                        Action(fun () ->
                            task {
                                try
                                    let! choice = confirmChanges window true

                                    match choice with
                                    | SaveChanges -> save ()
                                    | DiscardChanges -> close ()
                                    | CancelClose -> ()
                                finally
                                    prompting <- false
                            }
                            |> ignore)
                    ))

        window.Show()

    let private editors fields =
        let fieldAt (panel: StackPanel) label (value: string) =
            panel.Children.Add(TextBlock(Text = label))
            let editor = TextBox(Text = value)
            panel.Children.Add editor
            fun () -> editor.Text |> Option.ofObj |> Option.defaultValue ""

        let field = fieldAt fields

        let culture = CultureInfo.InvariantCulture

        let integer label (value: int) =
            let read = field label (value.ToString(culture))
            fun () -> Int32.Parse(read (), culture)

        let numberAt panel label (value: float) =
            let read = fieldAt panel label (value.ToString("R", culture))
            fun () -> Double.Parse(read (), culture)

        field, integer, numberAt

    let private readSettings (status: TextBlock) () =
        try
            BackendSettings.load ()
        with error ->
            status.Text <- error.Message
            BackendSettings.defaults

    let showInference () =
        let window =
            Window(Title = "Cosmos motion policy settings", Width = 490., Height = 550.)

        let fields = StackPanel(Margin = Thickness(16.), Spacing = 6.)
        let status = TextBlock(TextWrapping = Avalonia.Media.TextWrapping.Wrap)
        let settings = readSettings status ()
        let field, integer, numberAt = editors fields
        let number = numberAt fields
        let timeout = integer "Inference timeout (ms)" settings.InferenceTimeoutMs
        let poll = integer "Inference job polling interval (ms)" settings.PollIntervalMs

        let modelId =
            field "Fine-tuned motion model (exact served ID)" settings.MotionModelId

        let steps = integer "Inference steps" settings.InferenceSteps
        let guidance = number "Guidance scale" settings.GuidanceScale
        let shift = number "Flow shift" settings.FlowShift
        let seed = integer "Model seed" settings.Seed

        showForm window fields status "Save" (fun () ->
            BackendSettings.save
                { readSettings status () with
                    InferenceTimeoutMs = timeout ()
                    PollIntervalMs = poll ()
                    MotionModelId = (modelId ()).Trim()
                    InferenceSteps = steps ()
                    GuidanceScale = guidance ()
                    FlowShift = shift ()
                    Seed = seed () })

    let show transport offline =
        let window =
            Window(Title = "Controller backend settings", Width = 570., Height = 630.)

        let fields = StackPanel(Margin = Thickness(16.), Spacing = 6.)
        let status = TextBlock(TextWrapping = Avalonia.Media.TextWrapping.Wrap)

        let settings = readSettings status ()

        let field, integer, numberAt = editors fields
        let number = numberAt fields

        fields.Children.Add(TextBlock(Text = "Motion backend (disconnect to change)"))

        let backend =
            ComboBox(
                IsEnabled = offline,
                ItemsSource = [| "Workstation planner"; "Axol on Jetson" |],
                SelectedIndex = (if settings.JetsonMotion then 1 else 0)
            )

        fields.Children.Add backend

        let readTransportSettings =
            if transport = LiveKit then
                let root = field "LiveKit runtime directory" settings.LiveKitDirectory
                let version = field "LiveKit server version" settings.LiveKitVersion
                let signal = integer "LiveKit signaling TCP port" settings.LiveKitSignalPort
                let udp = integer "LiveKit media UDP port" settings.LiveKitMediaUdpPort
                let ice = integer "LiveKit ICE TCP port" settings.LiveKitIceTcpPort

                fun () ->
                    { readSettings status () with
                        LiveKitDirectory = root ()
                        LiveKitVersion = version ()
                        LiveKitSignalPort = signal ()
                        LiveKitMediaUdpPort = udp ()
                        LiveKitIceTcpPort = ice () }
            else
                readSettings status

        let jetsonLimits = StackPanel(Spacing = fields.Spacing)
        fields.Children.Add jetsonLimits
        let jetsonNumber = numberAt jetsonLimits

        let poseVelocity =
            jetsonNumber "Jetson pose joint speed (rad/s)" settings.PoseVelocity

        let poseAcceleration =
            jetsonNumber "Jetson pose acceleration (rad/s²)" settings.PoseAcceleration

        let poseTip = jetsonNumber "Jetson pose hand speed (m/s)" settings.PoseTipSpeed

        let rust =
            CheckBox(Content = "Use Rust motion numerics (restart controller)", IsChecked = Nullable settings.UseRustIk)

        fields.Children.Add rust

        let updateAvailability () =
            let jetson = backend.SelectedIndex > 0
            jetsonLimits.IsEnabled <- jetson
            rust.IsEnabled <- not jetson

        backend.SelectionChanged.Add(fun _ -> updateAvailability ())
        updateAvailability ()
        let model = field "Replay runtime URDF" settings.ReplayModelPath
        let rate = integer "Replay sample rate (Hz)" settings.SampleRateHz
        let velocity = number "Replay joint velocity (rad/s)" settings.JointVelocity
        let accel = number "Replay joint acceleration (rad/s²)" settings.JointAcceleration
        let tip = number "Replay tip speed (m/s)" settings.TipSpeed
        let duration = number "Maximum replay duration (s)" settings.MaxDurationSeconds
        let radius = number "Replay continuity radius (rad)" settings.ContinuityRadius
        let depth = integer "Replay subdivision depth" settings.SubdivisionDepth
        let points = integer "Maximum replay waypoints" settings.MaxWaypoints

        showForm window fields status "Save" (fun () ->
            BackendSettings.save
                { readTransportSettings () with
                    JetsonMotion = backend.SelectedIndex > 0
                    PoseVelocity =
                        if jetsonLimits.IsEnabled then
                            poseVelocity ()
                        else
                            settings.PoseVelocity
                    PoseAcceleration =
                        if jetsonLimits.IsEnabled then
                            poseAcceleration ()
                        else
                            settings.PoseAcceleration
                    PoseTipSpeed =
                        if jetsonLimits.IsEnabled then
                            poseTip ()
                        else
                            settings.PoseTipSpeed
                    UseRustIk =
                        if rust.IsEnabled then
                            rust.IsChecked.GetValueOrDefault()
                        else
                            settings.UseRustIk
                    ReplayModelPath = model ()
                    SampleRateHz = rate ()
                    JointVelocity = velocity ()
                    JointAcceleration = accel ()
                    TipSpeed = tip ()
                    MaxDurationSeconds = duration ()
                    ContinuityRadius = radius ()
                    SubdivisionDepth = depth ()
                    MaxWaypoints = points () })

    let showQuic () =
        let window = Window(Title = "QUIC transport settings", Width = 470., Height = 530.)
        let fields = StackPanel(Margin = Thickness(16.), Spacing = 6.)
        let status = TextBlock(TextWrapping = Avalonia.Media.TextWrapping.Wrap)

        let current =
            try
                QuicCamera.load QuicCamera.directory
            with error ->
                status.Text <- error.Message
                QuicCamera.defaults

        let field label (value: int) =
            fields.Children.Add(TextBlock(Text = label))
            let editor = TextBox(Text = value.ToString(CultureInfo.InvariantCulture))
            fields.Children.Add editor
            fun () -> Int32.Parse(editor.Text |> Option.ofObj |> Option.defaultValue "", CultureInfo.InvariantCulture)

        let admission = field "Camera admission (ms)" current.AdmissionMs
        let retention = field "Camera retention (ms)" current.RetentionMs
        let partial = field "Partial frame timeout (ms)" current.PartialTimeoutMs
        let keepAlive = field "Peer keepalive (ms)" current.KeepAliveMs
        let stale = field "Mark stream stale after (ms)" current.StaleAfterMs
        let reconnect = field "Reconnect stream after (ms)" current.ReconnectAfterMs

        showForm window fields status "Save for next connection" (fun () ->
            QuicCamera.save
                QuicCamera.directory
                { AdmissionMs = admission ()
                  RetentionMs = retention ()
                  PartialTimeoutMs = partial ()
                  KeepAliveMs = keepAlive ()
                  StaleAfterMs = stale ()
                  ReconnectAfterMs = reconnect () })
