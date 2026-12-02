namespace Axol.Controller

open System
open System.Globalization
open Avalonia
open Avalonia.Controls
open Avalonia.Layout
open Axol.Client

module BackendSettingsWindow =
    let show transport =
        let window =
            Window(Title = "Controller backend settings", Width = 570., Height = 630.)

        let fields = StackPanel(Margin = Thickness(16.), Spacing = 6.)
        let status = TextBlock(TextWrapping = Avalonia.Media.TextWrapping.Wrap)

        let settings =
            try
                BackendSettings.load ()
            with error ->
                status.Text <- error.Message
                BackendSettings.defaults

        let field label (value: string) =
            fields.Children.Add(TextBlock(Text = label))
            let editor = TextBox(Text = value)
            fields.Children.Add editor
            fun () -> editor.Text |> Option.ofObj |> Option.defaultValue ""

        let culture = CultureInfo.InvariantCulture

        let integer label (value: int) =
            let read = field label (value.ToString(culture))
            fun () -> Int32.Parse(read (), culture)

        let number label (value: float) =
            let read = field label (value.ToString("R", culture))
            fun () -> Double.Parse(read (), culture)

        let readTransportSettings =
            if transport = LiveKit then
                let root = field "LiveKit runtime directory" settings.LiveKitDirectory
                let version = field "LiveKit server version" settings.LiveKitVersion
                let signal = integer "LiveKit signaling TCP port" settings.LiveKitSignalPort
                let udp = integer "LiveKit media UDP port" settings.LiveKitMediaUdpPort
                let ice = integer "LiveKit ICE TCP port" settings.LiveKitIceTcpPort

                fun () ->
                    { settings with
                        LiveKitDirectory = root ()
                        LiveKitVersion = version ()
                        LiveKitSignalPort = signal ()
                        LiveKitMediaUdpPort = udp ()
                        LiveKitIceTcpPort = ice () }
            else
                fun () -> settings

        let rust =
            CheckBox(Content = "Use Rust motion numerics (restart controller)", IsChecked = Nullable settings.UseRustIk)

        fields.Children.Add rust
        let timeout = integer "Inference timeout (ms)" settings.InferenceTimeoutMs
        let poll = integer "Inference job polling interval (ms)" settings.PollIntervalMs
        let steps = integer "Inference steps" settings.InferenceSteps
        let guidance = number "Guidance scale" settings.GuidanceScale
        let shift = number "Flow shift" settings.FlowShift
        let seed = integer "Model seed" settings.Seed
        let model = field "Replay runtime URDF" settings.ReplayModelPath
        let rate = integer "Replay sample rate (Hz)" settings.SampleRateHz
        let velocity = number "Replay joint velocity (rad/s)" settings.JointVelocity
        let accel = number "Replay joint acceleration (rad/s²)" settings.JointAcceleration
        let tip = number "Replay tip speed (m/s)" settings.TipSpeed
        let duration = number "Maximum replay duration (s)" settings.MaxDurationSeconds
        let radius = number "Replay continuity radius (rad)" settings.ContinuityRadius
        let depth = integer "Replay subdivision depth" settings.SubdivisionDepth
        let points = integer "Maximum replay waypoints" settings.MaxWaypoints
        let save = Button(Content = "Save", HorizontalAlignment = HorizontalAlignment.Left)

        save.Click.Add(fun _ ->
            try
                BackendSettings.save
                    { readTransportSettings () with
                        UseRustIk = rust.IsChecked.GetValueOrDefault()
                        InferenceTimeoutMs = timeout ()
                        PollIntervalMs = poll ()
                        InferenceSteps = steps ()
                        GuidanceScale = guidance ()
                        FlowShift = shift ()
                        Seed = seed ()
                        ReplayModelPath = model ()
                        SampleRateHz = rate ()
                        JointVelocity = velocity ()
                        JointAcceleration = accel ()
                        TipSpeed = tip ()
                        MaxDurationSeconds = duration ()
                        ContinuityRadius = radius ()
                        SubdivisionDepth = depth ()
                        MaxWaypoints = points () }

                window.Close()
            with error ->
                status.Text <- error.Message)

        fields.Children.Add status
        fields.Children.Add save
        window.Content <- ScrollViewer(Content = fields)
        window.Show()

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
        let save = Button(Content = "Save for next connection")

        save.Click.Add(fun _ ->
            try
                QuicCamera.save
                    QuicCamera.directory
                    { AdmissionMs = admission ()
                      RetentionMs = retention ()
                      PartialTimeoutMs = partial ()
                      KeepAliveMs = keepAlive ()
                      StaleAfterMs = stale ()
                      ReconnectAfterMs = reconnect () }

                window.Close()
            with error ->
                status.Text <- error.Message)

        fields.Children.Add status
        fields.Children.Add save
        window.Content <- ScrollViewer(Content = fields)
        window.Show()
