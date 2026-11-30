namespace Axol.Controller

open System
open Avalonia
open Avalonia.Controls
open Avalonia.FuncUI.DSL
open Avalonia.FuncUI.Types
open Avalonia.Layout
open Avalonia.Media
open Axol.Client

module ControllerView =
    let private brush (color: string) : IBrush = SolidColorBrush(Color.Parse color)
    let private text = brush "#EAF0F7"
    let private muted = brush "#99A9BD"
    let private accent = brush "#55D6BE"

    let private label (content: string) (color: IBrush) size : IView =
        TextBlock.create
            [ TextBlock.text content
              TextBlock.foreground color
              TextBlock.fontSize size
              TextBlock.textWrapping TextWrapping.Wrap ]

    let private card children : IView =
        Border.create
            [ Border.background (brush "#141E2C")
              Border.cornerRadius 10.0
              Border.padding 20.0
              Border.child (StackPanel.create [ StackPanel.spacing 12.0; StackPanel.children children ]) ]

    let private button (title: string) enabled message dispatch : IView =
        View.createWithKey
            title
            Button.create
            [ Button.content title
              Button.isEnabled enabled
              Button.foreground text
              Button.background (
                  brush (
                      match message with
                      | Stop -> "#773A48"
                      | Arm -> "#205B51"
                      | _ -> "#25354A"
                  )
              )
              Button.margin (Thickness(0.0, 0.0, 8.0, 0.0))
              Button.padding (Thickness(18.0, 10.0))
              Button.onClick ((fun _ -> dispatch message), subPatchOptions = SubPatchOptions.OnChangeOf message) ]

    let private field title value enabled password changed : IView =
        StackPanel.create
            [ StackPanel.spacing 5.0
              StackPanel.children
                  [ label title muted 13.0
                    View.createWithKey
                        title
                        TextBox.create
                        [ TextBox.text value
                          TextBox.isEnabled enabled
                          TextBox.passwordChar (if password then '●' else Char.MinValue)
                          TextBox.onTextChanged (
                              (fun text ->
                                  if text <> value then
                                      changed text),
                              subPatchOptions = SubPatchOptions.OnChangeOf value
                          ) ] ] ]

    let private remoteTimeoutSettings (settings: ConnectionSettings) offline dispatch : IView list =
        let choices =
            settings.RemoteTimeoutMilliseconds :: [ 100..50..2000 ]
            |> List.distinct
            |> List.sort

        [ label "Remote link timeout (ms)" text 14.
          ComboBox.create
              [ ComboBox.name "RemoteLinkTimeout"
                ComboBox.dataItems choices
                ComboBox.selectedIndex (choices |> List.findIndex ((=) settings.RemoteTimeoutMilliseconds))
                ComboBox.isEnabled offline
                ComboBox.onSelectedIndexChanged (fun index ->
                    if index >= 0 && index < choices.Length then
                        let value = choices[index]

                        if value <> settings.RemoteTimeoutMilliseconds then
                            dispatch (RemoteTimeoutChanged value)) ]
          :> IView
          label "Arms and Wheels · 100–2,000 ms · default 500 ms. Saved automatically; applies on reconnect." muted 12.
          label "Arm input age and network delivery share this budget." muted 12.
          label
              "Higher values tolerate longer delivery gaps and allow a longer interval before stopping on link loss."
              muted
              12. ]

    let view model dispatch (cameras: Control) =
        let robot = model.Runtime.Robot
        let connected = model.Runtime.Connection = ConnectionState.Connected
        let offline = model.Session.Stage = Offline

        let connectionText =
            match model.Session.Stage with
            | Starting -> "CONNECTING"
            | Stopping -> "STOPPING / RESTORING SERVICE"
            | Offline -> "OFFLINE"
            | Ready when robot |> Option.exists _.Armed -> "ARMED · HOLD SHIFT TO DRIVE"
            | Ready -> "CONNECTED · DISARMED"

        let motion = robot |> Option.map _.Requested |> Option.defaultValue JellyMotion.zero

        let faults =
            [ model.Error
              model.Session.Error
              model.Runtime.Error
              robot |> Option.bind _.Fault ]
            |> List.choose id
            |> List.distinct

        let settings = model.Settings

        let settingsFields =
            [ label "CONNECTION SETTINGS" accent 14.0
              yield! remoteTimeoutSettings settings offline dispatch
              label "Live transport" muted 12.0
              ComboBox.create
                  [ ComboBox.name "RealtimeTransport"
                    ComboBox.dataItems
                        [ "SSH tunnels"
                          "LiveKit · H.265 over Tailscale"
                          "tmo-teleop · QUIC over Tailscale" ]
                    ComboBox.selectedIndex (
                        match settings.Transport with
                        | SshTunnels -> 0
                        | LiveKit -> 1
                        | TmoQuic -> 2
                    )
                    ComboBox.isEnabled offline
                    ComboBox.onSelectedIndexChanged (fun index ->
                        match List.tryItem index [ SshTunnels; LiveKit; TmoQuic ] with
                        | Some mode when mode <> settings.Transport ->
                            dispatch (SettingsChanged { settings with Transport = mode })
                        | _ -> ()) ]
              :> IView
              field "Tailscale host" settings.Host offline false (HostChanged >> dispatch)
              field
                  "User ID · existing Axol Linux username"
                  settings.Username
                  offline
                  false
                  (UsernameChanged >> dispatch)
              field "SSH password" model.Secrets.Password offline true (PasswordChanged >> dispatch)
              CheckBox.create
                  [ CheckBox.content "Use SSH password for sudo"
                    CheckBox.isChecked settings.SameSudoPassword
                    CheckBox.isEnabled offline
                    CheckBox.onIsCheckedChanged (fun args ->
                        match args.Source with
                        | :? CheckBox as box ->
                            dispatch (UseSshPasswordForSudoChanged(box.IsChecked.GetValueOrDefault()))
                        | _ -> ()) ]
              if not settings.SameSudoPassword then
                  field "sudo password" model.Secrets.SudoPassword offline true (SudoPasswordChanged >> dispatch)
              CheckBox.create
                  [ CheckBox.content "Remember password in Windows Credential Manager"
                    CheckBox.isChecked settings.RememberPassword
                    CheckBox.isEnabled offline
                    CheckBox.onIsCheckedChanged (fun args ->
                        match args.Source with
                        | :? CheckBox as box -> dispatch (RememberPasswordChanged(box.IsChecked.GetValueOrDefault()))
                        | _ -> ()) ]
              label
                  $"SSH {settings.SshPort} · local port {settings.LocalPort} → Axol loopback {settings.RemotePort}"
                  muted
                  12.0
              if settings.HostKey <> "" then
                  label ("Trusted SSH key: " + settings.HostKey) muted 11.0
              match model.Session.HostKey with
              | Some challenge ->
                  label
                      (if challenge.Changed then
                           "SSH HOST KEY CHANGED. Verify this fingerprint on Axol before trusting it."
                       else
                           "First connection: verify this SSH fingerprint on Axol before trusting it.")
                      (brush "#FFC77B")
                      13.0

                  label challenge.Fingerprint text 13.0

                  label
                      "On Axol: ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub -E sha256 (use the matching host key if another algorithm is selected)."
                      muted
                      12.0

                  button "Trust this SSH host" offline TrustHostKey dispatch
              | None -> ()
              button "Save settings" offline SaveSettings dispatch ]

        let controls =
            Border.create
                [ Border.background (brush "#0B111B")
                  Border.padding 28.0
                  Border.child (
                      ScrollViewer.create
                          [ ScrollViewer.verticalScrollBarVisibility Primitives.ScrollBarVisibility.Auto
                            ScrollViewer.content (
                                StackPanel.create
                                    [ StackPanel.spacing 20.0
                                      StackPanel.children
                                          [ label "AXOL / JELLY" accent 14.0
                                            label "Base and arm controller" text 30.0
                                            ToggleSwitch.create
                                                [ ToggleSwitch.name "RobotModeSwitch"
                                                  ToggleSwitch.content "Connection mode"
                                                  ToggleSwitch.onContent "Simulation"
                                                  ToggleSwitch.offContent "Real Axol"
                                                  ToggleSwitch.isChecked model.Simulation
                                                  ToggleSwitch.isEnabled (ControllerState.canSelectRobotMode model)
                                                  ToggleSwitch.onIsCheckedChanged (fun args ->
                                                      match args.Source with
                                                      | :? ToggleSwitch as control ->
                                                          dispatch (
                                                              SelectRobotMode(
                                                                  if control.IsChecked.GetValueOrDefault() then
                                                                      SimulatedRobot
                                                                  else
                                                                      RealRobot
                                                              )
                                                          )
                                                      | _ -> ()) ]
                                            if not (ControllerState.canSelectRobotMode model) then
                                                label "Disconnect before changing connection mode." muted 12.0
                                            label
                                                (if model.Simulation then
                                                     "SIMULATION · no hardware connected"
                                                 else
                                                     "REAL ROBOT · SSH over Tailscale")
                                                (if model.Simulation then brush "#FFC77B" else accent)
                                                15.0
                                            card
                                                [ label connectionText accent 15.0
                                                  label
                                                      (if model.Simulation && model.Session.Stage = Ready then
                                                           "Local simulator connected. Disconnect ends the test session."
                                                       else
                                                           model.Session.Progress)
                                                      muted
                                                      13.0
                                                  label
                                                      (if model.Simulation then
                                                           "Local simulator · moving squares are camera test images"
                                                       else
                                                           $"{settings.Username}@{settings.Host} · Connect starts the robot session")
                                                      muted
                                                      13.0
                                                  WrapPanel.create
                                                      [ WrapPanel.orientation Orientation.Horizontal
                                                        WrapPanel.children
                                                            [ button "Connect" offline Connect dispatch
                                                              button
                                                                  "Arm"
                                                                  (model.Session.Stage = Ready
                                                                   && not model.Arms.ModeActive
                                                                   && ControllerPolicy.canArm model.Runtime)
                                                                  Arm
                                                                  dispatch
                                                              button "Stop / Disarm" connected Stop dispatch
                                                              button "Disconnect" (not offline) Disconnect dispatch
                                                              button
                                                                  "Settings"
                                                                  (not model.Simulation)
                                                                  ToggleSettings
                                                                  dispatch ] ]
                                                  if not faults.IsEmpty then
                                                      let details = String.concat "\n\n" faults

                                                      TextBox.create
                                                          [ TextBox.name "ErrorDetails"
                                                            TextBox.text details
                                                            TextBox.isReadOnly true
                                                            TextBox.acceptsReturn true
                                                            TextBox.textWrapping TextWrapping.Wrap
                                                            TextBox.maxHeight 240.0
                                                            TextBox.fontSize 14.0
                                                            TextBox.foreground (brush "#FF9C9C") ]

                                                      button "Copy errors" true (CopyErrorText details) dispatch ]
                                            if model.SettingsOpen && not model.Simulation then
                                                card settingsFields
                                            card
                                                [ label "HOLD SHIFT +" accent 13.0
                                                  label
                                                      "W / S     Forward / Backward\nA / D     Strafe left / right\nQ / E     Turn left / right"
                                                      text
                                                      18.0
                                                  label "SPACE    Stop and disarm" text 16.0
                                                  label
                                                      "Release keys to stop. Changing windows or editing text disarms driving. Release all keys before rearming."
                                                      muted
                                                      13.0 ]
                                            card
                                                [ label "REQUESTED MOTION" muted 12.0
                                                  label
                                                      (sprintf
                                                          "Forward %+.3f    Left %+.3f    Turn %+.3f"
                                                          motion.Forward
                                                          motion.Left
                                                          motion.Counterclockwise)
                                                      text
                                                      17.0
                                                  label "Normalized demands · physical speed is not measured" muted 12.0
                                                  label
                                                      (match robot with
                                                       | Some status ->
                                                           $"Wheels enabled: {status.Enabled}   Parked: {status.Parked}   {status.Reason}"
                                                       | None -> "No robot status")
                                                      muted
                                                      13.0 ]
                                            card [ NavigationView.view model dispatch ]
                                            card [ ArmView.view model dispatch ] ] ]
                            ) ]
                  ) ]

        Grid.create
            [ Grid.columnDefinitions "*,*"
              Grid.children
                  [ ContentControl.create [ Grid.column 0; ContentControl.content controls ]
                    ContentControl.create [ Grid.column 1; ContentControl.content cameras ] ] ]

    let taskCompletionSettings (model: Model) dispatch : IView =
        let value = model.Settings.EndpointJointToleranceDegrees

        let choices =
            value :: [ for step in 2..20 -> float step / 20. ] |> List.distinct |> List.sort

        StackPanel.create
            [ StackPanel.spacing 6.
              StackPanel.children
                  [ label "Task endpoint joint tolerance (degrees)" text 14.
                    ComboBox.create
                        [ ComboBox.name "EndpointJointTolerance"
                          ComboBox.dataItems (
                              choices
                              |> List.map (fun value ->
                                  value.ToString("F2", Globalization.CultureInfo.InvariantCulture))
                          )
                          ComboBox.selectedIndex (choices |> List.findIndex ((=) value))
                          ComboBox.isEnabled (model.Session.Stage = Offline)
                          ComboBox.onSelectedIndexChanged (fun index ->
                              if index >= 0 && index < choices.Length && choices[index] <> value then
                                  dispatch (EndpointJointToleranceChanged choices[index])) ]
                    :> IView
                    label
                        "All 14 arm joints. Default 0.60 degrees. Disconnect to edit; saves automatically and applies on reconnect."
                        muted
                        12.
                    label
                        "Task completion only. Live tracking, hand position/orientation and clearance checks remain separate."
                        muted
                        12. ] ]
        :> IView

    let connectionSettings (model: Model) dispatch =
        let settings = model.Settings
        let offline = model.Session.Stage = Offline

        let settingsFields =
            [ label "CONNECTION SETTINGS" accent 14.0
              yield! remoteTimeoutSettings settings offline dispatch
              label "Live transport" muted 12.0
              ComboBox.create
                  [ ComboBox.name "RealtimeTransport"
                    ComboBox.dataItems
                        [ "SSH tunnels"
                          "LiveKit · H.265 over Tailscale"
                          "tmo-teleop · QUIC over Tailscale" ]
                    ComboBox.selectedIndex (
                        match settings.Transport with
                        | SshTunnels -> 0
                        | LiveKit -> 1
                        | TmoQuic -> 2
                    )
                    ComboBox.isEnabled offline
                    ComboBox.onSelectedIndexChanged (fun index ->
                        match List.tryItem index [ SshTunnels; LiveKit; TmoQuic ] with
                        | Some mode when mode <> settings.Transport ->
                            dispatch (SettingsChanged { settings with Transport = mode })
                        | _ -> ()) ]
              :> IView
              field "Tailscale host" settings.Host offline false (HostChanged >> dispatch)
              field
                  "User ID · existing Axol Linux username"
                  settings.Username
                  offline
                  false
                  (UsernameChanged >> dispatch)
              field "SSH password" model.Secrets.Password offline true (PasswordChanged >> dispatch)
              CheckBox.create
                  [ CheckBox.content "Use SSH password for sudo"
                    CheckBox.isChecked settings.SameSudoPassword
                    CheckBox.isEnabled offline
                    CheckBox.onIsCheckedChanged (fun args ->
                        match args.Source with
                        | :? CheckBox as box ->
                            dispatch (UseSshPasswordForSudoChanged(box.IsChecked.GetValueOrDefault()))
                        | _ -> ()) ]
              if not settings.SameSudoPassword then
                  field "sudo password" model.Secrets.SudoPassword offline true (SudoPasswordChanged >> dispatch)
              CheckBox.create
                  [ CheckBox.content "Remember password in Windows Credential Manager"
                    CheckBox.isChecked settings.RememberPassword
                    CheckBox.isEnabled offline
                    CheckBox.onIsCheckedChanged (fun args ->
                        match args.Source with
                        | :? CheckBox as box -> dispatch (RememberPasswordChanged(box.IsChecked.GetValueOrDefault()))
                        | _ -> ()) ]
              label
                  $"SSH {settings.SshPort} · local port {settings.LocalPort} → Axol loopback {settings.RemotePort}"
                  muted
                  12.0
              if settings.HostKey <> "" then
                  label ("Trusted SSH key: " + settings.HostKey) muted 11.0
              match model.Session.HostKey with
              | Some challenge ->
                  label
                      (if challenge.Changed then
                           "SSH HOST KEY CHANGED. Verify this fingerprint on Axol before trusting it."
                       else
                           "First connection: verify this SSH fingerprint on Axol before trusting it.")
                      (brush "#FFC77B")
                      13.0

                  label challenge.Fingerprint text 13.0

                  label
                      "On Axol: ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub -E sha256 (use the matching host key if another algorithm is selected)."
                      muted
                      12.0

                  button "Trust this SSH host" offline TrustHostKey dispatch
              | None -> ()
              button "Save settings" offline SaveSettings dispatch ]

        StackPanel.create [ StackPanel.spacing 10.; StackPanel.children settingsFields ] :> IView
