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
              Button.onClick (fun _ -> dispatch message) ]

    let private field title value enabled password changed : IView =
        StackPanel.create
            [ StackPanel.spacing 5.0
              StackPanel.children
                  [ label title muted 13.0
                    TextBox.create
                        [ TextBox.text value
                          TextBox.isEnabled enabled
                          TextBox.passwordChar (if password then '●' else Char.MinValue)
                          TextBox.onTextChanged changed ] ] ]

    let view model dispatch =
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
              field "Tailscale host" settings.Host offline false (fun value ->
                  dispatch (SettingsChanged { settings with Host = value }))
              field "User ID · existing Axol Linux username" settings.Username offline false (fun value ->
                  dispatch (SettingsChanged { settings with Username = value }))
              field "SSH password" model.Secrets.Password offline true (PasswordChanged >> dispatch)
              CheckBox.create
                  [ CheckBox.content "Use SSH password for sudo"
                    CheckBox.isChecked settings.SameSudoPassword
                    CheckBox.isEnabled offline
                    CheckBox.onIsCheckedChanged (fun args ->
                        match args.Source with
                        | :? CheckBox as box ->
                            dispatch (
                                SettingsChanged
                                    { settings with
                                        SameSudoPassword = box.IsChecked.GetValueOrDefault() }
                            )
                        | _ -> ()) ]
              if not settings.SameSudoPassword then
                  field "sudo password" model.Secrets.SudoPassword offline true (SudoPasswordChanged >> dispatch)
              CheckBox.create
                  [ CheckBox.content "Remember password in Windows Credential Manager"
                    CheckBox.isChecked settings.RememberPassword
                    CheckBox.isEnabled offline
                    CheckBox.onIsCheckedChanged (fun args ->
                        match args.Source with
                        | :? CheckBox as box ->
                            dispatch (
                                SettingsChanged
                                    { settings with
                                        RememberPassword = box.IsChecked.GetValueOrDefault() }
                            )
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
                                        label "Manual base controller" text 30.0
                                        label
                                            (if model.Simulation then
                                                 "SIMULATION · no hardware connected"
                                             else
                                                 "REAL ROBOT · SSH over Tailscale")
                                            (if model.Simulation then brush "#FFC77B" else accent)
                                            15.0
                                        card
                                            [ label connectionText accent 15.0
                                              label model.Session.Progress muted 13.0
                                              label
                                                  (if model.Simulation then
                                                       "Explicit simulator connection"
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
                                              label (String.concat "\n" faults) (brush "#FF9C9C") 14.0 ]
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
                                                  13.0 ] ] ]
                        ) ]
              ) ]
