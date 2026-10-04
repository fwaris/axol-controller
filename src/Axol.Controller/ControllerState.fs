namespace Axol.Controller

open System
open Axol.Client
open Elmish

type InputContext =
    { Active: bool
      Minimized: bool
      EditingText: bool }

module ControllerPolicy =
    let canDrive context =
        context.Active && not context.Minimized && not context.EditingText

    let canArm snapshot =
        snapshot.Connection = ConnectionState.Connected
        && (snapshot.Robot
            |> Option.exists (fun robot -> not robot.Armed && robot.Fault.IsNone))

type Model =
    { Settings: ConnectionSettings
      Secrets: LoginSecrets
      SettingsOpen: bool
      Simulation: bool
      Session: SessionSnapshot
      Runtime: RuntimeSnapshot
      Error: string option }

type Msg =
    | SettingsChanged of ConnectionSettings
    | PasswordChanged of string
    | SudoPasswordChanged of string
    | ToggleSettings
    | SaveSettings
    | TrustHostKey
    | SessionChanged of SessionSnapshot
    | RuntimeChanged of RuntimeSnapshot
    | ActionFinished of Result<unit, string>
    | Connect
    | Arm
    | Stop
    | Disconnect
    | InputRejected of string

type ControllerEffect =
    | SavePreferences of ConnectionSettings * LoginSecrets
    | ConnectSession of ConnectionSettings * LoginSecrets * simulation: bool
    | DisconnectSession
    | ArmWheels
    | StopWheels

/// Pure immutable application update. Only the effect interpreter touches resources.
module ControllerState =
    let init settings (secrets: LoginSecrets) simulation error =
        { Settings = settings
          Secrets = secrets
          SettingsOpen = not simulation && secrets.Password = ""
          Simulation = simulation
          Session = SessionSnapshot.offline
          Runtime = RuntimeSnapshot.offline
          Error = error }

    let update message (model: Model) : Model * ControllerEffect list =
        match message with
        | SettingsChanged value when model.Session.Stage = Offline ->
            let identityChanged =
                value.Host <> model.Settings.Host
                || value.Username <> model.Settings.Username
                || value.SshPort <> model.Settings.SshPort

            let settings =
                if value.Host <> model.Settings.Host || value.SshPort <> model.Settings.SshPort then
                    { value with HostKey = "" }
                else
                    value

            { model with
                Settings = settings
                Secrets =
                    if identityChanged then
                        LoginSecrets("", "")
                    else
                        model.Secrets },
            []
        | PasswordChanged value when model.Session.Stage = Offline ->
            { model with
                Secrets = LoginSecrets(value, model.Secrets.SudoPassword) },
            []
        | SudoPasswordChanged value when model.Session.Stage = Offline ->
            { model with
                Secrets = LoginSecrets(model.Secrets.Password, value) },
            []
        | ToggleSettings ->
            { model with
                SettingsOpen = not model.SettingsOpen },
            [ StopWheels ]
        | SaveSettings when model.Session.Stage = Offline -> model, [ SavePreferences(model.Settings, model.Secrets) ]
        | TrustHostKey when model.Session.Stage = Offline ->
            match model.Session.HostKey with
            | Some challenge when challenge.Host = model.Settings.Host ->
                let settings =
                    { model.Settings with
                        HostKey = challenge.Fingerprint }

                { model with
                    Settings = settings
                    Session =
                        Disconnected(SessionSnapshot.feedback "SSH host trusted. Click Connect to sign in." None None)
                    Error = None },
                [ SavePreferences(settings, model.Secrets) ]
            | _ ->
                { model with
                    Error = Some "No SSH host fingerprint is awaiting approval." },
                []
        | RuntimeChanged value -> { model with Runtime = value }, []
        | SessionChanged value ->
            { model with
                Session = value
                SettingsOpen = model.SettingsOpen || value.HostKey.IsSome },
            []
        | InputRejected error
        | ActionFinished(Error error) -> { model with Error = Some error }, []
        | ActionFinished(Ok()) -> { model with Error = None }, []
        | Connect when model.Session.Stage = Offline ->
            let valid =
                if model.Simulation then
                    Ok()
                else
                    ConnectionSettings.validate model.Settings model.Secrets

            match valid with
            | Error error ->
                { model with
                    Error = Some error
                    SettingsOpen = true },
                []
            | Ok() -> { model with Error = None }, [ ConnectSession(model.Settings, model.Secrets, model.Simulation) ]
        | Arm when model.Session.Stage = Ready -> model, [ ArmWheels ]
        | Arm ->
            { model with
                Error = Some "Wait for the robot connection before arming." },
            []
        | Stop -> { model with Error = None }, [ StopWheels ]
        | Disconnect -> model, [ StopWheels; DisconnectSession ]
        | _ -> model, []

module ControllerEffects =
    let initialize (repository: SettingsRepository) simulation () =
        let settings, secrets, error =
            try
                let settings, secrets = repository.Load() in settings, secrets, None
            with failure ->
                ConnectionSettings.defaults, LoginSecrets("", ""), Some failure.Message

        let env name fallback =
            Environment.GetEnvironmentVariable name
            |> Option.ofObj
            |> Option.filter ((<>) "")
            |> Option.defaultValue fallback

        let envPort name fallback =
            match Int32.TryParse(env name (string fallback)) with
            | true, value -> value
            | _ -> fallback

        let host = env "AXOL_HOST" settings.Host

        let seeded =
            { settings with
                Host = host
                HostKey = if host = settings.Host then settings.HostKey else ""
                Username = env "AXOL_USERNAME" settings.Username
                LocalPort = envPort "AXOL_LOCAL_PORT" settings.LocalPort
                RemotePort = envPort "AXOL_REMOTE_PORT" settings.RemotePort
                SdkPython = env "AXOL_SDK_PYTHON" settings.SdkPython
                AlmondHome = env "AXOL_ALMOND_HOME" settings.AlmondHome }

        let secrets =
            if ConnectionSettings.credentialTarget seeded = ConnectionSettings.credentialTarget settings then
                secrets
            else
                LoginSecrets("", "")

        ControllerState.init seeded secrets simulation error, Cmd.none

    let update
        (runtime: ControllerRuntime)
        (connection: ManagedConnection)
        (repository: SettingsRepository)
        message
        model
        =
        let model, effects = ControllerState.update message model

        let command effect =
            Cmd.OfTask.perform
                (fun () ->
                    task {
                        try
                            match effect with
                            | SavePreferences(settings, secrets) ->
                                repository.Save(settings, secrets)
                                return Ok()
                            | ConnectSession(settings, secrets, simulation) ->
                                if not simulation then
                                    repository.Save(settings, secrets)

                                return connection.Connect(settings, secrets)
                            | DisconnectSession ->
                                do! connection.DisconnectAsync()
                                return Ok()
                            | ArmWheels -> return runtime.Arm()
                            | StopWheels ->
                                runtime.Stop()
                                return Ok()
                        with error ->
                            return Error error.Message
                    })
                ()
                ActionFinished

        model, effects |> List.map command |> Cmd.batch
