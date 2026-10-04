namespace Axol.Controller.Tests

open Avalonia.Input
open Axol.Client
open Axol.Controller
open Xunit

module ControllerTests =
    let private offlineModel () =
        ControllerState.init
            { ConnectionSettings.defaults with
                Username = "operator" }
            (LoginSecrets("dummy-password", ""))
            false
            None

    [<Fact>]
    let ``connect creates an effect without mutating the application model`` () =
        let initial = offlineModel ()
        let updated, effects = ControllerState.update Connect initial
        Assert.Equal(Offline, updated.Session.Stage)
        Assert.Equal(ConnectionState.Offline, initial.Runtime.Connection)

        match effects with
        | [ ConnectSession(settings, secrets, false) ] ->
            Assert.Equal("operator", settings.Username)
            Assert.Equal("dummy-password", secrets.Password)
        | _ -> failwith "Connect must produce a typed session effect"

    [<Fact>]
    let ``changing robot identity clears the password and stale host pin`` () =
        let initial =
            { offlineModel () with
                Settings =
                    { ConnectionSettings.defaults with
                        Username = "operator"
                        HostKey = "SHA256:old" } }

        let changed, _ =
            ControllerState.update
                (SettingsChanged
                    { initial.Settings with
                        Host = "another-robot" })
                initial

        Assert.Equal("", changed.Secrets.Password)
        Assert.Equal("", changed.Settings.HostKey)

    [<Fact>]
    let ``settings editing is rejected while a robot session owns the base`` () =
        let initial =
            { offlineModel () with
                Session = Connected }

        let changed, effects = ControllerState.update (PasswordChanged "different") initial
        Assert.Equal(initial.Secrets.Password, changed.Secrets.Password)
        Assert.Empty effects
        let opened, effects = ControllerState.update ToggleSettings initial
        Assert.True opened.SettingsOpen

        match effects with
        | [ StopWheels ] -> ()
        | _ -> failwith "Opening Settings must disarm"

    [<Theory>]
    [<InlineData(false, false, false)>]
    [<InlineData(true, true, false)>]
    [<InlineData(true, false, true)>]
    let ``deactivation minimization and text entry prohibit driving`` active minimized editing =
        Assert.False(
            ControllerPolicy.canDrive
                { Active = active
                  Minimized = minimized
                  EditingText = editing }
        )

    [<Fact>]
    let ``active nonediting window permits driving`` () =
        Assert.True(
            ControllerPolicy.canDrive
                { Active = true
                  Minimized = false
                  EditingText = false }
        )

    [<Fact>]
    let ``keys use Jelly left positive conventions`` () =
        Assert.Equal(Some DriveKey.Left, Keyboard.driveKey Key.A)
        Assert.Equal(Some DriveKey.Counterclockwise, Keyboard.driveKey Key.Q)
        Assert.Equal(Some DriveKey.Deadman, Keyboard.driveKey Key.RightShift)

    [<Fact>]
    let ``offline app cannot arm`` () =
        Assert.False(ControllerPolicy.canArm RuntimeSnapshot.offline)
