namespace Axol.Client.Tests

open System
open System.IO
open Axol.Client
open Xunit

type private MemoryVault() =
    let mutable values = Map.empty
    member _.Values = values

    interface ICredentialStore with
        member _.Read target = Map.tryFind target values
        member _.Write(target, _, secrets) = values <- Map.add target secrets values
        member _.Delete target = values <- Map.remove target values

module SettingsTests =
    [<Fact>]
    let ``saved preferences contain no passwords and vault scopes credentials`` () =
        let vault = MemoryVault()

        let path =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString(), "settings.json")

        let repository = SettingsRepository(path, vault)

        let settings =
            { ConnectionSettings.defaults with
                Username = "operator" }

        let secrets = LoginSecrets("test-only-ssh-secret", "test-only-sudo-secret")
        repository.Save(settings, secrets)
        let json = File.ReadAllText path
        Assert.DoesNotContain(secrets.Password, json)
        Assert.DoesNotContain(secrets.SudoPassword, json)
        Assert.DoesNotContain(secrets.Password, string secrets)
        let loaded, login = repository.Load()
        Assert.Equal(settings, loaded)
        Assert.Equal(secrets.Password, login.Password)
        Assert.Equal(secrets.SudoPassword, login.SudoPassword)
        Assert.Equal("Axol.Controller/ssh/axol:22/operator", ConnectionSettings.credentialTarget settings)

        repository.Save(
            { settings with
                RememberPassword = false },
            secrets
        )

        Assert.Empty vault.Values
        let _, forgotten = repository.Load()
        Assert.Equal("", forgotten.Password)

    [<Fact>]
    let ``Windows Credential Manager round trips and deletes only a test credential`` () =
        if OperatingSystem.IsWindows() then
            let vault = WindowsCredentialStore() :> ICredentialStore
            let target = "Axol.Controller/tests/" + Guid.NewGuid().ToString()

            try
                vault.Write(target, "test-user", LoginSecrets("dummy-password", "dummy-sudo"))

                let saved =
                    vault.Read target
                    |> Option.defaultWith (fun () -> failwith "Credential was not saved")

                Assert.Equal("dummy-password", saved.Password)
                Assert.Equal("dummy-sudo", saved.SudoPassword)
            finally
                vault.Delete target

            Assert.True((vault.Read target).IsNone)

    [<Theory>]
    [<InlineData("", "SHA256:abc", false)>]
    [<InlineData("SHA256:abc", "SHA256:abc", true)>]
    [<InlineData("SHA256:abc", "SHA256:changed", false)>]
    let ``SSH host pin refuses unknown or changed keys`` expected received accepted =
        Assert.Equal(accepted, HostKeyPolicy.accepts expected received)

    [<Fact>]
    let ``settings reject shell injection and multiline passwords`` () =
        let settings =
            { ConnectionSettings.defaults with
                Username = "operator" }

        Assert.True(
            (ConnectionSettings.validate { settings with Host = "axol;evil" } (LoginSecrets("password", ""))).IsError
        )

        Assert.True((ConnectionSettings.validate settings (LoginSecrets("password\nAXOL_START", ""))).IsError)
