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

    [<Theory>]
    [<InlineData(100)>]
    [<InlineData(250)>]
    [<InlineData(500)>]
    [<InlineData(1000)>]
    [<InlineData(2000)>]
    let ``remote timeout preferences round trip without motion authority`` milliseconds =
        let vault = MemoryVault()

        let path =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString(), "settings.json")

        let repository = SettingsRepository(path, vault)

        let settings =
            { ConnectionSettings.defaults with
                RemoteTimeoutMilliseconds = milliseconds }

        repository.Save(settings, LoginSecrets("", ""))
        let restored, _ = repository.Load()
        Assert.Equal(milliseconds, restored.RemoteTimeoutMilliseconds)
        Assert.DoesNotContain("authority", File.ReadAllText path, StringComparison.OrdinalIgnoreCase)

    [<Fact>]
    let ``older settings default to 500ms while explicit invalid values remain invalid`` () =
        let path =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString(), "settings.json")

        Directory.CreateDirectory(Path.GetDirectoryName(path) |> Option.ofObj |> Option.get)
        |> ignore

        let repository = SettingsRepository(path, MemoryVault())

        let json =
            System.Text.Json.Nodes.JsonNode.Parse(System.Text.Json.JsonSerializer.Serialize ConnectionSettings.defaults)
            |> Option.ofObj
            |> Option.get

        json.AsObject().Remove("RemoteTimeoutMilliseconds") |> ignore
        json.AsObject().Remove("Transport") |> ignore
        File.WriteAllText(path, json.ToJsonString())
        let restored, _ = repository.Load()
        Assert.Equal(500, restored.RemoteTimeoutMilliseconds)
        Assert.Equal(SshTunnels, restored.Transport)
        json["RemoteTimeoutMilliseconds"] <- System.Text.Json.Nodes.JsonValue.Create(0)
        File.WriteAllText(path, json.ToJsonString())
        let invalid, _ = repository.Load()
        Assert.Equal(0, invalid.RemoteTimeoutMilliseconds)
        Assert.True(RemoteLinkTimeout.create invalid.RemoteTimeoutMilliseconds |> Result.isError)

    [<Fact>]
    let ``legacy LiveKit and pinned QUIC selections survive migration`` () =
        let path =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString(), "settings.json")

        let repository = SettingsRepository(path, MemoryVault())

        repository.Save(
            { ConnectionSettings.defaults with
                Transport = TmoQuic },
            LoginSecrets("", "")
        )

        Assert.Equal(TmoQuic, (repository.Load() |> fst).Transport)

        let old =
            (System.Text.Json.Nodes.JsonNode.Parse(File.ReadAllText path) |> nonNull).AsObject()

        old.Remove("Transport") |> ignore
        old["UseLiveKit"] <- System.Text.Json.Nodes.JsonValue.Create(true)
        File.WriteAllText(path, old.ToJsonString())
        Assert.Equal(LiveKit, (repository.Load() |> fst).Transport)

    [<Fact>]
    let ``LiveKit preference persists without restoring authority`` () =
        let path =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString(), "settings.json")

        let repository = SettingsRepository(path, MemoryVault())

        repository.Save(
            { ConnectionSettings.defaults with
                Transport = LiveKit },
            LoginSecrets("", "")
        )

        let restored, _ = repository.Load()
        Assert.Equal(LiveKit, restored.Transport)
        Assert.DoesNotContain("authority", File.ReadAllText path, StringComparison.OrdinalIgnoreCase)

    [<Fact>]
    let ``remote timeout bounds and transport allowances are explicit`` () =
        for value in [ 99; 2001; System.Int32.MaxValue ] do
            Assert.True(RemoteLinkTimeout.create value |> Result.isError)

        let standard = RemoteLinkTimeout.require 500
        let extended = RemoteLinkTimeout.require 1000
        let congested = RemoteLinkTimeout.require 2000
        Assert.Equal(32, RemoteLinkTimeout.outstandingCapacity standard)
        Assert.Equal(57, RemoteLinkTimeout.outstandingCapacity extended)
        Assert.Equal(107, RemoteLinkTimeout.outstandingCapacity congested)
        Assert.Equal(TimeSpan.FromMilliseconds 750., RemoteLinkTimeout.acknowledgementTimeout standard)
        Assert.Equal(TimeSpan.FromMilliseconds 1250., RemoteLinkTimeout.acknowledgementTimeout extended)
        Assert.Equal(TimeSpan.FromMilliseconds 2250., RemoteLinkTimeout.acknowledgementTimeout congested)


    [<Theory>]
    [<InlineData(0.10)>]
    [<InlineData(0.60)>]
    [<InlineData(0.85)>]
    [<InlineData(1.00)>]
    let ``endpoint tolerance persists independently of authority`` degrees =
        let path =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString(), "settings.json")

        let repository = SettingsRepository(path, MemoryVault())

        repository.Save(
            { ConnectionSettings.defaults with
                TableReadyElbowRadPerSec = 0.020
                EndpointJointToleranceDegrees = degrees
                RemoteTimeoutMilliseconds = 1000 },
            LoginSecrets("", "")
        )

        let restored, _ = repository.Load()
        Assert.Equal(0.020, restored.TableReadyElbowRadPerSec)
        Assert.Equal(degrees, restored.EndpointJointToleranceDegrees)
        Assert.Equal(1000, restored.RemoteTimeoutMilliseconds)
        Assert.DoesNotContain("authority", File.ReadAllText path, StringComparison.OrdinalIgnoreCase)

    [<Fact>]
    let ``legacy endpoint settings default to point six and malformed explicit values stay invalid`` () =
        let path =
            Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString(), "settings.json")

        Directory.CreateDirectory(Path.GetDirectoryName(path) |> Option.ofObj |> Option.get)
        |> ignore

        let repository = SettingsRepository(path, MemoryVault())

        let json =
            System.Text.Json.Nodes.JsonNode.Parse(System.Text.Json.JsonSerializer.Serialize ConnectionSettings.defaults)
            |> Option.ofObj
            |> Option.get

        json.AsObject().Remove("TableReadyElbowRadPerSec") |> ignore
        json.AsObject().Remove("EndpointJointToleranceDegrees") |> ignore
        File.WriteAllText(path, json.ToJsonString())
        let restored, _ = repository.Load()
        Assert.Equal(0.015, restored.TableReadyElbowRadPerSec)
        Assert.Equal(0.60, restored.EndpointJointToleranceDegrees)
        json["EndpointJointToleranceDegrees"] <- System.Text.Json.Nodes.JsonValue.Create(0.)
        File.WriteAllText(path, json.ToJsonString())
        let invalid, _ = repository.Load()

        Assert.True(
            EndpointJointTolerance.create invalid.EndpointJointToleranceDegrees
            |> Result.isError
        )

        for value in [ -0.1; 0.; 0.099; 1.001; Double.NaN; Double.PositiveInfinity ] do
            Assert.True(EndpointJointTolerance.create value |> Result.isError)

        let culture = Globalization.CultureInfo.CurrentCulture

        try
            Globalization.CultureInfo.CurrentCulture <- Globalization.CultureInfo "fr-FR"
            Assert.Equal("0.6", EndpointJointTolerance.format (EndpointJointTolerance.require 0.6))
        finally
            Globalization.CultureInfo.CurrentCulture <- culture
