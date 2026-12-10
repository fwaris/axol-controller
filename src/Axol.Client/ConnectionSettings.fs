namespace Axol.Client

open System
open System.IO
open System.Runtime.InteropServices
open System.Text
open System.Text.Json
open System.Text.RegularExpressions

/// Uniform completion tolerance for all fourteen task arm joints, separate from live tracking.
type EndpointJointTolerance = private EndpointJointTolerance of float

module EndpointJointTolerance =
    let defaults = EndpointJointTolerance 0.60

    let degrees (EndpointJointTolerance value) : float = value

    let create (value: float) : Result<EndpointJointTolerance, string> =
        if Double.IsFinite value && value >= 0.10 && value <= 1.00 then
            Ok(EndpointJointTolerance value)
        else
            Error "Maximum endpoint angular error must be between 0.10 and 1.00 degrees."

    let require (value: float) : EndpointJointTolerance =
        create value
        |> Result.defaultWith (fun reason -> invalidArg (nameof value) reason)

    let format (value: EndpointJointTolerance) : string =
        (degrees value).ToString("R", Globalization.CultureInfo.InvariantCulture)

type LoginSecrets(password: string, sudoPassword: string) =
    member _.Password = password
    member _.SudoPassword = sudoPassword
    override _.ToString() = "<credentials>"

[<System.Text.Json.Serialization.JsonConverter(typeof<TransportModeConverter>)>]
type TransportMode =
    | SshTunnels
    | LiveKit
    | TmoQuic

and TransportModeConverter() =
    inherit System.Text.Json.Serialization.JsonConverter<TransportMode>()

    override _.Read(reader, _, _) =
        match reader.GetString() with
        | "ssh" -> SshTunnels
        | "livekit" -> LiveKit
        | "tmo-quic" -> TmoQuic
        | _ -> raise (JsonException "Unknown controller transport")

    override _.Write(writer, mode, _) =
        writer.WriteStringValue(
            match mode with
            | SshTunnels -> "ssh"
            | LiveKit -> "livekit"
            | TmoQuic -> "tmo-quic"
        )

type ConnectionSettings =
    { Host: string
      Transport: TransportMode
      Username: string
      SshPort: int
      LocalPort: int
      RemotePort: int
      RemoteTimeoutMilliseconds: int
      TableReadyElbowRadPerSec: float
      LiveTrackingTenths: int
      EndpointJointToleranceDegrees: float
      RememberPassword: bool
      SameSudoPassword: bool
      HostKey: string
      SdkPython: string
      AlmondHome: string }

module ConnectionSettings =
    let defaults =
        { Host = "axol"
          Transport = SshTunnels
          Username = ""
          SshPort = 22
          LocalPort = 8766
          TableReadyElbowRadPerSec = Axol.Motion.TableReadyElbowSpeed.defaults
          LiveTrackingTenths = 20
          RemotePort = 8766
          RemoteTimeoutMilliseconds = RemoteLinkTimeout.milliseconds RemoteLinkTimeout.defaults
          EndpointJointToleranceDegrees = EndpointJointTolerance.degrees EndpointJointTolerance.defaults
          RememberPassword = true
          SameSudoPassword = true
          HostKey = ""
          SdkPython = ""
          AlmondHome = "" }

    let credentialTarget settings =
        $"Axol.Controller/ssh/{settings.Host.ToLowerInvariant()}:{settings.SshPort}/{settings.Username}"

    let validate settings (secrets: LoginSecrets) =
        if not (Regex.IsMatch(settings.Host, "^[a-zA-Z0-9][a-zA-Z0-9.-]*$")) then
            Error "Enter a Tailscale hostname or IPv4 address."
        elif not (Regex.IsMatch(settings.Username, "^[a-z_][a-z0-9_-]*$")) then
            Error "Enter the existing Axol Linux user ID."
        elif
            [ settings.SshPort; settings.LocalPort; settings.RemotePort ]
            |> List.exists (fun p -> p < 1 || p > 65535)
        then
            Error "Ports must be between 1 and 65535."
        elif RemoteLinkTimeout.create settings.RemoteTimeoutMilliseconds |> Result.isError then
            Error "Remote link timeout must be between 100 and 2,000 ms."
        elif not (List.contains settings.TableReadyElbowRadPerSec Axol.Motion.TableReadyElbowSpeed.choices) then
            Error "Select a supported Table Ready elbow speed."
        elif settings.LiveTrackingTenths < 10 || settings.LiveTrackingTenths > 30 then
            Error "Live tracking tolerance must be between 1 and 3 degrees."
        elif
            EndpointJointTolerance.create settings.EndpointJointToleranceDegrees
            |> Result.isError
        then
            Error "Maximum endpoint angular error must be between 0.10 and 1.00 degrees."
        elif String.IsNullOrEmpty secrets.Password then
            Error "Enter the SSH password in Settings."
        elif not settings.SameSudoPassword && String.IsNullOrEmpty secrets.SudoPassword then
            Error "Enter the sudo password or select Use SSH password for sudo."
        elif
            [ secrets.Password; secrets.SudoPassword ]
            |> List.exists (fun p -> p.Contains '\n' || p.Contains '\r')
        then
            Error "Passwords cannot contain line breaks."
        elif
            [ settings.SdkPython; settings.AlmondHome ]
            |> List.exists (fun p -> p <> "" && not (Regex.IsMatch(p, "^/[a-zA-Z0-9_./-]+$")))
        then
            Error "SDK paths must be absolute Linux paths without spaces or shell metacharacters."
        else
            Ok()

type ICredentialStore =
    abstract Read: string -> LoginSecrets option
    abstract Write: string * string * LoginSecrets -> unit
    abstract Delete: string -> unit

[<Struct; StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)>]
type private NativeCredential =
    val mutable Flags: uint32
    val mutable Type: uint32
    val mutable TargetName: string
    val mutable Comment: string
    val mutable LastWritten: int64
    val mutable BlobSize: uint32
    val mutable Blob: nativeint
    val mutable Persist: uint32
    val mutable AttributeCount: uint32
    val mutable Attributes: nativeint
    val mutable TargetAlias: string
    val mutable UserName: string

module private CredentialApi =
    [<DllImport("advapi32.dll", EntryPoint = "CredWriteW", CharSet = CharSet.Unicode, SetLastError = true)>]
    extern bool write(NativeCredential& credential, uint32 flags)

    [<DllImport("advapi32.dll", EntryPoint = "CredReadW", CharSet = CharSet.Unicode, SetLastError = true)>]
    extern bool read(string target, uint32 kind, uint32 flags, nativeint& credential)

    [<DllImport("advapi32.dll", EntryPoint = "CredDeleteW", CharSet = CharSet.Unicode, SetLastError = true)>]
    extern bool delete(string target, uint32 kind, uint32 flags)

    [<DllImport("advapi32.dll")>]
    extern void CredFree(nativeint credential)

type WindowsCredentialStore() =
    interface ICredentialStore with
        member _.Read target =
            let mutable pointer = 0n

            if CredentialApi.read (target, 1u, 0u, &pointer) then
                try
                    let credential =
                        Marshal.PtrToStructure(pointer, typeof<NativeCredential>)
                        |> unbox<NativeCredential>

                    let bytes = Array.zeroCreate<byte> (int credential.BlobSize)

                    try
                        Marshal.Copy(credential.Blob, bytes, 0, bytes.Length)

                        let values =
                            JsonSerializer.Deserialize<string array>(bytes)
                            |> Option.ofObj
                            |> Option.defaultWith (fun () -> failwith "Invalid saved credentials.")

                        if values.Length <> 2 then
                            failwith "Invalid saved credentials."

                        Some(LoginSecrets(values[0], values[1]))
                    finally
                        Array.Clear bytes
                finally
                    CredentialApi.CredFree pointer
            elif Marshal.GetLastWin32Error() = 1168 then
                None
            else
                raise (
                    System.ComponentModel.Win32Exception(
                        Marshal.GetLastWin32Error(),
                        "Cannot read Axol saved credentials."
                    )
                )

        member _.Write(target, username, secrets) =
            let bytes =
                JsonSerializer.SerializeToUtf8Bytes [| secrets.Password; secrets.SudoPassword |]

            if bytes.Length > 2560 then
                invalidArg "secrets" "Saved credentials exceed Windows Credential Manager's size limit."

            let pointer = Marshal.AllocHGlobal bytes.Length

            try
                Marshal.Copy(bytes, 0, pointer, bytes.Length)
                let mutable credential = Unchecked.defaultof<NativeCredential>
                credential.Type <- 1u
                credential.TargetName <- target
                credential.UserName <- username
                credential.Comment <- "Axol controller SSH and sudo credentials"
                credential.BlobSize <- uint32 bytes.Length
                credential.Blob <- pointer
                credential.Persist <- 2u

                if not (CredentialApi.write (&credential, 0u)) then
                    raise (
                        System.ComponentModel.Win32Exception(
                            Marshal.GetLastWin32Error(),
                            "Cannot save Axol credentials."
                        )
                    )
            finally
                Array.Clear bytes
                Marshal.Copy(bytes, 0, pointer, bytes.Length)
                Marshal.FreeHGlobal pointer

        member _.Delete target =
            if
                not (CredentialApi.delete (target, 1u, 0u))
                && Marshal.GetLastWin32Error() <> 1168
            then
                raise (
                    System.ComponentModel.Win32Exception(
                        Marshal.GetLastWin32Error(),
                        "Cannot remove Axol saved credentials."
                    )
                )

type SettingsRepository(path: string, vault: ICredentialStore) =
    member _.Load() =
        let settings =
            if File.Exists path then
                let json = File.ReadAllText path

                let restored =
                    JsonSerializer.Deserialize<ConnectionSettings>(json)
                    |> Option.ofObj
                    |> Option.defaultWith (fun () -> failwith "Invalid saved settings.")

                use document = JsonDocument.Parse json

                let restored =
                    match document.RootElement.TryGetProperty "Transport" with
                    | true, value when value.ValueKind = JsonValueKind.String -> restored
                    | true, _ -> raise (JsonException "Invalid controller transport")
                    | _ ->
                        let legacy =
                            match document.RootElement.TryGetProperty "UseLiveKit" with
                            | true, flag -> flag.GetBoolean()
                            | _ -> false

                        { restored with
                            Transport = if legacy then LiveKit else SshTunnels }

                let restored =
                    match document.RootElement.TryGetProperty "RemoteTimeoutMilliseconds" with
                    | false, _ ->
                        { restored with
                            RemoteTimeoutMilliseconds = RemoteLinkTimeout.milliseconds RemoteLinkTimeout.defaults }
                    | _ -> restored

                let restored =
                    match document.RootElement.TryGetProperty "LiveTrackingTenths" with
                    | false, _ ->
                        { restored with
                            LiveTrackingTenths = ConnectionSettings.defaults.LiveTrackingTenths }
                    | _ -> restored

                let restored =
                    match document.RootElement.TryGetProperty "TableReadyElbowRadPerSec" with
                    | false, _ ->
                        { restored with
                            TableReadyElbowRadPerSec = Axol.Motion.TableReadyElbowSpeed.defaults }
                    | _ -> restored

                match document.RootElement.TryGetProperty "EndpointJointToleranceDegrees" with
                | false, _ ->
                    { restored with
                        EndpointJointToleranceDegrees = EndpointJointTolerance.degrees EndpointJointTolerance.defaults }
                | _ -> restored
            else
                ConnectionSettings.defaults

        let secrets =
            if settings.RememberPassword && settings.Username <> "" then
                vault.Read(ConnectionSettings.credentialTarget settings)
                |> Option.defaultValue (LoginSecrets("", ""))
            else
                LoginSecrets("", "")

        settings, secrets

    member _.Save(settings: ConnectionSettings, secrets: LoginSecrets) =
        Directory.CreateDirectory(
            Path.GetDirectoryName path
            |> Option.ofObj
            |> Option.defaultWith (fun () -> invalidArg "path" "Settings require an absolute path.")
        )
        |> ignore

        let temporary = path + ".new"
        File.WriteAllText(temporary, JsonSerializer.Serialize(settings, JsonSerializerOptions(WriteIndented = true)))
        File.Move(temporary, path, true)

        if settings.RememberPassword && settings.Username <> "" then
            vault.Write(ConnectionSettings.credentialTarget settings, settings.Username, secrets)
        elif settings.Username <> "" then
            vault.Delete(ConnectionSettings.credentialTarget settings)

    static member Default() =
        SettingsRepository(
            Path.Combine(
                Environment.GetFolderPath Environment.SpecialFolder.LocalApplicationData,
                "Axol.Controller",
                "settings.json"
            ),
            WindowsCredentialStore()
        )
