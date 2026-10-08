namespace Axol.Client

open System
open System.IO
open System.Reflection
open System.Text
open System.Threading
open System.Threading.Tasks
open Renci.SshNet
open Renci.SshNet.Common

type HostKeyChallenge =
    { Host: string
      Fingerprint: string
      Changed: bool }

exception HostKeyApprovalRequired of HostKeyChallenge

module HostKeyPolicy =
    let accepts expected received = expected <> "" && expected = received

type IRobotSession =
    abstract StartAsync: CancellationToken -> Task<Uri>
    abstract StopAsync: unit -> Task
    abstract Completion: Task

type CameraAccess = { Endpoint: Uri; Token: string }

type ICameraSession =
    abstract CameraAccess: CameraAccess option

type IArmSession =
    abstract ArmAccess: ArmAccess option

/// SSH and remote process resources live only in this transport boundary.
type SshRobotSession(settings: ConnectionSettings, secrets: LoginSecrets, progress: string -> unit) =
    let mutable client: SshClient option = None
    let mutable forward: ForwardedPortLocal option = None
    let mutable videoClient: SshClient option = None
    let mutable videoForward: ForwardedPortLocal option = None
    let mutable armClient: SshClient option = None
    let mutable armForward: ForwardedPortLocal option = None
    let mutable armAccess: ArmAccess option = None
    let mutable command: SshCommand option = None
    let mutable input: Stream option = None
    let mutable execution: Task option = None
    let mutable pumps: Task array = [||]
    let mutable challenge: HostKeyChallenge option = None
    let mutable cameraAccess: CameraAccess option = None

    let authenticated =
        TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously)

    let ready = TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously)
    let ended = TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously)

    let startSent =
        TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously)

    let completion =
        TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously)

    let output = StringBuilder()
    let inputGate = obj ()

    let safeText (text: string) =
        [ secrets.Password; secrets.SudoPassword ]
        |> List.filter (String.IsNullOrEmpty >> not)
        |> List.fold (fun (value: string) secret -> value.Replace(secret, "<redacted>")) text

    let connectionInfo () =
        let password = new PasswordAuthenticationMethod(settings.Username, secrets.Password)
        let keyboard = new KeyboardInteractiveAuthenticationMethod(settings.Username)

        keyboard.AuthenticationPrompt.Add(fun args ->
            for prompt in args.Prompts do
                if prompt.Request.Contains("password", StringComparison.OrdinalIgnoreCase) then
                    prompt.Response <- secrets.Password)

        let info =
            ConnectionInfo(settings.Host, settings.SshPort, settings.Username, password, keyboard)

        info.Timeout <- TimeSpan.FromSeconds 10.0
        info

    let checkHostKey (args: HostKeyEventArgs) =
        let fingerprint = "SHA256:" + args.FingerPrintSHA256
        args.CanTrust <- HostKeyPolicy.accepts settings.HostKey fingerprint

        if not args.CanTrust then
            challenge <-
                Some
                    { Host = settings.Host
                      Fingerprint = fingerprint
                      Changed = settings.HostKey <> "" }

    let writeLine value =
        lock inputGate (fun () ->
            match input with
            | Some stream ->
                let bytes = Encoding.UTF8.GetBytes(value + "\n")

                try
                    stream.Write(bytes, 0, bytes.Length)
                    stream.Flush()
                finally
                    Array.Clear bytes
            | None -> ())

    let readOutput (stream: Stream) isError =
        task {
            let bytes = Array.zeroCreate<byte> 1024
            let buffer = Array.zeroCreate<char> 1024
            let decoder = Encoding.UTF8.GetDecoder()
            let accumulated = StringBuilder()
            let mutable passwordSent = false
            let mutable reading = true

            while reading do
                let! received = stream.ReadAsync(bytes.AsMemory())
                let count = decoder.GetChars(bytes, 0, received, buffer, 0, false)

                if received = 0 then
                    reading <- false
                else
                    accumulated.Append(buffer, 0, count) |> ignore
                    let text = accumulated.ToString()

                    if isError && text.Contains "__AXOL_SUDO_PASSWORD__" then
                        if passwordSent then
                            ready.TrySetException(IOException "sudo rejected the password. Check Settings.")
                            |> ignore

                            authenticated.TrySetException(IOException "sudo rejected the password. Check Settings.")
                            |> ignore
                        else
                            passwordSent <- true

                            writeLine (
                                if settings.SameSudoPassword then
                                    secrets.Password
                                else
                                    secrets.SudoPassword
                            )

                        accumulated.Clear() |> ignore
                    elif text.Contains '\n' then
                        let last = text.LastIndexOf '\n'
                        let lines = text.Substring(0, last + 1).Split '\n'

                        for line in lines do
                            if line = "SESSION_AUTHENTICATED" then
                                authenticated.TrySetResult() |> ignore
                            elif line.StartsWith "READY " then
                                ready.TrySetResult() |> ignore
                            elif line.StartsWith "SESSION_ENDED " then
                                ended.TrySetResult() |> ignore
                            elif line.StartsWith "VIDEO_SESSION " then
                                if videoForward.IsSome then
                                    cameraAccess <-
                                        Some
                                            { Endpoint = Uri $"ws://127.0.0.1:{settings.LocalPort + 1}/video"
                                              Token = line.Substring("VIDEO_SESSION ".Length) }
                            elif line.StartsWith "ARM_SESSION " then
                                if armForward.IsSome then
                                    armAccess <-
                                        Some
                                            { Endpoint = Uri $"ws://127.0.0.1:{settings.LocalPort + 2}/arms"
                                              Token = line.Substring("ARM_SESSION ".Length) }
                            elif line <> "" then
                                lock output (fun () ->
                                    output.AppendLine(safeText line) |> ignore

                                    if output.Length > 4096 then
                                        output.Remove(0, output.Length - 4096) |> ignore)

                        accumulated.Clear().Append(text.Substring(last + 1)) |> ignore
                    elif accumulated.Length > 8192 then
                        accumulated.Clear() |> ignore
        }
        :> Task

    let connectError (error: exn) =
        match challenge with
        | Some value -> HostKeyApprovalRequired value
        | None -> IOException("SSH connection failed: " + safeText error.Message, error) :> exn

    let sessionEndedError () =
        let details = lock output (fun () -> output.ToString().Trim())
        IOException("Axol session refused or ended. " + details)

    let awaitMarker (marker: Task) (running: Task) (token: CancellationToken) =
        task {
            let! winner = Task.WhenAny([| marker; running |]).WaitAsync(token)

            if winner = running && not marker.IsCompletedSuccessfully then
                return raise (sessionEndedError ())
            else
                do! marker.WaitAsync(token)
        }

    let completeCommand (remote: SshCommand) =
        let status = remote.ExitStatus

        if status.HasValue && status.Value = 0 then
            completion.TrySetResult() |> ignore
        else
            let message =
                "Axol session failed. " + lock output (fun () -> output.ToString().Trim())

            completion.TrySetException(IOException message) |> ignore

    let observe (remote: SshCommand) (running: Task) (readers: Task array) =
        task {
            try
                do! running
                do! Task.WhenAll(readers :> seq<Task>)
                completeCommand remote
            with error ->
                completion.TrySetException error |> ignore
        }
        |> ignore

    interface ICameraSession with
        member _.CameraAccess = cameraAccess

    interface IArmSession with
        member _.ArmAccess = armAccess

    interface IRobotSession with
        member _.Completion = completion.Task

        member _.StartAsync token =
            task {
                match ConnectionSettings.validate settings secrets with
                | Error error -> raise (ArgumentException error)
                | Ok() -> ()

                progress "Signing in to Axol over Tailscale…"
                let ssh = new SshClient(connectionInfo ())
                ssh.HostKeyReceived.Add checkHostKey
                ssh.KeepAliveInterval <- TimeSpan.FromSeconds 5.0
                client <- Some ssh

                try
                    do! ssh.ConnectAsync token
                with error ->
                    raise (connectError error)

                progress "Deploying the adapter; checking the installed SDK and ownership…"
                use sftp = new SftpClient(connectionInfo ())
                sftp.HostKeyReceived.Add checkHostKey

                try
                    do! sftp.ConnectAsync token
                with error ->
                    raise (connectError error)

                let home = sftp.WorkingDirectory.TrimEnd '/'

                if not (home.StartsWith "/") || home.Contains '\'' then
                    raise (IOException "Invalid remote home directory.")

                let mutable directory = home

                for part in [ ".local"; "share"; "axol-controller" ] do
                    directory <- directory + "/" + part

                    if not (sftp.Exists directory) then
                        sftp.CreateDirectory directory

                for file in
                    [ "adapter.py"
                      "session.py"
                      "video_server.py"
                      "arm_interlock.py"
                      "arm_server.py"
                      "arm_planner.py"
                      "axol_arms.urdf"
                      "AXOL_SDK_LICENSE"
                      "axol-mathnet-planner" ] do
                    use source =
                        Assembly.GetExecutingAssembly().GetManifestResourceStream("Axol.Robot." + file)
                        |> Option.ofObj
                        |> Option.defaultWith (fun () -> raise (IOException "Bundled robot adapter is missing."))

                    do! sftp.UploadFileAsync(source, directory + "/" + file, token)

                    if file = "axol-mathnet-planner" then
                        // SSH.NET accepts chmod digits, not the POSIX bitmask.
                        sftp.ChangePermissions(directory + "/" + file, 755s)

                token.ThrowIfCancellationRequested()

                // Complete both SSH handshakes before the control socket starts its timed requests.
                if settings.LocalPort < 65535 && settings.RemotePort < 65535 then
                    progress "Preparing the separate camera tunnel…"
                    let cameraSsh = new SshClient(connectionInfo ())
                    videoClient <- Some cameraSsh
                    cameraSsh.HostKeyReceived.Add checkHostKey
                    cameraSsh.KeepAliveInterval <- TimeSpan.FromSeconds 5.0

                    try
                        do! cameraSsh.ConnectAsync token

                        let cameraPort =
                            new ForwardedPortLocal(
                                "127.0.0.1",
                                uint32 (settings.LocalPort + 1),
                                "127.0.0.1",
                                uint32 (settings.RemotePort + 1)
                            )

                        cameraSsh.AddForwardedPort cameraPort
                        cameraPort.Start()
                        videoForward <- Some cameraPort
                    with
                    | :? OperationCanceledException as error -> raise error
                    | error ->
                        cameraSsh.Dispose()
                        videoClient <- None
                        progress ("Camera tunnel unavailable: " + safeText error.Message)

                if settings.LocalPort <= 65533 && settings.RemotePort <= 65533 then
                    progress "Preparing the separate arm tunnel; motors stay disabled…"
                    let armsSsh = new SshClient(connectionInfo ())
                    armClient <- Some armsSsh
                    armsSsh.HostKeyReceived.Add checkHostKey
                    armsSsh.KeepAliveInterval <- TimeSpan.FromSeconds 5.0
                    do! armsSsh.ConnectAsync token

                    let port =
                        new ForwardedPortLocal(
                            "127.0.0.1",
                            uint32 (settings.LocalPort + 2),
                            "127.0.0.1",
                            uint32 (settings.RemotePort + 2)
                        )

                    armsSsh.AddForwardedPort port
                    port.Start()
                    armForward <- Some port

                let tunnel =
                    new ForwardedPortLocal(
                        "127.0.0.1",
                        uint32 settings.LocalPort,
                        "127.0.0.1",
                        uint32 settings.RemotePort
                    )

                ssh.AddForwardedPort tunnel
                forward <- Some tunnel

                try
                    tunnel.Start()
                with _ ->
                    raise (
                        IOException
                            $"Cannot open local port {settings.LocalPort}. End the older controller or simulator session first."
                    )

                let flags =
                    [ "--sdk-python", settings.SdkPython; "--almond-home", settings.AlmondHome ]
                    |> List.choose (fun (name, value) -> if value = "" then None else Some $" {name} '{value}'")
                    |> String.concat ""

                let remote =
                    ssh.CreateCommand(
                        $"sudo -S -p '__AXOL_SUDO_PASSWORD__' -- python3 -u '{directory}/session.py' run --stdin-control --port {settings.RemotePort}{flags}"
                    )

                command <- Some remote
                let running = remote.ExecuteAsync(CancellationToken.None)
                execution <- Some running
                input <- Some(remote.CreateInputStream())

                pumps <-
                    [| readOutput remote.OutputStream false
                       readOutput remote.ExtendedOutputStream true |]

                observe remote running pumps
                do! awaitMarker authenticated.Task completion.Task token
                token.ThrowIfCancellationRequested()
                progress "Starting the exclusive base session; movement stays disarmed…"
                startSent.TrySetResult() |> ignore
                writeLine "AXOL_START"
                do! awaitMarker ready.Task completion.Task token
                return Uri $"ws://127.0.0.1:{settings.LocalPort}/control"
            }

        member _.StopAsync() =
            task {
                let mutable failure: exn option = None

                try
                    match execution with
                    | Some _ ->
                        progress "Stopping the adapter and restoring Axol’s previous service…"

                        try
                            writeLine "AXOL_STOP"
                        with _ ->
                            ()

                        input |> Option.iter _.Dispose()
                        input <- None
                        do! completion.Task.WaitAsync(TimeSpan.FromSeconds 20.0)

                        if startSent.Task.IsCompletedSuccessfully && not ended.Task.IsCompletedSuccessfully then
                            raise (
                                IOException
                                    "Remote shutdown was not confirmed. Check that the adapter has exited before restoring axol.service."
                            )
                    | None -> ()
                with error ->
                    failure <- Some error

                input |> Option.iter _.Dispose()
                input <- None

                forward
                |> Option.iter (fun port ->
                    try
                        port.Stop()
                        port.Dispose()
                    with _ ->
                        ())

                command |> Option.iter _.Dispose()
                client |> Option.iter _.Dispose()
                videoForward |> Option.iter _.Dispose()
                videoClient |> Option.iter _.Dispose()
                armForward |> Option.iter _.Dispose()
                armClient |> Option.iter _.Dispose()

                match failure with
                | Some error when startSent.Task.IsCompletedSuccessfully ->
                    return
                        raise (
                            IOException("Service restoration could not be confirmed: " + safeText error.Message, error)
                        )
                | _ -> ()
            }
