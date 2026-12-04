namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Reflection
open System.Text
open System.Text.Json
open System.Threading
open System.Threading.Tasks
open Renci.SshNet
open Renci.SshNet.Common
open Axol.Motion

type HostKeyChallenge =
    { Host: string
      Fingerprint: string
      Changed: bool }

exception HostKeyApprovalRequired of HostKeyChallenge

module HostKeyPolicy =
    let accepts expected received = expected <> "" && expected = received

module RobotTransportDiagnostics =
    let transportFailure (reason: string) : string =
        let matched =
            System.Text.RegularExpressions.Regex.Match(reason, @"^LiveKit (control|media|bulk|media_peer) failure: ")

        let source =
            if matched.Success then
                matched.Groups[1].Value
            else
                "session"

        let code =
            if reason.Contains("LiveKit video offer rejected: ", StringComparison.Ordinal) then
                "video_offer_rejected"
            elif reason.Contains("Robot LiveKit participant disconnected", StringComparison.Ordinal) then
                "participant_disconnected"
            elif reason.Contains("LiveKit receive backlog exceeded", StringComparison.Ordinal) then
                "receive_backlog"
            elif reason.Contains("frame lacks capture identity", StringComparison.Ordinal) then
                "video_capture_identity_missing"
            elif reason.Contains("Invalid native H.265 capture binding or pixels", StringComparison.Ordinal) then
                "video_capture_binding_invalid"
            elif reason.Contains("Native LiveKit negotiated ", StringComparison.Ordinal) then
                "video_codec_mismatch"
            elif reason.Contains("Native LiveKit video track ended", StringComparison.Ordinal) then
                "video_track_ended"
            elif reason.Contains("reconnecting", StringComparison.Ordinal) then
                "reconnecting"
            elif reason.Contains("disconnected:", StringComparison.Ordinal) then
                "disconnected"
            else
                "link_failed"

        $"LiveKit transport failure: component={source} code={code}"

    let sessionFailure (reason: string) =
        let backlog =
            System.Text.RegularExpressions.Regex.Match(
                reason,
                @"\A(QUIC|LiveKit) receive backlog exceeded: /(control|arms|authority|stream|task-plan|planner|policy|depth)\z"
            )

        if backlog.Success then
            Some
                $"{backlog.Groups[1].Value} transport failure: component={backlog.Groups[2].Value} code=receive_backlog"
        elif reason.StartsWith("LiveKit ", StringComparison.Ordinal) then
            Some(transportFailure reason)
        elif reason.Contains("Base acknowledgement timed out", StringComparison.Ordinal) then
            Some "Base transport failure: code=acknowledgement_timeout"
        else
            None

    /// Only the bridge's fixed machine fields may enter the desktop rolling log.
    let bridgeFailure (line: string) : string option =
        if
            System.Text.RegularExpressions.Regex.IsMatch(
                line,
                @"^LiveKit bridge operation failed: purpose=(control|media|bulk) operation=[a-zA-Z_][a-zA-Z0-9_]{0,63} code=[a-zA-Z_][a-zA-Z0-9_]{0,63}$"
            )
        then
            Some line
        else
            None

type IRobotSession =
    abstract StartAsync: CancellationToken -> Task<Uri>
    abstract StopAsync: unit -> Task
    abstract Completion: Task

type CameraAccess = { Endpoint: Uri; Token: string }

type ICameraSession =
    abstract CameraAccess: CameraAccess option

type IArmSession =
    abstract ArmAccess: ArmAccess option

/// Hash on the robot rather than downloading the large planner to check it.
type SshArtifactStore(ssh: SshClient, sftp: SftpClient, directory: string) =
    let quote (value: string) =
        "'" + value.Replace("'", "'\"'\"'") + "'"

    let path name = directory + "/" + name

    let inspectScript =
        """# AXOL_DEPLOYMENT_INSPECT_V1
import hashlib,json,sys
from pathlib import Path
result={}
for name in sys.argv[2:]:
 p=Path(sys.argv[1])/name
 if p.is_symlink(): raise RuntimeError('Adapter symlinks are not supported')
 if p.is_file():
  digest=hashlib.sha256()
  with p.open('rb') as f:
   for chunk in iter(lambda:f.read(1048576),b''): digest.update(chunk)
  result[name]={'length':p.stat().st_size,'sha256':digest.hexdigest(),'executable':bool(p.stat().st_mode & 0o111)}
print(json.dumps(result))
"""

    interface IArtifactStore with
        member _.Inspect(names, token) =
            task {
                let arguments = (directory :: names) |> List.map quote |> String.concat " "

                use command =
                    ssh.CreateCommand("python3 -c " + quote inspectScript + " " + arguments)

                command.CommandTimeout <- TimeSpan.FromSeconds 15.0
                do! command.ExecuteAsync token

                if command.ExitStatus <> Nullable 0 then
                    raise (IOException "Cannot verify remote adapter hashes; no deployment committed.")

                use document = JsonDocument.Parse command.Result

                return
                    document.RootElement.EnumerateObject()
                    |> Seq.map (fun item ->
                        item.Name,
                        { Length = item.Value.GetProperty("length").GetInt64()
                          Sha256 =
                            item.Value.GetProperty("sha256").GetString()
                            |> Option.ofObj
                            |> Option.defaultWith (fun () -> raise (IOException "Missing remote SHA256."))
                          Executable = item.Value.GetProperty("executable").GetBoolean() })
                    |> Map.ofSeq
            }

        member _.Upload(name, stream, token) =
            sftp.UploadFileAsync(stream, path name, token)

        member _.Commit(temporary, destination, executable) =
            if executable then
                sftp.ChangePermissions(path temporary, 755s)

            // OpenSSH POSIX rename replaces the destination atomically, including on reconnect.
            sftp.RenameFile(path temporary, path destination, true)

        member _.DeleteTemporary name =
            if sftp.Exists(path name) then
                sftp.DeleteFile(path name)

module NativeJog =
    // Use the same ownership lock as the managed adapter. Only trust the
    // loopback HTTPS listener inside the already pinned SSH connection.
    let private startCommand simulation =
        let simulated = if simulation then "true" else "false"

        """
        sudo -S -p '' -- /usr/bin/flock -n -E 75 /run/axol-controller.lock /bin/sh -c '
            test ! -e /run/axol-controller-state.json || exit 76
            /usr/bin/systemctl is-active --quiet axol.service || exit 77
            exec /usr/bin/curl --silent --show-error --fail-with-body --noproxy "*" \
                --insecure --connect-timeout 3 --max-time 15 \
                --header "Content-Type: application/json" \
                --data "{\"op\":\"jog\",\"args\":{\"sim\":SIMULATION,\"arms\":true}}" \
                https://127.0.0.1:8001/api/op/start
        '
        """
            .ReplaceLineEndings("\n")
            .Replace("SIMULATION", simulated)

    let private statusCommand =
        "/usr/bin/curl --silent --show-error --fail --noproxy '*' --insecure --connect-timeout 3 --max-time 5 https://127.0.0.1:8001/api/op/status"

    let private unconfirmed =
        "Jog startup was not confirmed. Check Operations in the Almond web panel before retrying."

    let private property (name: string) (value: JsonElement) =
        match value.ValueKind with
        | JsonValueKind.Object ->
            match value.TryGetProperty name with
            | true, field -> Some field
            | _ -> None
        | _ -> None

    let private text name value =
        property name value
        |> Option.filter (fun field -> field.ValueKind = JsonValueKind.String)
        |> Option.bind (fun field -> field.GetString() |> Option.ofObj)

    let private readReply (body: string) parse =
        try
            use document = JsonDocument.Parse body
            parse document.RootElement
        with :? JsonException ->
            Error unconfirmed

    let private accepted status body =
        match status with
        | 75
        | 76 -> Error "The managed adapter still owns the robot. Wait for disconnect to finish before starting Jog."
        | 77 -> Error "Almond’s service is offline. Check that it was restored after disconnecting."
        | _ ->
            readReply body (fun result ->
                match status, text "id" result, text "status" result, text "error" result with
                | 0, Some id, Some("starting" | "running"), None -> Ok id
                | _, _, _, Some reason -> Error reason
                | _ -> Error unconfirmed)

    let private readiness id body =
        readReply body (fun result ->
            match property "session" result with
            | Some session when text "id" session = Some id ->
                match text "status" session, text "error" session with
                | _, Some reason -> Error reason
                | Some("starting" | "running"), None ->
                    property "progress" session
                    |> Option.bind (property "ready")
                    |> Option.exists (fun ready -> ready.ValueKind = JsonValueKind.True)
                    |> Ok
                | _ -> Error "Almond Jog stopped before it was ready. Check its operation log in the web panel."
            | _ -> Error "The Almond Jog session changed before it was ready.")

    let private waitForReady (ssh: SshClient) id (token: CancellationToken) =
        let timer = Stopwatch.StartNew()

        let rec poll () =
            task {
                use command = ssh.CreateCommand statusCommand
                do! command.ExecuteAsync token

                match readiness id command.Result with
                | Ok true -> return Ok()
                | Error reason -> return Error reason
                | Ok false when timer.Elapsed >= TimeSpan.FromSeconds 40. -> return Error unconfirmed
                | Ok false ->
                    do! Task.Delay(TimeSpan.FromSeconds 1., token)
                    return! poll ()
            }

        poll ()

    let private startOperation simulation (settings: ConnectionSettings) (secrets: LoginSecrets) =
        task {
            match ConnectionSettings.validate settings secrets with
            | Error reason -> return Error reason
            | Ok() ->
                use budget = new CancellationTokenSource(TimeSpan.FromSeconds 70.)

                let authentication =
                    new PasswordAuthenticationMethod(settings.Username, secrets.Password)

                let info =
                    ConnectionInfo(settings.Host, settings.SshPort, settings.Username, authentication)

                info.Timeout <- TimeSpan.FromSeconds 8.
                use ssh = new SshClient(info)

                ssh.HostKeyReceived.Add(fun args ->
                    args.CanTrust <- HostKeyPolicy.accepts settings.HostKey ("SHA256:" + args.FingerPrintSHA256))

                do! ssh.ConnectAsync budget.Token
                use command = ssh.CreateCommand(startCommand simulation)
                let execution = command.ExecuteAsync budget.Token
                use input = command.CreateInputStream()

                let password =
                    if settings.SameSudoPassword then
                        secrets.Password
                    else
                        secrets.SudoPassword

                let bytes = Encoding.UTF8.GetBytes(password + "\n")

                try
                    do! input.WriteAsync(bytes.AsMemory(), budget.Token)
                    do! input.FlushAsync budget.Token
                finally
                    Array.Clear bytes

                do! execution

                match accepted (command.ExitStatus.GetValueOrDefault(-1)) command.Result with
                | Error reason -> return Error reason
                | Ok id -> return! waitForReady ssh id budget.Token
        }

    let start settings secrets = startOperation false settings secrets

/// SSH and remote process resources live only in this transport boundary.
type SshRobotSession
    (
        settings: ConnectionSettings,
        secrets: LoginSecrets,
        progress: string -> unit,
        ?planningHost: AppPlanningHost,
        ?backendSettings: BackendSettings,
        ?readOnlyProbe: bool
    ) =
    let planner =
        lazy
            (let host =
                planningHost
                |> Option.defaultWith (fun () -> new AppPlanningHost(useRustIk = (BackendSettings.load ()).UseRustIk))

             host.ConfigureTableReadyElbowSpeed(settings.TableReadyElbowRadPerSec)
             host)

    let selectedBackend =
        lazy (backendSettings |> Option.defaultWith BackendSettings.load)

    let probeOnly = defaultArg readOnlyProbe false
    let mutable jetsonAcknowledged = false
    let ownsPlanner = planningHost.IsNone
    let mutable planningClient: SshClient option = None
    let mutable planningForward: ForwardedPortRemote option = None
    let mutable client: SshClient option = None
    let mutable forward: ForwardedPortLocal option = None
    let mutable videoClient: SshClient option = None
    let mutable videoForward: ForwardedPortLocal option = None
    let mutable armClient: SshClient option = None
    let mutable armForward: ForwardedPortLocal option = None
    let mutable taskForward: ForwardedPortLocal option = None
    let mutable startQuic: (CancellationToken -> Task<unit>) option = None
    let mutable stopQuic: (unit -> unit) option = None
    let mutable realtime: Axol.LiveKit.SessionBootstrap option = None
    let mutable stoppingRealtime = false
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
                            elif line = "MOTION_BACKEND axol_jetson_pose_motion_v1" && not probeOnly then
                                jetsonAcknowledged <- true
                                progress "Jetson acknowledged local named-pose motion"
                            elif line = "MOTION_BACKEND axol_jetson_pose_preview_v1" && probeOnly then
                                jetsonAcknowledged <- true
                                progress "Jetson acknowledged local named-pose preview"
                            elif line.StartsWith "READY " then
                                if selectedBackend.Value.JetsonMotion && not jetsonAcknowledged then
                                    ready.TrySetException(
                                        IOException "Jetson did not acknowledge the selected motion backend"
                                    )
                                    |> ignore
                                else
                                    ready.TrySetResult() |> ignore
                            elif line.StartsWith "SESSION_ENDED " then
                                ended.TrySetResult() |> ignore
                            elif line.StartsWith "VIDEO_SESSION " then
                                match realtime with
                                | Some value ->
                                    cameraAccess <-
                                        Some
                                            { Endpoint = value.Session.Endpoint "/video"
                                              Token = line.Substring("VIDEO_SESSION ".Length) }
                                | None when videoForward.IsSome ->
                                    cameraAccess <-
                                        Some
                                            { Endpoint = Uri $"ws://127.0.0.1:{settings.LocalPort + 1}/video"
                                              Token = line.Substring("VIDEO_SESSION ".Length) }
                                | None -> ()
                            elif line.StartsWith "ARM_SESSION " then
                                match realtime, armForward, taskForward with
                                | Some value, _, _ ->
                                    armAccess <-
                                        Some
                                            { Endpoint = value.Session.Endpoint "/arms"
                                              TaskEndpoint = value.Session.Endpoint "/task-plan"
                                              Token = line.Substring("ARM_SESSION ".Length) }
                                | None, Some _, Some tasks ->
                                    armAccess <-
                                        Some
                                            { Endpoint = Uri $"ws://127.0.0.1:{settings.LocalPort + 2}/arms"
                                              TaskEndpoint = Uri $"ws://127.0.0.1:{tasks.BoundPort}/task-plan"
                                              Token = line.Substring("ARM_SESSION ".Length) }
                                | _ -> ()
                            elif line <> "" then
                                RobotTransportDiagnostics.bridgeFailure line |> Option.iter progress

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
                use deploymentBudget = CancellationTokenSource.CreateLinkedTokenSource token
                deploymentBudget.CancelAfter ConnectionBudgets.deployment
                let deploymentToken = deploymentBudget.Token

                match ConnectionSettings.validate settings secrets with
                | Error error -> raise (ArgumentException error)
                | Ok() -> ()

                if selectedBackend.Value.JetsonMotion && settings.Transport = SshTunnels then
                    invalidOp "Jetson motion requires TMO-teleop or LiveKit."

                let desktopPlannerPort =
                    if selectedBackend.Value.JetsonMotion then
                        0
                    else
                        planner.Value.Port

                progress "Signing in to Axol over Tailscale…"
                let ssh = new SshClient(connectionInfo ())
                ssh.HostKeyReceived.Add checkHostKey
                ssh.KeepAliveInterval <- TimeSpan.FromSeconds 5.0
                client <- Some ssh

                try
                    do! ssh.ConnectAsync deploymentToken
                with error ->
                    raise (connectError error)

                progress "Deploying the adapter; checking the installed SDK and ownership…"
                use sftp = new SftpClient(connectionInfo ())
                sftp.HostKeyReceived.Add checkHostKey

                try
                    do! sftp.ConnectAsync deploymentToken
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

                let files =
                    [ "quic_policy_guard.py"
                      "quic_bridge.py"
                      "livekit_bridge.py"
                      "rtc_wire.py"
                      "rtc_hevc.py"
                      "app_motion_model.py"
                      "app_motion_bridge.py"
                      "arm_model.py"
                      "arm_validation.py"
                      "sdk_reset.py"
                      "wrist_reference.py"
                      "sdk_collision.py"
                      "preparation_geometry.py"
                      "native_actions.py"
                      "tip_height.py"
                      "surface_recovery.py"
                      "raised_ready.py"
                      "task_surface_retarget.py"
                      "pose_scene_override.py"
                      "pose_retraction.py"
                      "pose_depth.py"
                      "pose_self_filter.py"
                      "pose_self_alignment.json"
                      "center_lift.py"
                      "pose_obstacles.py"
                      "task_trajectory.py"
                      "continuous_trajectory.py"
                      "planning_worker.py"
                      "jetson_pose.py"
                      "jetson_cartesian.py"
                      "planner_wire.py"
                      "preparation_kinematics.py"
                      "preparation.py"
                      "preparation_geometry.json"
                      "training_ready_pose.json"
                      "adapter.py"
                      "session.py"
                      "video_server.py"
                      "video_stream.py"
                      "arm_interlock.py"
                      "arm_server.py"
                      "arm_authority.py"
                      "native_authority.py"
                      "remote_link.py"
                      "task_completion.py"
                      "task_executor.py"
                      "pose_history.py"
                      "cartesian_preview.py"
                      "sequential_cycle.py"
                      "operator_control.py"
                      "axol_arms.urdf"
                      "AXOL_SDK_LICENSE" ]

                let artifacts =
                    files
                    |> List.map (fun file ->
                        AdapterDeployment.artifact file false (fun () ->
                            Assembly
                                .GetExecutingAssembly()
                                .GetManifestResourceStream(
                                    if file = "training_ready_pose.json" then
                                        "Axol.Client.TrainingReadyPose.json"
                                    else
                                        "Axol.Robot." + file
                                )
                            |> Option.ofObj
                            |> Option.defaultWith (fun () -> raise (IOException "Bundled robot adapter is missing."))))

                let artifacts =
                    if selectedBackend.Value.JetsonMotion || settings.Transport <> SshTunnels then
                        let path = Path.Combine(AppContext.BaseDirectory, "jetson", "axol-jetson")

                        if not (File.Exists path) then
                            invalidOp
                                "Rust Jetson planner missing. Run scripts/Build-JetsonPlanner.ps1 and rebuild the controller."

                        AdapterDeployment.artifact "axol-jetson" true (fun () -> File.OpenRead(path) :> Stream)
                        :: artifacts
                    else
                        artifacts

                sftp.OperationTimeout <- TimeSpan.FromSeconds 15.0

                try
                    do!
                        AdapterDeployment.deploy
                            (SshArtifactStore(ssh, sftp, directory))
                            artifacts
                            progress
                            deploymentToken
                with :? OperationCanceledException when not token.IsCancellationRequested ->
                    raise (
                        TimeoutException
                            "Adapter deployment exceeded five minutes. Retry on a faster connection; incomplete uploads never replace installed files."
                    )

                token.ThrowIfCancellationRequested()
                use startupBudget = CancellationTokenSource.CreateLinkedTokenSource token
                startupBudget.CancelAfter ConnectionBudgets.robotStartup
                let startupToken = startupBudget.Token

                if settings.Transport = TmoQuic then
                    let value, start, stop = QuicSession.prepare desktopPlannerPort
                    realtime <- Some value
                    startQuic <- Some start
                    stopQuic <- Some stop

                    value.Session.Failed.Add(fun reason ->
                        if not stoppingRealtime then
                            completion.TrySetException(IOException reason) |> ignore)

                if settings.Transport = LiveKit then
                    progress "Preparing local LiveKit rooms; movement stays disarmed…"
                    let profile = BackendSettings.load ()

                    let options: Axol.LiveKit.LocalServer.Settings =
                        { RuntimeDirectory = profile.LiveKitDirectory
                          ServerVersion = profile.LiveKitVersion
                          SignalPort = profile.LiveKitSignalPort
                          MediaUdpPort = profile.LiveKitMediaUdpPort
                          IceTcpPort = profile.LiveKitIceTcpPort }

                    let! value = Axol.LiveKit.LocalServer.prepare options desktopPlannerPort startupToken
                    realtime <- Some value

                    value.Session.Failed.Add(fun reason ->
                        if not stoppingRealtime then
                            progress (RobotTransportDiagnostics.transportFailure reason)
                            completion.TrySetException(IOException reason) |> ignore)

                if settings.Transport = SshTunnels then
                    progress "Preparing the separate app-planning tunnel�"
                    let planningSsh = new SshClient(connectionInfo ())
                    planningClient <- Some planningSsh
                    planningSsh.HostKeyReceived.Add checkHostKey
                    planningSsh.KeepAliveInterval <- TimeSpan.FromSeconds 5.0
                    do! planningSsh.ConnectAsync startupToken

                    let planningPort =
                        new ForwardedPortRemote("127.0.0.1", 0u, "127.0.0.1", uint32 planner.Value.Port)

                    planningSsh.AddForwardedPort planningPort
                    planningPort.Start()
                    planningForward <- Some planningPort

                // Complete all SSH handshakes before control sockets start timed requests.
                if
                    settings.Transport = SshTunnels
                    && settings.LocalPort < 65535
                    && settings.RemotePort < 65535
                then
                    progress "Preparing the separate camera tunnel…"
                    let cameraSsh = new SshClient(connectionInfo ())
                    videoClient <- Some cameraSsh
                    cameraSsh.HostKeyReceived.Add checkHostKey
                    cameraSsh.KeepAliveInterval <- TimeSpan.FromSeconds 5.0

                    try
                        do! cameraSsh.ConnectAsync startupToken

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

                if
                    settings.Transport = SshTunnels
                    && settings.LocalPort <= 65533
                    && settings.RemotePort <= 65533
                then
                    progress "Preparing the separate arm tunnel; motors stay disabled…"
                    let armsSsh = new SshClient(connectionInfo ())
                    armClient <- Some armsSsh
                    armsSsh.HostKeyReceived.Add checkHostKey
                    armsSsh.KeepAliveInterval <- TimeSpan.FromSeconds 5.0
                    do! armsSsh.ConnectAsync startupToken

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

                if settings.Transport = SshTunnels then
                    ssh.AddForwardedPort tunnel

                forward <- Some tunnel

                try
                    if settings.Transport = SshTunnels then
                        tunnel.Start()
                with _ ->
                    raise (
                        IOException
                            $"Cannot open local port {settings.LocalPort}. End the older controller or simulator session first."
                    )

                if armForward.IsSome then
                    // Bulk trajectory uploads must not share the SSH connection
                    // that carries arm commands and movement authority.
                    let tasks =
                        new ForwardedPortLocal("127.0.0.1", 0u, "127.0.0.1", uint32 (settings.RemotePort + 2))

                    taskForward <- Some tasks
                    planningClient.Value.AddForwardedPort tasks
                    tasks.Start()

                let flags =
                    [ "--sdk-python", settings.SdkPython; "--almond-home", settings.AlmondHome ]
                    |> List.choose (fun (name, value) -> if value = "" then None else Some $" {name} '{value}'")
                    |> String.concat ""

                let remote =
                    ssh.CreateCommand(
                        $"sudo -S -p '__AXOL_SUDO_PASSWORD__' -- python3 -u '{directory}/session.py' run --stdin-control --port {settings.RemotePort} --remote-timeout-ms {settings.RemoteTimeoutMilliseconds} --tracking-tenths {settings.LiveTrackingTenths} --endpoint-joint-degrees {EndpointJointTolerance.format (EndpointJointTolerance.require settings.EndpointJointToleranceDegrees)}{flags}"
                    )

                command <- Some remote
                let running = remote.ExecuteAsync(CancellationToken.None)
                execution <- Some running
                input <- Some(remote.CreateInputStream())

                pumps <-
                    [| readOutput remote.OutputStream false
                       readOutput remote.ExtendedOutputStream true |]

                observe remote running pumps
                do! awaitMarker authenticated.Task completion.Task startupToken
                startupToken.ThrowIfCancellationRequested()
                progress "Starting the exclusive base session; movement stays disarmed…"
                startSent.TrySetResult() |> ignore

                realtime
                |> Option.iter (fun value ->
                    writeLine (
                        (if settings.Transport = TmoQuic then
                             "AXOL_QUIC "
                         else
                             "AXOL_LIVEKIT ")
                        + value.RobotConfiguration
                    ))

                if selectedBackend.Value.JetsonMotion then
                    let configuration =
                        BackendSettings.jetsonPoseConfiguration selectedBackend.Value settings.TableReadyElbowRadPerSec
                        |> JsonSerializer.Serialize

                    let command =
                        if not probeOnly then
                            "AXOL_JETSON_MOTION "
                        else
                            "AXOL_JETSON_PREVIEW "

                    writeLine (command + configuration)
                else
                    let port =
                        planningForward
                        |> Option.map (fun value -> int value.BoundPort)
                        |> Option.defaultValue 1

                    let config =
                        JsonSerializer.Serialize
                            {| port = port
                               token = planner.Value.Token |}

                    writeLine ("AXOL_APP_PLANNER " + config)

                writeLine "AXOL_START"

                match startQuic with
                | Some start -> do! start startupToken
                | None -> ()

                do! awaitMarker ready.Task completion.Task startupToken

                return
                    realtime
                    |> Option.map (fun value -> value.Session.Endpoint "/control")
                    |> Option.defaultValue (Uri $"ws://127.0.0.1:{settings.LocalPort}/control")
            }

        member _.StopAsync() =
            task {
                stoppingRealtime <- true
                let mutable failure: exn option = None

                try
                    match execution with
                    | Some running ->
                        progress "Stopping the adapter and restoring Axol’s previous service…"

                        try
                            writeLine "AXOL_STOP"
                        with _ ->
                            ()

                        input |> Option.iter _.Dispose()
                        input <- None
                        // A QUIC/LiveKit failure may already have faulted Completion.
                        // Restoration is confirmed independently by the SSH supervisor.
                        do! Task.WhenAll(Array.append [| running |] pumps).WaitAsync(TimeSpan.FromSeconds 20.0)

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

                match realtime with
                | Some value ->
                    try
                        do! value.Session.StopAsync()
                    with _ ->
                        ()

                    realtime <- None
                | None -> ()

                stopQuic |> Option.iter (fun stop -> stop ())
                stopQuic <- None
                startQuic <- None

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

                taskForward
                |> Option.iter (fun value ->
                    try
                        value.Dispose()
                    with _ ->
                        ())

                planningForward
                |> Option.iter (fun value ->
                    try
                        value.Dispose()
                    with _ ->
                        ())

                planningClient
                |> Option.iter (fun value ->
                    try
                        value.Dispose()
                    with _ ->
                        ())

                if ownsPlanner && planner.IsValueCreated then
                    do! planner.Value.StopAsync()

                match failure with
                | Some error when startSent.Task.IsCompletedSuccessfully ->
                    return
                        raise (
                            IOException("Service restoration could not be confirmed: " + safeText error.Message, error)
                        )
                | _ -> ()
            }
