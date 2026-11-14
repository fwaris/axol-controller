namespace Axol.Client

open System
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
            else
                "link_failed"

        $"LiveKit transport failure: component={source} code={code}"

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

/// SSH and remote process resources live only in this transport boundary.
type SshRobotSession
    (settings: ConnectionSettings, secrets: LoginSecrets, progress: string -> unit, ?planningHost: AppPlanningHost) =
    let planner =
        lazy (planningHost |> Option.defaultWith (fun () -> new AppPlanningHost()))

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
                            elif line.StartsWith "READY " then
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
                    [ "livekit_bridge.py"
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

                if settings.UseLiveKit then
                    progress "Preparing local LiveKit rooms; movement stays disarmed…"
                    let! value = Axol.LiveKit.LocalServer.prepare planner.Value.Port startupToken
                    realtime <- Some value

                    value.Session.Failed.Add(fun reason ->
                        if not stoppingRealtime then
                            progress (RobotTransportDiagnostics.transportFailure reason)
                            completion.TrySetException(IOException reason) |> ignore)

                progress "Preparing the separate app-planning tunnel…"
                let planningSsh = new SshClient(connectionInfo ())
                planningClient <- Some planningSsh
                planningSsh.HostKeyReceived.Add checkHostKey
                planningSsh.KeepAliveInterval <- TimeSpan.FromSeconds 5.0

                if not settings.UseLiveKit then
                    do! planningSsh.ConnectAsync startupToken

                let planningPort =
                    new ForwardedPortRemote("127.0.0.1", 0u, "127.0.0.1", uint32 planner.Value.Port)

                if not settings.UseLiveKit then
                    planningSsh.AddForwardedPort planningPort
                    planningPort.Start()

                planningForward <- Some planningPort

                // Complete all SSH handshakes before control sockets start timed requests.
                if
                    not settings.UseLiveKit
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
                    not settings.UseLiveKit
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

                if not settings.UseLiveKit then
                    ssh.AddForwardedPort tunnel

                forward <- Some tunnel

                try
                    if not settings.UseLiveKit then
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
                    planningSsh.AddForwardedPort tasks
                    tasks.Start()

                let flags =
                    [ "--sdk-python", settings.SdkPython; "--almond-home", settings.AlmondHome ]
                    |> List.choose (fun (name, value) -> if value = "" then None else Some $" {name} '{value}'")
                    |> String.concat ""

                let remote =
                    ssh.CreateCommand(
                        $"sudo -S -p '__AXOL_SUDO_PASSWORD__' -- python3 -u '{directory}/session.py' run --stdin-control --port {settings.RemotePort} --remote-timeout-ms {settings.RemoteTimeoutMilliseconds} --endpoint-joint-degrees {EndpointJointTolerance.format (EndpointJointTolerance.require settings.EndpointJointToleranceDegrees)}{flags}"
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

                let planningPort =
                    planningForward
                    |> Option.defaultWith (fun () -> invalidOp "App planning tunnel is unavailable")

                let planningConfig =
                    JsonSerializer.Serialize
                        {| port =
                            if settings.UseLiveKit then
                                1
                            else
                                int planningPort.BoundPort
                           token = planner.Value.Token |}

                realtime
                |> Option.iter (fun value -> writeLine ("AXOL_LIVEKIT " + value.RobotConfiguration))

                writeLine ("AXOL_APP_PLANNER " + planningConfig)
                writeLine "AXOL_START"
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

                match realtime with
                | Some value ->
                    try
                        do! value.Session.StopAsync()
                    with _ ->
                        ()

                    realtime <- None
                | None -> ()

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
