namespace Axol.Client.Tests

open System
open System.Diagnostics
open System.IO
open System.Net
open System.Net.Sockets
open System.Text.Json
open System.Threading.Tasks
open Axol.Client
open Xunit

module RobotTransportDiagnosticTests =
    [<Fact>]
    let ``Transport failure logging identifies its component without arbitrary exception data`` () =
        Assert.Equal(
            "LiveKit transport failure: component=media_peer code=video_offer_rejected",
            RobotTransportDiagnostics.transportFailure
                "LiveKit media_peer failure: LiveKit video offer rejected: NoMatchingMediaType"
        )

        Assert.Equal(
            "LiveKit transport failure: component=session code=link_failed",
            RobotTransportDiagnostics.transportFailure "https://private/?token=secret"
        )

    [<Fact>]
    let ``Session failure logging preserves safe LiveKit and base failure codes`` () =
        Assert.Equal(
            Some "LiveKit transport failure: component=media_peer code=video_capture_identity_missing",
            RobotTransportDiagnostics.sessionFailure
                "LiveKit media_peer failure: Native H.265 frame lacks capture identity; matching publisher required"
        )

        Assert.Equal(
            Some "LiveKit transport failure: component=control code=reconnecting",
            RobotTransportDiagnostics.sessionFailure
                "LiveKit control failure: LiveKit reconnecting; movement authority revoked"
        )

        Assert.Equal(
            Some "Base transport failure: code=acknowledgement_timeout",
            RobotTransportDiagnostics.sessionFailure
                "Connection ended: Base acknowledgement timed out after 3000 ms for Status."
        )

        Assert.Equal(None, RobotTransportDiagnostics.sessionFailure "Unknown error at wss://private/?token=secret")

    [<Fact>]
    let ``Bridge machine failures remain visible without forwarding arbitrary remote output`` () =
        let message =
            "LiveKit bridge operation failed: purpose=media operation=forward_video code=video_codec"

        Assert.Equal(Some message, RobotTransportDiagnostics.bridgeFailure message)

        for privateLine in
            [ message + " token=private"
              "https://private/?token=secret"
              message + "\nprivate" ] do
            Assert.Equal(None, RobotTransportDiagnostics.bridgeFailure privateLine)

type private SshFixture(?readyDelay: float) =
    let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../.."))

    let directory =
        Path.Combine(Path.GetTempPath(), "Axol.Tests", Guid.NewGuid().ToString())

    let python =
        Environment.GetEnvironmentVariable "AXOL_TEST_PYTHON"
        |> Option.ofObj
        |> Option.defaultValue (Path.Combine(root, ".venv/Scripts/python.exe"))

    let start = ProcessStartInfo(python)

    do
        start.ArgumentList.Add(Path.Combine(root, "robot/tests/ssh_fixture.py"))
        start.ArgumentList.Add "--root"
        start.ArgumentList.Add directory
        start.ArgumentList.Add "--ready-delay"
        start.ArgumentList.Add(string (defaultArg readyDelay 0.0))
        start.UseShellExecute <- false
        start.CreateNoWindow <- true
        start.RedirectStandardOutput <- true
        start.RedirectStandardError <- true

    let server =
        Process.Start start
        |> Option.ofObj
        |> Option.defaultWith (fun () -> failwith "SSH fixture failed to start")

    // Drain the redirected diagnostic pipe throughout the server's lifetime.
    let stderrLines = System.Collections.Concurrent.ConcurrentQueue<string>()

    do
        server.ErrorDataReceived.Add(fun event -> event.Data |> Option.ofObj |> Option.iter stderrLines.Enqueue)

        server.BeginErrorReadLine()

    let ready =
        server.StandardOutput.ReadLineAsync().WaitAsync(TimeSpan.FromSeconds 10.0).GetAwaiter().GetResult()

    let json =
        JsonDocument.Parse(
            ready
            |> Option.ofObj
            |> Option.defaultWith (fun () -> failwith (String.concat "\n" stderrLines))
        )

    let settings =
        // Reserve a whole forwarding triplet outside Windows' ephemeral client
        // range: an SSH connection must not consume cameraPort or armPort.
        let localPort =
            [ 19000..3..23000 ]
            |> List.tryFind (fun first ->
                let ports =
                    [ first .. first + 2 ]
                    |> List.map (fun port -> new TcpListener(IPAddress.Loopback, port))

                try
                    try
                        ports |> List.iter _.Start()
                        true
                    with :? SocketException ->
                        false
                finally
                    ports |> List.iter _.Stop())
            |> Option.defaultWith (fun () -> failwith "No free loopback forwarding triplet for the SSH fixture")

        { ConnectionSettings.defaults with
            Host = "127.0.0.1"
            Username = "operator"
            SshPort = json.RootElement.GetProperty("port").GetInt32()
            RemotePort = json.RootElement.GetProperty("remote_port").GetInt32()
            LocalPort = localPort
            HostKey =
                json.RootElement.GetProperty("fingerprint").GetString()
                |> Option.ofObj
                |> Option.defaultValue ""
            SameSudoPassword = false
            RememberPassword = false }

    member _.Settings = settings
    member _.Directory = directory

    member _.Terminate() =
        if not server.HasExited then
            server.Kill true

        server.WaitForExit()

    member _.Errors = String.concat "\n" stderrLines

    member _.Events =
        let path = Path.Combine(directory, "events.log")

        if File.Exists path then
            // Observe progress without denying the fixture's concurrent append.
            use input =
                new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.ReadWrite ||| FileShare.Delete)

            use reader = new StreamReader(input)
            reader.ReadToEnd()
        else
            ""

    interface IDisposable with
        member _.Dispose() =
            json.Dispose()

            if not server.HasExited then
                server.Kill true

            server.WaitForExit()
            server.Dispose()

module SshTests =
    let private traceFactory (errors: System.Collections.Concurrent.ConcurrentQueue<string>) settings secrets progress =
        let transport =
            SshRobotSession(settings, secrets, progress, backendSettings = BackendSettings.defaults) :> IRobotSession

        { new IRobotSession with
            member _.StartAsync token =
                task {
                    try
                        return! transport.StartAsync token
                    with error ->
                        errors.Enqueue(error.ToString())
                        return raise error
                }

            member _.StopAsync() =
                (task {
                    try
                        do! transport.StopAsync()
                    with error ->
                        errors.Enqueue(error.ToString())
                        return raise error
                }
                :> Task)

            member _.Completion = transport.Completion }

    let private login =
        LoginSecrets("dummy-ssh-test-password", "dummy-sudo-test-password")

    let private waitFor predicate =
        task {
            let clock = Stopwatch.StartNew()

            while not (predicate ()) && clock.Elapsed < TimeSpan.FromSeconds 15.0 do
                do! Task.Delay 20

            Assert.True(predicate (), "SSH fixture condition timed out")
        }

    [<Fact>]
    let ``untrusted SSH key blocks password authentication and hardware startup`` () =
        task {
            use fixture = new SshFixture()
            use runtime = new ControllerRuntime()

            let connection =
                ManagedConnection(
                    runtime,
                    (fun settings secrets progress ->
                        SshRobotSession(settings, secrets, progress, backendSettings = BackendSettings.defaults)),
                    None
                )

            Assert.Equal(Ok(), connection.Connect({ fixture.Settings with HostKey = "" }, login))
            do! waitFor (fun () -> connection.Snapshot.HostKey.IsSome)
            Assert.Equal(fixture.Settings.HostKey, connection.Snapshot.HostKey.Value.Fingerprint)
            Assert.DoesNotContain("SSH_AUTH", fixture.Events)
            Assert.DoesNotContain("START", fixture.Events)
        }

    [<Fact>]
    let ``SSH login upload sudo tunnel and disconnect use the managed lifecycle`` () =
        task {
            use fixture = new SshFixture()
            use runtime = new ControllerRuntime()
            let errors = System.Collections.Concurrent.ConcurrentQueue<string>()

            let connection = ManagedConnection(runtime, traceFactory errors, None)

            Assert.Equal(Ok(), connection.Connect(fixture.Settings, login))

            try
                do! waitFor (fun () -> connection.Snapshot.Stage <> Starting)
            with error ->
                let details = String.concat " " errors

                failwith
                    $"{error.Message}. Snapshot: {connection.Snapshot}. Events: {fixture.Events}. Errors: {details}. Fixture diagnostics: {fixture.Errors}"

            Assert.True(
                connection.Snapshot.Error.IsNone,
                (connection.Snapshot.Error |> Option.defaultValue "")
                + " "
                + String.concat " " errors
            )

            Assert.Equal(Ready, connection.Snapshot.Stage)
            Assert.False runtime.Snapshot.Robot.Value.Armed
            Assert.False runtime.Snapshot.Robot.Value.Enabled

            Assert.True(
                File.Exists(Path.Combine(fixture.Directory, "home/operator/.local/share/axol-controller/adapter.py"))
            )

            Assert.True(
                File.Exists(Path.Combine(fixture.Directory, "home/operator/.local/share/axol-controller/session.py"))
            )

            runtime.SubmitInput
                { Keys = Set.empty
                  CanDrive = true
                  CapturedAt = Stopwatch.GetTimestamp() }

            Assert.Equal(Ok(), runtime.Arm())

            do!
                waitFor (fun () ->
                    runtime.SubmitInput
                        { Keys = Set.empty
                          CanDrive = true
                          CapturedAt = Stopwatch.GetTimestamp() }

                    runtime.Snapshot.Robot |> Option.exists _.Armed)

            do! connection.DisconnectAsync()
            Assert.Equal(Offline, connection.Snapshot.Stage)

            Assert.True(
                connection.Snapshot.Error.IsNone,
                (connection.Snapshot.Error |> Option.defaultValue "")
                + " "
                + String.concat " " errors
            )

            Assert.Contains("STOP armed=False zero=True", fixture.Events)
            Assert.Contains("RESTORED", fixture.Events)
            Assert.DoesNotContain("PASSWORD_ON_COMMAND_LINE", fixture.Events)
            Assert.Equal(ConnectionState.Offline, runtime.Snapshot.Connection)
        }

    [<Fact>]
    let ``verified SSH reconnect repairs corruption and skips unchanged bundle`` () =
        task {
            use fixture = new SshFixture()
            use runtime = new ControllerRuntime()

            let connection =
                ManagedConnection(
                    runtime,
                    (fun settings secrets progress ->
                        SshRobotSession(settings, secrets, progress, backendSettings = BackendSettings.defaults)),
                    None
                )

            let connect () =
                task {
                    Assert.Equal(Ok(), connection.Connect(fixture.Settings, login))
                    do! waitFor (fun () -> connection.Snapshot.Stage <> Starting)
                    Assert.True(connection.Snapshot.Stage = Ready, $"{connection.Snapshot} {fixture.Errors}")
                    Assert.False runtime.Snapshot.Robot.Value.Enabled
                    do! connection.DisconnectAsync()
                }

            let uploads () =
                fixture.Events.Split('\n')
                |> Array.filter (fun line -> line.StartsWith "UPLOAD ")
                |> Array.length

            do! connect ()
            let first = uploads ()

            let adapterFiles =
                typeof<ControllerRuntime>.Assembly.GetManifestResourceNames()
                |> Array.filter (fun name ->
                    name.StartsWith("Axol.Robot.") || name = "Axol.Client.TrainingReadyPose.json")

            Assert.Equal(adapterFiles.Length, first)
            do! connect ()
            Assert.Equal(first, uploads ())

            let directory =
                Path.Combine(fixture.Directory, "home/operator/.local/share/axol-controller")

            Assert.True(File.Exists(Path.Combine(directory, "remote_link.py")))
            Assert.True(File.Exists(Path.Combine(directory, "wrist_reference.py")))
            Assert.False(File.Exists(Path.Combine(directory, "wrist-startup-reference.json")))
            Assert.True(File.Exists(Path.Combine(directory, "tip_height.py")))
            Assert.True(File.Exists(Path.Combine(directory, "surface_recovery.py")))
            Assert.True(File.Exists(Path.Combine(directory, "raised_ready.py")))
            Assert.True(File.Exists(Path.Combine(directory, "task_surface_retarget.py")))
            Assert.True(File.Exists(Path.Combine(directory, "cartesian_preview.py")))
            Assert.True(File.Exists(Path.Combine(directory, "pose_history.py")))
            Assert.True(File.Exists(Path.Combine(directory, "pose_retraction.py")))
            Assert.True(File.Exists(Path.Combine(directory, "pose_scene_override.py")))
            Assert.True(File.Exists(Path.Combine(directory, "pose_depth.py")))
            Assert.True(File.Exists(Path.Combine(directory, "pose_self_filter.py")))
            Assert.True(File.Exists(Path.Combine(directory, "pose_self_alignment.json")))
            Assert.True(File.Exists(Path.Combine(directory, "pose_obstacles.py")))
            Assert.True(File.Exists(Path.Combine(directory, "center_lift.py")))
            let planner = Path.Combine(directory, "planning_worker.py")
            let original = File.ReadAllBytes planner
            File.WriteAllBytes(planner, original[..31])
            do! connect ()
            Assert.Equal(first + 1, uploads ())
            Assert.Equal<byte>(original, File.ReadAllBytes planner)
            let operator = Path.Combine(directory, "operator_control.py")
            let operatorOriginal = File.ReadAllBytes operator
            File.WriteAllBytes(operator, operatorOriginal[..31])
            do! connect ()
            Assert.Equal(first + 2, uploads ())
            Assert.Equal<byte>(operatorOriginal, File.ReadAllBytes operator)
            Assert.Empty(Directory.GetFiles(directory, ".*.upload-*"))
        }

    [<Fact>]
    let ``cancel during remote startup stops the adapter and confirms restoration`` () =
        task {
            use fixture = new SshFixture(readyDelay = 10.0)
            use runtime = new ControllerRuntime()
            let errors = System.Collections.Concurrent.ConcurrentQueue<string>()

            let connection = ManagedConnection(runtime, traceFactory errors, None)

            Assert.Equal(Ok(), connection.Connect(fixture.Settings, login))

            try
                do! waitFor (fun () -> fixture.Events.Split('\n') |> Array.exists (fun line -> line.Trim() = "START"))
            with error ->
                let details = String.concat " " errors

                failwith
                    $"{error.Message}. Snapshot: {connection.Snapshot}. Events: {fixture.Events}. Errors: {details}. Fixture diagnostics: {fixture.Errors}"

            do! connection.DisconnectAsync().WaitAsync(TimeSpan.FromSeconds 5.0)
            Assert.Equal(Offline, connection.Snapshot.Stage)
            Assert.Contains("RESTORED", fixture.Events)
            Assert.Equal(ConnectionState.Offline, runtime.Snapshot.Connection)
        }

    [<Fact>]
    let ``wrong sudo password never grants startup or wheel authority`` () =
        task {
            use fixture = new SshFixture()
            use runtime = new ControllerRuntime()

            let connection =
                ManagedConnection(
                    runtime,
                    (fun settings secrets progress ->
                        SshRobotSession(settings, secrets, progress, backendSettings = BackendSettings.defaults)),
                    None
                )

            Assert.Equal(
                Ok(),
                connection.Connect(fixture.Settings, LoginSecrets(login.Password, "incorrect-dummy-password"))
            )

            do! waitFor (fun () -> connection.Snapshot.Stage = Offline && connection.Snapshot.Error.IsSome)
            Assert.Contains("password", connection.Snapshot.Error.Value)
            Assert.Contains("SUDO_REJECTED", fixture.Events)
            Assert.DoesNotContain("START", fixture.Events)
            Assert.Equal(ConnectionState.Offline, runtime.Snapshot.Connection)
        }

    [<Fact>]
    let ``SSH loss disarms and reports unconfirmed service restoration`` () =
        task {
            use fixture = new SshFixture()
            use runtime = new ControllerRuntime()

            let connection =
                ManagedConnection(
                    runtime,
                    (fun settings secrets progress ->
                        SshRobotSession(settings, secrets, progress, backendSettings = BackendSettings.defaults)),
                    None
                )

            Assert.Equal(Ok(), connection.Connect(fixture.Settings, login))
            do! waitFor (fun () -> connection.Snapshot.Stage = Ready)
            fixture.Terminate()
            do! waitFor (fun () -> connection.Snapshot.Stage = Offline && connection.Snapshot.Error.IsSome)
            Assert.Contains("could not be confirmed", connection.Snapshot.Error.Value)
            Assert.Equal(ConnectionState.Offline, runtime.Snapshot.Connection)
            Assert.True runtime.Snapshot.Robot.IsNone
        }
