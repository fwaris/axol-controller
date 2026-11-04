namespace Axol.Client.Tests

open System
open System.Diagnostics
open System.IO
open System.Net
open System.Net.Sockets
open System.Threading.Tasks
open Axol.Client
open Xunit

type SimulatorFixture
    (
        ?replyDelay: float,
        ?enableDelay: float,
        ?replySpikeEvery: int,
        ?replySpikeDelay: float,
        ?remoteTimeoutMilliseconds: int
    ) =
    let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../.."))

    let python =
        Environment.GetEnvironmentVariable "AXOL_TEST_PYTHON"
        |> Option.ofObj
        |> Option.defaultValue (Path.Combine(root, ".venv/Scripts/python.exe"))

    let listener = new TcpListener(IPAddress.Loopback, 0)
    do listener.Start()
    let port = (listener.LocalEndpoint :?> IPEndPoint).Port
    do listener.Stop()
    let start = ProcessStartInfo(python)

    do
        start.ArgumentList.Add(Path.Combine(root, "robot/adapter.py"))
        start.ArgumentList.Add "--simulate"
        start.ArgumentList.Add "--port"
        start.ArgumentList.Add(string port)
        start.ArgumentList.Add "--simulation-reply-delay"
        start.ArgumentList.Add(string (defaultArg replyDelay 0.0))
        start.ArgumentList.Add "--simulation-enable-delay"
        start.ArgumentList.Add(string (defaultArg enableDelay 0.0))
        start.ArgumentList.Add "--simulation-reply-spike-every"
        start.ArgumentList.Add(string (defaultArg replySpikeEvery 0))
        start.ArgumentList.Add "--simulation-reply-spike-delay"
        start.ArgumentList.Add(string (defaultArg replySpikeDelay 0.0))
        start.Environment["AXOL_CONTROLLER_REMOTE_TIMEOUT_MS"] <- string (defaultArg remoteTimeoutMilliseconds 500)
        start.UseShellExecute <- false
        start.CreateNoWindow <- true
        start.RedirectStandardOutput <- true
        start.RedirectStandardError <- true

    let simulatorProcess =
        Process.Start start
        |> Option.ofObj
        |> Option.defaultWith (fun () -> failwith "Simulator did not start")

    do
        let ready = simulatorProcess.StandardOutput.ReadLineAsync()

        if
            not (ready.Wait(TimeSpan.FromSeconds 5.0))
            || (ready.Result
                |> Option.ofObj
                |> Option.forall (fun line -> not (line.StartsWith "READY")))
        then
            if not simulatorProcess.HasExited then
                simulatorProcess.Kill true

            failwith $"Simulator did not become ready: {simulatorProcess.StandardError.ReadToEnd()}"

    member _.Endpoint = Uri $"ws://127.0.0.1:{port}/control"

    member _.Terminate() =
        if not simulatorProcess.HasExited then
            simulatorProcess.Kill true

        simulatorProcess.WaitForExit()

    interface IDisposable with
        member _.Dispose() =
            if not simulatorProcess.HasExited then
                simulatorProcess.Kill true

            simulatorProcess.WaitForExit()
            simulatorProcess.Dispose()

module RuntimeTests =
    let private feedUntil (runtime: ControllerRuntime) keys predicate =
        task {
            let elapsed = Stopwatch.StartNew()

            while not (predicate runtime.Snapshot) && elapsed.Elapsed < TimeSpan.FromSeconds 3.0 do
                runtime.SubmitInput
                    { Keys = Set.ofList keys
                      CanDrive = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                do! Task.Delay 20

            Assert.True(predicate runtime.Snapshot, $"Condition timed out: {runtime.Snapshot}")
        }

    let private connected snapshot =
        snapshot.Connection = ConnectionState.Connected

    let private armed snapshot = snapshot.Robot |> Option.exists _.Armed

    let private moving snapshot =
        snapshot.Robot
        |> Option.exists (fun robot -> robot.Armed && robot.Requested.Forward > 0.0)

    let private connectAndArm (runtime: ControllerRuntime) (endpoint: Uri) =
        task {
            Assert.True(runtime.Connect endpoint |> Result.isOk)
            do! feedUntil runtime [] connected

            runtime.SubmitInput
                { Keys = Set.empty
                  CanDrive = true
                  CapturedAt = Stopwatch.GetTimestamp() }

            Assert.True(runtime.Arm() |> Result.isOk)
            do! feedUntil runtime [] armed
        }

    [<Fact>]
    let ``acknowledgement latency preserves stationary arming without extra delay`` () =
        task {
            use simulator = new SimulatorFixture(replyDelay = 0.135)
            use runtime = new ControllerRuntime()
            Assert.True(runtime.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil runtime [] connected
            Assert.True runtime.Snapshot.Robot.Value.Simulation

            let renew () =
                runtime.SubmitInput
                    { Keys = Set.empty
                      CanDrive = true
                      CapturedAt = Stopwatch.GetTimestamp() }

            renew ()
            Assert.Equal(Ok(), runtime.Arm())
            do! feedUntil runtime [] armed

            try
                let duration = Stopwatch.StartNew()

                while duration.Elapsed < TimeSpan.FromSeconds 1. do
                    renew ()
                    do! Task.Delay 10
                    Assert.True(armed runtime.Snapshot, $"Wheel authority expired: {runtime.Snapshot}")
                    Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)

                // The existing stop deadline still applies when UI input ends.
                do! Task.Delay 500
                Assert.True(connected runtime.Snapshot)
                Assert.False(armed runtime.Snapshot)

                // Fresh input alone must never rearm an expired session.
                for _ in 1..20 do
                    renew ()
                    do! Task.Delay 20

                Assert.False(armed runtime.Snapshot)
                Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)
            finally
                runtime.Stop()

            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``fresh wheel input continues through a delayed acknowledgement`` () =
        task {
            use simulator =
                new SimulatorFixture(replyDelay = 0.02, replySpikeEvery = 8, replySpikeDelay = 0.45)

            use runtime = new ControllerRuntime()
            do! connectAndArm runtime simulator.Endpoint
            Assert.True runtime.Snapshot.Robot.Value.Simulation
            let duration = Stopwatch.StartNew()

            while duration.Elapsed < TimeSpan.FromSeconds 2. do
                runtime.SubmitInput
                    { Keys = Set.empty
                      CanDrive = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                do! Task.Delay 10
                Assert.True(armed runtime.Snapshot, $"Wheel authority expired during a reply delay: {runtime.Snapshot}")
                Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)

            // The sender living through an ack delay cannot renew stale UI input.
            do! Task.Delay 500
            Assert.False(armed runtime.Snapshot)
            Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)
            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``connecting does not enable wheels`` () =
        task {
            use simulator = new SimulatorFixture()
            use runtime = new ControllerRuntime()
            Assert.True(runtime.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil runtime [] connected
            Assert.False(runtime.Snapshot.Robot.Value.Enabled)
            Assert.False(runtime.Snapshot.Robot.Value.Armed)
            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``motion stops when the UI stops publishing even though the worker lives`` () =
        task {
            use simulator = new SimulatorFixture()
            use runtime = new ControllerRuntime()
            do! connectAndArm runtime simulator.Endpoint
            do! feedUntil runtime [ DriveKey.Deadman; DriveKey.Forward ] moving
            do! Task.Delay 350
            Assert.False(runtime.Snapshot.Robot.Value.Armed)
            Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)
            Assert.True(runtime.Snapshot.Robot.Value.Parked)
            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``key release commands zero while preserving arm authority`` () =
        task {
            use simulator = new SimulatorFixture()
            use runtime = new ControllerRuntime()
            do! connectAndArm runtime simulator.Endpoint
            do! feedUntil runtime [ DriveKey.Deadman; DriveKey.Forward ] moving

            do!
                feedUntil runtime [] (fun state ->
                    state.Robot
                    |> Option.exists (fun robot -> robot.Armed && JellyMotion.isZero robot.Requested))

            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``stop overrides held motion and held keys cannot rearm`` () =
        task {
            use simulator = new SimulatorFixture()
            use runtime = new ControllerRuntime()
            do! connectAndArm runtime simulator.Endpoint
            do! feedUntil runtime [ DriveKey.Deadman; DriveKey.Forward ] moving
            runtime.Stop()

            runtime.SubmitInput
                { Keys = Set.ofList [ DriveKey.Deadman; DriveKey.Forward ]
                  CanDrive = true
                  CapturedAt = Stopwatch.GetTimestamp() }

            Assert.True(runtime.Arm() |> Result.isError)
            do! Task.Delay 80
            Assert.False(runtime.Snapshot.Robot.Value.Armed)
            Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)
            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``lost focus disarms and reconnect cannot resume motion`` () =
        task {
            use simulator = new SimulatorFixture()
            use runtime = new ControllerRuntime()
            do! connectAndArm runtime simulator.Endpoint
            do! feedUntil runtime [ DriveKey.Deadman; DriveKey.Forward ] moving

            runtime.SubmitInput
                { InputSnapshot.empty with
                    CapturedAt = Stopwatch.GetTimestamp() }

            do! Task.Delay 100
            Assert.False(runtime.Snapshot.Robot.Value.Armed)
            do! runtime.DisconnectAsync()
            Assert.True(runtime.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil runtime [] connected
            Assert.False(runtime.Snapshot.Robot.Value.Armed)
            Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)
            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``losing the adapter closes authority`` () =
        task {
            use simulator = new SimulatorFixture()
            use runtime = new ControllerRuntime()
            do! connectAndArm runtime simulator.Endpoint
            do! feedUntil runtime [ DriveKey.Deadman; DriveKey.Forward ] moving
            simulator.Terminate()
            do! feedUntil runtime [] (fun state -> state.Connection = ConnectionState.Offline)
            Assert.True(runtime.Snapshot.Robot.IsNone)
        }

    [<Fact>]
    let ``competing client is rejected without replacing the first`` () =
        task {
            use simulator = new SimulatorFixture()
            use first = new ControllerRuntime()
            use second = new ControllerRuntime()
            Assert.True(first.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil first [] connected
            Assert.True(second.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil second [] (fun state -> state.Connection = ConnectionState.Offline)
            Assert.True(connected first.Snapshot)
            do! first.DisconnectAsync()
        }

    [<Fact>]
    let ``delayed replies disconnect rather than building a movement backlog`` () =
        task {
            use simulator = new SimulatorFixture(replyDelay = 3.25)
            use runtime = new ControllerRuntime()
            Assert.True(runtime.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil runtime [] connected
            do! Task.Delay 3600
            Assert.Equal(ConnectionState.Offline, runtime.Snapshot.Connection)
            Assert.True(runtime.Snapshot.Error.IsSome)
            Assert.Contains("timed out", runtime.Snapshot.Error.Value)
        }

    [<Fact>]
    let ``transport jitter preserves the connection but cannot renew expired movement authority`` () =
        task {
            use simulator = new SimulatorFixture(replyDelay = 0.25)
            use runtime = new ControllerRuntime()
            Assert.True(runtime.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil runtime [] connected

            runtime.SubmitInput
                { Keys = Set.empty
                  CanDrive = true
                  CapturedAt = Stopwatch.GetTimestamp() }

            Assert.True(runtime.Arm() |> Result.isOk)
            do! feedUntil runtime [] (fun state -> state.Robot |> Option.exists _.Enabled)

            runtime.SubmitInput
                { Keys = Set.ofList [ DriveKey.Deadman; DriveKey.Forward ]
                  CanDrive = true
                  CapturedAt = Stopwatch.GetTimestamp() }

            do! Task.Delay 850
            Assert.True(connected runtime.Snapshot)
            Assert.False(runtime.Snapshot.Robot.Value.Armed)
            Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)

            for _ in 1..20 do
                runtime.SubmitInput
                    { Keys = Set.ofList [ DriveKey.Deadman; DriveKey.Forward ]
                      CanDrive = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                do! Task.Delay 20

            do! Task.Delay 400
            Assert.True(connected runtime.Snapshot)
            Assert.False(runtime.Snapshot.Robot.Value.Armed)
            Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)
            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``stop during a slow arm cannot be overwritten by its late acknowledgement`` () =
        task {
            use simulator = new SimulatorFixture(enableDelay = 0.25)
            use runtime = new ControllerRuntime()
            Assert.True(runtime.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil runtime [] connected

            runtime.SubmitInput
                { Keys = Set.empty
                  CanDrive = true
                  CapturedAt = Stopwatch.GetTimestamp() }

            Assert.True(runtime.Arm() |> Result.isOk)
            do! Task.Delay 60
            runtime.Stop()
            do! Task.Delay 350
            Assert.False(runtime.Snapshot.Robot.Value.Armed)
            Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)
            do! runtime.DisconnectAsync()
        }


    [<Theory>]
    [<InlineData(1.5, false)>]
    [<InlineData(3.5, true)>]
    let ``disarmed base reply delay has a bounded stationary budget`` delay expires =
        task {
            use simulator = new SimulatorFixture(replyDelay = delay)
            use runtime = new ControllerRuntime()
            Assert.True(runtime.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil runtime [] connected
            do! Task.Delay 3700

            if expires then
                Assert.Equal(ConnectionState.Offline, runtime.Snapshot.Connection)
                Assert.Contains("Base acknowledgement timed out after 3000 ms", runtime.Snapshot.Error.Value)
                Assert.Contains("armed=False", runtime.Snapshot.Error.Value)
            else
                Assert.True(connected runtime.Snapshot)
                Assert.False(runtime.Snapshot.Robot.Value.Armed)
                Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)

            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``armed base keeps its one second acknowledgement deadline`` () =
        task {
            use simulator = new SimulatorFixture(replyDelay = 1.5)
            use runtime = new ControllerRuntime()
            Assert.True(runtime.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil runtime [] connected

            runtime.SubmitInput
                { Keys = Set.empty
                  CanDrive = true
                  CapturedAt = Stopwatch.GetTimestamp() }

            Assert.Equal(Ok(), runtime.Arm())
            let deadline = DateTime.UtcNow.AddSeconds 7.

            while runtime.Snapshot.Connection <> ConnectionState.Offline
                  && DateTime.UtcNow < deadline do
                runtime.SubmitInput
                    { Keys = Set.empty
                      CanDrive = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                do! Task.Delay 20

            Assert.Equal(ConnectionState.Offline, runtime.Snapshot.Connection)
            Assert.Contains("Base acknowledgement timed out after 1000 ms", runtime.Snapshot.Error.Value)
            Assert.Contains("armed=True", runtime.Snapshot.Error.Value)
            do! runtime.DisconnectAsync()
        }


    [<Fact>]
    let parkingReturnsOnlyAcknowledgedStoppedStatus () =
        task {
            use fixture = new SimulatorFixture()
            use runtime = new ControllerRuntime()

            try
                do! connectAndArm runtime fixture.Endpoint
                do! feedUntil runtime [ DriveKey.Deadman; DriveKey.Forward ] moving
                let before = runtime.Snapshot.Robot.Value
                let! result = runtime.ParkPositioningAsync()

                match result with
                | Ok status ->
                    Assert.False status.Armed
                    Assert.True status.Parked
                    Assert.True(JellyMotion.isZero status.Requested)
                    Assert.Equal(before.Generation, status.Generation)
                    Assert.True(status.Epoch > before.Epoch)
                | Error error -> failwith error
            finally
                runtime.Stop()
                runtime.DisconnectAsync().GetAwaiter().GetResult()
        }

    [<Fact>]
    let ``focus loss while disarmed preserves the stationary preparation epoch`` () =
        task {
            use simulator = new SimulatorFixture()
            use runtime = new ControllerRuntime()
            Assert.True(runtime.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil runtime [] connected
            let original = runtime.Snapshot.Robot.Value

            for _ in 1..3 do
                runtime.SubmitInput
                    { Keys = Set.empty
                      CanDrive = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                runtime.SubmitInput
                    { InputSnapshot.empty with
                        CapturedAt = Stopwatch.GetTimestamp() }

                do! Task.Delay 100
                let stopped = runtime.Snapshot.Robot.Value
                Assert.False(stopped.Armed)
                Assert.Equal(JellyMotion.zero, stopped.Requested)
                Assert.Equal(original.Generation, stopped.Generation)
                Assert.Equal(original.Epoch, stopped.Epoch)

            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``passive suspension preserves a stopped binding but explicit Stop revokes it`` () =
        task {
            use simulator = new SimulatorFixture()
            use runtime = new ControllerRuntime()
            Assert.True(runtime.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil runtime [] connected
            let original = runtime.Snapshot.Robot.Value.Epoch
            runtime.SuspendDriving()
            runtime.SuspendDriving()
            do! Task.Delay 120
            Assert.Equal(original, runtime.Snapshot.Robot.Value.Epoch)
            runtime.Stop()

            do!
                feedUntil runtime [] (fun snapshot ->
                    snapshot.Robot |> Option.exists (fun robot -> robot.Epoch > original))

            Assert.False(runtime.Snapshot.Robot.Value.Armed)
            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``passive suspension revokes arming even when its enable is in flight`` () =
        task {
            use simulator = new SimulatorFixture(enableDelay = 0.20)
            use runtime = new ControllerRuntime()
            Assert.True(runtime.Connect simulator.Endpoint |> Result.isOk)
            do! feedUntil runtime [] connected
            let original = runtime.Snapshot.Robot.Value.Epoch
            Assert.True(runtime.Arm() |> Result.isOk)
            do! Task.Delay 60
            runtime.SuspendDriving()
            do! Task.Delay 350
            Assert.False(runtime.Snapshot.Robot.Value.Armed)
            Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)
            Assert.True(runtime.Snapshot.Robot.Value.Epoch > original)
            Assert.True(runtime.Arm() |> Result.isError)
            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``passive suspension stops active driving and cannot automatically rearm`` () =
        task {
            use simulator = new SimulatorFixture()
            use runtime = new ControllerRuntime()
            do! connectAndArm runtime simulator.Endpoint
            do! feedUntil runtime [ DriveKey.Deadman; DriveKey.Forward ] moving
            let original = runtime.Snapshot.Robot.Value.Epoch
            runtime.SuspendDriving()

            do!
                feedUntil runtime [] (fun snapshot ->
                    snapshot.Robot
                    |> Option.exists (fun robot -> not robot.Armed && robot.Epoch > original))

            Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)
            do! runtime.DisconnectAsync()
        }


    [<Fact>]
    let ``focus loss preserves the acknowledged parked epoch after driving`` () =
        task {
            use simulator = new SimulatorFixture()
            use runtime = new ControllerRuntime()
            do! connectAndArm runtime simulator.Endpoint
            let armedEpoch = runtime.Snapshot.Robot.Value.Epoch
            runtime.Stop()

            do!
                feedUntil runtime [] (fun snapshot ->
                    snapshot.Robot
                    |> Option.exists (fun robot -> not robot.Armed && robot.Parked && robot.Epoch > armedEpoch))

            let parked = runtime.Snapshot.Robot.Value
            runtime.SuspendDriving()

            runtime.SubmitInput
                { InputSnapshot.empty with
                    CapturedAt = Stopwatch.GetTimestamp() }

            do! Task.Delay 120
            Assert.Equal(parked.Epoch, runtime.Snapshot.Robot.Value.Epoch)
            Assert.True(runtime.Snapshot.Robot.Value.Parked)
            Assert.Equal(JellyMotion.zero, runtime.Snapshot.Robot.Value.Requested)
            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``configured timeout mismatch fails before wheel authority`` () =
        task {
            use simulator = new SimulatorFixture(remoteTimeoutMilliseconds = 1000)
            use runtime = new ControllerRuntime()
            Assert.Equal(Ok(), runtime.Connect(simulator.Endpoint, remoteTimeoutMilliseconds = 250))
            let deadline = Stopwatch.StartNew()

            while runtime.Snapshot.Error.IsNone && deadline.Elapsed < TimeSpan.FromSeconds 5. do
                do! Task.Delay 20

            Assert.True(runtime.Snapshot.Error.IsSome)
            Assert.Contains("timeout does not match", runtime.Snapshot.Error.Value)
            Assert.False(runtime.Snapshot.Robot |> Option.exists _.Armed)
            do! runtime.DisconnectAsync()
        }

    [<Fact>]
    let ``one second budget tolerates 800ms replies without starving input`` () =
        task {
            use simulator =
                new SimulatorFixture(replyDelay = 0.8, remoteTimeoutMilliseconds = 1000)

            use runtime = new ControllerRuntime()
            Assert.Equal(Ok(), runtime.Connect(simulator.Endpoint, remoteTimeoutMilliseconds = 1000))
            do! feedUntil runtime [] connected

            runtime.SubmitInput
                { Keys = Set.empty
                  CanDrive = true
                  CapturedAt = Stopwatch.GetTimestamp() }

            Assert.Equal(Ok(), runtime.Arm())
            do! feedUntil runtime [] armed
            let duration = Stopwatch.StartNew()

            while duration.Elapsed < TimeSpan.FromSeconds 2. do
                runtime.SubmitInput
                    { Keys = Set.ofList [ DriveKey.Deadman; DriveKey.Forward ]
                      CanDrive = true
                      CapturedAt = Stopwatch.GetTimestamp() }

                do! Task.Delay 10
                Assert.True(armed runtime.Snapshot, $"Higher-jitter session stopped: {runtime.Snapshot}")

            runtime.Stop()
            do! runtime.DisconnectAsync()
        }
