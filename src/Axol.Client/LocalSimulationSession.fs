namespace Axol.Client

open System
open System.Diagnostics
open System.IO
open System.Net
open System.Net.Sockets
open System.Text
open System.Threading
open System.Threading.Tasks
open Axol.Motion

module private LocalSimulation =
    let repository () =
        let rec find (directory: DirectoryInfo option) =
            match directory with
            | Some directory when File.Exists(Path.Combine(directory.FullName, "robot/adapter.py")) ->
                directory.FullName
            | Some directory -> find (directory.Parent |> Option.ofObj)
            | None -> failwith "Local simulator files were not found. Run the app from the axol-controller repository."

        find (Some(DirectoryInfo AppContext.BaseDirectory))

    let python root =
        let configured =
            Environment.GetEnvironmentVariable "AXOL_SIMULATOR_PYTHON" |> Option.ofObj

        let executable =
            configured
            |> Option.filter (String.IsNullOrWhiteSpace >> not)
            |> Option.defaultValue (Path.Combine(root, ".venv/Scripts/python.exe"))

        if not (File.Exists executable) then
            failwith
                "Simulation requires the repository's Python environment. Install robot/requirements-simulator.txt into .venv, or set AXOL_SIMULATOR_PYTHON."

        executable

    let ports () =
        let available first =
            let listeners =
                [ for port in first .. first + 2 -> new TcpListener(IPAddress.Loopback, port) ]

            try
                try
                    for listener in listeners do
                        listener.Start()

                    true
                with :? SocketException ->
                    false
            finally
                for listener in listeners do
                    listener.Stop()

        [ 18766..3..19066 ]
        |> List.tryFind available
        |> Option.defaultWith (fun () ->
            failwith "No free local simulator ports. Close older simulator sessions and retry.")

/// Owns only local simulator processes; it never opens SSH or imports the hardware SDK.
type LocalSimulationSession
    (
        ?planningHost: AppPlanningHost,
        ?remoteTimeoutMilliseconds: int,
        ?endpointJointToleranceDegrees: float,
        ?tableReadyElbowRadPerSec: float,
        ?liveTrackingTenths: int
    ) =
    let endpointTolerance =
        EndpointJointTolerance.require (defaultArg endpointJointToleranceDegrees 0.60)

    let remoteTimeout =
        RemoteLinkTimeout.require (defaultArg remoteTimeoutMilliseconds 500)

    let planner =
        lazy
            (let host =
                planningHost
                |> Option.defaultWith (fun () -> new AppPlanningHost(useRustIk = (BackendSettings.load ()).UseRustIk))

             host.ConfigureTableReadyElbowSpeed(defaultArg tableReadyElbowRadPerSec TableReadyElbowSpeed.defaults)
             host)

    let ownsPlanner = planningHost.IsNone
    let children = ResizeArray<Process>()

    let completed =
        TaskCompletionSource(TaskCreationOptions.RunContinuationsAsynchronously)

    let interlock =
        Path.Combine(Path.GetTempPath(), "axol-controller-simulation-" + Guid.NewGuid().ToString("N"))

    let mutable cameras: CameraAccess option = None
    let mutable arms: ArmAccess option = None

    let startChild
        (root: string)
        (python: string)
        (cancellation: CancellationToken)
        (file: string)
        (port: int)
        (prefix: string)
        =
        task {
            let info = ProcessStartInfo(python)
            info.WorkingDirectory <- root
            info.UseShellExecute <- false
            info.CreateNoWindow <- true
            info.RedirectStandardOutput <- true
            info.RedirectStandardError <- true
            info.Environment["AXOL_CONTROLLER_INTERLOCK"] <- interlock

            info.Environment["AXOL_CONTROLLER_REMOTE_TIMEOUT_MS"] <-
                string (RemoteLinkTimeout.milliseconds remoteTimeout)

            info.Environment["AXOL_TRACKING_TENTHS"] <-
                string (defaultArg liveTrackingTenths ConnectionSettings.defaults.LiveTrackingTenths)

            info.Environment["AXOL_CONTROLLER_ENDPOINT_JOINT_DEGREES"] <-
                EndpointJointTolerance.format endpointTolerance

            if file = "arm_server.py" then
                let settings = BackendSettings.load ()

                if settings.JetsonMotion then
                    let elbow = defaultArg tableReadyElbowRadPerSec TableReadyElbowSpeed.defaults

                    info.Environment["AXOL_JETSON_NAMED_EXECUTION"] <- "1"

                    info.Environment["AXOL_JETSON_PREVIEW"] <-
                        BackendSettings.jetsonPoseConfiguration settings elbow
                        |> System.Text.Json.JsonSerializer.Serialize
                else
                    info.Environment["AXOL_APP_PLANNER_PORT"] <- string planner.Value.Port
                    info.Environment["AXOL_APP_PLANNER_TOKEN"] <- planner.Value.Token
            // One-way visualization only; unavailable viewers never affect control.
            info.Environment["AXOL_SIMULATION_VIEWER_PORT"] <- "8003"

            for argument in [ "-u"; Path.Combine(root, "robot", file); "--simulate"; "--port"; string port ] do
                info.ArgumentList.Add argument

            let errors = StringBuilder()
            let child = new Process(StartInfo = info, EnableRaisingEvents = true)

            child.ErrorDataReceived.Add(fun item ->
                if not (isNull item.Data) then
                    lock errors (fun () ->
                        errors.AppendLine item.Data |> ignore

                        if errors.Length > 4096 then
                            errors.Remove(0, errors.Length - 4096) |> ignore))

            child.Exited.Add(fun _ -> completed.TrySetResult() |> ignore)

            if not (child.Start()) then
                child.Dispose()
                failwithf "Could not start simulated %s" file

            children.Add child
            child.BeginErrorReadLine()
            let! ready = child.StandardOutput.ReadLineAsync().WaitAsync(TimeSpan.FromSeconds 10.0, cancellation)

            if
                ready
                |> Option.ofObj
                |> Option.forall (fun line -> not (line.StartsWith(prefix, StringComparison.Ordinal)))
            then
                failwithf "Simulated %s failed to start: %s" file (lock errors (fun () -> errors.ToString()))
        }

    interface IRobotSession with
        member _.StartAsync cancellation =
            task {
                let root = LocalSimulation.repository ()
                let python = LocalSimulation.python root
                let port = LocalSimulation.ports ()
                do! startChild root python cancellation "adapter.py" port "READY "
                do! startChild root python cancellation "arm_server.py" (port + 2) "ARM_READY "
                do! startChild root python cancellation "video_server.py" (port + 1) "VIDEO_READY "
                cancellation.ThrowIfCancellationRequested()

                cameras <-
                    Some
                        { Endpoint = Uri $"ws://127.0.0.1:{port + 1}/video"
                          Token = "simulation" }

                arms <-
                    Some
                        { Endpoint = Uri $"ws://127.0.0.1:{port + 2}/arms"
                          TaskEndpoint = Uri $"ws://127.0.0.1:{port + 2}/task-plan"
                          Token = "simulation" }

                return Uri $"ws://127.0.0.1:{port}/control"
            }

        member _.Completion = completed.Task

        member _.StopAsync() =
            task {
                for child in children do
                    if not child.HasExited then
                        child.Kill true

                for child in children do
                    do! child.WaitForExitAsync()
                    child.Dispose()

                children.Clear()
                cameras <- None
                arms <- None

                for suffix in [ ".arms"; ".base"; ".base.new" ] do
                    File.Delete(interlock + suffix)

                if ownsPlanner && planner.IsValueCreated then
                    do! planner.Value.StopAsync()

                completed.TrySetResult() |> ignore
            }
            :> Task

    interface ICameraSession with
        member _.CameraAccess = cameras

    interface IArmSession with
        member _.ArmAccess = arms
