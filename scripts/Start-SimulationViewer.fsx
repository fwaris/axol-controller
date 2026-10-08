open System
open System.Diagnostics
open System.IO
open System.Text.Json
open System.Threading.Tasks

let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, ".."))
let args = fsi.CommandLineArgs |> Array.skip 1

let option name fallback =
    args
    |> Array.tryFindIndex ((=) name)
    |> Option.map (fun index -> args[index + 1])
    |> Option.defaultValue fallback

let python =
    option "--python" (Path.Combine(root, "temp/mathnet-ik/Simulation/.venv/Scripts/python.exe"))

let urdf =
    option "--urdf" (Path.Combine(root, "temp/mathnet-ik/Simulation/sdk/almond_axol/kinematics/urdf/axol.urdf"))

if not (File.Exists python && File.Exists urdf) then
    failwith "Supply --python for an environment with viser/yourdfpy and --urdf for the Axol URDF with meshes."

let info = ProcessStartInfo(python)
info.WorkingDirectory <- root
info.UseShellExecute <- false
info.CreateNoWindow <- true
info.RedirectStandardOutput <- true
info.RedirectStandardError <- true

for argument in
    [ "-u"
      Path.Combine(root, "robot/simulation_viewer.py")
      "--urdf"
      urdf
      "--port"
      "8002" ] do
    info.ArgumentList.Add argument

let runViewer () =
    use viewer = new Process(StartInfo = info)

    let ready =
        TaskCompletionSource<string>(TaskCreationOptions.RunContinuationsAsynchronously)

    viewer.OutputDataReceived.Add(fun event ->
        if not (isNull event.Data) then
            if event.Data.StartsWith "LIVE_VIEWER_READY " then
                ready.TrySetResult event.Data |> ignore

            printfn "%s" event.Data)

    viewer.ErrorDataReceived.Add(fun event ->
        if not (isNull event.Data) then
            eprintfn "%s" event.Data)

    if not (viewer.Start()) then
        failwith "Viewer did not start."

    viewer.BeginOutputReadLine()
    viewer.BeginErrorReadLine()

    try
        let message =
            ready.Task.WaitAsync(TimeSpan.FromSeconds(30.0)).GetAwaiter().GetResult()

        Directory.CreateDirectory(Path.Combine(root, "temp/live-viewer")) |> ignore

        File.WriteAllText(
            Path.Combine(root, "temp/live-viewer/process.json"),
            JsonSerializer.Serialize
                {| pid = viewer.Id
                   url = "http://127.0.0.1:8002" |}
        )

        printfn "%s" message
        viewer.WaitForExit()
    finally
        if not viewer.HasExited then
            viewer.Kill true

runViewer ()
