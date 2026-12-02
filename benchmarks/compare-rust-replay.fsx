#I "../src/Axol.Controller/bin/Release/net11.0-windows"
#r "MathNet.Numerics.dll"
#r "FsIK.dll"
#r "Axol.Client.dll"

open System
open System.Diagnostics
open System.IO
open System.Text.Json
open FsIK

let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, ".."))

let cycle =
    match fsi.CommandLineArgs with
    | [| _; directory |] -> directory
    | _ -> failwith "Pass the path of a recorded Cartesian cycle"

let model = Path.Combine(root, "training/geometry/axol-runtime-sdk-0.2.37.urdf")
let exe = Path.Combine(root, "native/axol-backend/target/release/axol-backend.exe")

let run () =
    let info =
        ProcessStartInfo(exe, UseShellExecute = false, RedirectStandardOutput = true)

    for value in [ "replay-trace"; cycle; model ] do
        info.ArgumentList.Add value

    info.ArgumentList.Add(JsonSerializer.Serialize Axol.Client.BackendSettings.defaults)
    use child = Process.Start(info)
    let output = child.StandardOutput.ReadToEnd()
    child.WaitForExit()

    if child.ExitCode <> 0 then
        failwith "Rust replay rejected the cycle"

    use result = JsonDocument.Parse output
    result.RootElement.Clone()

let numbers (value: JsonElement) =
    value.EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList

let read name =
    JsonDocument.Parse(File.ReadAllText(Path.Combine(cycle, name)))

let input = read "input.json"
let prediction = read "prediction.json"

let state =
    numbers (input.RootElement.GetProperty("observation").GetProperty("state"))
    |> List.take 7

let chain = Geometry.load model "root" "left_gripper"

let action =
    prediction.RootElement.GetProperty("cartesian").GetProperty("actions")[0]
    |> numbers

let pose = Geometry.forward chain state

let delta =
    Geometry.rotate pose.Orientation (Geometry.v action[0] action[1] action[2])

let plan () =
    Translation.planContinuous chain state delta |> Result.defaultWith failwith

plan () |> ignore

let traces =
    [ for _ in 1..5 do
          let rust = run ()
          let timer = Stopwatch.StartNew()
          let reference = plan ()
          timer.Stop()

          let actual =
              rust.GetProperty("path").EnumerateArray() |> Seq.map numbers |> Seq.toList

          let maxError =
              List.map2 (List.map2 (fun a b -> abs (a - b))) reference.Samples actual
              |> List.concat
              |> List.max

          if
              maxError > 1e-8
              || abs (reference.DurationSeconds - rust.GetProperty("duration_s").GetDouble()) > 1e-9
          then
              failwithf "Trajectory mismatch: %.6g radians" maxError

          yield
              {| fsharp_ms = timer.Elapsed.TotalMilliseconds
                 rust_ms = rust.GetProperty("planning_ms").GetDouble()
                 max_error_rad = maxError
                 samples = actual.Length |} ]

printfn "%s" (JsonSerializer.Serialize traces)
