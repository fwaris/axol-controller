#r "../../tests/Axol.Motion.Tests/bin/Release/net11.0/FSharp.Control.AsyncSeq.dll"
#r "../../tests/Axol.Motion.Tests/bin/Release/net11.0/FsIK.dll"
#r "../../tests/Axol.Motion.Tests/bin/Release/net11.0/FsMotion.dll"
#r "../../tests/Axol.Motion.Tests/bin/Release/net11.0/Axol.Motion.dll"

open System
open System.IO
open System.Text.Json
open System.Threading
open System.Diagnostics
open Axol.Motion

let fixture =
    JsonDocument.Parse(File.ReadAllText(Path.Combine(__SOURCE_DIRECTORY__, "fixture.json")))

let template = fixture.RootElement.GetProperty("template")
let profile = JsonDocument.Parse(File.ReadAllText(fsi.CommandLineArgs[1]))

let calibration =
    JsonDocument.Parse(File.ReadAllText("src/Axol.Client/Assets/training-ready-pose.json"))

let baseModel = MotionModel.load "temp/table-planner-model" profile.RootElement

let values name =
    calibration.RootElement.GetProperty(string name).GetProperty(baseModel.Id)

let sdk =
    { baseModel with
        TableReadySplayed = Some(values "table_ready_splayed_by_model" |> MotionJson.numbers 14)
        TableReadySplayedLevels =
            values "table_ready_splayed_levels_by_model"
            |> fun rows -> rows.EnumerateArray() |> Seq.map (MotionJson.numbers 14) |> Seq.toList }

let start = template.GetProperty("start") |> MotionJson.numbers 14

let action =
    {| kind = template.GetProperty("preparation_profile")
       model_id = sdk.Id
       request_id = template.GetProperty("request_id")
       carry_policy = template.GetProperty("carry_policy")
       default_pose_policy = template.GetProperty("default_pose_policy")
       preparation_binding = template.GetProperty("preparation_binding")
       operator_direct = true
       pose_scene_override_policy = template.GetProperty("pose_scene_override_policy") |}

let request = JsonSerializer.Serialize {| start = start; action = action |}

let trials = ResizeArray<_>()

for speed, count in [ 0.015, 34645; 0.020, 25985 ] do
    let mutable first = None

    for run in 1..3 do
        let watch = Stopwatch.StartNew()

        let plan =
            MotionPlanning.plan
                { MotionPlanning.defaults with
                    TableReadyElbowRadPerSec = speed }
                sdk
                request
                (JsonSerializer.SerializeToElement {| default_contact_threshold = 6. |})
                ignore
                CancellationToken.None
            |> Async.RunSynchronously

        watch.Stop()
        let rows = plan.GetProperty("path")
        let digest = plan.GetProperty("digest").GetString()

        if rows.GetArrayLength() <> count || (first.IsSome && first.Value <> digest) then
            failwith "Baseline changed"

        first <- Some digest

        trials.Add
            {| speed = speed
               run = run
               planning_s = watch.Elapsed.TotalSeconds
               duration = plan.GetProperty("duration").GetDouble()
               samples = count
               digest = digest |}

        printfn
            "%.3f run %d planning %.4fs duration %.4fs samples %d"
            speed
            run
            watch.Elapsed.TotalSeconds
            (plan.GetProperty("duration").GetDouble())
            count

File.WriteAllText(
    Path.Combine(Path.GetDirectoryName(Path.GetFullPath(fsi.CommandLineArgs[1])), "production.json"),
    JsonSerializer.Serialize trials
)
