#r "nuget: MathNet.Numerics, 5.0.0"
#load "Profile.fsx"

open Profile
open System
open System.IO
open System.Diagnostics
open System.Text.Json
open System.Threading
open FsIK
open FsMotion

let watch = Stopwatch.StartNew()
let s = sqrt 0.5
let orientationL: Quaternion = { W = s; X = -s; Y = 0.; Z = 0. }
let orientationR: Quaternion = { W = 0.; X = 0.; Y = -s; Z = s }

let target isLeft y z : Pose =
    { Position = Geometry.v 0.35 (y + (if isLeft then 0.145 else -0.145)) z
      Orientation = if isLeft then orientationL else orientationR }

let options =
    { Solver.defaults with
        PositionTolerance = 1e-5
        OrientationTolerance = 1e-4 }

let solve chain pose seed local =
    match
        (if local then
             Solver.solveNear options 0.1 chain pose seed
         else
             Solver.solve options chain pose seed)
    with
    | Solved solution -> solution.Angles
    | Failed error -> failwithf "Box IK failed: %A" error

let mutable previous = start
let samples = ResizeArray<float list>()
let boxes = ResizeArray<float array>()
let held = ResizeArray<bool>()
let segments = ResizeArray<obj>()

let get chain (q: Map<string, float>) =
    Geometry.names chain |> List.map (fun n -> q[n])

let both y z local =
    let l = solve left (target true y z) (get left previous) local
    let r = solve right (target false (-y) z) (get right previous) local
    Map.ofList (List.zip names (l @ r))
// Shared quintic clock for all 14 joints, with rest at each verified waypoint.
let append title (waypoints: Map<string, float> list) z attached =
    let before = samples.Count

    for goal in waypoints do
        match edge previous goal CancellationToken.None |> unwrap with
        | ClearEdge -> ()
        | e -> failwithf "%s swept collision check failed: %A" title e

        let a = names |> List.map (fun n -> previous[n]) |> List.toArray
        let b = names |> List.map (fun n -> goal[n]) |> List.toArray
        let delta = Array.map2 (fun x y -> abs (x - y)) a b |> Array.max
        let duration = max 0.25 (max (1.875 * delta / 0.08) (sqrt (6. * delta / 0.15)))
        let count = int (ceil (duration * 120.))

        for i in (if samples.Count = 0 then 0 else 1) .. count do
            let t = float i / float count
            let blend = t * t * t * (10. + t * (-15. + 6. * t))
            let q = Array.map2 (fun x y -> x + (y - x) * blend) a b
            samples.Add(Array.toList q)
            let pose = Geometry.forward left (q[0..6] |> Array.toList)
            let offset = Geometry.rotate pose.Orientation (Geometry.v 0. 0. -0.145)
            boxes.Add [| 0.35; 0.; (if attached then pose.Position.Z + offset.Z else z) |]
            held.Add attached

        previous <- goal

    segments.Add(
        box
            {| title = title
               end_frame = samples.Count - 1
               duration_s = float (samples.Count - before) / 120. |}
    )

    printfn "%s: %d frames" title (samples.Count - before)

let approach = both 0.27 0.45 false

let path =
    Planner.plan
        { Planner.defaults with
            Margin = margin
            MaxSeconds = 30. }
        model
        sceneId
        checker
        names
        previous
        approach
        CancellationToken.None
    |> unwrap

append "Approach opposite box sides" (List.tail path.Configurations) 0.45 false

for i in 1..14 do
    let q = both (0.27 - 0.005 * float i) 0.45 true

    append
        (if i = 14 then
             "Grasp both sides (simulated)"
         else
             "Close hands toward box")
        [ q ]
        0.45
        false

for i in 1..20 do
    let q = both 0.20 (0.45 + 0.005 * float i) true
    append "Lift together +10 cm" [ q ] 0.45 true

for i in 1..20 do
    let q = both 0.20 (0.55 - 0.005 * float i) true
    append "Lower together onto support" [ q ] 0.45 true

for i in 1..14 do
    let q = both (0.20 + 0.005 * float i) 0.45 true
    append "Release and withdraw" [ q ] 0.45 false

let returning =
    Planner.plan
        { Planner.defaults with
            Margin = margin
            MaxSeconds = 30. }
        model
        sceneId
        checker
        names
        previous
        start
        CancellationToken.None
    |> unwrap

append "Return both arms to start" (List.tail returning.Configurations) 0.45 false

let payload =
    {| title = "Coordinated two-arm cardboard box lift"
       planner = "FsIK + FsMotion 0.1.0-local.2"
       profile =
        "SIMULATION ONLY: home-calibrated collision profile with cross-arm checks. Box contact and grip forces are not modeled."
       names = names
       rate = 120
       frames = samples.ToArray()
       box_positions = boxes.ToArray()
       box_attached = held.ToArray()
       box_size = [| 0.22; 0.40; 0.20 |]
       segments = segments.ToArray()
       planning_ms = watch.Elapsed.TotalMilliseconds
       urdf = folder + "/axol.urdf"
       other_arm_fixed = false
       hardware_connected = false |}

File.WriteAllText(Path.Combine(__SOURCE_DIRECTORY__, "box-motion.json"), JsonSerializer.Serialize payload)
printfn "BOX_PLAN_READY %.1f s, %.0f ms generation" (float samples.Count / 120.) watch.Elapsed.TotalMilliseconds
