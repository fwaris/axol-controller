#r "../../src/Axol.Controller/bin/Release/net11.0-windows/FsIK.dll"
#r "../../src/Axol.Controller/bin/Release/net11.0-windows/FsMotion.dll"

open System
open System.IO
open System.Diagnostics
open System.Text.Json
open System.Threading
open FsIK
open FsMotion

let unwrap =
    function
    | Ok x -> x
    | Error e -> failwithf "%A" e

let directory = __SOURCE_DIRECTORY__

let folder =
    Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, "../../../FsIK/tests/FsMotion.Tests/axol"))

let links =
    [ "base"
      "s1"
      "left_s2"
      "left_s3"
      "left_e1"
      "left_e2"
      "left_w0"
      "left_w1"
      "left_w2"
      "left_gripper"
      "right_s2"
      "right_s3"
      "right_e1"
      "right_e2"
      "right_w0"
      "right_w1"
      "right_w2"
      "right_gripper" ]

let side (name: string) =
    if name.StartsWith "left_" then Some "left"
    elif name.StartsWith "right_" then Some "right"
    else None

let torso name = name = "base" || name = "s1"

let mount (name: string) =
    name.EndsWith "_s2" || name.EndsWith "_s3"
// Explicit SIMULATION-ONLY profile: SDK within-arm/mount exclusions;
// cross-arm checks additionally retained. Not a production collision profile.
let allowed =
    [ for a in links do
          for b in links do
              if
                  a < b
                  && ((torso a && torso b)
                      || (side a = side b && (side a |> Option.isSome))
                      || (torso a && mount b)
                      || (torso b && mount a))
              then
                  yield a, b ]

let model =
    Model.load
        (folder + "/axol.urdf")
        (fun (uri: string) ->
            Path.Combine(folder, "meshes", Path.GetFileName uri |> Option.ofObj |> Option.defaultValue ""))
        allowed
    |> unwrap

let left = Model.chain model "left_gripper" |> unwrap
let right = Model.chain model "right_gripper" |> unwrap
let names = Geometry.names left @ Geometry.names right
let active = Geometry.names left
let initial = [ -0.2; -0.4; 0.; 0.7; 0.; -0.3; 0. ]
let start = List.zip names (initial @ List.map (~-) initial) |> Map.ofList
let home = Model.joints model |> Map.map (fun _ _ -> 0.)
let homeShapes = Model.shapesAt model home |> List.toArray
let margin = 0.005

let floors =
    [ for i in 0 .. homeShapes.Length - 1 do
          for j in i + 1 .. homeShapes.Length - 1 do
              let a, b = homeShapes[i], homeShapes[j]

              if not (Model.excluded model a.Link b.Link) then
                  let floor =
                      if torso a.Link || torso b.Link then
                          min margin (Collision.distance a.Shape b.Shape - margin)
                      else
                          margin

                  yield Model.pair a.Link b.Link, floor ]
    |> Map.ofList

let report q =
    try
        let shapes = Model.shapesAt model q |> List.toArray

        let contacts =
            [ for i in 0 .. shapes.Length - 1 do
                  for j in i + 1 .. shapes.Length - 1 do
                      let a, b = shapes[i], shapes[j]

                      match floors.TryFind(Model.pair a.Link b.Link) with
                      | Some floor ->
                          yield
                              { First = a.Link
                                Second = b.Link
                                Clearance = Collision.distance a.Shape b.Shape - floor + margin }
                      | None -> () ]

        let nearest = contacts |> List.minBy _.Clearance

        Ok
            { MinimumClearance = nearest.Clearance
              Closest = Some nearest }
    with error ->
        Error error.Message

let edge a b (token: CancellationToken) =
    let rec certify depth a b =
        if token.IsCancellationRequested then
            Ok InterruptedEdge
        else
            match report a, report b with
            | Error e, _
            | _, Error e -> Error e
            | Ok ra, Ok rb when min ra.MinimumClearance rb.MinimumClearance <= margin ->
                Ok(
                    BlockedEdge(
                        if ra.MinimumClearance < rb.MinimumClearance then
                            ra.Closest
                        else
                            rb.Closest
                    )
                )
            | Ok ra, Ok rb ->
                let delta = a |> Map.toList |> List.sumBy (fun (n, q) -> abs (q - b[n]))

                if min ra.MinimumClearance rb.MinimumClearance - margin > 2. * Model.reach model * delta then
                    Ok ClearEdge
                elif depth >= 20 then
                    Ok UncertifiedEdge
                else
                    let mid = a |> Map.map (fun n q -> (q + b[n]) / 2.)

                    match certify (depth + 1) a mid with
                    | Ok ClearEdge -> certify (depth + 1) mid b
                    | r -> r

    certify 0 a b

let sceneId = "simulation-only-sdk-inspired-home-calibration"

let checker =
    { ModelId = Model.id model
      SceneId = sceneId
      Margin = margin
      Configuration = report
      Edge = edge }

printfn "Simulation profile starting clearance: %A" (report start)
