namespace Axol.Motion

open System
open System.IO
open System.Security.Cryptography
open System.Text
open System.Text.Json
open FsIK
open FsMotion

type LinkEnvelope = { Link: string; Corners: Vec3 list }

type MotionModel =
    { Id: string
      ProfileId: string
      Simulation: bool
      NativeJoints: string list
      Limits: Limit list
      Robot: RobotModel
      Collision: CollisionChecker
      Shapes: LinkShape list
      ShapeNames: string list
      PairRules: CollisionPairRule list
      Left: Chain
      Right: Chain
      Envelope: LinkEnvelope list
      TrainingReady: float list
      TrainingBaseline: float list
      FrameProvider: (float list -> Map<string, Pose>) option }

module MotionJson =
    let text (value: JsonElement) : string =
        value.GetString()
        |> Option.ofObj
        |> Option.defaultWith (fun () -> invalidArg "json" "Null text")

    let number (value: JsonElement) : float =
        let result = value.GetDouble()

        if not (Double.IsFinite result) then
            invalidArg "json" "Finite number required"

        result

    let numbers count (value: JsonElement) : float list =
        let result = value.EnumerateArray() |> Seq.map number |> Seq.toList

        if result.Length <> count then
            invalidArg "json" $"Expected {count} values"

        result

    let vector value : Vec3 =
        match numbers 3 value with
        | [ x; y; z ] -> Geometry.v x y z
        | _ -> invalidOp "Invalid vector"

    let optional name (value: JsonElement) : JsonElement option =
        match value.TryGetProperty(name: string) with
        | true, item when item.ValueKind <> JsonValueKind.Null -> Some item
        | _ -> None

    let digest (bytes: byte array) : string =
        SHA256.HashData bytes |> Convert.ToHexStringLower

module MotionModel =
    let configuration (model: MotionModel) (q: float list) : Map<string, float> =
        if q.Length <> model.NativeJoints.Length || not (List.forall Double.IsFinite q) then
            invalidArg "q" "Fourteen finite native joint positions required"

        List.zip model.NativeJoints q |> Map.ofList

    let frames model q : Map<string, Pose> =
        match model.FrameProvider with
        | Some evaluate -> evaluate q
        | None -> Model.frames model.Robot (configuration model q)

    /// A bounded, per-search cache behind an immutable numerical interface.
    /// Repeated prefix poses dominate preparation's measured FK workload.
    let withFrameCache (model: MotionModel) : MotionModel =
        let cache =
            System.Collections.Concurrent.ConcurrentDictionary<float list, Lazy<Map<string, Pose>>>()

        let admissions = Array.zeroCreate<int> 1

        let evaluate q =
            match cache.TryGetValue q with
            | true, value -> value.Value
            | _ when System.Threading.Interlocked.Increment(&admissions[0]) <= 8192 ->
                cache.GetOrAdd(q, fun key -> lazy (frames model key)).Value
            | _ -> frames model q

        { model with
            FrameProvider = Some evaluate }

    let private require result =
        match result with
        | Ok value -> value
        | Error error -> invalidOp error

    /// Authenticate the immutable model definition by its exact serialized bytes;
    /// all geometry and per-pair rules participate in this fingerprint.
    let load (cacheRoot: string) (envelope: JsonElement) : MotionModel =
        let fingerprint = MotionJson.text (envelope.GetProperty "profile_id")
        let definition = MotionJson.text (envelope.GetProperty "definition")

        if
            fingerprint.Length <> 64
            || fingerprint <> MotionJson.digest (Encoding.UTF8.GetBytes definition)
        then
            invalidArg "model" "Collision model fingerprint mismatch"

        if Encoding.UTF8.GetByteCount definition > 1024 * 1024 then
            invalidArg "model" "Collision model exceeds size bound"

        use document = JsonDocument.Parse definition
        let data = document.RootElement

        if data.GetProperty("version").GetInt32() <> 1 then
            invalidArg "model" "Unsupported app collision model"

        let id = MotionJson.text (data.GetProperty "model_id")
        let urdf = MotionJson.text (data.GetProperty "urdf")

        if id <> MotionJson.digest (Encoding.UTF8.GetBytes urdf) then
            invalidArg "model" "Robot URDF identity mismatch"

        let directory = Path.Combine(cacheRoot, fingerprint)
        Directory.CreateDirectory directory |> ignore
        let path = Path.Combine(directory, "robot.urdf")

        if not (File.Exists path) || File.ReadAllText path <> urdf then
            File.WriteAllText(path, urdf)

        let shapes =
            data.GetProperty("shapes").EnumerateArray()
            |> Seq.map (fun shape ->
                { Link = MotionJson.text (shape.GetProperty "link")
                  Shape =
                    { A = MotionJson.vector (shape.GetProperty "a")
                      B = MotionJson.vector (shape.GetProperty "b")
                      Radius = MotionJson.number (shape.GetProperty "radius") } })
            |> Seq.toList

        let rules =
            data.GetProperty("pairs").EnumerateArray()
            |> Seq.map (fun pair ->
                { First = pair.GetProperty("first").GetInt32()
                  Second = pair.GetProperty("second").GetInt32()
                  MinimumDistance = MotionJson.number (pair.GetProperty "minimum_distance") + 0.000002 })
            |> Seq.toList

        let simulation = data.GetProperty("simulation").GetBoolean()

        if not simulation && (rules.IsEmpty || shapes.IsEmpty) then
            invalidArg "model" "Hardware collision profile is empty"

        let robot = Model.loadWithShapes path fingerprint shapes |> require

        let names =
            data.GetProperty("native_joints").EnumerateArray()
            |> Seq.map MotionJson.text
            |> Seq.toList

        let nativeNames =
            [ for side in [ "left"; "right" ] do
                  for suffix in [ "s1_0"; "s2_0"; "s3_0"; "e1_0"; "e2_0"; "w1_0"; "w2_0" ] do
                      yield side + "_" + suffix ]

        if names <> nativeNames then
            invalidArg "model" "Unsupported native joint order"

        let limits = Model.joints robot

        if limits.Count <> 14 || names |> List.exists (limits.ContainsKey >> not) then
            invalidArg "model" "Robot joint layout mismatch"

        let boxes =
            let geometry = data.GetProperty "envelope"

            if MotionJson.text (geometry.GetProperty "model_id") <> id then
                invalidArg "model" "Envelope identity mismatch"

            geometry.GetProperty("links").EnumerateObject()
            |> Seq.map (fun link ->
                let lo = MotionJson.vector (link.Value.GetProperty "min")
                let hi = MotionJson.vector (link.Value.GetProperty "max")

                if lo.X > hi.X || lo.Y > hi.Y || lo.Z > hi.Z then
                    invalidArg "model" "Invalid link envelope"

                { Link = link.Name
                  Corners =
                    [ for x in [ lo.X; hi.X ] do
                          for y in [ lo.Y; hi.Y ] do
                              for z in [ lo.Z; hi.Z ] do
                                  yield Geometry.v x y z ] })
            |> Seq.toList

        let training = data.GetProperty "training"

        if MotionJson.text (training.GetProperty "model_id") <> id then
            invalidArg "model" "Training target identity mismatch"

        let arms value =
            let q = MotionJson.numbers 16 value in List.take 7 q @ (q |> List.skip 8 |> List.take 7)

        { Id = id
          ProfileId = fingerprint
          Simulation = simulation
          NativeJoints = names
          Limits = names |> List.map (fun name -> limits[name])
          Robot = robot
          Collision = CalibratedCollision.create robot fingerprint rules 20 |> require
          Shapes = shapes
          ShapeNames =
            data.GetProperty("shapes").EnumerateArray()
            |> Seq.map (fun shape -> MotionJson.text (shape.GetProperty "name"))
            |> Seq.toList
          PairRules = rules
          Left = Model.chain robot "left_gripper" |> require
          Right = Model.chain robot "right_gripper" |> require
          Envelope = boxes
          TrainingReady = arms (training.GetProperty "native_state")
          TrainingBaseline = arms (training.GetProperty "baseline_state")
          FrameProvider = None }
