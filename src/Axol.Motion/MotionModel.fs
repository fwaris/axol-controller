namespace Axol.Motion

open System
open System.IO
open System.Security.Cryptography
open System.Text
open System.Text.Json
open FsIK
open FsMotion

type LinkEnvelope = { Link: string; Corners: Vec3 list }

type FingerTipReference =
    { Name: string
      Link: string
      Closed: Vec3
      Open: Vec3 }

type GripperSurface =
    { Name: string
      Link: string
      Vertices: Vec3 list }

module SurfacePolicy =
    [<Literal>]
    let Version = 3

    [<Literal>]
    let Margin = 0.010

    [<Literal>]
    let GeometryId = "b671d9f0ffdd49342019ab4b5882f5cf2cf6cbd7c923db82cfec72bd7ca72e01"

type BodyRepair =
    { Links: string list
      Capsules: CollisionPairRule list
      Boxes: CollisionPairRule list
      Reserve: float }

type MotionModel =
    { UrdfPath: string
      RustNumerics: bool
      Id: string
      ProfileId: string
      Simulation: bool
      NativeJoints: string list
      Limits: Limit list
      Robot: RobotModel
      Collision: CollisionChecker
      Shapes: LinkShape list
      ShapeNames: string list
      PairRules: CollisionPairRule list
      BoxShapes: SdkBodyBox list
      BoxRules: CollisionPairRule list
      Left: Chain
      Right: Chain
      Envelope: LinkEnvelope list
      Surfaces: GripperSurface list
      DepthScene: (PoseDepthGrid * GripperSurface list) option
      SurfaceRadius: float
      FingerTips: FingerTipReference list
      MinimumTipHeight: float option
      TableReady: float list option
      TableReadySplayed: float list option
      VrTableRoute: JsonElement option
      FullArmTableLevels: Map<string, float list list>
      TableReadySplayedLevels: float list list
      TrainingReady: float list
      TrainingBaseline: float list
      BodyRepair: BodyRepair option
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
    /// Depth envelopes use the six SDK mesh hulls, including both jaw extremes.
    /// The legacy single gripper box contains empty space far below those meshes.
    /// Keep every observed depth return; this is geometry refinement, not self masking.
    let depthSurfaces (model: MotionModel) : GripperSurface list =
        let grippers =
            [ for side in [ "left"; "right" ] do
                  let link = side + "_gripper"

                  for suffix in [ "gripper"; "finger_1"; "finger_2" ] do
                      let name = side + "_" + suffix

                      match model.Surfaces |> List.filter (fun part -> part.Name = name && part.Link = link) with
                      | [ part ] when part.Vertices.Length >= 4 -> yield part
                      | _ -> invalidOp $"Missing SDK depth surface: {name}" ]

        let arms =
            model.Envelope
            |> List.filter (fun box ->
                (box.Link.StartsWith("left_") || box.Link.StartsWith("right_"))
                && not (box.Link.EndsWith("_gripper")))
            |> List.map (fun box ->
                { Name = box.Link
                  Link = box.Link
                  Vertices = box.Corners })

        arms @ grippers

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

    let private measureCollisions allowBroadPhase reserve (model: MotionModel) (frames: Map<string, Pose>) =
        let capsules =
            model.Shapes
            |> List.map (fun shape -> Model.transformShape frames[shape.Link] shape.Shape)
            |> List.toArray

        let labels = List.toArray model.ShapeNames
        let broadPhase = allowBroadPhase && CollisionBounds.enabled

        let bounds =
            if broadPhase then
                capsules
                |> Array.map (fun capsule -> CollisionBounds.segment capsule.A capsule.B)
            else
                [||]

        let capsulePairs =
            [ for rule in model.PairRules do
                  let first = capsules[rule.First]
                  let second = capsules[rule.Second]

                  let clear =
                      broadPhase
                      && abs first.Radius <= 16.
                      && abs second.Radius <= 16.
                      && CollisionBounds.separated
                          bounds[rule.First]
                          bounds[rule.Second]
                          (first.Radius + second.Radius + rule.MinimumDistance + reserve)

                  if not clear then
                      struct (labels[rule.First],
                              labels[rule.Second],
                              (if model.RustNumerics then
                                   NativeCollision.capsule first second
                               else
                                   Collision.distance first second),
                              rule.MinimumDistance) ]

        let boxes =
            model.BoxShapes
            |> List.map (fun box -> box, Geometry.compose frames[box.Link] box.Pose)
            |> List.toArray

        let boxPairs =
            [ for rule in model.BoxRules do
                  let box, pose = boxes[rule.Second]
                  let capsule = capsules[rule.First]

                  let distance =
                      if broadPhase then
                          SdkBodyCollision.distanceIfNear
                              model.RustNumerics
                              capsule
                              pose
                              box.HalfExtent
                              (rule.MinimumDistance + reserve)
                      else
                          ValueSome(SdkBodyCollision.distance model.RustNumerics capsule pose box.HalfExtent)

                  match distance with
                  | ValueSome separation -> struct (labels[rule.First], box.Name, separation, rule.MinimumDistance)
                  | ValueNone -> () ]

        capsulePairs @ boxPairs

    let private nativeDistances =
        System.Runtime.CompilerServices.ConditionalWeakTable<
            MotionModel,
            System.Func<Map<string, Pose>, struct (string * string * float * float) list>
         >()

    let private rustMeasurements model frames =
        let evaluate =
            nativeDistances.GetValue(
                model,
                fun key ->
                    let links =
                        (key.Shapes |> List.map _.Link) @ (key.BoxShapes |> List.map _.Link)
                        |> List.distinct
                        |> List.toArray

                    let rules = key.PairRules @ key.BoxRules
                    let packed = NativePairs.pack links key.Shapes key.BoxShapes rules
                    let capsules = List.toArray key.ShapeNames
                    let boxes = key.BoxShapes |> List.map _.Name |> List.toArray
                    let nc = key.PairRules.Length

                    let labels =
                        rules
                        |> List.mapi (fun i r ->
                            capsules[r.First],
                            (if i < nc then capsules[r.Second] else boxes[r.Second]),
                            r.MinimumDistance)
                        |> List.toArray

                    System.Func<_, _>(fun positions ->
                        let distances = NativePairs.evaluate links packed nc positions

                        Array.map2 (fun (a, b, floor) d -> struct (a, b, d, floor)) labels distances
                        |> Array.toList)
            )

        evaluate.Invoke frames

    let collisionMeasurements model frames =
        if model.RustNumerics then
            rustMeasurements model frames
        else
            measureCollisions false 0. model frames

    let internal collisionCandidates model frames = measureCollisions true 0. model frames

    let timedBodyViolation model q reserve =
        measureCollisions true reserve model (frames model q)
        |> List.tryPick (fun struct (first, second, distance, minimum) ->
            if not (Double.IsFinite distance) || distance < minimum + reserve then
                Some(first, second, distance, minimum + reserve)
            else
                None)

    // A custom or replaced checker must continue to certify its own edges.
    let private sdkEdges =
        System.Runtime.CompilerServices.ConditionalWeakTable<CollisionChecker, objnull array * (float * float)>()

    let private sources model : objnull array =
        [| box model.Robot
           box model.NativeJoints
           box model.Shapes
           box model.BoxShapes
           box model.PairRules
           box model.BoxRules |]

    let internal sdkEdgeParameters model =
        match sdkEdges.TryGetValue model.Collision with
        | true, (original, parameters) when
            Array.forall2 (fun a b -> obj.ReferenceEquals(a, b)) original (sources model)
            ->
            Some parameters
        | _ -> None

    let withCollisionRules (model: MotionModel) rules boxRules =
        let capsuleChecker =
            CalibratedCollision.create model.Robot model.ProfileId rules 20 |> require

        let configured =
            { model with
                PairRules = rules
                BoxRules = boxRules
                Collision = capsuleChecker }

        if List.isEmpty boxRules then
            configured
        else
            let report q =
                let measurements =
                    (if model.RustNumerics then
                         frames configured (model.NativeJoints |> List.map (fun name -> Map.find name q))
                     else
                         Model.frames model.Robot q)
                    |> collisionMeasurements configured

                if measurements |> List.exists (fun struct (_, _, d, _) -> not (Double.IsFinite d)) then
                    Error "Invalid SDK collision distance"
                else
                    let struct (first, second, distance, floor) =
                        measurements |> List.minBy (fun struct (_, _, d, f) -> d - f)

                    let margin = distance - floor

                    Ok
                        { MinimumClearance = margin
                          Closest =
                            Some
                                { First = first
                                  Second = second
                                  Clearance = margin } }

            let boxReach =
                model.BoxShapes
                |> List.map (fun box -> Geometry.norm box.Pose.Position + Geometry.norm box.HalfExtent)
                |> List.max

            let reach = 2. * (Model.reach model.Robot + boxReach)

            let searchError =
                model.Shapes
                |> List.map (fun shape -> SdkBodyCollision.searchError shape.Shape)
                |> List.max

            let result =
                { configured with
                    Collision =
                        { capsuleChecker with
                            Configuration = report
                            Edge =
                                if model.RustNumerics && NativeFrames.isCanonical model.FrameProvider then
                                    NativePairs.edge
                                        model.Robot
                                        model.NativeJoints
                                        model.Shapes
                                        model.BoxShapes
                                        rules
                                        boxRules
                                        model.ShapeNames
                                        reach
                                        searchError
                                else
                                    SdkBodyCollision.edge reach searchError model.NativeJoints report } }

            if model.RustNumerics && NativeFrames.isCanonical model.FrameProvider then
                sdkEdges.Add(result.Collision, (sources result, (reach, searchError)))

            result

    /// Keep a moving pair clear of the observed sweep allowance while fitting
    /// another posture. The measured start remains eligible for a departure.
    let reserveBodyPair model state first second reserve =
        let measurements = collisionMeasurements model (frames model state)

        let room =
            measurements
            |> List.choose (fun struct (a, b, d, floor) -> if a = first && b = second then Some(d - floor) else None)

        match room with
        | [] -> model
        | available ->
            let searchError =
                model.Shapes
                |> List.map (fun shape -> SdkBodyCollision.searchError shape.Shape)
                |> List.fold max 0.
            // Leave room to certify departure from the measured start.
            // The IK target still requests the full moving clearance.
            let extra = min reserve (max 0. (List.min available - 2. * searchError - 0.000002))

            let active box (rule: CollisionPairRule) =
                let name =
                    if box then
                        model.BoxShapes[rule.Second].Name
                    else
                        model.ShapeNames[rule.Second]

                model.ShapeNames[rule.First] = first && name = second

            let raiseRule box (rule: CollisionPairRule) =
                if active box rule then
                    { rule with
                        MinimumDistance = rule.MinimumDistance + extra }
                else
                    rule

            let configured =
                withCollisionRules
                    model
                    (List.map (raiseRule false) model.PairRules)
                    (List.map (raiseRule true) model.BoxRules)

            let pairModel =
                { configured with
                    PairRules = List.filter (active false) configured.PairRules
                    BoxRules = List.filter (active true) configured.BoxRules }

            let movingLinks =
                [ for rule in pairModel.PairRules do
                      yield model.Shapes[rule.First].Link
                      yield model.Shapes[rule.Second].Link
                  for rule in pairModel.BoxRules do
                      yield model.Shapes[rule.First].Link
                      yield model.BoxShapes[rule.Second].Link ]

            { configured with
                BodyRepair =
                    Some
                        { Links = movingLinks
                          Capsules = pairModel.PairRules
                          Boxes = pairModel.BoxRules
                          Reserve = reserve - extra } }

    let activeRepair model side =
        model.BodyRepair
        |> Option.filter (fun repair ->
            repair.Links
            |> List.exists (fun link -> link.StartsWith(side + "_", StringComparison.Ordinal)))

    let repairGap model side frames =
        match activeRepair model side with
        | None -> 1.
        | Some repair ->
            collisionMeasurements
                { model with
                    PairRules = repair.Capsules
                    BoxRules = repair.Boxes }
                frames
            |> List.map (fun struct (_, _, distance, floor) -> distance - floor - repair.Reserve)
            |> List.min

    /// Authenticate the immutable model definition by its exact serialized bytes;
    /// all geometry and per-pair rules participate in this fingerprint.
    let loadWithIk useRust (cacheRoot: string) (envelope: JsonElement) : MotionModel =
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

        let version = data.GetProperty("version").GetInt32()

        if version <> 1 && version <> 2 then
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

        let pairRules (name: string) =
            data.GetProperty(name).EnumerateArray()
            |> Seq.map (fun pair ->
                { First = pair.GetProperty("first").GetInt32()
                  Second = pair.GetProperty("second").GetInt32()
                  MinimumDistance = MotionJson.number (pair.GetProperty "minimum_distance") + 0.000002 })
            |> Seq.toList

        let rules = pairRules "pairs"

        let boxShapes, boxRules =
            if version = 1 then
                [], []
            else
                let boxes =
                    data.GetProperty("boxes").EnumerateArray()
                    |> Seq.map (fun box ->
                        let orientation =
                            match MotionJson.numbers 4 (box.GetProperty "orientation") with
                            | [ w; x; y; z ] when abs (w * w + x * x + y * y + z * z - 1.) < 1e-6 ->
                                { W = w; X = x; Y = y; Z = z }
                            | _ -> invalidArg "model" "Invalid SDK box orientation"

                        let half = MotionJson.vector (box.GetProperty "half_extent")

                        if min half.X (min half.Y half.Z) <= 0. then
                            invalidArg "model" "Invalid SDK box size"

                        { Name = MotionJson.text (box.GetProperty "name")
                          Link = MotionJson.text (box.GetProperty "link")
                          Pose =
                            { Position = MotionJson.vector (box.GetProperty "position")
                              Orientation = orientation }
                          HalfExtent = half })
                    |> Seq.toList

                let rules = pairRules "box_pairs"

                if
                    boxes.IsEmpty
                    || rules.IsEmpty
                    || rules
                       |> List.exists (fun rule ->
                           rule.First < 0
                           || rule.First >= shapes.Length
                           || rule.Second < 0
                           || rule.Second >= boxes.Length)
                then
                    invalidArg "model" "Invalid SDK capsule-to-box policy"

                boxes, rules

        let simulation = data.GetProperty("simulation").GetBoolean()

        if not simulation && ((rules.IsEmpty && boxRules.IsEmpty) || shapes.IsEmpty) then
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

                let corners =
                    [ for x in [ lo.X; hi.X ] do
                          for y in [ lo.Y; hi.Y ] do
                              for z in [ lo.Z; hi.Z ] do
                                  yield Geometry.v x y z ]

                if
                    (link.Name = "left_e2" || link.Name = "right_e2")
                    && (lo.X = hi.X
                        || lo.Y = hi.Y
                        || lo.Z = hi.Z
                        || List.exists (fun v -> Geometry.norm v > 0.5) corners)
                then
                    invalidArg "model" "Invalid elbow envelope"

                { Link = link.Name; Corners = corners })
            |> Seq.toList

        let training = data.GetProperty "training"

        if MotionJson.text (training.GetProperty "model_id") <> id then
            invalidArg "model" "Training target identity mismatch"

        let arms value =
            let q = MotionJson.numbers 16 value in List.take 7 q @ (q |> List.skip 8 |> List.take 7)

        let armChain tip =
            let chain = Model.chain robot tip |> require

            if useRust then
                let joints = Model.jointDefinitions robot

                let root =
                    Set.difference (joints |> Seq.map _.Parent |> Set.ofSeq) (joints |> Seq.map _.Child |> Set.ofSeq)
                    |> Seq.exactlyOne

                NativeIk.register urdf root tip chain
            else
                chain

        { UrdfPath = path
          RustNumerics = useRust
          Id = id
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
          BoxShapes = boxShapes
          BoxRules = boxRules
          Left = armChain "left_gripper"
          Right = armChain "right_gripper"
          Envelope = boxes
          Surfaces =
            match MotionJson.optional "gripper_surfaces" (data.GetProperty "envelope") with
            | None -> []
            | Some geometry ->
                if MotionJson.text (geometry.GetProperty "geometry_id") <> SurfacePolicy.GeometryId then
                    invalidArg "model" "Gripper surface geometry identity mismatch"

                geometry.GetProperty("surfaces").EnumerateArray()
                |> Seq.map (fun part ->
                    { Name = MotionJson.text (part.GetProperty "name")
                      Link = MotionJson.text (part.GetProperty "link")
                      Vertices =
                        part.GetProperty("vertices").EnumerateArray()
                        |> Seq.map MotionJson.vector
                        |> Seq.toList })
                |> Seq.toList
                |> fun surfaces ->
                    let expected =
                        Set.ofList
                            [ "left_gripper"
                              "left_finger_1"
                              "left_finger_2"
                              "right_gripper"
                              "right_finger_1"
                              "right_finger_2" ]

                    if
                        surfaces.Length <> 6
                        || (surfaces |> List.map _.Name |> Set.ofList) <> expected
                        || (surfaces
                            |> List.exists (fun part ->
                                part.Link <> part.Name.Split('_')[0] + "_gripper"
                                || part.Vertices.Length < 4
                                || part.Vertices.Length > 512
                                || part.Vertices |> List.exists (fun v -> Geometry.norm v > 0.5)))
                    then
                        invalidArg "model" "Six bounded SDK gripper surface hulls required"

                    surfaces
          SurfaceRadius =
            let origins =
                System.Xml.Linq.XDocument.Parse(urdf).Descendants(System.Xml.Linq.XName.Get "origin")

            0.5
            + (origins
               |> Seq.sumBy (fun origin ->
                   match origin.Attribute(System.Xml.Linq.XName.Get "xyz") |> Option.ofObj with
                   | None -> 0.
                   | Some xyz ->
                       xyz.Value.Split(' ', StringSplitOptions.RemoveEmptyEntries)
                       |> Array.map (fun x -> Double.Parse(x, Globalization.CultureInfo.InvariantCulture) ** 2.)
                       |> Array.sum
                       |> sqrt))
          FingerTips =
            match MotionJson.optional "tip_centers" (data.GetProperty "envelope") with
            | None -> []
            | Some entries ->
                let tips: FingerTipReference list =
                    entries.EnumerateArray()
                    |> Seq.map (fun entry ->
                        { Name = MotionJson.text (entry.GetProperty "name")
                          Link = MotionJson.text (entry.GetProperty "link")
                          Closed = MotionJson.vector (entry.GetProperty "closed")
                          Open = MotionJson.vector (entry.GetProperty "open") })
                    |> Seq.toList

                let expected =
                    Set.ofList [ "left_finger_1"; "left_finger_2"; "right_finger_1"; "right_finger_2" ]

                if
                    tips.Length <> 4
                    || Set.ofList (List.map (fun (tip: FingerTipReference) -> tip.Name) tips)
                       <> expected
                    || tips
                       |> List.exists (fun tip ->
                           tip.Link
                           <> (if tip.Name.StartsWith("left_", StringComparison.Ordinal) then
                                   "left_gripper"
                               else
                                   "right_gripper"))
                then
                    invalidArg "model" "Invalid fingertip reference geometry"

                tips
          DepthScene = None
          MinimumTipHeight = None
          TableReady =
            MotionJson.optional "table_ready_joints" training
            |> Option.map (MotionJson.numbers 14)
          TableReadySplayed =
            MotionJson.optional "table_ready_splayed_joints" training
            |> Option.map (MotionJson.numbers 14)
          VrTableRoute =
            MotionJson.optional "vr_table_routes" training
            |> Option.bind (MotionJson.optional id)
            |> Option.map _.Clone()
          FullArmTableLevels =
            MotionJson.optional "table_ready_full_arm_levels" training
            |> Option.bind (MotionJson.optional id)
            |> Option.map (fun levels ->
                levels.EnumerateObject()
                |> Seq.map (fun field ->
                    field.Name, (field.Value.EnumerateArray() |> Seq.map (MotionJson.numbers 14) |> Seq.toList))
                |> Map.ofSeq)
            |> Option.defaultValue Map.empty
          TableReadySplayedLevels =
            MotionJson.optional "table_ready_splayed_levels" training
            |> Option.map (fun value ->
                if value.GetArrayLength() > 12 then
                    invalidArg "model" "Too many splayed Table ready calibrations"

                value.EnumerateArray() |> Seq.map (MotionJson.numbers 14) |> Seq.toList)
            |> Option.defaultValue []
          TrainingReady = arms (training.GetProperty "native_state")
          TrainingBaseline = arms (training.GetProperty "baseline_state")
          BodyRepair = None
          FrameProvider =
            if useRust then
                Some(NativeFrames.provider robot names)
            else
                None }
        |> fun model ->
            if version = 2 then
                let samples = data.GetProperty("fixtures").EnumerateArray() |> Seq.toList

                if samples.Length <> 21 then
                    invalidArg "model" "SDK box collision fixtures required"

                for sample in samples do
                    let q = MotionJson.numbers 14 (sample.GetProperty "q")

                    let expected =
                        MotionJson.numbers (rules.Length + boxRules.Length) (sample.GetProperty "distances")

                    let actual =
                        collisionMeasurements model (frames model q)
                        |> List.map (fun struct (_, _, distance, _) -> distance)

                    if List.exists2 (fun a b -> not (Double.IsFinite a) || abs (a - b) > 0.000002) actual expected then
                        invalidArg "model" "App collision distances differ from the SDK fixtures"

                withCollisionRules model rules boxRules
            else
                model

    let load cacheRoot envelope = loadWithIk false cacheRoot envelope
