namespace Axol.Client

open System
open System.IO
open System.Text.Json

type BackendSettings =
    { JetsonMotion: bool
      UseMinkTaskIk: bool
      PoseVelocity: float
      PoseAcceleration: float
      PoseTipSpeed: float
      UseRustIk: bool
      InferenceTimeoutMs: int
      PollIntervalMs: int
      MotionModelId: string
      InferenceSteps: int
      GuidanceScale: float
      FlowShift: float
      Seed: int
      ReplayModelPath: string
      SampleRateHz: int
      JointVelocity: float
      JointAcceleration: float
      TipSpeed: float
      MaxDurationSeconds: float
      ContinuityRadius: float
      SubdivisionDepth: int
      MaxWaypoints: int
      LiveKitDirectory: string
      LiveKitVersion: string
      LiveKitSignalPort: int
      LiveKitMediaUdpPort: int
      LiveKitIceTcpPort: int }

module BackendSettings =
    let defaults =
        { JetsonMotion = false
          UseMinkTaskIk = true
          PoseVelocity = 0.05
          PoseAcceleration = 0.05
          PoseTipSpeed = 0.01
          UseRustIk = false
          InferenceTimeoutMs = 55000
          PollIntervalMs = 50
          MotionModelId = "axol-cartesian-v1-175117af4038-iter-1000"
          InferenceSteps = 16
          GuidanceScale = 1.5
          FlowShift = 5.
          Seed = 42
          SampleRateHz = 120
          JointVelocity = 0.1
          JointAcceleration = 0.2
          TipSpeed = 0.02
          MaxDurationSeconds = 150.
          ContinuityRadius = 0.1
          SubdivisionDepth = 8
          MaxWaypoints = 4096
          LiveKitDirectory = @"D:\s\axol-runtime\livekit"
          LiveKitVersion = "1.13.11"
          LiveKitSignalPort = 7880
          LiveKitMediaUdpPort = 7882
          LiveKitIceTcpPort = 7881
          ReplayModelPath = Path.Combine(AppContext.BaseDirectory, "policy", "axol-runtime-sdk-0.2.37.urdf") }

    let jetsonPoseConfiguration settings elbow =
        {| version = 1
           elbow = elbow
           mink_task_ik = settings.UseMinkTaskIk
           velocity = settings.PoseVelocity
           acceleration = settings.PoseAcceleration
           tip = settings.PoseTipSpeed |}

    let validate value =
        if
            String.IsNullOrWhiteSpace value.MotionModelId
            || not (value.MotionModelId.StartsWith("axol-", StringComparison.Ordinal))
        then
            invalidArg "MotionModelId" "Select the exact served ID of the fine-tuned Axol motion model."

        let poseLimits =
            [ value.PoseVelocity, 0.05
              value.PoseAcceleration, 0.05
              value.PoseTipSpeed, 0.01 ]

        if
            poseLimits
            |> List.exists (fun (v, ceiling) -> not (Double.IsFinite v) || v <= 0. || v > ceiling)
        then
            invalidArg "poseLimits" "Jetson pose limits exceed the validated joint, acceleration or tip speed range."

        if
            value.InferenceTimeoutMs <= 0
            || value.PollIntervalMs <= 0
            || value.PollIntervalMs > value.InferenceTimeoutMs
        then
            invalidArg
                "timing"
                "Polling interval and timeout must be positive, with polling interval at most the timeout."

        if
            value.InferenceSteps < 1
            || not (Double.IsFinite value.GuidanceScale && Double.IsFinite value.FlowShift)
            || value.GuidanceScale < 0.
            || value.FlowShift <= 0.
        then
            invalidArg "sampling" "Provide positive steps and flow shift, and a finite nonnegative guidance scale."

        if
            String.IsNullOrWhiteSpace value.ReplayModelPath
            || not (Path.IsPathFullyQualified value.ReplayModelPath)
        then
            invalidArg "model" "Choose an absolute runtime URDF path."

        if
            not (Path.IsPathFullyQualified value.LiveKitDirectory)
            || not (Version.TryParse(value.LiveKitVersion) |> fst)
            || value.LiveKitSignalPort = value.LiveKitIceTcpPort
            || List.exists
                (fun p -> p < 1 || p > 65535)
                [ value.LiveKitIceTcpPort; value.LiveKitSignalPort; value.LiveKitMediaUdpPort ]
        then
            invalidArg
                "livekit"
                "Select an absolute runtime directory, an installed server version and valid ports with distinct TCP listeners."

        let limits =
            [ value.JointVelocity
              value.JointAcceleration
              value.TipSpeed
              value.MaxDurationSeconds
              value.ContinuityRadius ]

        if
            value.SampleRateHz < 1
            || value.SubdivisionDepth < 0
            || value.SubdivisionDepth > 255
            || value.MaxWaypoints < 2
            || value.MaxWaypoints > 1000000
            || float value.SampleRateHz * value.MaxDurationSeconds > 1000000.
            || List.exists (fun x -> not (Double.IsFinite x) || x <= 0.) limits
        then
            invalidArg "planner" "Invalid replay motion limits or trajectory capacity."

        value

    let private path =
        Path.Combine(
            Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData),
            "Axol.Controller",
            "policy-backend.json"
        )

    let load () =
        if not (File.Exists path) then
            defaults
        else
            let merged =
                JsonSerializer.SerializeToNode(defaults)
                |> Option.ofObj
                |> Option.get
                |> _.AsObject()

            use document = JsonDocument.Parse(File.ReadAllText path)

            for field in document.RootElement.EnumerateObject() do
                if merged.ContainsKey field.Name then
                    merged[field.Name] <- System.Text.Json.Nodes.JsonNode.Parse(field.Value.GetRawText())

            let stored = JsonSerializer.Deserialize<BackendSettings>(merged.ToJsonString())

            stored
            |> Option.ofObj
            |> Option.defaultWith (fun () -> invalidOp "Invalid policy backend settings")
            |> validate

    let save settings =
        let value = validate settings

        Directory.CreateDirectory((FileInfo path).DirectoryName |> Option.ofObj |> Option.get)
        |> ignore

        let temporary = path + "." + Guid.NewGuid().ToString("N") + ".tmp"

        try
            File.WriteAllText(temporary, JsonSerializer.Serialize value)
            File.Move(temporary, path, true)
        finally
            if File.Exists temporary then
                File.Delete temporary
