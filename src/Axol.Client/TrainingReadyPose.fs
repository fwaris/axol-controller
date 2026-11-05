namespace Axol.Client

open System
open System.Text.Json

type RecordedReadyPose =
    { Id: Guid
      Name: string
      ModelId: string
      Dataset: string
      Revision: string
      Episode: int
      Frame: int
      SourceUrl: string
      NativeState: float list
      BaselineState: float list
      Links: float list list
      BaselineLinks: float list list }

module TrainingReadyPose =
    let reference: RecordedReadyPose =
        use stream =
            typeof<ArmPose>.Assembly.GetManifestResourceStream("Axol.Client.TrainingReadyPose.json")
            |> Option.ofObj
            |> Option.defaultWith (fun () -> invalidOp "Missing recorded ready-pose resource.")

        use document = JsonDocument.Parse stream
        let root = document.RootElement

        let text name =
            root.GetProperty(name: string).GetString()
            |> Option.ofObj
            |> Option.defaultWith (fun () -> invalidOp "Invalid recorded ready-pose text.")

        let vector (value: JsonElement) =
            value.EnumerateArray() |> Seq.map _.GetDouble() |> Seq.toList

        let points name =
            root.GetProperty(name: string).EnumerateArray() |> Seq.map vector |> Seq.toList

        let value =
            { Id = Guid.Parse(text "id")
              Name = text "name"
              ModelId = text "model_id"
              Dataset = text "dataset"
              Revision = text "revision"
              Episode = root.GetProperty("episode_index").GetInt32()
              Frame = root.GetProperty("frame_index").GetInt32()
              SourceUrl = text "source_url"
              NativeState = vector (root.GetProperty("native_state"))
              BaselineState = vector (root.GetProperty("baseline_state"))
              Links = points "links"
              BaselineLinks = points "baseline_links" }

        let validState state =
            List.length state = 16 && List.forall Double.IsFinite state

        let validLinks links =
            List.length links = 18
            && links
               |> List.forall (fun point ->
                   List.length point = 3
                   && point |> List.forall (fun v -> Double.IsFinite v && abs v <= 3.))

        if
            root.GetProperty("version").GetInt32() <> 1
            || value.ModelId.Length <> 64
            || value.Revision.Length <> 40
            || not (validState value.NativeState && validState value.BaselineState)
            || not (validLinks value.Links && validLinks value.BaselineLinks)
        then
            invalidOp "Invalid recorded ready-pose resource."

        value

    let forRobot (host: string) (modelId: string) : Result<SavedArmPose, string> =
        if modelId <> reference.ModelId then
            Error "This recorded ready pose belongs to a different arm model. Capture a ready pose for this robot."
        elif String.IsNullOrWhiteSpace host then
            Error "A robot identity is required for the recorded ready pose."
        else
            Ok
                { Id = reference.Id
                  Name = reference.Name
                  RobotHost = host
                  ModelId = reference.ModelId
                  // Exclude both gripper channels; moving to this posture never commands the jaws.
                  Pose =
                    ArmPose.ofValues (
                        List.take 7 reference.NativeState
                        @ (reference.NativeState |> List.skip 8 |> List.take 7)
                    ) }

    let visualization (generation: Guid) : VisualizationPreview =
        { Generation = generation
          ModelId = reference.ModelId
          Duration = 4.
          Links = List.replicate 33 reference.Links
          GrippersMeasured = false
          SurfaceAudit = None
          IllustratedPose = None
          Depth = None
          CorrectedLinks = [] }
