namespace Axol.Client

open System
open System.IO
open System.Text.Json

type ArmWorkspaceState =
    { Chat: ArmChatSettings
      Poses: SavedArmPose list }

/// Persistence boundary. Domain state and pose catalogs stay immutable.
type ArmWorkspace(path: string) =
    let gate = obj ()

    let validate (poses: SavedArmPose list) =
        if
            poses.Length > 100
            || (poses |> List.map _.Id |> Set.ofList).Count <> poses.Length
            || (poses
                |> List.exists (fun pose ->
                    String.IsNullOrWhiteSpace pose.Name
                    || pose.Name.Length > 80
                    || String.IsNullOrWhiteSpace pose.RobotHost
                    || pose.ModelId.Length <> 64
                    || not (ArmPose.valid pose.Pose)))
        then
            invalidArg "poses" "Invalid saved pose catalog."

    member private _.LoadCore() =
        if not (File.Exists path) then
            { Chat = ArmChatSettings.defaults
              Poses = [] }
        else
            use document = JsonDocument.Parse(File.ReadAllText path)
            let root = document.RootElement

            if root.GetProperty("version").GetInt32() <> 1 then
                failwith "Unsupported arm workspace version."

            let text name (value: JsonElement) =
                value.GetProperty(name: string).GetString()
                |> Option.ofObj
                |> Option.defaultWith (fun () -> failwith "Null workspace value.")

            let poses =
                root.GetProperty("poses").EnumerateArray()
                |> Seq.map (fun value ->
                    { Id = Guid.Parse(text "id" value)
                      Name = text "name" value
                      RobotHost = text "robot_host" value
                      ModelId = text "model_id" value
                      Pose =
                        value.GetProperty("joints").EnumerateArray()
                        |> Seq.map _.GetDouble()
                        |> ArmPose.ofValues })
                |> Seq.toList

            validate poses

            { Chat =
                { BaseUrl = text "base_url" root
                  Model = text "model" root }
              Poses = poses }

    member private _.SaveCore(state: ArmWorkspaceState) =
        validate state.Poses

        let directory =
            Path.GetDirectoryName path |> Option.ofObj |> Option.defaultValue "."

        Directory.CreateDirectory directory |> ignore
        use stream = new MemoryStream()
        use writer = new Utf8JsonWriter(stream, JsonWriterOptions(Indented = true))
        writer.WriteStartObject()
        writer.WriteNumber("version", 1)
        writer.WriteString("base_url", state.Chat.BaseUrl)
        writer.WriteString("model", state.Chat.Model)
        writer.WritePropertyName "poses"
        writer.WriteStartArray()

        for pose in state.Poses do
            if not (ArmPose.valid pose.Pose) then
                invalidArg "state" "Invalid saved pose."

            writer.WriteStartObject()
            writer.WriteString("id", pose.Id.ToString())
            writer.WriteString("name", pose.Name)
            writer.WriteString("robot_host", pose.RobotHost)
            writer.WriteString("model_id", pose.ModelId)
            writer.WritePropertyName "joints"
            writer.WriteStartArray()

            for value in ArmPose.values pose.Pose do
                writer.WriteNumberValue value

            writer.WriteEndArray()
            writer.WriteEndObject()

        writer.WriteEndArray()
        writer.WriteEndObject()
        writer.Flush()
        let temporary = path + ".new"
        File.WriteAllBytes(temporary, stream.ToArray())
        File.Move(temporary, path, true)

    member this.Load() = lock gate (fun () -> this.LoadCore())

    member this.Save state =
        lock gate (fun () -> this.SaveCore state)

    static member Default() =
        ArmWorkspace(
            Path.Combine(
                Environment.GetFolderPath Environment.SpecialFolder.LocalApplicationData,
                "Axol.Controller",
                "poses.json"
            )
        )
