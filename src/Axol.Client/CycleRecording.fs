namespace Axol.Client

open System
open System.IO
open System.Text.Json
open System.Threading.Tasks

/// Bounded evidence storage. Callers run writes off the UI and motor threads.
module CycleRecording =
    let private gate = obj ()
    let directory = @"D:\s\diagnostics\axol-cycles"
    let maximumBytes = 500L * 1024L * 1024L

    let private cycles root =
        DirectoryInfo(root).EnumerateDirectories()
        |> Seq.filter (fun d ->
            (d.Attributes &&& FileAttributes.ReparsePoint) = enum 0
            && (Guid.TryParse d.Name |> fst))
        |> Seq.sortByDescending _.LastWriteTimeUtc
        |> Seq.toList

    let private bytes (dir: DirectoryInfo) =
        dir.EnumerateFiles() |> Seq.sumBy _.Length

    let retain root =
        if Directory.Exists root then
            let entries = cycles root
            let mutable count = entries.Length
            let mutable size = entries |> List.sumBy bytes

            for entry in List.rev entries do
                if count > 100 || size > maximumBytes then
                    size <- size - bytes entry
                    // Only our GUID cycle folders, with flat owned files, are eligible.
                    for file in entry.EnumerateFiles() do
                        file.Delete()

                    if Seq.isEmpty (entry.EnumerateDirectories()) then
                        entry.Delete()

                    count <- count - 1

    let writeAt root (cycle: Guid) (name: string) (content: byte array) =
        if Path.GetFileName name <> name || content.LongLength > maximumBytes then
            invalidArg "content" "Invalid cycle recording entry"

        lock gate (fun () ->
            let folder = Path.Combine(root, string cycle)
            Directory.CreateDirectory folder |> ignore
            let target = Path.Combine(folder, name)
            File.WriteAllBytes(target + ".pending", content)
            File.Move(target + ".pending", target, true)
            retain root)

    let write cycle name content = writeAt directory cycle name content

    let json cycle name value =
        write cycle name (JsonSerializer.SerializeToUtf8Bytes value)

    let receipt (raw: string) =
        task {
            use document = JsonDocument.Parse raw
            let value = document.RootElement

            match value.TryGetProperty "cycle_id", value.TryGetProperty "kind" with
            | (true, id), (true, kind) when kind.GetString() = "task_cycle_receipt" ->
                let cycle = id.GetGuid()
                let stage = value.GetProperty("stage").GetString()
                do! Task.Run(fun () -> json cycle ($"receipt-{stage}.json") value)
            | _ -> ()
        }
