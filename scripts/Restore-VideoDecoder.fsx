open System
open System.IO
open System.IO.Compression
open System.Net.Http
open System.Security.Cryptography

let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__, ".."))
let folder = Path.Combine(root, "artifacts/video")
let archive = Path.Combine(folder, "ffmpeg.zip")
let runtime = Path.Combine(folder, "runtime")

let url =
    "https://github.com/BtbN/FFmpeg-Builds/releases/download/autobuild-2026-11-03-12-50/ffmpeg-n9.0.2-45-g1e65c6cd5d-win64-lgpl-shared-9.0.zip"

let expected = "BE035A7F1763FDAB8430949BED65EAB94DC91CBDEA1D03607E4AC5403E73CE76"

let restore () =
    Directory.CreateDirectory folder |> ignore

    if not (File.Exists archive) then
        use http = new HttpClient(Timeout = TimeSpan.FromMinutes 5.)
        use output = File.Create(archive + ".download")
        use input = http.GetStreamAsync(url).GetAwaiter().GetResult()
        input.CopyTo output
        output.Close()
        File.Move(archive + ".download", archive, true)

    use stream = File.OpenRead archive

    if Convert.ToHexString(SHA256.HashData stream) <> expected then
        failwith "Video decoder archive hash mismatch"

    ZipFile.ExtractToDirectory(archive, runtime, true)
    printfn "Pinned FFmpeg LGPL runtime restored"

restore ()
