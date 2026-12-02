#r "nuget: SSH.NET, 2026.0.0"
#r "../../src/Axol.Controller/bin/Release/net11.0-windows/FsIK.dll"
#r "../../src/Axol.Controller/bin/Release/net11.0-windows/FsMotion.dll"
#r "../../src/Axol.Client/bin/Release/net11.0/Axol.Motion.dll"
#r "../../src/Axol.Client/bin/Release/net11.0/Axol.LiveKit.dll"
#r "../../src/Axol.Client/bin/Release/net11.0/Axol.Client.dll"

open System
open System.IO
open Axol.Client
open Renci.SshNet

let settings, secrets = SettingsRepository.Default().Load()

let info =
    ConnectionInfo(
        settings.Host,
        settings.SshPort,
        settings.Username,
        new PasswordAuthenticationMethod(settings.Username, secrets.Password)
    )

let trust (client: BaseClient) =
    client.HostKeyReceived.Add(fun args ->
        args.CanTrust <- settings.HostKey <> "" && settings.HostKey = "SHA256:" + args.FingerPrintSHA256)

    client.Connect()

let run () =
    use ssh = new SshClient(info)
    trust ssh
    use create = ssh.RunCommand("mktemp -d /tmp/axol-retiming-XXXXXXXX")
    let directory = create.Result.Trim()

    if not (Text.RegularExpressions.Regex.IsMatch(directory, "^/tmp/axol-retiming-[A-Za-z0-9]+$")) then
        failwith "Temporary directory unavailable"

    use sftp = new SftpClient(info)
    trust sftp

    let files =
        Array.append
            [| Path.Combine(__SOURCE_DIRECTORY__, "validate_on_jetson.py") |]
            (Directory.GetFiles(fsi.CommandLineArgs[1], "*.json.gz"))

    try
        for file in files do
            use input = File.OpenRead file
            sftp.UploadFile(input, directory + "/" + Path.GetFileName file)

        use command =
            ssh.CreateCommand(
                "/opt/axol/uv/tools/almond-axol/bin/python "
                + directory
                + "/validate_on_jetson.py"
            )

        command.CommandTimeout <- TimeSpan.FromMinutes 12.
        let output = command.Execute()

        if command.ExitStatus.GetValueOrDefault(-1) <> 0 then
            failwith command.Error

        File.WriteAllText(Path.Combine(fsi.CommandLineArgs[1], "jetson.jsonl"), output)
        printfn "%s" output
    finally
        for file in files do
            let path = directory + "/" + Path.GetFileName file

            if sftp.Exists path then
                sftp.DeleteFile path

        if sftp.Exists directory then
            // Python may generate a cache in this private folder. Leave any unrecognized files alone.
            if
                sftp.ListDirectory(directory)
                |> Seq.forall (fun f -> f.Name = "." || f.Name = "..")
            then
                sftp.DeleteDirectory directory

run ()
