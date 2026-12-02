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

    use command =
        ssh.CreateCommand(
            "/opt/axol/uv/tools/almond-axol/bin/python -c 'import json,sys,os;sys.path.insert(0,os.path.expanduser(\"~/.local/share/axol-controller\"));from app_motion_model import model_bundle;print(json.dumps(model_bundle(False)))'"
        )

    let output = command.Execute()

    if command.ExitStatus.GetValueOrDefault(-1) <> 0 then
        failwith command.Error

    let lines = output.Split('\n') |> Array.filter (fun line -> line.StartsWith "{")
    File.WriteAllText("temp/table-comparison/live-profile.json", Array.last lines)

run ()
