#r "nuget: SSH.NET, 2026.0.0"
#r "../src/Axol.Controller/bin/Release/net11.0-windows/FsIK.dll"
#r "../src/Axol.Controller/bin/Release/net11.0-windows/FsMotion.dll"
#r "../src/Axol.Client/bin/Release/net11.0/Axol.Motion.dll"
#r "../src/Axol.Client/bin/Release/net11.0/Axol.LiveKit.dll"
#r "../src/Axol.Client/bin/Release/net11.0/Axol.Client.dll"

open System
open System.IO
open System.Security.Cryptography
open System.Text
open Axol.Client
open Renci.SshNet

let install () =
    let settings, secrets = SettingsRepository.Default().Load()

    let connection () =
        let authentication =
            new PasswordAuthenticationMethod(settings.Username, secrets.Password)

        ConnectionInfo(settings.Host, settings.SshPort, settings.Username, authentication)

    let trust (client: BaseClient) =
        client.HostKeyReceived.Add(fun args ->
            args.CanTrust <- settings.HostKey <> "" && settings.HostKey = "SHA256:" + args.FingerPrintSHA256)

    use ssh = new SshClient(connection ())
    trust ssh
    ssh.Connect()

    let code =
        """import os,pathlib,subprocess,sys
root=pathlib.Path.home()/'.local/share/axol-controller'
root.mkdir(parents=True,exist_ok=True)
sdk='/opt/axol/uv/tools/almond-axol/bin/python'
if not pathlib.Path(sdk).is_file(): sdk=sys.executable
venv=root/'livekit-venv'
if not (venv/'bin/python').exists():subprocess.run([sdk,'-m','venv',str(venv)],check=True)
subprocess.run([str(venv/'bin/python'),'-m','pip','install','livekit==1.2.1','websockets==15.0.1'],check=True)
print('LIVEKIT_DEPENDENCIES_READY',flush=True)
"""

    let encoded = Convert.ToBase64String(Encoding.UTF8.GetBytes code)

    use command =
        ssh.CreateCommand($"python3 -c 'exec(__import__(\"base64\").b64decode(\"{encoded}\"))'")

    command.CommandTimeout <- TimeSpan.FromMinutes 5.
    let result = command.Execute()

    if command.ExitStatus.GetValueOrDefault(-1) <> 0 then
        failwith ("LiveKit isolated dependency setup failed: " + command.Error)

    if not (result.Contains "LIVEKIT_DEPENDENCIES_READY") then
        failwith "LiveKit dependency setup was not acknowledged"

    use sftp = new SftpClient(connection ())
    trust sftp
    sftp.Connect()

    let local =
        Path.Combine(
            Environment.GetFolderPath Environment.SpecialFolder.UserProfile,
            ".nuget/packages/livekit.rtc.dotnet/0.1.7-axol.4/runtimes/linux-arm64/native/liblivekit_ffi.so"
        )

    use bytes = File.OpenRead local

    if
        (SHA256.HashData bytes |> Convert.ToHexStringLower)
        <> "122f1435a24eaece572732177fdf2af62c769ff678c9ef1cca641d97dd06225b"
    then
        failwith "Pinned LiveKit ARM64 runtime hash mismatch"

    bytes.Position <- 0L

    let target =
        sftp.WorkingDirectory.TrimEnd('/')
        + "/.local/share/axol-controller/liblivekit_ffi-0.13.4.so"

    let temporary = target + ".stage-" + Guid.NewGuid().ToString("N")
    sftp.UploadFile(bytes, temporary)
    use verify = ssh.CreateCommand($"sha256sum '{temporary}'")

    if not (verify.Execute().StartsWith "122f1435a24eaece572732177fdf2af62c769ff678c9ef1cca641d97dd06225b") then
        failwith "Uploaded LiveKit runtime verification failed"

    sftp.RenameFile(temporary, target, true)
    printfn "Installed isolated LiveKit Python 1.2.1 and pinned ARM64 FFI 0.13.4. Robot SDK unchanged."
    sftp.Disconnect()
    ssh.Disconnect()

install ()
