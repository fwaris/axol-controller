namespace Axol.LiveKit

open System
open System.Diagnostics
open System.IO
open System.Net
open System.Net.Http
open System.Net.NetworkInformation
open System.Text.Json
open System.Threading
open System.Threading.Tasks
open Livekit.Server.Sdk.Dotnet

type SessionBootstrap(session: RealtimeSession, robotConfiguration: string) =
    member _.Session = session
    member _.RobotConfiguration = robotConfiguration

    override _.ToString() =
        "LiveKit session bootstrap (credentials hidden)"

module LocalServer =
    type Settings =
        { RuntimeDirectory: string
          ServerVersion: string
          SignalPort: int
          MediaUdpPort: int
          IceTcpPort: int }

    let private gate = new SemaphoreSlim(1, 1)

    let private tailscaleAddress () =
        NetworkInterface.GetAllNetworkInterfaces()
        |> Array.collect (fun nic -> nic.GetIPProperties().UnicastAddresses |> Seq.map _.Address |> Seq.toArray)
        |> Array.tryFind (fun address ->
            let bytes = address.GetAddressBytes()
            bytes.Length = 4 && bytes[0] = 100uy && bytes[1] >= 64uy && bytes[1] <= 127uy)
        |> Option.defaultWith (fun () -> invalidOp "Tailscale IPv4 address unavailable; connect Tailscale first")

    let private reachable (address: Uri) (token: CancellationToken) =
        task {
            try
                use handler = new HttpClientHandler(UseProxy = false)
                use http = new HttpClient(handler, Timeout = TimeSpan.FromSeconds 1.)
                let uri = UriBuilder(address, Scheme = "http")
                let! result = http.GetAsync(uri.Uri, token)
                return result.IsSuccessStatusCode
            with _ ->
                return false
        }

    let private ensure (settings: Settings) (token: CancellationToken) =
        task {
            do! gate.WaitAsync token

            try
                let address = tailscaleAddress ()
                let endpoint = Uri $"ws://{address}:{settings.SignalPort}"
                let secretsPath = Path.Combine(settings.RuntimeDirectory, "server-secrets.json")

                let executable =
                    Path.Combine(settings.RuntimeDirectory, settings.ServerVersion, "livekit-server.exe")

                if not (File.Exists secretsPath && File.Exists executable) then
                    invalidOp "Local LiveKit runtime missing. Run scripts/Start-LiveKit.ps1 once to install it."

                use credentials = JsonDocument.Parse(File.ReadAllText secretsPath)

                let text key =
                    credentials.RootElement.GetProperty(key: string).GetString()
                    |> Option.ofObj
                    |> Option.get

                let apiKey, secret = text "key", text "secret"
                let! running = reachable endpoint token

                if not running then
                    let config =
                        JsonSerializer.Serialize
                            {| port = settings.SignalPort
                               bind_addresses = [| string address |]
                               log_level = "warn"
                               rtc =
                                {| node_ip = string address
                                   use_external_ip = false
                                   udp_port = settings.MediaUdpPort
                                   tcp_port = settings.IceTcpPort
                                   stun_servers = [||]
                                   ips = {| includes = [| string address + "/32" |] |} |}
                               turn = {| enabled = false |}
                               keys = Map.ofList [ apiKey, secret ] |}

                    let configPath = Path.Combine(settings.RuntimeDirectory, "server-managed.json")
                    File.WriteAllText(configPath, config)
                    // Config contains the API secret; inherit the installer-protected ACL.
                    if OperatingSystem.IsWindows() then
                        let info = System.IO.FileInfo secretsPath
                        let target = System.IO.FileInfo configPath

                        System.IO.FileSystemAclExtensions.SetAccessControl(
                            target,
                            System.IO.FileSystemAclExtensions.GetAccessControl info
                        )

                    let start =
                        ProcessStartInfo(
                            executable,
                            UseShellExecute = false,
                            CreateNoWindow = true,
                            RedirectStandardOutput = true,
                            RedirectStandardError = true
                        )

                    start.ArgumentList.Add "--config"
                    start.ArgumentList.Add configPath

                    let serverProcess =
                        Process.Start start
                        |> Option.ofObj
                        |> Option.defaultWith (fun () -> invalidOp "Could not start local LiveKit")

                    serverProcess.BeginOutputReadLine()
                    serverProcess.BeginErrorReadLine()
                    let began = Stopwatch.StartNew()
                    let mutable ready = false

                    while not ready && began.Elapsed.TotalSeconds < 8. && not serverProcess.HasExited do
                        do! Task.Delay(100, token)
                        let! value = reachable endpoint token
                        ready <- value

                    if not ready then
                        invalidOp
                            "Local LiveKit failed to start; check the configured media and signaling ports and the managed server configuration"

                return endpoint, apiKey, secret
            finally
                gate.Release() |> ignore
        }

    let prepare settings planningPort (cancellation: CancellationToken) =
        task {
            let! endpoint, apiKey, secret = ensure settings cancellation
            let id = Guid.NewGuid()

            let binding =
                { Session = id
                  Server = endpoint
                  RobotIdentity = "robot-" + id.ToString("N")
                  DesktopIdentity = "desktop-" + id.ToString("N")
                  RoomPrefix = "axol-" + id.ToString("N") }

            let mint identity purpose publish =
                AccessToken(apiKey, secret)
                    .WithIdentity(identity)
                    .WithGrants(
                        VideoGrants(
                            RoomJoin = true,
                            Room = RoomNames.name binding purpose,
                            CanPublish = publish,
                            CanSubscribe = true,
                            CanPublishData = true
                        )
                    )
                    .ToJwt()

            let robotTokens =
                [ Control; Media; Bulk ]
                |> List.map (fun purpose ->
                    RoomNames.suffix purpose,
                    mint (binding.RobotIdentity + "-" + RoomNames.suffix purpose) purpose (purpose = Media))
                |> Map.ofList

            let links =
                [ Control; Media; Bulk ]
                |> List.map (fun purpose ->
                    let identity = binding.DesktopIdentity + "-" + RoomNames.suffix purpose

                    purpose,
                    new RoomLink(
                        endpoint,
                        RoomNames.name binding purpose,
                        binding.RobotIdentity + "-" + RoomNames.suffix purpose,
                        mint identity purpose false,
                        settings.MediaUdpPort
                    ))
                |> Map.ofList

            let mediaIdentity = binding.DesktopIdentity + "-video"

            let media =
                new MediaPeer(
                    endpoint,
                    RoomNames.name binding Media,
                    mediaIdentity,
                    mint mediaIdentity Media false,
                    binding.RobotIdentity + "-media",
                    settings.MediaUdpPort
                )

            // Standard native LiveKit video track; H.265 is decoded by our pinned FFI.
            let videoTransport = EncodedRtp

            let session =
                let transportLinks =
                    links
                    |> Map.map (fun _ (link: RoomLink) ->
                        { Messages = link.Messages
                          Failed = link.Failed
                          StartAsync = fun token -> link.StartAsync token :> Task
                          StopAsync = fun () -> link.StopAsync() :> Task
                          Send = fun _ id seq msg lossy token -> link.SendAsync(id, seq, msg, lossy, token) :> Task })

                new RealtimeSession(binding, transportLinks, Some media, planningPort, videoTransport = videoTransport)

            try
                do! session.StartAsync cancellation
            with error ->
                do! session.StopAsync()
                raise error

            let robot =
                JsonSerializer.Serialize
                    {| version = 2
                       topology = RoomNames.topology
                       room = RoomNames.name binding Control
                       encoded_video_transport = EncodedVideoTransport.wire videoTransport
                       session = id.ToString("N")
                       ice_udp_port = settings.MediaUdpPort
                       server = string endpoint
                       room_prefix = binding.RoomPrefix
                       robot_identity = binding.RobotIdentity
                       desktop_identity = binding.DesktopIdentity
                       robot_tokens = robotTokens |}

            return SessionBootstrap(session, robot)
        }
