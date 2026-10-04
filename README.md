# Axol controller

Standalone F#/.NET 10 Windows desktop controller for supervised Jelly base motion without VR. Uses Avalonia.FuncUI/Elmish and the UI/runtime patterns from `C:\s\repos\vllm_study`. There is no project dependency on the drone repository.

```text
Avalonia keyboard/UI -> F# runtime -> loopback SSH forward over Tailscale
                                       -> Python adapter on Axol -> Jelly SDK -> Rust/CAN
```

## Build and run

Requires the .NET 10 SDK (`global.json` pins 10.0.401, allowing newer patches) and Tailscale. The Windows app uses SSH.NET; no terminal or local Python is required for a normal robot connection. Windows OpenSSH is used only for manual recovery.

```powershell
cd C:\s\repos\axol-controller
dotnet build Axol.slnx -c Release
.\scripts\Start-Controller.ps1
```

Open **Settings**, enter the Tailscale host (`axol`), existing Linux **User ID**, and **SSH password**. Leave **Use SSH password for sudo** checked when both passwords are the same; otherwise enter the separate sudo password. **Save settings** saves preferences and, when Remember is checked, stores the passwords in Windows Credential Manager under a host/user-specific target. `%LOCALAPPDATA%\Axol.Controller\settings.json` contains no passwords. Unchecking Remember and saving removes the saved credential for that host/user; the password stays available only for this app session.

Click **Connect**. On first connection, the app refuses authentication until you verify and explicitly trust the displayed SHA256 SSH host fingerprint. A changed host key is also refused. You can verify the matching key on Axol with `ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub -E sha256` (or the matching host key file if another algorithm was selected). Then click **Trust this SSH host**, followed by **Connect** again.

The app signs in, deploys two bundled scripts to `~/.local/share/axol-controller`, establishes a loopback SSH forward, authenticates sudo through the SSH command's stdin, and starts the supervised adapter. Passwords are never passed in command-line arguments or environment variables. The supervisor discovers the installed SDK interpreter, checks watchdogs, Rust binary and existing settings, and refuses active operations or lockouts. It does not install or upgrade robot packages. **Connected · Disarmed** means the actual adapter handshake succeeded; connecting enables no motors. Real mode rejects simulator handshakes.

If discovery cannot locate the existing installation, supply its paths:

```powershell
.\scripts\Start-Controller.ps1 -Username YOUR_USERNAME -SdkPython /absolute/sdk/environment/bin/python -AlmondHome /absolute/almond/settings/directory
```

Close other robot-control clients before connecting. End an older manual launcher with Ctrl+C before using the app's managed connection. The supervisor refuses competing manual sessions and existing Jelly Rust processes. It temporarily stops `axol.service` while the F# app owns the base. **The browser host connection is unavailable during this exclusive session.** Click **Disconnect** or close the app to stop/disarm, end the adapter, and restore the service if it was previously running. Wait for shutdown/restoration to finish before reconnecting through the browser.

Cancelling Connect stops startup; the supervisor requires an explicit authenticated start handshake before changing service ownership. EOF or Stop on its control stream requests adapter shutdown, including when the desktop process disappears. If SSH loss prevents confirming shutdown, the app reports that restoration is unconfirmed; verify that the adapter has exited before manual recovery. It never blindly restarts a service while a Jelly controller is alive.

After an interrupted supervisor, inspect the robot and use:

```powershell
.\scripts\Start-Controller.ps1 -Username YOUR_USERNAME -RestoreAfterCrash
```

Recovery requires the inherited session lock to be free and no Jelly Rust controller to remain. It restores a service only when the saved session says that service was previously active. Independent SDK processes do not share this application's lock; the startup checks do not fence other programs launched later.

## Driving

Connecting enables no motors. Release all keys and click **Arm** to enable stationary wheels. Hold **Shift**, then use **W/S** for forward/backward, **A/D** for left/right strafe, and **Q/E** for counterclockwise/clockwise turning. Opposite directions cancel; diagonals retain the translation limit.

Release movement keys to request zero. **Space** or **Stop / Disarm** revokes movement authority. Window deactivation, minimization, text entry, stale UI input, and lost connections stop/disarm. Reconnect does not resume motion. Explicit rearming is required.

Initial settings: wheel max 5 rad/s, translation magnitude <=0.2 normalized, yaw <=0.2 normalized, turn scale 0.5. Existing parking gains and slew are retained; axis snap and yaw hold are disabled for first calibration. Lift is disabled and arms are untouched. Requests are **normalized demands**, not m/s or rad/s body motion, odometry, or verified position. The displayed parking/fault flags are SDK reports.

The UI captures input every 20 ms. The F# worker sends only fresh captures (100 ms maximum age), keeps one request in flight and no motion backlog, and disconnects after a 120 ms non-arm response timeout. The adapter independently expires motion after 150 ms, checks expiry before renewing, and invalidates old arm epochs. Its loop runs at 50 Hz, with SDK command timeout 200 ms and CAN timeout 200 ms. Zero commands use the configured slew; these timeouts are not a guaranteed physical stopping distance. Stop/disarm retains parking hold; adapter shutdown disables wheels.

## Development simulation and tests

Python 3.12+ is needed only for the simulator and adapter tests on a development PC. Hardware mode reuses Axol's installed SDK and `websockets` dependency.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r robot\requirements-tests.txt
.\scripts\Start-Controller.ps1 -Simulation
dotnet test Axol.slnx -c Release
.\.venv\Scripts\python.exe -m unittest discover -s robot\tests -v
dotnet tool restore
dotnet fantomas src tests --check
```

Client integration tests start isolated simulators and an SSH test server on ephemeral loopback ports. Set `AXOL_TEST_PYTHON` to use another interpreter with the test dependencies installed. These fixtures never import the Axol SDK or access hardware. The simulator launcher explicitly selects SIMULATION mode, displayed before Connect.

## Hardware acceptance and later work

Hardware validation is required on the installed robot before relying on motion behavior: confirm settings/CAN mapping, wheel signs with short low-speed forward/strafe/turn trials, parking, key release, Stop, focus loss, SSH loss, adapter/process termination, and measured stopping distances. Use a clear level area with secured arms and a human operator. Initial development and automated tests do not constitute a hardware validation.

Camera views, Cosmos3 Edge chat, and navigation are deferred. Model inference must stay separate from the motion loop and produce reviewable mission proposals; applying a proposal alone will not authorize movement. Arm manipulation is a later stage.

## Layout

- `src/Axol.Client`: immutable input/domain model, versioned protocol, transport runtime, DU/message-driven connection lifecycle, SSH transport and credential boundary.
- `src/Axol.Controller`: pure Elmish model/update, effect interpreter, Settings UI, keyboard/focus handling, desktop lifecycle.
- `robot`: Linux SDK adapter, service/session supervisor, simulator, adapter tests.
- `scripts`: manual launcher.
- `tests`: domain, UI-policy, and F#-to-Python integration tests.

SDK behavior was inspected against [Almond's public Axol source](https://github.com/almond-bot/axol) at revision `823cc3b5a6f0e64c733ecf815e8178c917c389ae` and the [Axol documentation](https://docs.almond.bot/). The installed robot is checked separately at startup.
