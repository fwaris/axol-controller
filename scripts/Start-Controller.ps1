[CmdletBinding()]
param(
    [string]$RobotHost,
    [string]$Username,
    [ValidateRange(1, 65535)][int]$LocalPort = 8766,
    [ValidateRange(1, 65535)][int]$RemotePort = 8766,
    [string]$SdkPython,
    [string]$AlmondHome,
    [switch]$RestoreAfterCrash,
    [switch]$Simulation,
    [string]$PythonPath
)
$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot
$project = Join-Path $repoRoot 'src\Axol.Controller\Axol.Controller.fsproj'
$application = Join-Path $repoRoot 'src\Axol.Controller\bin\Release\net10.0-windows\Axol.Controller.dll'
$seedLocalPort = if ($PSBoundParameters.ContainsKey('LocalPort')) { [string]$LocalPort } else { $null }
$seedRemotePort = if ($PSBoundParameters.ContainsKey('RemotePort')) { [string]$RemotePort } else { $null }

function Start-Desktop {
    $names = @('AXOL_MODE','AXOL_ENDPOINT','AXOL_HOST','AXOL_USERNAME','AXOL_LOCAL_PORT','AXOL_REMOTE_PORT','AXOL_SDK_PYTHON','AXOL_ALMOND_HOME','AXOL_SIMULATOR_PYTHON')
    $previous = @{}
    foreach ($name in $names) { $previous[$name] = [Environment]::GetEnvironmentVariable($name) }
    try {
        $env:AXOL_MODE = if ($Simulation) { 'simulation' } else { 'real' }
        $env:AXOL_ENDPOINT = if ($Simulation) { $null } else { "ws://127.0.0.1:$LocalPort/control" }
        if ($Simulation) { $env:AXOL_SIMULATOR_PYTHON = $PythonPath }
        $env:AXOL_HOST = $RobotHost
        $env:AXOL_USERNAME = $Username
        $env:AXOL_LOCAL_PORT = $seedLocalPort
        $env:AXOL_REMOTE_PORT = $seedRemotePort
        $env:AXOL_SDK_PYTHON = $SdkPython
        $env:AXOL_ALMOND_HOME = $AlmondHome
        Start-Process -FilePath (Get-Command dotnet).Source -ArgumentList @('exec', ('"' + $application + '"')) -WorkingDirectory $repoRoot -WindowStyle Hidden -PassThru
    } finally {
        foreach ($name in $names) { [Environment]::SetEnvironmentVariable($name, $previous[$name]) }
    }
}

if ($Simulation -and $RestoreAfterCrash) { throw 'Simulation and recovery cannot be combined.' }
if ($RestoreAfterCrash) {
    if (-not $RobotHost) { $RobotHost = 'axol' }
    if (-not $Username) { $Username = Read-Host 'Existing Axol Linux username' }
    if ($Username -notmatch '^[a-z_][a-z0-9_-]*$' -or $RobotHost -notmatch '^[a-zA-Z0-9][a-zA-Z0-9.-]*$') { throw 'Enter a Linux username and Tailscale hostname or IPv4 address.' }
    & ssh -tt "$Username@$RobotHost" 'sudo -- python3 .local/share/axol-controller/session.py recover'
    if ($LASTEXITCODE -ne 0) { throw 'Recovery refused. Confirm the adapter has exited before restoring the service.' }
    return
}
& dotnet fsi (Join-Path $repoRoot 'scripts/Restore-VideoDecoder.fsx')
if ($LASTEXITCODE -ne 0) { throw 'Video decoder restore failed.' }
& dotnet build $project -c Release --nologo
if ($LASTEXITCODE -ne 0) { throw 'Desktop build failed.' }

if (-not $Simulation) {
    $desktop = Start-Desktop
    Write-Host "Controller opened (PID $($desktop.Id)). Enter the login in Settings and click Connect."
    return
}
if (-not $PythonPath) { $PythonPath = Join-Path $repoRoot '.venv\Scripts\python.exe' }
if (-not (Test-Path -LiteralPath $PythonPath)) { throw 'Simulator Python is missing; supply -PythonPath.' }
$desktop = Start-Desktop
Write-Host "SIMULATION: controller opened (PID $($desktop.Id)). Connect starts the app-owned planning host and simulator workers."
