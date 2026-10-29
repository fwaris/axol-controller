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
    $names = @('AXOL_MODE','AXOL_ENDPOINT','AXOL_HOST','AXOL_USERNAME','AXOL_LOCAL_PORT','AXOL_REMOTE_PORT','AXOL_SDK_PYTHON','AXOL_ALMOND_HOME')
    $previous = @{}
    foreach ($name in $names) { $previous[$name] = [Environment]::GetEnvironmentVariable($name) }
    try {
        $env:AXOL_MODE = if ($Simulation) { 'simulation' } else { 'real' }
        $env:AXOL_ENDPOINT = "ws://127.0.0.1:$LocalPort/control"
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
& dotnet build $project -c Release --nologo
if ($LASTEXITCODE -ne 0) { throw 'Desktop build failed.' }

if (-not $Simulation) {
    $desktop = Start-Desktop
    Write-Host "Controller opened (PID $($desktop.Id)). Enter the login in Settings and click Connect."
    return
}
if (-not $PythonPath) { $PythonPath = Join-Path $repoRoot '.venv\Scripts\python.exe' }
if (-not (Test-Path -LiteralPath $PythonPath)) { throw 'Simulator Python is missing; supply -PythonPath.' }
$logDirectory = Join-Path $repoRoot 'temp'
New-Item -ItemType Directory -Path $logDirectory -Force | Out-Null
$log = Join-Path $logDirectory 'simulator.stdout.log'
$errorLog = Join-Path $logDirectory 'simulator.stderr.log'
$adapterPath = Join-Path $repoRoot 'robot\adapter.py'
$interlock = Join-Path $logDirectory ('axol-controller-session-' + [Guid]::NewGuid().ToString('N'))
$simEnvironment = @{ AXOL_CONTROLLER_INTERLOCK = $interlock }
$adapter = Start-Process -FilePath $PythonPath -ArgumentList @('-u', ('"' + $adapterPath + '"'), '--simulate', '--port', $LocalPort) -Environment $simEnvironment -WindowStyle Hidden -PassThru -RedirectStandardOutput $log -RedirectStandardError $errorLog
$video = $null
$arms = $null
try {
    if ($LocalPort -le 65533) {
        $armPath = Join-Path $repoRoot 'robot\arm_server.py'
        $arms = Start-Process -FilePath $PythonPath -ArgumentList @('-u', ('"' + $armPath + '"'), '--simulate', '--port', ($LocalPort + 2)) -Environment $simEnvironment -WindowStyle Hidden -PassThru -RedirectStandardOutput (Join-Path $logDirectory 'arms.stdout.log') -RedirectStandardError (Join-Path $logDirectory 'arms.stderr.log')
    }
    if ($LocalPort -lt 65535) {
        $videoPath = Join-Path $repoRoot 'robot\video_server.py'
        $video = Start-Process -FilePath $PythonPath -ArgumentList @('-u', ('"' + $videoPath + '"'), '--simulate', '--port', ($LocalPort + 1)) -Environment $simEnvironment -WindowStyle Hidden -PassThru -RedirectStandardOutput (Join-Path $logDirectory 'video.stdout.log') -RedirectStandardError (Join-Path $logDirectory 'video.stderr.log')
    }
    $deadline = [DateTime]::UtcNow.AddSeconds(8)
    while ([DateTime]::UtcNow -lt $deadline) {
        if ($adapter.HasExited) { throw "Simulator exited. Read $errorLog" }
        if ($arms -and $arms.HasExited) { throw 'Arm simulator exited. Read temp/arms.stderr.log.' }
        $baseReady = (Get-Content -LiteralPath $log -Raw -ErrorAction SilentlyContinue) -match '^READY'
        $armsReady = (-not $arms) -or ((Get-Content -LiteralPath (Join-Path $logDirectory 'arms.stdout.log') -Raw -ErrorAction SilentlyContinue) -match '^ARM_READY')
        if ($baseReady -and $armsReady) { break }
        Start-Sleep -Milliseconds 100
    }
    if ([DateTime]::UtcNow -ge $deadline) { throw 'Simulator startup timed out.' }
    $desktop = Start-Desktop
    Write-Host 'SIMULATION: click Connect. Close the app to end the simulator.'
    $desktop.WaitForExit()
} finally {
    if ($arms -and -not $arms.HasExited) { $arms.Kill($true); $arms.WaitForExit() }
    if ($video -and -not $video.HasExited) { $video.Kill($true); $video.WaitForExit() }
    if (-not $adapter.HasExited) { $adapter.Kill($true); $adapter.WaitForExit() }
    foreach ($extension in @('.arms','.base','.base.new')) { Remove-Item -LiteralPath ($interlock + $extension) -ErrorAction SilentlyContinue }
}
