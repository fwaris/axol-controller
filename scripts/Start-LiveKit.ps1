[CmdletBinding()]
param(
    [string]$RuntimeRoot = 'D:\s\axol-runtime\livekit',
    [string]$BindAddress = '127.0.0.1'
)
$ErrorActionPreference = 'Stop'
$version = '1.13.11'
$directory = Join-Path $RuntimeRoot $version
$executable = Join-Path $directory 'livekit-server.exe'
if (!(Test-Path -LiteralPath $executable)) {
    New-Item -ItemType Directory -Path $directory -Force | Out-Null
    $archive = Join-Path $directory 'livekit-windows-amd64.zip'
    Invoke-WebRequest "https://github.com/livekit/livekit/releases/download/v$version/livekit_${version}_windows_amd64.zip" -OutFile $archive
    if ((Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash.ToLowerInvariant() -ne '5d071ea43339f0140d24a66f0b2ff8a7bf6c4d0dceb19b30abca835670213667') {
        throw 'LiveKit archive hash mismatch'
    }
    Expand-Archive -LiteralPath $archive -DestinationPath $directory -Force
}
$secretsPath = Join-Path $RuntimeRoot 'server-secrets.json'
if (!(Test-Path -LiteralPath $secretsPath)) {
    $credentials = @{ key = 'axol-' + [Guid]::NewGuid().ToString('N'); secret = [Convert]::ToBase64String([Security.Cryptography.RandomNumberGenerator]::GetBytes(48)) }
    $credentials | ConvertTo-Json | Set-Content -LiteralPath $secretsPath -Encoding utf8
    $identity = [Security.Principal.WindowsIdentity]::GetCurrent().Name
    $acl = [Security.AccessControl.FileSecurity]::new()
    $acl.SetAccessRuleProtection($true, $false)
    $acl.AddAccessRule([Security.AccessControl.FileSystemAccessRule]::new($identity, 'FullControl', 'Allow'))
    Set-Acl -LiteralPath $secretsPath -AclObject $acl
}
$credentials = Get-Content -LiteralPath $secretsPath -Raw | ConvertFrom-Json
$configPath = Join-Path $RuntimeRoot 'server.yaml'
$config = @"
port: 7880
bind_addresses: ['$BindAddress']
log_level: info
rtc:
  node_ip: '$BindAddress'
  use_external_ip: false
  udp_port: 7882
  tcp_port: 7881
  stun_servers: []
turn:
  enabled: false
keys:
  '$($credentials.key)': '$($credentials.secret)'
"@
$running = Get-CimInstance Win32_Process -Filter "Name='livekit-server.exe'" | Where-Object { $_.ExecutablePath -eq $executable }
if ($running) {
    if (!(Test-Path -LiteralPath $configPath) -or (Get-Content -LiteralPath $configPath -Raw).Trim() -ne $config.Trim()) {
        throw 'The running LiveKit configuration differs. Stop the managed server before changing its bind address.'
    }
    Write-Output "LiveKit already running (PID $($running.ProcessId)); ws://${BindAddress}:7880"
    return
}
$config | Set-Content -LiteralPath $configPath -Encoding utf8
Set-Acl -LiteralPath $configPath -AclObject (Get-Acl -LiteralPath $secretsPath)
$process = Start-Process -FilePath $executable -ArgumentList @('--config', $configPath) -PassThru -WindowStyle Hidden -RedirectStandardOutput (Join-Path $RuntimeRoot 'server.stdout.log') -RedirectStandardError (Join-Path $RuntimeRoot 'server.stderr.log')
Write-Output "Started LiveKit (PID $($process.Id)); ws://${BindAddress}:7880"
