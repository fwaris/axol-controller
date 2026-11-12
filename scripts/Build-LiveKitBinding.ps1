[CmdletBinding()]
param([Parameter(Mandatory=$true)][string]$NativeLibrary)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$artifacts = Join-Path $root 'artifacts/livekit-host-ice'
$archive = Join-Path $artifacts 'rtc-0.1.7.zip'
New-Item -ItemType Directory -Path $artifacts -Force | Out-Null
if (!(Test-Path -LiteralPath $archive)) {
    Invoke-WebRequest 'https://github.com/pabloFuente/livekit-server-sdk-dotnet/archive/refs/tags/rtc-0.1.7.zip' -OutFile $archive
}
if ((Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash.ToLowerInvariant() -ne '81acdd3b5ac5ce2a24abfac423f0c9374f5df2dff6b7799eec1b754e217fff18') {
    throw 'LiveKit source archive hash mismatch'
}
Expand-Archive -LiteralPath $archive -DestinationPath $artifacts -Force
$project = Join-Path $artifacts 'livekit-server-sdk-dotnet-rtc-0.1.7/LivekitRtc'
$room = Join-Path $project 'Room.cs'
$text = Get-Content -LiteralPath $room -Raw
# The upstream public options omit RtcConfig, although the pinned FFI supports it.
# Expose that existing protobuf option; keep all connection/event logic unchanged.
$text = $text.Replace('internal Proto.RoomOptions ToProto()', '/// <summary>Explicit ICE configuration, overriding signaling defaults.</summary>' + [Environment]::NewLine + '        public Proto.RtcConfig? RtcConfig { get; set; }' + [Environment]::NewLine + '        internal Proto.RoomOptions ToProto()')
$text = $text.Replace('return proto;', 'proto.RtcConfig = RtcConfig?.Clone();' + [Environment]::NewLine + '            return proto;')
Set-Content -LiteralPath $room -Value $text
$native = Join-Path $env:USERPROFILE '.nuget/packages/livekit.rtc.dotnet/0.1.7/runtimes'
if (!(Test-Path -LiteralPath $native)) {
    $upstream = Join-Path $artifacts 'rtc-0.1.7-native.zip'
    Invoke-WebRequest 'https://api.nuget.org/v3-flatcontainer/livekit.rtc.dotnet/0.1.7/livekit.rtc.dotnet.0.1.7.nupkg' -OutFile $upstream
    if ((Get-FileHash -LiteralPath $upstream -Algorithm SHA256).Hash.ToLowerInvariant() -ne '89a5c5e8fc8c9cfe40ed7b49ce2b11ac3ebf14961df9f70442713eb444d003ee') {
        throw 'LiveKit native package hash mismatch'
    }
    Expand-Archive -LiteralPath $upstream -DestinationPath (Join-Path $artifacts 'native') -Force
    $native = Join-Path $artifacts 'native/runtimes'
}
Copy-Item -LiteralPath $native -Destination (Join-Path $project 'runtimes') -Recurse -Force
if (!(Test-Path -LiteralPath $NativeLibrary)) { throw 'Build the patched native LiveKit DLL first' }
Copy-Item -LiteralPath $NativeLibrary -Destination (Join-Path $project 'runtimes/win-x64/native/livekit_ffi.dll') -Force
$videoStream = Join-Path $project 'VideoStream.cs'
$video = Get-Content -LiteralPath $videoStream -Raw
$video = $video.Replace('public Proto.VideoRotation Rotation { get; }', 'public Proto.VideoRotation Rotation { get; }' + [Environment]::NewLine + '        /// <summary>Original capture metadata associated with this decoded frame.</summary>' + [Environment]::NewLine + '        public Proto.FrameMetadata? Metadata { get; }')
$video = $video.Replace('VideoFrame frame, long timestampUs, Proto.VideoRotation rotation)', 'VideoFrame frame, long timestampUs, Proto.VideoRotation rotation, Proto.FrameMetadata? metadata = null)')
$video = $video.Replace('/// <param name="rotation">The frame rotation.</param>', '/// <param name="rotation">The frame rotation.</param>' + [Environment]::NewLine + '        /// <param name="metadata">Original native frame identity and user data.</param>')
$video = $video.Replace('Rotation = rotation;', 'Rotation = rotation;' + [Environment]::NewLine + '            Metadata = metadata?.Clone();')
$video = $video.Replace('new VideoFrameEvent(frame, timestampUs, rotation)', 'new VideoFrameEvent(frame, timestampUs, rotation, videoEvent.FrameReceived.Metadata)')
Set-Content -LiteralPath $videoStream -Value $video
$isolatedProps = Join-Path $artifacts 'Directory.Build.props'
'<Project />' | Set-Content -LiteralPath $isolatedProps
dotnet pack (Join-Path $project 'LivekitRtc.csproj') -c Release -p:Version=0.1.7-axol.4 -p:ManagePackageVersionsCentrally=false -p:EnableNETAnalyzers=false "-p:DirectoryBuildPropsPath=$isolatedProps" -o (Join-Path $root 'artifacts/livekit-packages')
if ($LASTEXITCODE -ne 0) { throw 'LiveKit H.265 binding build failed' }
