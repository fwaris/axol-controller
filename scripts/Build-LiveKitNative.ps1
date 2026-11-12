[CmdletBinding()]
param(
    [string]$BuildRoot = 'D:\s\axol-native',
    [string]$VisualStudio = 'C:\Program Files\Microsoft Visual Studio\18\Community',
    [string]$LibClangPath
)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$source = Join-Path $root 'temp/lk'
$commit = '88705b15086ecbe2c26ee91ede6203f974a0fc62'
$ffmpeg = Join-Path $root 'artifacts/video/runtime/ffmpeg-n9.0.2-45-g1e65c6cd5d-win64-lgpl-shared-9.0'
if (!$LibClangPath) { $LibClangPath = Join-Path $root 'artifacts/livekit-venv/Lib/site-packages/clang/native' }
$vcvars = Join-Path $VisualStudio 'VC/Auxiliary/Build/vcvars64.bat'
$cmake = Join-Path $VisualStudio 'Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin'
$ninja = Join-Path $VisualStudio 'Common7/IDE/CommonExtensions/Microsoft/CMake/Ninja'
$env:RUSTUP_HOME = Join-Path $BuildRoot 'rustup'
$env:CARGO_HOME = Join-Path $BuildRoot 'cargo'
$cargo = Join-Path $env:CARGO_HOME 'bin/cargo.exe'
foreach ($required in @($cargo,$vcvars,(Join-Path $LibClangPath 'libclang.dll'),(Join-Path $ffmpeg 'include/libavcodec/avcodec.h'))) {
    if (!(Test-Path -LiteralPath $required)) { throw "Missing native build prerequisite: $required. See docs/LIVEKIT_H265.md." }
}
if (!(Test-Path -LiteralPath $source)) {
    git -c core.longpaths=true clone --branch livekit-ffi/v0.13.4 --depth 1 --recurse-submodules --shallow-submodules https://github.com/livekit/rust-sdks.git $source
    if ($LASTEXITCODE -ne 0) { throw 'Pinned LiveKit checkout failed' }
}
if ((git -C $source rev-parse HEAD).Trim() -ne $commit) { throw 'Unexpected LiveKit native source identity' }
$patch = Join-Path $root 'native/livekit/livekit-0.13.4.patch'
git -C $source apply --reverse --check $patch 2>$null
if ($LASTEXITCODE -ne 0) {
    git -C $source apply --check $patch
    if ($LASTEXITCODE -ne 0) { throw 'Native checkout differs from the pinned patch' }
    git -C $source apply $patch
    if ($LASTEXITCODE -ne 0) { throw 'Native LiveKit patch failed' }
}
Copy-Item (Join-Path $root 'native/livekit/h265_decoder.*') (Join-Path $source 'webrtc-sys/src') -Force
$protoc = Join-Path $root 'temp/native-tools/protoc/bin/protoc.exe'
if (!(Test-Path -LiteralPath $protoc)) { throw 'Install official protoc 30.2 in temp/native-tools/protoc; see documentation' }
$target = Join-Path $BuildRoot 'target'
$command = @"
@echo off
call "$vcvars" >nul
set "RUSTUP_HOME=$env:RUSTUP_HOME"
set "CARGO_HOME=$env:CARGO_HOME"
set "CARGO_TARGET_DIR=$target"
set "LIBCLANG_PATH=$LibClangPath"
set "PROTOC=$protoc"
set "LK_FFMPEG_INCLUDE=$ffmpeg\include"
set "PATH=$env:CARGO_HOME\bin;$cmake;$ninja;%PATH%"
"$cargo" +1.97.1 build -p livekit-ffi --release --locked
"@
$script = Join-Path $source 'build-axol.cmd'
Set-Content -LiteralPath $script -Value $command
Push-Location $source
try {
    & $script
    if ($LASTEXITCODE -ne 0) { throw 'Native LiveKit H.265 build failed' }
} finally { Pop-Location }
$dll = Join-Path $target 'release/livekit_ffi.dll'
& (Join-Path $PSScriptRoot 'Build-LiveKitBinding.ps1') -NativeLibrary $dll
if ($LASTEXITCODE -ne 0) { throw 'Managed LiveKit binding packaging failed' }
$manifest = [ordered]@{
    source = $commit
    toolchain = '1.97.1-x86_64-pc-windows-msvc'
    webrtc = 'webrtc-a545de4'
    package = '0.1.7-axol.4'
    native_sha256 = (Get-FileHash $dll -Algorithm SHA256).Hash.ToLowerInvariant()
    patch_sha256 = (Get-FileHash $patch -Algorithm SHA256).Hash.ToLowerInvariant()
}
$manifest | ConvertTo-Json | Set-Content (Join-Path $root 'artifacts/livekit-packages/native-h265-build.json')
Write-Output "Built native LiveKit H.265 package $($manifest.package); SHA256 $($manifest.native_sha256)"
