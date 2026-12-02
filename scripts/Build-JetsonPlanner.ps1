$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$manifest = Join-Path $root 'native/axol-jetson/Cargo.toml'
$sysroot = rustc --print sysroot
$hostTriple = (rustc -vV | Select-String '^host: (.+)$').Matches.Groups[1].Value
$linker = Join-Path $sysroot "lib/rustlib/$hostTriple/bin/rust-lld.exe"
if (!(Test-Path -LiteralPath $linker)) { throw 'Windows Rust linker missing' }
$env:CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER = $linker
cargo build --locked --manifest-path $manifest --release
if ($LASTEXITCODE) { exit $LASTEXITCODE }
cargo build --locked --manifest-path $manifest --release --target aarch64-unknown-linux-musl
exit $LASTEXITCODE
