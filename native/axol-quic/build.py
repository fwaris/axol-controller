"""Build the Axol peer with the pinned SDK on Windows x64 or Linux aarch64."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import tempfile
import zipfile

ARCHIVES = {
    ("Windows", "amd64"): "0c6074444ec1347c8feadc70b8dde772d3c6bea0dd008014e49b9ebc3e2fdb79",
    ("Linux", "aarch64"): "8e9fbd1927c00ca4aec711db67a711038fa9c2ad7491072d73903f68b43d7d15",
}


def build_guard(source, output):
    name = "axol_policy_guard.dll" if platform.system()=="Windows" else "libaxol_policy_guard.so"
    subprocess.run(["rustc","--edition=2021","--crate-type=cdylib","-C","opt-level=2",str(source/"policy_guard.rs"),"-o",str(output/name)],check=True)
    return output/name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sdk_zip", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--msquic", type=Path, help="ARM64 MsQuic 2.6.3 headers and libmsquic.so.2")
    args = parser.parse_args()
    system = platform.system()
    expected = ARCHIVES.get((system, platform.machine().lower()))
    if not expected or hashlib.sha256(args.sdk_zip.read_bytes()).hexdigest() != expected:
        parser.error("unsupported target or SDK archive digest")
    source = Path(__file__).resolve().parent
    args.output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp)
        with zipfile.ZipFile(args.sdk_zip) as archive:
            archive.extractall(root)
        if system == "Linux":
            # Linux aarch64 uses unsigned C char. The pinned SDK initializes
            # both FFI output buffers as signed i8, which fails type checking.
            ffi = root / "crates/tmo-teleop/src/native.rs"
            native_source = ffi.read_text()
            for original in ("[0i8; 1024]", "[0i8; 32768]"):
                if native_source.count(original) != 1:
                    raise ValueError("pinned SDK C char compatibility patch mismatch")
                native_source = native_source.replace(original, original.replace("0i8", "0 as c_char"))
            ffi.write_text(native_source)
        # The pinned SDK has no PeerConfig property for keepalive. Supply the
        # process-local validated interval when it constructs QUIC_SETTINGS.
        engine = root / "crates/tmo-teleop/native/engine.hpp"
        header = engine.read_text()
        setter = "config.KeepAliveIntervalMs = 1000;"
        if header.count(setter) != 1 or header.count("namespace {") != 1:
            raise ValueError("pinned SDK keepalive configuration hook mismatch")
        header = header.replace("namespace {", "#include <cstdlib>\nnamespace {")
        hook = ('if (const char* interval = std::getenv("AXOL_MSQUIC_KEEP_ALIVE_MS")) '
                '{ config.KeepAliveIntervalMs = static_cast<uint32_t>(std::stoul(interval)); }')
        engine.write_text(header.replace(setter, setter + " " + hook))
        examples = root / "crates/tmo-teleop/examples"
        support = examples / "axol_support"
        support.mkdir()
        shutil.copy2(source / "axol_peer.rs", examples)
        for name in ("pipe.rs", "channels.json"):
            shutil.copy2(source / name, support)
        native = (args.msquic or root / "msquic-include").resolve()
        library = root / "msquic.dll" if system == "Windows" else native / "libmsquic.so.2"
        if not library.is_file() or not (native / "msquic.h").is_file():
            parser.error("missing target-native MsQuic runtime or headers")
        env = dict(os.environ, TMO_MSQUIC_DIR=str(native), CARGO_TARGET_DIR=str(root / "target"))
        flags = ["--release", "--locked", "-p", "tmo-teleop", "--features", "native", "--example", "axol_peer"]
        for command in ("test", "build"):
            subprocess.run(["cargo", command, *flags], cwd=root, env=env, check=True)
        exe = "axol_peer.exe" if system == "Windows" else "axol_peer"
        shutil.copy2(root / "target/release/examples" / exe, args.output)
        shutil.copy2(library, args.output)
        guard = build_guard(source,args.output.resolve())
        release = {"version":1, "sdkSha256":expected,"target":platform.machine(),
                   "registrySha256":hashlib.sha256((source/"channels.json").read_bytes()).hexdigest(),
                   "files":{n:hashlib.sha256((args.output/n).read_bytes()).hexdigest() for n in (exe,library.name,guard.name)}}
        (args.output/"manifest.json").write_text(json.dumps(release,indent=2)+"\n")


if __name__ == "__main__":
    main()
