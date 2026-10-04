"""Linux-only session supervisor: inspect, claim service/CAN ownership, recover."""
from __future__ import annotations

import argparse
import contextlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import ssl
import subprocess
import sys
import threading
import urllib.request

SERVICE = "axol.service"
LOCK = Path("/run/axol-controller.lock")
STATE = Path("/run/axol-controller-state.json")


def authorize_stdin(stream, output):
    """No ownership or service changes until the authenticated app says START."""
    print("SESSION_AUTHENTICATED", file=output, flush=True)
    return stream.readline().strip() == "AXOL_START"


def monitor_stdin(stream, stop):
    # EOF covers app/SSH crashes; any message after START requests shutdown.
    stream.readline()
    stop()


def command(*args):
    return subprocess.run(args, check=True, text=True, capture_output=True).stdout.strip()


def service_property(name):
    return command("systemctl", "show", SERVICE, "-p", name, "--value")


def idle_payloads(operation, sessions):
    if not isinstance(operation, dict) or not isinstance(sessions, list):
        raise RuntimeError("Unexpected operation/session response")
    if operation.get("running") is not False or operation.get("lockout"):
        raise RuntimeError("Axol has an active operation or lockout")
    terminal = {"exited", "error", "completed", "stopped", "failed", "cancelled", "done"}
    if any(not isinstance(session, dict) or session.get("status") not in terminal for session in sessions):
        raise RuntimeError("An Axol session is active")


def check_idle():
    # The existing certificate is self-signed. These probes only reach loopback.
    context = ssl._create_unverified_context()
    def get(path):
        with urllib.request.urlopen(f"https://127.0.0.1:8001{path}", context=context, timeout=4) as response:
            return json.load(response)
    idle_payloads(get("/api/op/status"), get("/api/sessions"))


def wheel_processes():
    owners = []
    for path in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            args = path.read_bytes().replace(b"\0", b" ").decode(errors="replace")
            if "axol-rt" in args and re.search(r"\bjelly\b", args):
                owners.append(int(path.parent.name))
        except (OSError, ValueError):
            pass
    return owners


def runtime(args):
    candidates = [args.sdk_python] if args.sdk_python else []
    entrypoints = [shutil.which("axol"), "/root/.local/bin/axol"]
    match = re.search(r"path=([^ ;}]+)", service_property("ExecStart"))
    if match:
        entrypoints.append(match.group(1))
    for entrypoint in entrypoints:
        if entrypoint and Path(entrypoint).is_file():
            line = Path(entrypoint).read_text(errors="replace").splitlines()[0]
            if line.startswith("#!/") and "python" in line:
                candidates.append(line[2:].strip())
    candidates.extend([sys.executable])
    probe = "import sys,json,importlib.metadata; from almond_axol.robot import JellyConfig; from almond_axol.rt.link import find_binary; import websockets; print(json.dumps({'python':sys.version.split()[0],'sdk':importlib.metadata.version('almond-axol'),'watchdogs':all(hasattr(JellyConfig,k) for k in ('can_timeout_ms','command_timeout')),'rt':str(find_binary())}))"
    for candidate in dict.fromkeys(candidates):
        if candidate:
            try:
                report = json.loads(command(candidate, "-c", probe))
                if not report["watchdogs"] or tuple(map(int, report["python"].split(".")[:2])) < (3, 12):
                    continue
                return candidate, report
            except (OSError, subprocess.CalledProcessError, ValueError):
                pass
    raise RuntimeError("Cannot find a compatible installed SDK. Supply -SdkPython with its Python 3.12+ interpreter; no packages will be upgraded.")


def almond_home(args):
    if args.almond_home:
        return Path(args.almond_home)
    environment = shlex.split(service_property("Environment"))
    for value in environment:
        if value.startswith("ALMOND_HOME="):
            return Path(value.split("=", 1)[1])
    import pwd
    service_user = service_property("User") or "root"
    return Path(pwd.getpwnam(service_user).pw_dir) / ".almond"


def inspect_runtime(args):
    python, report = runtime(args)
    home = almond_home(args)
    settings = home / "settings.json"
    if not settings.is_file():
        raise RuntimeError(f"Existing settings not found at {settings}; supply -AlmondHome explicitly")
    json.loads(settings.read_text())
    report.update(interpreter=python, almond_home=str(home), settings=str(settings),
                  service=service_property("ActiveState"), wheel_controllers=wheel_processes())
    return report


@contextlib.contextmanager
def ownership():
    import fcntl
    descriptor = os.open(LOCK, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    try:
        fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield descriptor
    finally:
        os.close(descriptor)


def restore_saved_service():
    if wheel_processes():
        raise RuntimeError("A Jelly Rust controller still exists; service restoration refused")
    if not STATE.exists():
        raise RuntimeError("No interrupted session state exists")
    saved = json.loads(STATE.read_text())
    if saved["service_was_active"]:
        command("systemctl", "start", SERVICE)
    STATE.unlink()


def run_session(args):
    with ownership() as descriptor:
        if STATE.exists():
            raise RuntimeError("Interrupted session state exists. Inspect the robot and use -RestoreAfterCrash first.")
        report = inspect_runtime(args)
        state = report["service"]
        if state not in ("active", "inactive"):
            raise RuntimeError(f"Service is {state}; resolve it before claiming hardware")
        if report["wheel_controllers"]:
            raise RuntimeError("Another Jelly controller is running")
        was_active = state == "active"
        if was_active:
            check_idle()
        STATE.write_text(json.dumps({"service_was_active": was_active, "pid": os.getpid()}))
        child = None
        interrupted = False
        def interrupt(_signal, _frame):
            nonlocal interrupted
            interrupted = True
            if child is not None and child.poll() is None:
                os.killpg(child.pid, signal.SIGTERM)
        previous = {sig: signal.signal(sig, interrupt) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        try:
            if getattr(args, "stdin_control", False) is True:
                # Raw stdin avoids a daemon reader holding TextIO's lock during interpreter exit.
                threading.Thread(target=monitor_stdin, args=(sys.stdin.buffer.raw, lambda: interrupt(None, None)), daemon=True).start()
            if was_active:
                command("systemctl", "stop", SERVICE)
            if interrupted:
                raise RuntimeError("Session interrupted before adapter startup")
            if wheel_processes():
                raise RuntimeError("Wheel controller remained after service stop")
            environment = dict(os.environ, ALMOND_HOME=report["almond_home"], AXOL_CONTROLLER_MANAGED_SESSION="1")
            child = subprocess.Popen([report["interpreter"], "-u", str(Path(__file__).with_name("adapter.py")), "--port", str(args.port)],
                                     env=environment, start_new_session=True, pass_fds=(descriptor,))
            if interrupted:
                os.killpg(child.pid, signal.SIGTERM)
            result = child.wait()
            if result and not interrupted:
                raise RuntimeError(f"Adapter exited with status {result}")
        finally:
            if child is not None and child.poll() is None:
                os.killpg(child.pid, signal.SIGTERM)
                try:
                    child.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
            for sig, handler in previous.items():
                signal.signal(sig, handler)
            restore_saved_service()
            if getattr(args, "stdin_control", False) is True:
                print(f"SESSION_ENDED service_restored={was_active}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("inspect", "run", "recover"))
    parser.add_argument("--sdk-python")
    parser.add_argument("--almond-home")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--stdin-control", action="store_true")
    args = parser.parse_args()
    if sys.platform != "linux" or os.geteuid() != 0:
        parser.error("Run this supervisor with sudo on Axol")
    if not 1 <= args.port <= 65535:
        parser.error("Port must be 1..65535")
    if args.mode == "inspect":
        print(json.dumps(inspect_runtime(args), indent=2))
    elif args.mode == "recover":
        with ownership():
            restore_saved_service()
    else:
        if not args.stdin_control or authorize_stdin(sys.stdin, sys.stdout):
            run_session(args)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(f"Session refused/failed: {error}", file=sys.stderr)
        sys.exit(1)
