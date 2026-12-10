"""Linux-only session supervisor: inspect, claim service/CAN ownership, recover."""
from __future__ import annotations

import argparse
from remote_link import parse_timeout_ms, DEFAULT_TIMEOUT_MS
from task_completion import parse_joint_degrees, DEFAULT_JOINT_DEGREES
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
import secrets
import time

SERVICE = "axol.service"
LOCK = Path("/run/axol-controller.lock")
STATE = Path("/run/axol-controller-state.json")


def authorize_stdin(stream, output, planning=None, livekit=None):
    "No ownership or service changes until the authenticated app says START."
    print("SESSION_AUTHENTICATED", file=output, flush=True)
    line=stream.readline(4096).strip()
    if line.startswith("AXOL_QUIC "):
        nonce, _, camera = line[len("AXOL_QUIC "):].partition(" ")
        if livekit is None or not re.fullmatch("[0-9a-f]{32}",nonce):
            raise ValueError("Invalid QUIC session binding")
        if camera:
            values = json.loads(camera)
            if isinstance(values, dict) and "controllerPort" in values:
                port = values.pop("controllerPort")
                if type(port) is not int or not 1 <= port <= 65535:
                    raise ValueError("Invalid QUIC controller source port")
                livekit["controller_port"] = port
            if (not isinstance(values, dict) or set(values) != {"admissionMs", "retentionMs", "partialTimeoutMs", "keepAliveMs"}
                    or not all(type(v) is int and 1 <= v <= 60000 for v in values.values()) or not 100 <= values["keepAliveMs"] <= 4000):
                raise ValueError("Invalid QUIC camera configuration")
            livekit["camera_channel"] = json.dumps(values)
        livekit.update(quic_session=nonce)
        line = stream.readline(4096).strip()
    elif line.startswith('AXOL_LIVEKIT '):
        data=json.loads(line[len('AXOL_LIVEKIT '):])
        from urllib.parse import urlparse
        import ipaddress
        endpoint=urlparse(data.get('server',''))
        address=ipaddress.ip_address(endpoint.hostname or '')
        port=data.get('ice_udp_port')
        if type(port) is not int or not 1 <= port <= 65535: raise ValueError('Invalid controller ICE port')
        if (data.get('version')!=2 or data.get('topology')!='single_room_separate_links_v1'
            or data.get('room')!='axol-'+data.get('session','') or data.get('room_prefix')!=data.get('room')
            or endpoint.scheme!='ws' or endpoint.username or endpoint.password
            or not (address.is_loopback or address in ipaddress.ip_network('100.64.0.0/10'))
            or not re.fullmatch('[0-9a-f]{32}',data.get('session',''))
            or set(data.get('robot_tokens',{}))!={'control','media','bulk'}):
            raise ValueError('Invalid LiveKit session bootstrap')
        if livekit is not None:livekit.update(data)
        line=stream.readline(4096).strip()
    if line.startswith(("AXOL_JETSON_PREVIEW ", "AXOL_JETSON_MOTION ")):
        from math import isfinite
        command, configuration = line.split(" ", 1)
        limits = json.loads(configuration)
        ceilings = dict(elbow=.05, velocity=.05, acceleration=.05, tip=.01)
        if (not livekit or not isinstance(limits, dict) or set(limits) - {"mink_task_ik"} != set(ceilings) | {"version"}
                or type(limits.get("mink_task_ik", False)) is not bool
                or type(limits["version"]) is not int or limits["version"] != 1
                or any(type(limits[k]) not in (int,float) or not isfinite(limits[k])
                       or not 0 < limits[k] <= ceiling for k,ceiling in ceilings.items())):
            raise ValueError("Unsupported Jetson preview configuration or motion limits")
        if planning is None:
            raise ValueError("Missing Jetson motion session")
        if command == "AXOL_JETSON_MOTION":
            planning["named_execution"] = True
        planning["jetson_limits"] = {k:limits[k] for k in ceilings}
        if "mink_task_ik" in limits:
            planning["jetson_limits"]["mink_task_ik"] = limits["mink_task_ik"]
        line = stream.readline(4096).strip()
    elif line.startswith("AXOL_APP_PLANNER "):
        data=json.loads(line[len("AXOL_APP_PLANNER "):])
        if (not isinstance(data,dict) or set(data)!={"port","token"}
            or type(data["port"]) is not int or not 1<=data["port"]<=65535
            or not isinstance(data["token"],str) or not re.fullmatch("[0-9a-f]{64}",data["token"])):
            raise ValueError("Invalid loopback app planning configuration")
        if planning is not None:planning.update(data)
        line=stream.readline(4096).strip()
    return line == "AXOL_START"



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
            executable = path.read_bytes().split(b"\0", 1)[0].decode(errors="replace")
            if "axol-rt" in Path(executable).name:
                owners.append(int(path.parent.name))
        except (OSError, ValueError):
            pass
    return owners


def idle_service_proxy(pid, service_pid, proc=Path("/proc")):
    """Only idle maintenance proxies descended from this web service may hand over."""
    if service_pid <= 0 or pid == service_pid:
        return False
    try:
        args = (proc / str(pid) / "cmdline").read_bytes().split(b"\0")
        if Path(args[0].decode()).name != "axol-rt" or args[1] != b"proxy":
            return False
        visited = set()
        current = pid
        while current > 0 and current not in visited:
            if current == service_pid:
                return True
            visited.add(current)
            lines = (proc / str(current) / "status").read_text().splitlines()
            current = int(next(line.split()[1] for line in lines if line.startswith("PPid:")))
    except (OSError, ValueError, UnicodeError, IndexError, StopIteration):
        pass
    return False


def check_handoff(report):
    was_active = report["service"] == "active"
    if was_active:
        check_idle()
    for pid in report["wheel_controllers"]:
        if not was_active or not idle_service_proxy(pid, report.get("service_pid", 0)):
            raise RuntimeError("Another Axol Rust controller is running; only the idle web service's diagnostic proxies may be released")


def session_workers():
    workers = []
    directory = str(Path(__file__).resolve().parent)
    for path in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            args = path.read_bytes().replace(b"\0", b" ").decode(errors="replace")
            if directory in args and any(name in args for name in ("adapter.py", "arm_server.py", "arm_planner.py", "planning_worker.py", "video_server.py", "livekit_bridge.py", "quic_bridge.py")):
                workers.append(int(path.parent.name))
        except (OSError, ValueError):
            pass
    return workers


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
    probe = "import sys,json,inspect,importlib.metadata; from almond_axol.robot import JellyConfig,Axol; from almond_axol.rt.link import find_binary; import websockets; print(json.dumps({'python':sys.version.split()[0],'sdk':importlib.metadata.version('almond-axol'),'watchdogs':all(hasattr(JellyConfig,k) for k in ('can_timeout_ms','command_timeout')),'arm_hold':all(k in inspect.signature(Axol).parameters for k in ('left_joints','right_joints','watchdog_ms')) and 'hold' in inspect.signature(Axol.enable).parameters,'rt':str(find_binary())}))"
    for candidate in dict.fromkeys(candidates):
        if candidate:
            try:
                report = json.loads(command(candidate, "-c", probe))
                if not report["watchdogs"] or not report["arm_hold"] or tuple(map(int, report["python"].split(".")[:2])) < (3, 12):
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
                  service=service_property("ActiveState"), service_pid=int(service_property("MainPID")),
                  wheel_controllers=wheel_processes())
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
    if wheel_processes() or session_workers():
        raise RuntimeError("A robot controller/worker still exists; service restoration refused")
    if not STATE.exists():
        raise RuntimeError("No interrupted session state exists")
    saved = json.loads(STATE.read_text())
    prefix = saved.get("interlock")
    if prefix:
        path = Path(prefix)
        if path.parent != STATE.parent or not path.name.startswith("axol-controller-session-"):
            raise RuntimeError("Invalid saved interlock path")
        for extension in (".pose-depth.sock", ".arms", ".base", ".base.new", ".navigation", ".navigation.new", ".camera-left_arm", ".camera-left_arm.new", ".camera-right_arm", ".camera-right_arm.new", ".camera-overhead", ".camera-overhead.new"):
            path.with_suffix(extension).unlink(missing_ok=True)
    if saved["service_was_active"]:
        command("systemctl", "start", SERVICE)
    STATE.unlink()


def camera_group_alive(group):
    for path in Path("/proc").glob("[0-9]*/stat"):
        try:
            fields = path.read_text().rpartition(")")[2].split()
            if int(fields[2]) == group and fields[0] != "Z":
                return True
        except (OSError, ValueError, IndexError):
            pass
    return False


def stop_camera_group(video):
    try:
        os.killpg(video.pid, signal.SIGTERM)
        video.wait(timeout=3)
    except subprocess.TimeoutExpired:
        pass
    except ProcessLookupError:
        pass
    try:
        os.killpg(video.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    video.wait()
    deadline = time.monotonic() + 2
    while camera_group_alive(video.pid):
        if time.monotonic() >= deadline:
            raise RuntimeError("Camera workers still exist; service restoration refused")
        time.sleep(.05)


def stop_arm_group(arms, already_signalled=False):
    try:
        if arms.poll() is None and not already_signalled:
            try:
                os.killpg(arms.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        result = arms.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(arms.pid, signal.SIGKILL)
        arms.wait()
        raise RuntimeError("Arm teardown timed out; inspect core ownership before restoring service")
    if result:
        raise RuntimeError(f"Arm teardown failed (exit {result}); inspect retained torque/core ownership before restoring service")
    if camera_group_alive(arms.pid):
        raise RuntimeError("Arm planning workers remain; service restoration refused")


def run_session(args):
    if type(args.tracking_tenths) is not int or not 10 <= args.tracking_tenths <= 30:
        raise ValueError("App-supplied live tracking tolerance required before starting hardware")
    limits = (getattr(args, "app_planning", None) or {}).get("jetson_limits")
    if limits is not None:
        handshake = dict(limits, mode="named_pose", version=1, rate=120, stage_ticks=18000, total_ticks=72000)
        probe = subprocess.run([str(Path(__file__).with_name("axol-jetson")), "--probe"],
                               input=json.dumps(handshake)+"\n", capture_output=True, text=True, timeout=5, check=True)
        if json.loads(probe.stdout) != {"version":1, "ready":"named_pose"}:
            raise ValueError("Incompatible Rust Jetson planner")
        print("MOTION_BACKEND axol_jetson_pose_motion_v1" if args.app_planning.get("named_execution") else
              "MOTION_BACKEND axol_jetson_pose_preview_v1", flush=True)
    with ownership() as descriptor:
        if STATE.exists():
            raise RuntimeError("Interrupted session state exists. Inspect the robot and use -RestoreAfterCrash first.")
        report = inspect_runtime(args)
        state = report["service"]
        if state not in ("active", "inactive"):
            raise RuntimeError(f"Service is {state}; resolve it before claiming hardware")
        was_active = state == "active"
        check_handoff(report)
        if was_active:
            check_handoff(dict(report, wheel_controllers=wheel_processes()))
        interlock = STATE.parent / ("axol-controller-session-" + secrets.token_hex(12))
        STATE.write_text(json.dumps({"service_was_active": was_active, "pid": os.getpid(), "interlock": str(interlock)}))
        child = None
        video = None
        arms = None
        bridges = []
        interrupted = False
        signalled = set()
        authority_directory = None
        def request_stop(process):
            if process is not None and process.pid not in signalled and process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                    signalled.add(process.pid)
                except ProcessLookupError:
                    pass
        def interrupt(_signal, _frame):
            nonlocal interrupted
            interrupted = True
            for process in (child, video, arms, *bridges):
                request_stop(process)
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
                raise RuntimeError("A Rust controller remained after service stop")
            environment = dict(os.environ, ALMOND_HOME=report["almond_home"], AXOL_CONTROLLER_MANAGED_SESSION="1", AXOL_CONTROLLER_INTERLOCK=str(interlock),
                               AXOL_CONTROLLER_REMOTE_TIMEOUT_MS=str(getattr(args,'remote_timeout_ms',DEFAULT_TIMEOUT_MS)),
                               AXOL_TRACKING_TENTHS=str(args.tracking_tenths),
                               AXOL_CONTROLLER_ENDPOINT_JOINT_DEGREES=str(getattr(args,'endpoint_joint_degrees',DEFAULT_JOINT_DEGREES)))
            if isinstance(getattr(args,'livekit',None),dict):
                import tempfile
                authority_directory = tempfile.TemporaryDirectory(prefix="axol-auth-")
                environment["AXOL_AUTHORITY_SOCKET"] = str(Path(authority_directory.name) / "receiver")
            if isinstance(getattr(args,'livekit',None),dict) and 'quic_session' in args.livekit:
                import select
                root=Path(__file__).parent
                if 'camera_channel' in args.livekit:
                    environment['AXOL_QUIC_CAMERA_CHANNEL'] = args.livekit['camera_channel']
                port_option = (['--controller-port', str(args.livekit['controller_port'])]
                               if 'controller_port' in args.livekit else [])
                bridge=subprocess.Popen([report['interpreter'],'-u',str(root/'quic_bridge.py'),'--base-port',str(args.port),*port_option],
                    stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=sys.stderr,env=environment,start_new_session=True)
                bridges.append(bridge)
                bridge.stdin.write((args.livekit['quic_session']+'\n').encode());bridge.stdin.flush()
                if not select.select([bridge.stdout],[],[],25)[0]:raise RuntimeError('QUIC startup timed out')
                line=bridge.stdout.readline(128).decode().strip()
                if not re.fullmatch(r'QUIC_READY [0-9]{1,5}',line):raise RuntimeError('QUIC pairing failed')
                args.app_planning['port']=int(line.split()[1])
                environment['AXOL_QUIC_POLICY']='1'
            elif isinstance(getattr(args,'livekit',None),dict):
                root=Path(__file__).parent
                interpreter=root/'livekit-venv/bin/python'
                native=root/'liblivekit_ffi-0.13.4.so'
                if not interpreter.is_file() or not native.is_file():
                    raise RuntimeError('LiveKit runtime missing; run scripts/Install-RobotLiveKit.fsx before connecting')
                import select
                for purpose in ('bulk','control','media'):
                    bridge=subprocess.Popen([str(interpreter),'-u',str(root/'livekit_bridge.py'),'--purpose',purpose,'--base-port',str(args.port)],
                        env=dict(environment,LIVEKIT_LIB_PATH=str(native)),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=sys.stderr,start_new_session=True)
                    bridges.append(bridge)
                    bridge.stdin.write((json.dumps(args.livekit)+'\n').encode());bridge.stdin.flush()
                    if not select.select([bridge.stdout],[],[],15)[0]:raise RuntimeError('LiveKit bridge startup timed out')
                    line=bridge.stdout.readline(4096).decode().strip()
                    if not line.startswith('LIVEKIT_READY '):raise RuntimeError('LiveKit bridge did not join its room')
                    joined=json.loads(line[len('LIVEKIT_READY '):])
                    if joined.get('room')!=args.livekit['room'] or joined.get('purpose')!=purpose:
                        raise RuntimeError('LiveKit bridge joined an unexpected room or purpose')
                    if purpose=='bulk':args.app_planning['port']=joined['planner_port']
            if args.port <= 65533:
                arm_token = secrets.token_hex(32)
                arms = subprocess.Popen([report["interpreter"], "-u", str(Path(__file__).with_name("arm_server.py")), "--port", str(args.port + 2)],
                    env=dict(environment, AXOL_CONTROLLER_ARM_TOKEN=arm_token, AXOL_JETSON_NAMED_EXECUTION="1" if (getattr(args, "app_planning", None) or {}).get("named_execution") else "0", **({'AXOL_JETSON_PREVIEW':json.dumps(args.app_planning['jetson_limits'])} if 'jetson_limits' in (getattr(args,'app_planning',None) or {}) else {'AXOL_APP_PLANNER_PORT':str(args.app_planning['port']),'AXOL_APP_PLANNER_TOKEN':args.app_planning['token']} if getattr(args,'app_planning',None) else {})), stdout=subprocess.PIPE, stderr=sys.stderr,
                    start_new_session=True, pass_fds=(descriptor,))
                import select
                if not select.select([arms.stdout], [], [], 8)[0] or not arms.stdout.readline(256).startswith(b"ARM_READY "):
                    raise RuntimeError("Arm service failed to start; existing SDK was not modified")
                print(f"ARM_SESSION {arm_token}", flush=True)
            if args.port < 65535:
                video_token = secrets.token_hex(32)
                print(f"VIDEO_SESSION {video_token}", flush=True)
                try:
                    video = subprocess.Popen([report["interpreter"], "-u", str(Path(__file__).with_name("video_server.py")),
                                              "--port", str(args.port + 1), "--lock-fd", str(descriptor)],
                                             env=dict(environment, AXOL_CONTROLLER_VIDEO_TOKEN=video_token),
                                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                             start_new_session=True, pass_fds=(descriptor,))
                    # Video announces readiness after camera warmup; wheels are still disabled.
                    ready = video.stdout.readline(256)
                    if not ready.startswith(b"VIDEO_READY "):
                        print("Video startup unavailable; base control remains independent", file=sys.stderr, flush=True)
                    if interrupted:
                        raise RuntimeError("Session interrupted during camera startup")
                except OSError as error:
                    print(f"Video unavailable: {error}", file=sys.stderr, flush=True)
            child = subprocess.Popen([report["interpreter"], "-u", str(Path(__file__).with_name("adapter.py")), "--port", str(args.port)],
                                     env=environment, start_new_session=True, pass_fds=(descriptor,))
            if interrupted:
                request_stop(child)
            reported_media_failure = False
            for_quic = isinstance(getattr(args, 'livekit', None), dict) and 'quic_session' in args.livekit
            purposes = ('quic',) if for_quic else ('bulk', 'control', 'media')
            while child.poll() is None and not interrupted:
                for purpose, bridge in zip(purposes, bridges):
                    code = bridge.poll()
                    if code is None:
                        continue
                    if purpose == 'media':
                        if not reported_media_failure:
                            print(f'Camera transport ended (exit {code}); control session retained', file=sys.stderr, flush=True)
                            reported_media_failure = True
                    else:
                        raise RuntimeError(f'{purpose} transport ended (exit {code}); reconnect explicitly')
                time.sleep(.05)
            result = child.wait()
            if result and not interrupted:
                raise RuntimeError(f"Adapter exited with status {result}")
        finally:
            if child is not None and child.poll() is None:
                request_stop(child)
                try:
                    child.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
            # Release native camera workers before restoring the regular service.
            if video is not None:
                stop_camera_group(video)
            if arms is not None:
                stop_arm_group(arms, already_signalled=arms.pid in signalled)
            for bridge in bridges:
                request_stop(bridge)
                try:bridge.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(bridge.pid,signal.SIGKILL);bridge.wait()
            if authority_directory is not None:
                authority_directory.cleanup()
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
    parser.add_argument("--remote-timeout-ms",type=parse_timeout_ms,default=DEFAULT_TIMEOUT_MS)
    parser.add_argument("--tracking-tenths", type=int, choices=range(10,31))
    parser.add_argument("--endpoint-joint-degrees",type=parse_joint_degrees,default=DEFAULT_JOINT_DEGREES)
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
        planning={};livekit={}
        if not args.stdin_control or authorize_stdin(sys.stdin, sys.stdout, planning,livekit):
            args.app_planning=planning
            args.livekit=livekit or None
            run_session(args)


if __name__ == "__main__":
    try:
        main()
    except Exception as error:
        print(f"Session refused/failed: {error}", file=sys.stderr)
        sys.exit(1)
