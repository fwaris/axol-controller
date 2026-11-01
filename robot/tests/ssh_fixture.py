"""Loopback-only SSH/SFTP fixture. Dummy passwords and simulated motors; no SDK."""
import argparse
import asyncio
import base64
import hashlib
import json
import os
from pathlib import Path
import posixpath
import re
import shlex
import socket
import struct
import sys
import threading

import paramiko
from paramiko.sftp import CMD_INIT, CMD_VERSION, SFTPError, _VERSION

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from adapter import Controller, Simulator

PASSWORD = "dummy-ssh-test-password"
SUDO = "dummy-sudo-test-password"
MODES = {}  # Model POSIX execute bits when the loopback fixture runs on Windows.


class FixtureSftpServer(paramiko.SFTPServer):
    def _send_server_version(self):
        kind, data = self._read_packet()
        if kind != CMD_INIT:
            raise SFTPError("Incompatible sftp protocol")
        message = paramiko.Message()
        message.add_int(_VERSION)
        message.add("check-file", "md5,sha1", "posix-rename@openssh.com", "1")
        self._send_packet(CMD_VERSION, message)
        return struct.unpack(">I", data[:4])[0]


def free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


class VirtualSftp(paramiko.SFTPServerInterface):
    def __init__(self, server, root):
        super().__init__(server)
        self.root = Path(root).resolve()

    def canonicalize(self, path):
        return posixpath.normpath(path if path.startswith("/") else "/home/operator/" + path)

    def local(self, path):
        value = (self.root / self.canonicalize(path).lstrip("/")).resolve()
        value.relative_to(self.root)
        return value

    def stat(self, path):
        try:
            return paramiko.SFTPAttributes.from_stat(self.local(path).stat())
        except OSError as error:
            return paramiko.SFTPServer.convert_errno(error.errno)

    lstat = stat

    def chattr(self, path, attr):
        try:
            local = self.local(path)
            paramiko.SFTPServer.set_file_attr(str(local), attr)
            if attr.st_mode is not None:
                MODES[str(local)] = attr.st_mode & 0o777
                with (self.root / "events.log").open("a", encoding="utf-8") as output:
                    output.write(f"CHMOD {attr.st_mode & 0o777:o} {local.name}\n")
            return paramiko.SFTP_OK
        except OSError as error:
            return paramiko.SFTPServer.convert_errno(error.errno)

    def mkdir(self, path, attr):
        try:
            self.local(path).mkdir()
            return paramiko.SFTP_OK
        except OSError as error:
            return paramiko.SFTPServer.convert_errno(error.errno)

    def remove(self, path):
        try:
            self.local(path).unlink()
            MODES.pop(str(self.local(path)), None)
            return paramiko.SFTP_OK
        except OSError as error:
            return paramiko.SFTPServer.convert_errno(error.errno)

    def posix_rename(self, oldpath, newpath):
        try:
            os.replace(self.local(oldpath), self.local(newpath))
            MODES[str(self.local(newpath))] = MODES.pop(str(self.local(oldpath)), 0o600)
            with (self.root / "events.log").open("a", encoding="utf-8") as output:
                output.write(f"PROMOTE {self.local(newpath).name}\n")
            return paramiko.SFTP_OK
        except OSError as error:
            return paramiko.SFTPServer.convert_errno(error.errno)

    def open(self, path, flags, attr):
        try:
            fd = os.open(self.local(path), flags, 0o600)
            if flags & (os.O_WRONLY | os.O_RDWR):
                with (self.root / "events.log").open("a", encoding="utf-8") as output:
                    output.write(f"UPLOAD {self.local(path).name}\n")
            stream = os.fdopen(fd, "w+b" if flags & os.O_RDWR else "wb" if flags & os.O_WRONLY else "rb")
            handle = paramiko.SFTPHandle(flags)
            if flags & (os.O_WRONLY | os.O_RDWR):
                handle.writefile = stream
            if not flags & os.O_WRONLY:
                handle.readfile = stream
            return handle
        except OSError as error:
            return paramiko.SFTPServer.convert_errno(error.errno)


class Server(paramiko.ServerInterface):
    def __init__(self, root, remote_port, delay):
        self.root = root
        self.remote_port = remote_port
        self.delay = delay
        self.destinations = {}
        self.reverse_listeners = {}
        self.transport = None

    def event(self, text):
        with (self.root / "events.log").open("a", encoding="utf-8") as output:
            output.write(text + "\n")

    def get_allowed_auths(self, username):
        return "password"

    def check_auth_password(self, username, password):
        self.event("SSH_AUTH")
        return paramiko.AUTH_SUCCESSFUL if username == "operator" and password == PASSWORD else paramiko.AUTH_FAILED

    def check_channel_request(self, kind, chanid):
        return paramiko.OPEN_SUCCEEDED if kind == "session" else paramiko.OPEN_FAILED_ADMINISTRATIVELY_PROHIBITED

    def check_channel_direct_tcpip_request(self, chanid, origin, destination):
        if destination != ("127.0.0.1", self.remote_port):
            return paramiko.OPEN_FAILED_ADMINISTRATIVELY_PROHIBITED
        self.destinations[chanid] = destination
        return paramiko.OPEN_SUCCEEDED

    def check_port_forward_request(self,address,port):
        if address!='127.0.0.1':return False
        listener=socket.socket()
        listener.bind((address,port));listener.listen(8);listener.settimeout(.2)
        actual=listener.getsockname()[1]
        self.reverse_listeners[(address,actual)]=listener
        self.event('PLANNING_TUNNEL')
        def accept():
            while self.transport.is_active():
                try:peer,origin=listener.accept()
                except socket.timeout:continue
                except OSError:break
                def bridge(peer=peer,origin=origin):
                    channel=self.transport.open_forwarded_tcpip_channel((address,actual),origin)
                    def outgoing():
                        try:
                            while data:=peer.recv(8192):channel.sendall(data)
                        except OSError:pass
                        finally:channel.shutdown_write()
                    threading.Thread(target=outgoing,daemon=True).start()
                    try:
                        while data:=channel.recv(8192):peer.sendall(data)
                    finally:channel.close();peer.close()
                threading.Thread(target=bridge,daemon=True).start()
        threading.Thread(target=accept,daemon=True).start()
        return actual

    def cancel_port_forward_request(self,address,port):
        listener=self.reverse_listeners.pop((address,port),None)
        if listener is not None:listener.close()

    def check_channel_exec_request(self, channel, command):
        if PASSWORD.encode() in command or SUDO.encode() in command:
            self.event("PASSWORD_ON_COMMAND_LINE")
            return False
        args = shlex.split(command.decode())
        if len(args) >= 4 and args[:2] == ["python3", "-c"] and args[2].startswith("# AXOL_DEPLOYMENT_INSPECT_V1"):
            threading.Thread(target=self.manifest, args=(channel, args[3], args[4:]), daemon=True).start()
            return True
        if not re.search(rb"sudo .*session\.py' run --stdin-control --port \d+", command):
            self.event("BAD_COMMAND")
            return False
        threading.Thread(target=self.supervisor, args=(channel,), daemon=True).start()
        return True

    def manifest(self, channel, directory, names):
        """Emulate only the known hash command; never execute supplied Python."""
        try:
            sftp = VirtualSftp(self, self.root)
            result = {}
            for name in names:
                path = sftp.local(posixpath.join(directory, name))
                if path.is_file():
                    result[name] = dict(length=path.stat().st_size,
                                        sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                                        executable=bool(MODES.get(str(path), path.stat().st_mode) & 0o111))
            channel.sendall(json.dumps(result).encode())
            channel.send_exit_status(0)
        except Exception as error:
            channel.send_stderr(str(error).encode())
            channel.send_exit_status(1)
        finally:
            channel.close()

    def supervisor(self, channel):
        try:
            stream = channel.makefile("rb")
            channel.send_stderr(b"__AXOL_SUDO_PASSWORD__")
            if stream.readline().strip().decode() != SUDO:
                self.event("SUDO_REJECTED")
                channel.send_stderr(b"incorrect password\n__AXOL_SUDO_PASSWORD__")
                channel.send_exit_status(1)
                return
            self.event("SUDO_AUTH")
            channel.sendall(b"SESSION_AUTHENTICATED\n")
            instruction = stream.readline().strip()
            if instruction.startswith(b'AXOL_APP_PLANNER '):
                data=json.loads(instruction[len(b'AXOL_APP_PLANNER '):])
                if not 1<=data['port']<=65535 or len(data['token'])!=64:raise ValueError('Bad planning configuration')
                self.event('PLANNING_CONFIGURED')
                instruction=stream.readline().strip()
            if instruction != b"AXOL_START":
                self.event("CANCEL_BEFORE_START " + (instruction.decode() if instruction in (b"", b"AXOL_STOP") else f"unexpected bytes={len(instruction)}"))
                channel.send_exit_status(0)
                return
            self.event("START")
            asyncio.run(self.adapter(channel, stream))
            channel.sendall(b"SESSION_ENDED service_restored=True\n")
            self.event("RESTORED")
            channel.send_exit_status(0)
        except Exception as error:
            self.event("ERROR " + str(error))
            try:
                channel.send_exit_status(1)
            except Exception:
                pass
        finally:
            channel.close()

    async def adapter(self, channel, stream):
        from websockets.asyncio.server import serve
        from websockets.exceptions import ConnectionClosed
        # Test-only handshake of real mode, with a simulator implementation.
        driver = Simulator()
        driver.simulation = False
        controller = Controller(driver)
        stopped = asyncio.Event()
        loop = asyncio.get_running_loop()

        def watch_stdin():
            stream.readline()
            self.event(f"STOP armed={controller.armed} zero={controller.motion.forward == 0 and controller.motion.left == 0 and controller.motion.counterclockwise == 0}")
            loop.call_soon_threadsafe(stopped.set)

        threading.Thread(target=watch_stdin, daemon=True).start()

        async def peer(socket):
            generation = controller.claim()
            if generation is None:
                await socket.close(1008, "Owned")
                return
            try:
                await socket.send(json.dumps(controller.reply("hello", 0)))
                async for raw in socket:
                    await socket.send(json.dumps(await controller.handle(json.loads(raw))))
            except ConnectionClosed:
                pass
            finally:
                controller.release(generation)

        async def tick():
            while not stopped.is_set():
                controller.tick()
                await asyncio.sleep(0.02)

        try:
            if self.delay:
                try:
                    await asyncio.wait_for(stopped.wait(), self.delay)
                except asyncio.TimeoutError:
                    pass
            if stopped.is_set():
                return
            async with serve(peer, "127.0.0.1", self.remote_port, close_timeout=0.5):
                channel.sendall(b"READY ws://127.0.0.1/control simulation=False\n")
                ticker = asyncio.create_task(tick())
                try:
                    await stopped.wait()
                finally:
                    ticker.cancel()
                    await asyncio.gather(ticker, return_exceptions=True)
        finally:
            controller.stop("Fixture ended")
            await driver.disable()


def connection(sock, key, root, remote_port, delay):
    transport = paramiko.Transport(sock)
    server = Server(root, remote_port, delay)
    server.transport=transport
    # Paramiko keeps weak channel references. Retain accepted session channels
    # until closed, including the interval before the exec request arrives.
    channels = []
    try:
        transport.add_server_key(key)
        transport.set_subsystem_handler("sftp", FixtureSftpServer, VirtualSftp, root=root)
        transport.start_server(server=server)
        while transport.is_active():
            channel = transport.accept(1)
            channels = [item for item in channels if not item.closed]
            if channel is not None:
                channels.append(channel)
                if channel.chanid in server.destinations:
                    threading.Thread(target=forward, args=(channel, server.destinations[channel.chanid]), daemon=True).start()
    except (EOFError, paramiko.SSHException):
        pass
    finally:
        transport.close()
        for listener in server.reverse_listeners.values():listener.close()


def forward(channel, destination):
    with socket.create_connection(destination) as target:
        def outgoing():
            try:
                while data := channel.recv(8192):
                    target.sendall(data)
            finally:
                try:
                    target.shutdown(socket.SHUT_WR)
                except OSError:
                    pass
        threading.Thread(target=outgoing, daemon=True).start()
        try:
            while data := target.recv(8192):
                channel.sendall(data)
        finally:
            channel.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--ready-delay", type=float, default=0)
    args = parser.parse_args()
    (args.root / "home/operator").mkdir(parents=True)
    key = paramiko.RSAKey.generate(2048)
    fingerprint = "SHA256:" + base64.b64encode(hashlib.sha256(key.asbytes()).digest()).decode().rstrip("=")
    remote_port = free_port()
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen(8)
        print(json.dumps({"port": listener.getsockname()[1], "remote_port": remote_port, "fingerprint": fingerprint}), flush=True)
        while True:
            sock, _ = listener.accept()
            threading.Thread(target=connection, args=(sock, key, args.root, remote_port, args.ready_delay), daemon=True).start()
