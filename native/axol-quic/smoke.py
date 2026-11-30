"""Exchange synthetic records over two authenticated loopback peers without motor adapters."""
import argparse
import asyncio
import contextlib
import datetime
import hashlib
import json
from pathlib import Path
import socket
import struct
import tempfile

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID

HEADER = struct.Struct("<BHBI")


def setup(root):
    now = datetime.datetime.now(datetime.timezone.utc)
    def identity(name, issuer=None):
        key = ec.generate_private_key(ec.SECP256R1())
        subject = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, name)])
        authority, signer = issuer if issuer else (subject, key)
        cert = (x509.CertificateBuilder().subject_name(subject).issuer_name(authority)
                .public_key(key.public_key()).serial_number(x509.random_serial_number())
                .not_valid_before(now - datetime.timedelta(minutes=5))
                .not_valid_after(now + datetime.timedelta(hours=1))
                .add_extension(x509.BasicConstraints(ca=issuer is None, path_length=None), True))
        if issuer:
            cert = (cert.add_extension(x509.SubjectAlternativeName([x509.DNSName("tmo-teleop-peer")]), False)
                    .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH, ExtendedKeyUsageOID.CLIENT_AUTH]), False))
        cert = cert.sign(signer, hashes.SHA256())
        (root / (name + ".pem")).write_bytes(cert.public_bytes(serialization.Encoding.PEM))
        if issuer:
            (root / (name + ".key")).write_bytes(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
        return subject, key, cert.fingerprint(hashes.SHA256()).hex()
    ca, key, _ = identity("ca")
    with socket.socket(type=socket.SOCK_DGRAM) as a, socket.socket(type=socket.SOCK_DGRAM) as b:
        for s in (a,b):
            s.bind(("127.0.0.1", 0))
        ports = [a.getsockname()[1], b.getsockname()[1]]
    names = ["robot","desktop"]
    pins = [identity(n, (ca, key))[2] for n in names]
    for i, name in enumerate(names):
        auth = dict(mode="mutual-tls", ca=str(root/"ca.pem"), certificate=str(root/(name+".pem")),
                    key=str(root/(name+".key")), peerFingerprint=pins[1-i])
        peer = dict(robot=i==0, bind=f"127.0.0.1:{ports[i]}", peer=f"127.0.0.1:{ports[1-i]}",
                    nativeLog=str(root/(name+".log")), authentication=auth)
        (root/(name+".json")).write_text(json.dumps({"peer":peer}))


async def packet(proc):
    kind, channel, _, length = HEADER.unpack(await proc.stdout.readexactly(HEADER.size))
    if length > 512 * 1024:
        raise ValueError("invalid event length")
    return kind, channel, await proc.stdout.readexactly(length)


async def expect(proc, kind, channel, data):
    async with asyncio.timeout(15):
        while True:
            event = await packet(proc)
            if event[0] != 3:
                if event != (kind, channel, data):
                    raise ValueError("unexpected application event")
                return


async def receiver_pause(robot, desktop, pause_ms):
    payloads = [struct.pack("<I", seq) + bytes(8000) for seq in range(80)]

    async def send():
        for data in payloads:
            robot.stdin.write(HEADER.pack(1, 2, 0, len(data)) + data)
            await robot.stdin.drain()

    async with asyncio.TaskGroup() as tasks:
        tasks.create_task(send())
        await asyncio.sleep(pause_ms / 1000)
        for data in payloads:
            await expect(desktop, 1, 2, data)


async def run(exe, seconds, pause_ms=0):
    with tempfile.TemporaryDirectory() as temp:
        root = Path(temp)
        setup(root)
        procs = []
        try:
            for role in ("robot","desktop"):
                procs.append(await asyncio.create_subprocess_exec(str(exe), str(root/(role+".json")),
                    stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, limit=4096 if pause_ms else 65536))
                if role == "robot":
                    await asyncio.sleep(.3)
            await asyncio.gather(*(expect(p,2,0,b"") for p in procs))
            if pause_ms:
                await receiver_pause(*procs, pause_ms)
            start = asyncio.get_running_loop().time()
            cycles = 0
            while True:
                obs = struct.pack("<Q16f", cycles, *[i/16 for i in range(16)])
                for src, channel, payload in [(0,5,obs),(1,7,hashlib.sha256(obs).digest())]:
                    procs[src].stdin.write(HEADER.pack(1,channel,0,len(payload))+payload)
                    await procs[src].stdin.drain()
                    await expect(procs[1-src],1,channel,payload)
                cycles += 1
                if asyncio.get_running_loop().time()-start >= seconds:
                    break
                await asyncio.sleep(.25)
            print(f"Passed {cycles} synthetic observation/reply exchanges over pinned TLS in {seconds}s")
        finally:
            for p in procs:
                p.stdin.close()
            for p in procs:
                try:
                    await asyncio.wait_for(p.wait(), 3)
                except asyncio.TimeoutError:
                    with contextlib.suppress(ProcessLookupError):
                        p.kill()
                    await p.wait()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("peer",type=Path)
    parser.add_argument("--seconds",type=int,default=3)
    parser.add_argument("--receiver-pause-ms", type=int, default=0)
    args=parser.parse_args()
    asyncio.run(run(args.peer.resolve(),args.seconds,args.receiver_pause_ms))
