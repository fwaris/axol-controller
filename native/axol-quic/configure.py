"""Create or pair a pinned endpoint. Run on each endpoint under its owning account."""
import argparse
import datetime
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import secrets

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID


def identity(root):
    key_path=root/"identity.key"
    cert_path=root/"identity.pem"
    if key_path.exists() or cert_path.exists():
        raise ValueError("identity already exists")
    key=ec.generate_private_key(ec.SECP256R1())
    subject=x509.Name([x509.NameAttribute(NameOID.COMMON_NAME,"tmo-teleop-peer")])
    now=datetime.datetime.now(datetime.timezone.utc)
    cert=(x509.CertificateBuilder().subject_name(subject).issuer_name(subject)
          .public_key(key.public_key()).serial_number(x509.random_serial_number())
          .not_valid_before(now-datetime.timedelta(minutes=5)).not_valid_after(now+datetime.timedelta(days=365))
          .add_extension(x509.SubjectAlternativeName([x509.DNSName("tmo-teleop-peer")]),False)
          .add_extension(x509.BasicConstraints(ca=True,path_length=0),True)
          .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH,ExtendedKeyUsageOID.CLIENT_AUTH]),False)
          .sign(key,hashes.SHA256()))
    fd=os.open(key_path,os.O_WRONLY|os.O_CREAT|os.O_EXCL,0o600)
    with os.fdopen(fd,"wb") as output:
        output.write(key.private_bytes(serialization.Encoding.PEM,serialization.PrivateFormat.PKCS8,serialization.NoEncryption()))
    cert_path.write_bytes(cert.public_bytes(serialization.Encoding.PEM))
    print(cert.fingerprint(hashes.SHA256()).hex())


def pair(root,args):
    if (root/"peer.json").exists():
        raise ValueError("peer is already configured; disconnect before credential rotation")
    own=x509.load_pem_x509_certificate((root/"identity.pem").read_bytes())
    other=x509.load_pem_x509_certificate(args.partner.read_bytes())
    fingerprint=other.fingerprint(hashes.SHA256()).hex()
    if own.fingerprint(hashes.SHA256()).hex()==fingerprint or fingerprint!=args.pin.lower():
        raise ValueError("partner fingerprint mismatch")
    local=str(ipaddress.IPv4Address(args.local))
    remote=str(ipaddress.IPv4Address(args.remote))
    if local==remote: raise ValueError("two distinct endpoint addresses required")
    robot=args.role=="jetson"
    trust=root/(fingerprint+".pem")
    trust.write_bytes(other.public_bytes(serialization.Encoding.PEM))
    config=dict(peer=dict(robot=robot,bind=f"{local}:{50070 if robot else 50071}",peer=f"{remote}:{50071 if robot else 50070}",
        nativeLog=str(root/"native.jsonl"),authentication=dict(mode="mutual-tls",ca=str(trust),certificate=str(root/"identity.pem"),
        key=str(root/"identity.key"),peerFingerprint=fingerprint)))
    with (root/"peer.json").open("x") as stream:
        json.dump(config,stream,indent=2)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory",type=Path)
    sub=parser.add_subparsers(dest="command",required=True)
    sub.add_parser("identity")
    link=sub.add_parser("pair")
    link.add_argument("role",choices=["jetson","windows"])
    link.add_argument("local")
    link.add_argument("remote")
    link.add_argument("partner",type=Path)
    link.add_argument("pin")
    args=parser.parse_args()
    folder=args.directory.resolve()
    folder.mkdir(parents=True,exist_ok=True,mode=0o700)
    if args.command=="identity":identity(folder)
    else:pair(folder,args)
