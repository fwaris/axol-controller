"""Application capture provenance in a prefix SEI; leaves coded pixels unchanged."""
import uuid

MARKER=uuid.UUID('3e9dc3ba-9382-4a61-83b9-dace214ba312').bytes_le
MAX_METADATA=32768

def attach(payload,metadata):
    if not isinstance(payload,bytes) or not payload or len(payload)>8*1024*1024:
        raise ValueError('Invalid HEVC access unit')
    if not isinstance(metadata,bytes) or not metadata or len(metadata)>MAX_METADATA:
        raise ValueError('Invalid HEVC capture metadata')
    data=MARKER+metadata
    size=b'\xff'*(len(data)//255)+bytes([len(data)%255])
    rbsp=b'\x05'+size+data+b'\x80'
    escaped=bytearray();zeros=0
    for value in rbsp:
        if zeros>=2 and value<=3:
            escaped.append(3);zeros=0
        escaped.append(value)
        zeros=zeros+1 if value==0 else 0
    return b'\x00\x00\x00\x01\x4e\x01'+bytes(escaped)+payload
