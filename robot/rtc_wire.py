"""Bounded logical streams over LiveKit reliable/lossy data packets."""
import struct,uuid

MAX_MESSAGE=32*1024*1024
FRAGMENT=8192
HEADER=struct.Struct('<BBBB16sIHHI')

def encode(stream,sequence,kind,payload=b'',binary=False):
    if not isinstance(payload,bytes) or len(payload)>MAX_MESSAGE or kind not in (1,2,3):
        raise ValueError('Invalid LiveKit message')
    count=max(1,(len(payload)+FRAGMENT-1)//FRAGMENT)
    for index in range(count):
        data=payload[index*FRAGMENT:(index+1)*FRAGMENT]
        yield HEADER.pack(1,kind,int(binary),0,uuid.UUID(str(stream)).bytes_le,sequence,index,count,len(data))+data

class Reassembly:
    def __init__(self):self.parts={}
    def accept(self,packet):
        if not isinstance(packet,bytes) or not 32<=len(packet)<=FRAGMENT+32:raise ValueError('Invalid LiveKit fragment')
        version,kind,binary,reserved,stream,sequence,index,count,length=HEADER.unpack_from(packet)
        stream=str(uuid.UUID(bytes_le=stream));data=packet[32:]
        if (version!=1 or kind not in (1,2,3) or binary not in (0,1) or reserved or length!=len(data)
            or not 1<=count<=MAX_MESSAGE//FRAGMENT or index>=count or kind!=2 and count!=1):
            raise ValueError('Invalid LiveKit fragment fields')
        if stream not in self.parts and len(self.parts)>=16:raise ValueError('Too many LiveKit streams')
        if index==0:self.parts[stream]=(sequence,kind,binary,count,[data])
        else:
            previous=self.parts.get(stream)
            if not previous or previous[:4]!=(sequence,kind,binary,count) or len(previous[4])!=index:
                raise ValueError('LiveKit fragment sequence changed')
            previous[4].append(data)
        if sum(sum(map(len,part[4])) for part in self.parts.values())>MAX_MESSAGE*2:
            raise ValueError('LiveKit reassembly capacity exceeded')
        if index+1<count:return None
        result=b''.join(self.parts.pop(stream)[4])
        return stream,kind,bool(binary),result
