#!/usr/bin/env python3
"""Deterministic V4 protocol golden vectors. Not flight-control runtime code."""
import json
import struct
from pathlib import Path

def crc_remainder(data):
    """CRC-16 reflected poly 0x8408, init 0xffff: MAVLink X.25 accumulator."""
    crc=0xffff
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc>>1) ^ (0x8408 if crc&1 else 0)
    return crc & 0xffff

def tflink_crc(data):
    """CRC-16/X25 outer frame additionally XORs final remainder with 0xffff."""
    return crc_remainder(data) ^ 0xffff

def mav_trim_payload(payload: bytes) -> bytes:
    """MAVLink 2 zero-trimming: strip trailing 0x00 bytes, keeping at least 1 byte."""
    trimmed = payload.rstrip(b'\x00')
    return trimmed if len(trimmed) > 0 else payload[:1]

def mav(msg_id, extra, payload, seq):
    trimmed = mav_trim_payload(payload)
    hdr=struct.pack('<BBBBBB',len(trimmed),0,0,seq,255,190)+bytes((msg_id&0xff,(msg_id>>8)&0xff,(msg_id>>16)&0xff))
    data=hdr+trimmed
    return b'\xfd'+data+struct.pack('<H',crc_remainder(data+bytes((extra,))))

def tf(msg_type,sender,payload,seq,session=0x01020304,stamp=123456):
    header=b'TF'+struct.pack('<BBBBHIII',3,msg_type,0,sender,len(payload),seq,session,stamp)
    assert len(header)==20
    return header+payload+struct.pack('<H',tflink_crc(header+payload))

rcvals=(1511,1505,1105,1515,65535,65535,65535,65535)
# Full 38-byte MAVLink 2 RC_CHANNELS_OVERRIDE payload (chan9..18 = 0); zero-trimmed to 18 bytes
rcpayload=struct.pack('<8HBB10H',*rcvals,1,1,*(0,)*10)
rc=mav(70,124,rcpayload,10)
assert len(rc)==30 # 12-byte MAVLink2 framing + 18-byte trimmed payload
# Official MAVLink common.xml: COMMAND_LONG 76, CRC_EXTRA 152
# confirmation=0 at byte 32 is trailing zero, so MAVLink 2 zero-trimming produces 32-byte payload (44-byte frame)
arm_payload=struct.pack('<7fHBBB',1.,0.,0.,0.,0.,0.,0.,400,1,1,0)
arm=mav(76,152,arm_payload,11)
assert len(arm)==44
mode_payload=struct.pack('<7fHBBB',1.,2.,0.,0.,0.,0.,0.,176,1,1,0)
mode=mav(76,152,mode_payload,12)
assert len(mode)==44
stop_payload=struct.pack('<7fHBBB',0.,21196.,0.,0.,0.,0.,0.,400,1,1,0)
stop=mav(76,152,stop_payload,13)
assert len(stop)==44
mode_tf_payload=struct.pack('<IHH',77,len(mode),len(rc))+mode+rc
assert len(mode_tf_payload)==8+len(mode)+len(rc)
frames={
  'rc_min': {'type':1,'sender':1,'sequence':100,'payloadHex':rc.hex(),'frameHex':tf(1,1,rc,100).hex()},
  'arm_action': {'type':3,'sender':1,'sequence':101,'payloadHex':(struct.pack('<I',78)+arm).hex(),'frameHex':tf(3,1,struct.pack('<I',78)+arm,101).hex()},
  'mode_althold_with_rc': {'type':2,'sender':1,'sequence':102,'payloadHex':mode_tf_payload.hex(),'frameHex':tf(2,1,mode_tf_payload,102).hex()},
  'emergency_stop': {'type':4,'sender':1,'sequence':103,'payloadHex':(struct.pack('<I',79)+stop).hex(),'frameHex':tf(4,1,struct.pack('<I',79)+stop,103).hex()},
  'telemetry_stream_fragment': {'type':16,'sender':2,'sequence':5,'payloadHex':b'TEST'.hex(),'frameHex':tf(16,2,b'TEST',5).hex()}
}
video_hdr=struct.pack('<IHHII',55,0,2,2000,123456)
video_payload=video_hdr+(b'\xff\xd8'+b'X'*1146+b'\xff\xd9')
assert len(video_payload)==1166
video_tf=tf(0x20,2,video_payload,20)
assert len(video_tf)==1188
frames['video_fragment_demo']={'type':32,'sender':2,'sequence':20,'payloadHex':video_payload.hex(),'frameHex':video_tf.hex(),'note':'synthetic JPEG slice for fragment sizing; not a complete valid 2-chunk frame'}
output={
  'schema':'tflink.v4.goldens.v1', 'description':'TEST CONTRACTS only; ground link action should be exercised in SITL before hardware',
  'crcX25KnownVector':{'ascii':'123456789','expectedHex':'906e'},
  'mavlinkFrames': {'rcMinHex':rc.hex(),'armHex':arm.hex(),'modeAltHoldHex':mode.hex(),'forceDisarmHex':stop.hex()},
  'tflinkFrames':frames,
  'usbCdcFrameExampleHex':(struct.pack('<H',len(tf(1,1,rc,100)))+tf(1,1,rc,100)).hex(),
  'pwmThrottleLevel': {'-70':1105,'-50':1241,'-40':1309,'-20':1444,'-10':1512,'-5':1546,'-1':1573,'0':1580,'1':1583,'5':1597,'10':1615,'20':1649,'40':1718,'50':1753,'70':1822},
  'radioChannelMapping': {'ch1':1511,'ch2':1505,'ch3_prearm':1105,'ch4':1515,'ch5to8_ignore':65535,'ch9to18_ignore':0},
  'videoFragment':{'headerBytes':16,'maxUdpDatagramBytes':1200,'maxSliceBytes':1162},
}
(Path(__file__).resolve().parent.parent / 'fixtures' / 'tf_contract_vectors.json').write_text(json.dumps(output,indent=2,ensure_ascii=False)+'\n', encoding='utf-8')
print('generated, bytes=',len((Path(__file__).resolve().parent.parent / 'fixtures' / 'tf_contract_vectors.json').read_bytes()))
