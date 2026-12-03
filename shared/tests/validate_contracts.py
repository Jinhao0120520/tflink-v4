#!/usr/bin/env python3
"""Standalone stdlib verification for frozen TFLink V4 engineering fixtures."""
import json,struct,unittest
from pathlib import Path
BASE=Path(__file__).resolve().parent.parent / "fixtures"
DATA=json.loads((BASE/'tf_contract_vectors.json').read_text(encoding='utf-8'))
PROFILE=json.loads((BASE/'aircraft_4oo.json').read_text(encoding='utf-8'))

def crc_remainder(buf):
    crc=0xffff
    for b in buf:
        crc ^= b
        for _ in range(8):
            crc=(crc>>1) ^ (0x8408 if crc&1 else 0)
    return crc & 0xffff

def crc_x25(buf):
    return crc_remainder(buf)^0xffff

class ContractTests(unittest.TestCase):
    def test_crc_reference(self):
        self.assertEqual(crc_x25(b'123456789'),0x906e)
    def test_profile(self):
        p=PROFILE['parameters']
        self.assertEqual(PROFILE['verifiedParameterCount'],1258)
        self.assertEqual((p['RC3_MIN'],p['RC3_MAX'],p['THR_DZ']),(1105,1925,100))
        self.assertEqual(PROFILE['userConfirmed']['throttleCenterUs'],1580)
        self.assertEqual((p['SERIAL2_PROTOCOL'],p['SERIAL2_BAUD']),(2,57))
    def test_pwm_levels(self):
        vals=DATA['pwmThrottleLevel']
        self.assertEqual(len(vals),15)
        self.assertEqual(vals['0'],1580)
        for level,pwm in vals.items():
            level=int(level)
            if level<0: ideal=1580-(-level)*(1580-1105)/70
            elif level>0: ideal=1580+level*(1925-1580)/100
            else: ideal=1580
            self.assertEqual(int(ideal+0.5),pwm,(level,pwm,ideal))
    def test_mavlink_golden_frames(self):
        known={70:124,76:152}
        for name,hexstr in DATA['mavlinkFrames'].items():
            m=bytes.fromhex(hexstr)
            self.assertEqual(m[0],0xfd)
            self.assertEqual(m[1]+12,len(m))
            payload=m[10:-2]
            if len(payload)>1:
                self.assertNotEqual(payload[-1],0,f"{name} violated MAVLink2 zero-trimming")
            msgid=m[7]+(m[8]<<8)+(m[9]<<16)
            self.assertIn(msgid,known)
            self.assertEqual(struct.unpack('<H',m[-2:])[0],crc_remainder(m[1:-2]+bytes([known[msgid]])),name)
            if msgid==76:
                self.assertEqual(len(payload),32,name)
                padded=payload.ljust(33,b'\x00')
                p1,p2,_,_,_,_,_,cmd,tsys,tcomp,conf=struct.unpack('<7fHBBB',padded)
                self.assertEqual((tsys,tcomp,conf),(1,1,0))
        r=bytes.fromhex(DATA['mavlinkFrames']['rcMinHex'])
        chans=struct.unpack('<8H',r[10:26])
        self.assertEqual(chans,(1511,1505,1105,1515,65535,65535,65535,65535))
    def test_tflink_frozen_frames(self):
        for name,case in DATA['tflinkFrames'].items():
            f=bytes.fromhex(case['frameHex'])
            self.assertEqual(f[:2],b'TF')
            self.assertEqual(f[2],3)
            self.assertEqual(f[3],case['type'])
            self.assertEqual(f[4],0)
            self.assertEqual(f[5],case['sender'])
            n=struct.unpack('<H',f[6:8])[0]
            self.assertEqual(len(f),22+n,name)
            self.assertEqual(f[20:-2],bytes.fromhex(case['payloadHex']))
            self.assertEqual(struct.unpack('<H',f[-2:])[0],crc_x25(f[:-2]))
            self.assertEqual(struct.unpack('<I',f[8:12])[0],case['sequence'])
            if case['type'] not in (32,):self.assertLessEqual(len(f),250,name)
            if case['type']==32:self.assertLessEqual(len(f),1200)
    def test_mode_two_mavlink_frames(self):
        p=bytes.fromhex(DATA['tflinkFrames']['mode_althold_with_rc']['payloadHex'])
        aid,clen,rlen=struct.unpack('<IHH',p[:8])
        self.assertEqual(aid,77)
        self.assertEqual(len(p),8+clen+rlen)
        self.assertEqual(p[8],0xfd)
        self.assertEqual(p[8+clen],0xfd)
    def test_usb_prefix(self):
        f=bytes.fromhex(DATA['usbCdcFrameExampleHex'])
        self.assertEqual(struct.unpack('<H',f[:2])[0],len(f)-2)
        self.assertEqual(f[2:4],b'TF')
    def test_bad_crc(self):
        frame=bytearray.fromhex(DATA['tflinkFrames']['rc_min']['frameHex'])
        frame[20]^=0x1
        self.assertNotEqual(struct.unpack('<H',frame[-2:])[0],crc_x25(frame[:-2]))

if __name__=='__main__':unittest.main(verbosity=2)
