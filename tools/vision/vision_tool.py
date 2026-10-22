#!/usr/bin/env python3
"""Offline 34-byte vision packet generator/checker and production-code replay.
No serial/network/device API. Wire angles explicitly rad, rate rad/s.
"""
from __future__ import annotations
import argparse
import json
import math
from pathlib import Path
import struct
import subprocess


def crc(data, width):
    value=(1<<width)-1; polynomial={8:0x8c,16:0x8408}[width]
    for byte in data:
        value ^= byte
        for _ in range(8): value=(value>>1)^polynomial if value&1 else value>>1
    return value


def pack(sequence, yaw, pitch, rate, target=True):
    if type(sequence) is not int or not 0<=sequence<=255 or not all(math.isfinite(x) and abs(x)<1e30 for x in (yaw,pitch,rate)):
        raise ValueError('invalid sequence or target numbers')
    header=bytearray(struct.pack('<BHB',0x55,25,sequence))
    header.append(crc(header,8))
    data=header+struct.pack('<HBfffhhhBhhB',1,0xaa,pitch,yaw,rate,0,0,int(target),0,0,0,0xa5)
    return bytes(data+struct.pack('<H',crc(data,16)))


def unpack(frame):
    if len(frame)!=34 or frame[0]!=0x55 or frame[1:3]!=b'\x19\0' or frame[5:8]!=b'\1\0\xaa' or frame[31]!=0xa5:
        raise ValueError('wire framing/length/command invalid')
    if crc(frame[:4],8)!=frame[4] or crc(frame[:32],16)!=int.from_bytes(frame[32:], 'little'):
        raise ValueError('CRC mismatch')
    pitch,yaw,rate,can_shoot,move,target,kind,x,y=struct.unpack('<fffhhhBhh',frame[8:31])
    if not all(math.isfinite(x) for x in (pitch,yaw,rate)) or target not in (0,1):
        raise ValueError('invalid semantic target values')
    return {'sequence':frame[3],'yaw_rad':yaw,'pitch_rad':pitch,'yaw_rate_rad_s':rate,'target':bool(target),'can_shoot':can_shoot}


def generate(scenario='sine',duration_ms=8000,period_ms=20,delay_ms=0,drop_every=0,corrupt_every=0,loss_from_ms=-1,loss_to_ms=-1,frequency=.5):
    if scenario not in ('fixed','ramp','sine','reverse') or not (3500<=duration_ms<=60000 and 5<=period_ms<=100 and 0<=delay_ms<=200 and 0<=drop_every<=10000 and 0<=corrupt_every<=10000 and 0<frequency<=3):
        raise ValueError('invalid generation limits')
    if (loss_from_ms,loss_to_ms)!=(-1,-1) and not 0<=loss_from_ms<loss_to_ms<=duration_ms:
        raise ValueError('loss interval must be inside the experiment')
    rows=[]
    for n,t in enumerate(range(0,duration_ms+1,period_ms)):
        phase=max(0.,(t-3200)*.001)
        if scenario=='fixed': yaw=.2; rate=0.
        elif scenario=='ramp': yaw=min(.5,.1*phase); rate=.1 if 0<phase<5 else 0.
        elif scenario=='reverse':
            yaw=.15*phase if phase<2 else max(-.3,.3-.15*(phase-2)); rate=.15 if 0<phase<2 else -.15 if 2<=phase<6 else 0.
        else: yaw=.2*math.sin(2*math.pi*frequency*phase); rate=.2*2*math.pi*frequency*math.cos(2*math.pi*frequency*phase)
        frame=bytearray(pack(n%256,yaw,yaw*.5,rate,not(loss_from_ms<=t<loss_to_ms)))
        if drop_every and (n+1)%drop_every==0: continue
        if corrupt_every and (n+1)%corrupt_every==0: frame[-1]^=1
        rows.append({'schema':1,'synthetic':True,'arrival_ms':t+delay_ms,'source_ms':t,'units':'rad,rad/s','frame_hex':frame.hex()})
    return rows


def load(path):
    rows=[json.loads(line) for line in path.read_text(encoding='utf-8').splitlines() if line.strip()]
    if not rows or len(rows)>13000: raise ValueError('need 1..13000 frames')
    previous=-1
    for row in rows:
        if not isinstance(row,dict) or row.get('schema')!=1 or row.get('units')!='rad,rad/s': raise ValueError('unsupported frame file contract')
        t=row.get('arrival_ms')
        if type(t) is not int or not 0<=t<=60200 or t<previous: raise ValueError('invalid/reordered arrival timestamp')
        previous=t
        if not isinstance(row.get('frame_hex'),str) or len(row['frame_hex'])!=68 or len(bytes.fromhex(row['frame_hex']))!=34: raise ValueError('34-byte hex frame required')
    return rows


def inspect(rows):
    errors=[]; valid=0; gaps=0; previous=None
    for i,row in enumerate(rows):
        try:
            frame=unpack(bytes.fromhex(row['frame_hex'])); valid+=1
            if previous is not None:
                delta=(frame['sequence']-previous)&255
                if not 0<delta<128: errors.append({'row':i,'error':'repeated/reordered sequence'})
                else: gaps+=delta-1
            previous=frame['sequence']
        except ValueError as e: errors.append({'row':i,'error':str(e)})
    return {'frames':len(rows),'valid_wire_frames':valid,'sequence_gaps':gaps,'errors':errors,
            'note':'Wire consistency only. CRC/sequence errors are deliberate in injected fault cases; use production replay for safety behavior.'}


def replay(rows,runner):
    data=''.join(f"{row['arrival_ms']} {row['frame_hex']}\n" for row in rows)
    result=subprocess.run([str(runner.resolve())],input=data,text=True,capture_output=True,check=True,timeout=120)
    return json.loads(result.stdout)


def main():
    p=argparse.ArgumentParser(description=__doc__); sub=p.add_subparsers(dest='action',required=True)
    g=sub.add_parser('generate'); g.add_argument('output',type=Path)
    g.add_argument('--scenario',choices=('fixed','ramp','sine','reverse'),default='sine')
    for key,default in (('duration-ms',8000),('period-ms',20),('delay-ms',0),('drop-every',0),('corrupt-every',0),('loss-from-ms',-1),('loss-to-ms',-1)):
        g.add_argument('--'+key,type=int,default=default)
    g.add_argument('--frequency',type=float,default=.5)
    i=sub.add_parser('inspect'); i.add_argument('input',type=Path)
    r=sub.add_parser('replay'); r.add_argument('input',type=Path); r.add_argument('--runner',type=Path,default=Path('build/host-tests/vision_replay')); r.add_argument('--output',type=Path)
    a=p.parse_args()
    try:
        if a.action=='generate':
            kwargs=vars(a).copy(); kwargs.pop('action'); path=kwargs.pop('output'); rows=generate(**kwargs)
            with path.open('x',encoding='utf-8') as f:
                for row in rows: f.write(json.dumps(row,separators=(',',':'))+'\n')
            print(f'Generated {len(rows)} offline frames: {path}'); return 0
        rows=load(a.input); report=inspect(rows) if a.action=='inspect' else replay(rows,a.runner)
        text=json.dumps(report,indent=2,allow_nan=False)+'\n'
        if getattr(a,'output',None):
            with a.output.open('x',encoding='utf-8') as f:f.write(text)
        print(text,end='')
        return 2 if a.action=='inspect' and report['errors'] else 0
    except (ValueError,OSError,subprocess.SubprocessError) as e: p.exit(2,str(e)+'\n')

if __name__=='__main__':raise SystemExit(main())
