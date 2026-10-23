#!/usr/bin/env python3
"""Repeat the offline extension experiments; no devices, ports or network access."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from vision.vision_tool import generate, replay
from gimbal.check_profile import validate


def save(path, data):
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--build',type=Path,default=ROOT/'build/host-tests')
    p.add_argument('--output',type=Path,required=True,help='new directory, never overwrite evidence')
    a=p.parse_args()
    try:
        a.output.mkdir(parents=True,exist_ok=False)
        runner=a.build/'vision_replay'; feeder=a.build/'feeder_simulation'
        f=json.loads(subprocess.check_output([str(feeder.resolve())],text=True,timeout=20))
        save(a.output/'feeder.json',f)
        scenarios={name:{'scenario':name} for name in ('fixed','ramp','sine','reverse')}
        scenarios.update({'sine_delay40_drop5':{'scenario':'sine','delay_ms':40,'drop_every':5},
            'sine_1_5hz':{'scenario':'sine','frequency':1.5},
            'target_loss':{'scenario':'fixed','loss_from_ms':4500,'loss_to_ms':5000},
            'crc_failure':{'scenario':'fixed','corrupt_every':200}})
        vision={}
        for name, options in scenarios.items():
            rows=generate(**options)
            frames=a.output/(name+'.jsonl')
            frames.write_text(''.join(json.dumps(row,separators=(',',':'))+'\n' for row in rows),encoding='utf-8')
            result=replay(rows,runner)
            vision[name]={'generator_options':options,'result':result}
            if name in ('target_loss','crc_failure'):
                assert result['final_fault'] & 256 and not result['restart_without_off']
            else:
                assert result['final_fault']==0 and result['ran_both_axes'] and result['samples']>0
        save(a.output/'vision.json',vision)
        profile=validate(json.loads((ROOT/'docs/gimbal/hardware-profile.json').read_text(encoding='utf-8')))
        assert not profile['invalid'] and not profile['record_complete'] and not profile['output_authorized']
        save(a.output/'profile-audit.json',profile)
        summary={'utc':datetime.now(timezone.utc).isoformat(),'hardware_io':False,'assumed_models':True,
            'feeder_cases':len(f['scenarios']),'vision_cases':len(vision),'unconfirmed_fields':len(profile['missing']),
            'host_executables':{str(x.resolve()):hashlib.sha256(x.read_bytes()).hexdigest() for x in (runner,feeder)},
            'software_head':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()}
        save(a.output/'summary.json',summary)
        print(json.dumps(summary,ensure_ascii=False,indent=2))
    except (AssertionError,ValueError,OSError,subprocess.SubprocessError) as error:
        p.exit(2,f'Incomplete offline report: {error}\n')

if __name__=='__main__': main()
