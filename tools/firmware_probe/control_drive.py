"""Bounded virtual forward MOVE: live Hengla mixer inputs -> simulation-only named station loads."""
import argparse
import csv
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('pool','firmware','native_report'): p.add_argument(key,type=Path)
    a=p.parse_args(); root=Path(__file__).resolve().parents[2]; local=root/'.local'; pool=a.pool.resolve(strict=True)
    assert pool.parent==local and a.native_report.resolve(strict=True).is_relative_to(local)
    report=json.loads(a.native_report.read_bytes()); exe=a.native_report.resolve().parent/'probe'
    assert hashlib.sha256(exe.read_bytes()).hexdigest()==report['candidate_executable_sha256']
    m=json.loads((pool/'connection.json').read_text()); names=report['names']
    assert m['profile']=='pool_drive' and m['run']==pool.name and m['state']=='sensors_fresh' and set(names)==set(m['stations']) and len(names)==7
    out=Path(tempfile.mkdtemp(prefix='control-drive.',dir=pool)); print('Evidence:',out,flush=True)
    def write(rpm):
        tmp=out/'lease.tmp';tmp.write_text(json.dumps({'run':pool.name,'issued_s':time.monotonic(),'rpm':rpm}));tmp.replace(pool/'manual.json')
    with (pool/'manual.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB);write({});start=time.monotonic(); active=[]
        alloc=subprocess.Popen(['stdbuf','-oL',exe],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
        host=subprocess.Popen([sys.executable,'-u',str(Path(__file__).with_name('run.py')),a.firmware,'--live-shadow',pool],
                              stdout=subprocess.PIPE,text=True,env={**os.environ,'MONGLA_AXIS_PIPE':'1'})
        try:
            assert alloc.stdout is not None and alloc.stdin is not None and host.stdout is not None
            assert len(alloc.stdout.readline().split())==6
            with (out/'axes.csv').open('x') as f:
                w=csv.writer(f); w.writerow(['board_ms','active','sway','surge','heave','pitch','roll','yaw',*names]);
                for line in host.stdout:
                    items=line.split()
                    if len(items)!=8 or not items[0].isdigit(): print(line.rstrip(),flush=True);continue
                    tick,enabled=map(int,items[:2]); d=list(map(float,items[2:]));assert all(math.isfinite(x) and abs(x)<=1.00001 for x in d)
                    if enabled:
                        alloc.stdin.write(' '.join(items[2:])+'\n');alloc.stdin.flush(); vals=list(map(float,alloc.stdout.readline().split()));assert len(vals)==8
                        u=vals[1:];assert all(abs(x)<=1 for x in u);active.append(d[1])
                    else: u=[0.]*7
                    # +/-4 N test capacity from the pool's synthetic curve, not DShot calibration.
                    write({n:math.copysign(180*math.sqrt(abs(x)),x) for n,x in zip(names,u)}); w.writerow([tick,enabled,*d,*u])
            assert host.wait(timeout=5)==0 and active and max(active)>.2
        finally:
            write({});alloc.terminate();alloc.wait(timeout=3)
            if host.poll() is None: host.terminate();host.wait(timeout=5)
        with (pool/'drive.csv').open() as f: rows=[r for r in csv.DictReader(f) if float(r['monotonic_s'])>=start]
        moving=[r for r in rows if float(r['axial_demand_rpm'])>25];assert len(moving)>=5 and abs(float(rows[0]['vx_world_m_s']))<.035
        peak=max(float(r['vx_world_m_s']) for r in rows);rpm=max(float(r['axial_joint_rpm']) for r in moving)
        dx=float(rows[-1]['x_m'])-float(rows[0]['x_m']);assert rpm>50 and peak>.025 and dx>.025 and float(rows[-1]['axial_demand_rpm'])==0
        result={'peak_surge_world_m_s':peak,'displacement_world_x_m':dx,'peak_axial_joint_rpm':rpm,'active_board_samples':len(active),'final_demand_rpm':0}
        (out/'result.json').write_text(json.dumps(result,indent=2));print('PASS',result)

if __name__=='__main__': main()
