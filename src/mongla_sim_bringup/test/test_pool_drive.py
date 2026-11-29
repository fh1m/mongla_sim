"""Opt-in installed-stack test, run in Bash with both ROS overlays sourced.

"$MONGLA_SIM_PYTHON" -I src/mongla_sim_bringup/test/test_pool_drive.py
"""
import argparse
import csv
import math
from defusedxml import ElementTree
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import tempfile
import time


def inspection_sheet(out, rows, seconds=(0,6,10,16), heave_roll=False):
    from PIL import Image, ImageDraw
    with (out/'captures.csv').open() as f:
        stamps = {r['image']:int(r['sim_ns'])*1e-9 for r in csv.DictReader(f)}
    sheet = Image.new('RGB',(1280,824)); label = ImageDraw.Draw(sheet)
    for j,name in enumerate(('overview','forward','downward','rotor')):
        for i,sec in enumerate(seconds):
            filename = f'{name}-{sec:03d}.png'; stamp = stamps[filename]
            row = min(rows,key=lambda r:abs(r['sim_s']-stamp))
            assert abs(row['sim_s']-stamp)<=.051, 'capture missing corresponding dynamics sample'
            with Image.open(out/filename) as im:
                sheet.paste(im.resize((320,180)),(320*i,206*j))
            state = (f"z={row['z_m']:.2f}m roll={math.degrees(row['roll_rad']):+.1f}deg" if heave_roll
                     else f"x={row['x_m']:.2f}m vx={row['vx_world_m_s']:+.2f}")
            label.text((320*i+2,206*j+184), f"{name} {stamp:.2f}s  {state}",fill='white')
    sheet.save(out/'inspection.jpg')


def allocator_drive(out, desc, driver, process, report, mode, imu, pressures):
    """Replay a named-station force solution through rotor lag, DART and real sensors."""
    from gz.math7 import Quaterniond, Vector3d
    import hashlib
    import numpy as np
    evidence = json.loads(report.read_bytes()); case = evidence['mixed']
    forces = case[mode+'_station_N']; names = list(forces)
    assert set(names)=={j.attrib['name'][:-5] for j in desc.findall("joint[@type='continuous']")}
    assert len(names)==7 and all(math.isfinite(f) and abs(f)<=1.000001 for f in forces.values())
    # Read the *launched* mount, spin axis and inertia reference, independently of report.B.
    def vec(node, key): return list(map(float,node.attrib[key].split()))
    cg = Vector3d(*vec(desc.find("link[@name='pressure_body']/inertial/origin"),'xyz'))
    columns=[]
    for n in names:
        mount=desc.find(f"joint[@name='{n}_mount']/origin")
        axis=Quaterniond(*vec(mount,'rpy')).rotate_vector(Vector3d(*vec(desc.find(f"joint[@name='{n}_spin']/axis"),'xyz')))
        moment=(Vector3d(*vec(mount,'xyz'))-cg).cross(axis)
        columns.append([axis.x(),axis.y(),axis.z(),moment.x(),moment.y(),moment.z()])
    B=np.array(columns).T
    target=np.array(case['requested'])*(case['baseline_scale'] if mode=='baseline' else 1.)
    np.testing.assert_allclose(B@list(forces.values()),target,atol=1e-6)
    # Inverse of the fixture's synthetic quadratic curve, NOT a DShot command.
    rpm={n: math.copysign(90*math.sqrt(abs(f)),f) if abs(f)>1e-7 else 0. for n,f in forces.items()}
    subprocess.run([*driver,*[f'{n}={v}' for n,v in rpm.items()],'--seconds','2.8'],check=True,timeout=7)
    if process.wait(timeout=50)!=0: raise RuntimeError('pool launch failed')
    with (out/'drive.csv').open() as f: rows=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
    inspection_sheet(out,rows,(0,2,4,16),heave_roll=True)
    active=[r for r in rows if abs(r['outboard_starboard_demand_rpm'])>25]
    assert active and active[-1]['sim_s']-active[0]['sim_s']>1.6
    row=active[-1]; observed=B@[row[n+'_force_N'] for n in names]
    np.testing.assert_allclose(observed,target,rtol=.02,atol=.001)
    for n,v in rpm.items(): assert abs(row[n+'_joint_rpm']-v)<1.
    t0,t1=active[0]['sim_s'],row['sim_s']; angles=[r['roll_rad'] for r in active]
    early_rates=[m[6] for m in imu if t0<m[0]<t0+.7]; wet=[pa for t,pa in pressures if t0<t<t1]
    assert early_rates and max(early_rates)>.02 and max(angles)>.02 and row['vz_world_m_s']<-.02
    assert len(wet)>20 and wet[-1]-wet[0]>150, 'expected positive pressure change on descent'
    assert all(abs(rows[-1][n+'_joint_rpm'])<.01 for n in names)
    assert json.loads((out/'connection.json').read_text())['state']=='pool_drive_ended'
    receipt={'mode':mode,'input_sha256':hashlib.sha256(report.read_bytes()).hexdigest(),
             'requested':case['requested'],'target':target.tolist(),'from_station_loads':observed.tolist(),
             'settled_sim_s':t1,'vz_world_m_s':row['vz_world_m_s'],'max_roll_deg':math.degrees(max(angles)),
             'pressure_change_Pa':wet[-1]-wet[0],'max_early_gyro_x_rad_s':max(early_rates)}
    (out/'allocation.json').write_text(json.dumps(receipt,indent=2)+'\n'); print('PASS:',receipt)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--axial-only', action='store_true', help='control: no pitch compensation; report the same excursion gate')
    parser.add_argument('--shadow-firmware', type=Path, help='also run a bounded real firmware task exercise against the live sensor topics')
    parser.add_argument('--private-review-urdf', type=Path, help='explicit private animated Assembly 1 review')
    parser.add_argument('--allocation-report', type=Path, help='drive mixed heave and roll from offline allocator evidence')
    parser.add_argument('--allocation-mode', choices=['baseline','candidate'])
    args = parser.parse_args()
    if bool(args.allocation_mode)!=bool(args.allocation_report) or (args.allocation_report and (args.axial_only or args.shadow_firmware)):
        parser.error('allocation requires both report and mode and an exclusive test drive')
    root = Path.cwd()
    if args.shadow_firmware:
        # Build outside the timed experiment so first use cannot eat the drive window.
        build = root/'.local/host-task-build'
        subprocess.run(['cmake','-S',str(root/'tools/firmware_probe'),'-B',str(build),'-G','Ninja',
                        f'-DFIRMWARE={args.shadow_firmware.resolve(strict=True)}'],check=True)
        subprocess.run(['cmake','--build',str(build),'-j4'],check=True,timeout=180)
    with tempfile.NamedTemporaryFile(prefix='drive-test.', suffix='.log', dir=root/'.local', delete=False) as log:
        logpath = Path(log.name)
        print('Launch log:', logpath, flush=True)
        process = subprocess.Popen(['ros2', 'launch', 'mongla_sim_bringup', 'sim.launch.py',
                                    'profile:=pool_drive', 'domain:=88', 'run_seconds:=20',
                                    *([f'private_review_urdf:={args.private_review_urdf.resolve(strict=True)}'] if args.private_review_urdf else [])],
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        client = shadow = None
        try:
            deadline = time.monotonic() + 18
            while True:
                m = re.search(r'Mongla fixture run: (.+)', logpath.read_text())
                if m and (Path(m[1])/'sensors.json').exists():
                    break
                if time.monotonic() > deadline or process.poll() is not None:
                    raise RuntimeError(logpath.read_text())
                time.sleep(.1)
            out = Path(m[1]); print('Pool run:', out, flush=True)
            from gz.transport13 import Node
            from gz.msgs10.imu_pb2 import IMU
            from gz.msgs10.fluid_pressure_pb2 import FluidPressure
            os.environ.update(GZ_PARTITION=out.name, GZ_IP='127.0.0.1')
            wire = Node()
            imu, pressures = [], []
            def stamp(m):
                return m.header.stamp.sec + m.header.stamp.nsec * 1e-9
            wire.subscribe(IMU, '/mongla_sim/board/imu', lambda m: imu.append((stamp(m), m.linear_acceleration.x,
                           m.linear_acceleration.y, m.linear_acceleration.z, m.angular_velocity.y, m.orientation.w,
                           m.angular_velocity.x, m.angular_velocity.z, m.orientation.x, m.orientation.y, m.orientation.z)))
            wire.subscribe(FluidPressure, '/mongla_sim/board/pressure', lambda m: pressures.append((stamp(m), m.pressure)))
            deadline = time.monotonic()+4
            while len(imu) < 30 or len(pressures) < 5:
                if time.monotonic() > deadline:
                    raise RuntimeError(f'missing board observations: IMU={len(imu)}, pressure={len(pressures)}')
                time.sleep(.04)
            assert all(abs(sample[3]-9.80665) < .15 for sample in imu[-20:]), imu[-1]
            assert abs(pressures[-1][1] - (101325 + 1000*9.80665*.82)) < 150, pressures[-1]
            prefix = subprocess.check_output(['ros2','pkg','prefix','mongla_sim_bringup'], text=True).strip()
            driver = [str(Path(prefix)/'lib/mongla_sim_bringup/station_drive'),
                      str(out/'connection.json')]
            bad = subprocess.run([*driver, 'not_a_station=1'], capture_output=True)
            assert bad.returncode != 0 and b'unknown station' in bad.stderr
            desc = ElementTree.parse(out/'installed.urdf')
            if args.allocation_report:
                return allocator_drive(out,desc,driver,process,args.allocation_report,args.allocation_mode,imu,pressures)
            def xyz(path):
                origin = desc.find(path)
                assert origin is not None
                return list(map(float, origin.attrib['xyz'].split()))
            cg_z = xyz("link[@name='pressure_body']/inertial/origin")[2]
            fore_x, aft_x = [xyz(f"joint[@name='tunnel_{end}_heave_mount']/origin")[0] for end in ('fore','aft')]
            arm_z = xyz("joint[@name='axial_mount']/origin")[2] - cg_z
            def vertical_sign(end):
                mount = desc.find(f"joint[@name='tunnel_{end}_heave_mount']/origin")
                assert mount is not None
                roll, pitch, _ = map(float, mount.attrib['rpy'].split())
                axis_z = math.cos(roll)*math.cos(pitch)
                assert abs(abs(axis_z)-1.) < 1e-8
                return math.copysign(1., axis_z)
            def surge(rpm):
                # Open-loop station test, NOT a firmware mixer. Opposed vertical loads
                # sum to zero and cancel the known axial pitching moment about the proxy CG.
                trim = rpm * math.sqrt(arm_z/(fore_x-aft_x))
                return [f'axial={rpm}'] + ([] if args.axial_only else
                    [f'tunnel_fore_heave={vertical_sign("fore")*trim}',
                     f'tunnel_aft_heave={-vertical_sign("aft")*trim}'])
            if args.shadow_firmware:
                shadow = subprocess.Popen(['python3','-B',str(root/'tools/firmware_probe/run.py'),
                                           str(args.shadow_firmware),'--live-shadow',str(out)],
                                          start_new_session=True)
            client = subprocess.Popen([*driver, *surge(180), '--seconds', '20'])
            time.sleep(5.0)
            # Abrupt sender death: no zero command and no finally block; plant must expire the lease.
            client.kill(); client.wait(); client = None
            expired_at = json.loads((out/'manual.json').read_text())['issued_s']
            time.sleep(2.)
            subprocess.run([*driver, *surge(-200), '--seconds', '6'], check=True)
            if shadow is not None and shadow.wait(timeout=10) != 0:
                raise RuntimeError('live firmware shadow failed')
            if process.wait(timeout=45) != 0:
                raise RuntimeError(logpath.read_text())
            with (out/'drive.csv').open() as stream:
                rows = [{k: float(v) for k,v in r.items()} for r in csv.DictReader(stream)]
            inspection_sheet(out,rows)
            for name, cols, data in [('imu', ['sim_s','ax_m_s2','ay_m_s2','az_m_s2','wy_rad_s','qw',
                                               'wx_rad_s','wz_rad_s','qx','qy','qz'], imu),
                                     ('pressure', ['sim_s','pressure_Pa'], pressures)]:
                with (out/f'{name}.csv').open('x') as dest:
                    w = csv.writer(dest); w.writerow(cols); w.writerows(data)
                assert all(b[0] > a[0] for a,b in zip(data, data[1:])), name
            if args.shadow_firmware:
                board, = out.glob('board-shadow.*/report.json')
                epoch = json.loads(board.read_text())['sensor_epoch_ms']
                # Independent Gazebo subscribers: same acquisition stamp AND pressure, including
                # samples while the hull is moving. The board has no access to drive.csv.
                reference = {round(t*1000):pa for t,pa in pressures}
                received = [(epoch+int(t),float(v)) for t,v in (l.split() for l in
                            (board.parent/'forward/pressure.tsv').read_text().splitlines())]
                paired = [(t,pa) for t,pa in received if t in reference]
                assert len(paired)>=90 and all(abs(pa-reference[t])<1e-5 for t,pa in paired)
                command_t = (epoch+2200)/1000
                pose = min(rows,key=lambda r:abs(r['sim_s']-command_t))
                assert abs(pose['sim_s']-command_t)<.05 and pose['vx_world_m_s']>.1
                print(f"Live board admission at pool t={command_t:.3f}s, actual vx={pose['vx_world_m_s']:.3f} m/s; {len(paired)} pressure pairs")
            assert len(imu) > 1200 and len(pressures) > 240, (len(imu), len(pressures))
            assert max(m[1] for m in imu) > .15 and min(m[1] for m in imu) < -.15
            assert max(abs(pa - (101325.-1000.*9.80665*min(rows, key=lambda r: abs(r['sim_s']-t))['z_m']))
                       for t,pa in pressures) < 2., 'pressure disagrees with port trajectory'
            assert len(rows) >= 390
            idle = rows[0]; fwd = [r for r in rows if r['axial_demand_rpm'] > 0]
            rev = [r for r in rows if r['axial_demand_rpm'] < 0]
            assert abs(idle['vx_world_m_s']) < .02 and abs(idle['vz_world_m_s']) < .02
            assert fwd[-1]['vx_world_m_s'] > .3 and fwd[-1]['axial_joint_rpm'] > 170, fwd[-1]
            assert rev[-1]['vx_world_m_s'] < -.3 and rev[-1]['axial_joint_rpm'] < -190, rev[-1]
            expired = [r for r in rows if .5 < r['monotonic_s'] - expired_at < 1.7]
            assert expired and all(r['axial_demand_rpm'] == 0 for r in expired)
            assert abs(expired[-1]['axial_joint_rpm']) < 10 and expired[-1]['vx_world_m_s'] < fwd[-1]['vx_world_m_s']
            assert max(abs(r['z_m'] + .82) for r in rows) < .20, 'unexpected vertical drift'
            active = {'axial'} if args.axial_only else {'axial', 'tunnel_fore_heave', 'tunnel_aft_heave'}
            assert all(abs(r[k]) < .01 for r in rows for k in r if k.endswith('_joint_rpm') and k[:-10] not in active)
            for station in active:
                for r in (fwd[-1], rev[-1]):
                    assert abs(r[station+'_joint_rpm']-r[station+'_demand_rpm']) < 1
            assert json.loads((out/'connection.json').read_text())['state'] == 'pool_drive_ended'
            print(f"PASS: forward {fwd[-1]['vx_world_m_s']:.3f}, reverse {rev[-1]['vx_world_m_s']:.3f} m/s; "
                  f"expired joint {expired[-1]['axial_joint_rpm']:.2f} RPM; z range "
                  f"{min(r['z_m'] for r in rows):.3f}..{max(r['z_m'] for r in rows):.3f} m")
        finally:
            if shadow is not None and shadow.poll() is None:
                os.killpg(shadow.pid, signal.SIGTERM); shadow.wait(timeout=6)
            if client is not None and client.poll() is None:
                client.kill(); client.wait()
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL); process.wait()


if __name__ == '__main__':
    main()
