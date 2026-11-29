#!/usr/bin/env python3
"""Exercise Hengla in memory: wire regression or native task replay from an installed pool run.

No physical device, external FC endpoint or downstream motor. The board runs unmodified
MAVLink and control tasks on a cooperative clock with live or recorded pool observations.
"""
import argparse
from bisect import bisect_right
import csv
import hashlib
import json
import math
import os
import time
from pathlib import Path
import subprocess
import tempfile

from pymavlink.dialects.v20 import ardupilotmega as mavlink


PIN = 'f1d3ba92667b7fd25010bcbab155de4184b9f9ea'


def git(source, *args):
    return subprocess.check_output(['git', '-C', str(source), *args], text=True).strip()


def recorded_channels(pool):
    # Both channels use the SAME mapping from sensor acquisition time to virtual board time.
    channels = {}
    hashes = {}
    for name, fields in [('pressure',['pressure_Pa']), ('imu',['qw','qx','qy','qz','wx_rad_s','wy_rad_s','wz_rad_s',
                                                               'ax_m_s2','ay_m_s2','az_m_s2'])]:
        path = pool/f'{name}.csv'
        hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
        with path.open() as f:
            data = [(round(1000*float(row['sim_s'])), [float(row[k]) for k in fields]) for row in csv.DictReader(f)]
        if not data or not all(t>=0 and all(map(math.isfinite,v)) for t,v in data) or any(
                b[0]<=a[0] for a,b in zip(data,data[1:])):
            raise ValueError(f'invalid recorded {name} samples')
        if name=='imu' and any(abs(sum(x*x for x in v[:4])-1)>.001 for _,v in data):
            raise ValueError('invalid sensor attitude')
        channels[name] = data
    origin = min(ch[0][0] for ch in channels.values()) - 1
    if any(ch[-1][0]-origin < 5400 or ch[0][0]-origin > 200 for ch in channels.values()):
        raise ValueError('insufficient common sensor coverage')
    return channels, hashes, origin


def check_live(pool):
    health = json.loads((pool/'sensors.json').read_text())
    if not health['fresh'] or not 0 <= time.monotonic()-health['checked_monotonic_s'] < .75:
        raise ValueError('pool camera lease is not fresh; refusing a stale run')


def wire_sensor_check(directory, case, depths, attitudes):
    def samples(name, upper=None):
        seq = [(int(t),tuple(map(float,x))) for t,*x in (s.split() for s in
               (directory/f'{name}.tsv').read_text().splitlines()) if upper is None or int(t)<upper]
        return [t for t,_ in seq], [v for _,v in seq]
    def last(ch, t):
        idx = bisect_right(ch[0],t)-1
        if idx<0: raise RuntimeError(f'no sensor observation by {t} ms')
        return ch[1][idx]
    pressure = samples('pressure',300 if case=='stale_depth' else None)
    imu = samples('imu')
    if len(depths)<10 or len(attitudes)<10: raise RuntimeError('board telemetry stalled')
    residuals = [abs(alt+(last(pressure,t)[0]-101325.)/9806.65) for t,alt in depths]
    rates = [max(abs(v-e) for v,e in zip(x,(0.,0.,0.) if case=='no_imu' else
             tuple(s*y for s,y in zip((1,-1,-1),last(imu,t)[4:7])))) for t,x in attitudes]
    if max(residuals)>1e-4 or max(rates)>1e-5:
        raise RuntimeError(f'wire telemetry disagrees with archived input: depth {max(residuals)}, gyro {max(rates)}')
    return max(residuals), max(rates)


def exercise(here, firmware, local, pool, live):
    pool = pool.resolve(strict=True)
    if not pool.is_relative_to(local): raise ValueError('pool must be under this workspace .local')
    manifest = json.loads((pool/'connection.json').read_text())
    if (manifest['run'],manifest['gz_partition'],manifest['profile'],manifest['state']) != (
            pool.name,pool.name,'pool_drive','sensors_fresh' if live else 'pool_drive_ended'):
        raise ValueError('pool manifest is not in the required live/completed state')
    if live: check_live(pool)
    run = Path(tempfile.mkdtemp(prefix='board-shadow.' if live else 'hengla-pool.', dir=pool if live else local))
    print(f'Native tasks; pool {pool.name}; receipts: {run}', flush=True)
    build = local/'host-task-build'
    subprocess.run(['cmake','-S',str(here),'-B',str(build),'-G','Ninja',f'-DFIRMWARE={firmware}'],check=True)
    subprocess.run(['cmake','--build',str(build),'-j4'],check=True,timeout=180)
    channels, hashes, origin = ({},{},0) if live else recorded_channels(pool)
    results = {'firmware': PIN, 'pool': pool.name, 'mode':'live_shadow' if live else 'replay',
               'actuator_sink':'trace_only', 'sha256': hashes, 'sensor_epoch_ms': origin, 'cases': {}}
    A, I = mavlink.MAV_RESULT_ACCEPTED, mavlink.MAV_RESULT_IN_PROGRESS
    for case in (['forward'] if live else ['forward','reverse','disarmed','no_imu','stale_depth','preempt']):
        d = run/case; d.mkdir()
        for name,ch in channels.items():
            with (d/f'{name}.tsv').open('x') as f:
                for t,v in ch:
                    if t-origin<=5400: print(t-origin,*v,file=f)
        encoder = mavlink.MAVLink(None,srcSystem=255,srcComponent=191)
        def cmd(verb: int, p1: float, p2: float=0., p3: float=0.):
            return encoder.command_long_encode(1,1,verb,0,p1,p2,p3,0,3,0,0)
        events: list[tuple[int, mavlink.MAVLink_message]] = [
            (t,encoder.heartbeat_encode(6,8,0,0,4)) for t in range(100,5400,500)]
        if case!='disarmed': events.append((600,cmd(400,1)))
        events.append((2200,cmd(31000,int(case=='reverse'),.8,.30)))
        if case=='preempt': events.append((2500,cmd(31000,6)))  # STOP displaces the first request
        with (d/'rx.tsv').open('x') as f:
            for t,msg in sorted(events,key=lambda v:v[0]):
                print(t,msg.pack(encoder).hex(),file=f); encoder.seq=(encoder.seq+1)%256
        if live: check_live(pool)
        child_env = {k:v for k,v in os.environ.items() if not k.startswith(('GZ_', 'IGN_'))}
        child_env.update(GZ_PARTITION=pool.name, GZ_IP='127.0.0.1')
        subprocess.run([str(build/'host_tasks'),'live' if live else case],cwd=d,env=child_env,check=True,timeout=18)
        if live:
            results['sensor_epoch_ms'] = int((d/'clock.tsv').read_text().splitlines()[0].split()[1])
            results['sha256'] = {n:hashlib.sha256((d/f'{n}.tsv').read_bytes()).hexdigest() for n in ('imu','pressure')}
        decoder = mavlink.MAVLink(None)
        acks, depth_samples, attitudes = [], [], []
        for line in (d/'tx.tsv').read_text().splitlines():
            t,payload=line.split()
            for msg in decoder.parse_buffer(bytes.fromhex(payload)) or []:
                if isinstance(msg,mavlink.MAVLink_command_ack_message):
                    acks.append((int(t),msg.command,msg.result,msg.progress))
                if int(t)>=600 and isinstance(msg,mavlink.MAVLink_vfr_hud_message): depth_samples.append((int(t),msg.alt))
                if int(t)>=600 and isinstance(msg,mavlink.MAVLink_attitude_message):
                    if msg.time_boot_ms!=int(t): raise RuntimeError('firmware clock disagrees with telemetry tick')
                    attitudes.append((int(t),(msg.rollspeed,msg.pitchspeed,msg.yawspeed)))
        with (d/'control.csv').open() as f:
            rows=[{k:float(v) for k,v in row.items()} for row in csv.DictReader(f)]
        move=[a for a in acks if a[1]==31000]; terminal=[a[2] for a in move if a[2]!=I]
        # Vendored common.h: MAV_RESULT_CANCELLED=6; Humble's Python dialect lacks the name.
        expected={'forward':[A],'reverse':[A],'preempt':[6,A],
                  'no_imu':[mavlink.MAV_RESULT_TEMPORARILY_REJECTED],
                  'disarmed':[mavlink.MAV_RESULT_TEMPORARILY_REJECTED], 'stale_depth':[mavlink.MAV_RESULT_FAILED]}
        active=[r for r in rows if r['active']]
        if terminal!=expected[case] or not move: raise RuntimeError(f'{case}: unexpected ACKs {acks}')
        if case=='no_imu' and (not any(a[1:3]==(400,mavlink.MAV_RESULT_FAILED) for a in acks) or any(r['armed'] for r in rows)):
            raise RuntimeError('missing IMU did not prevent arming')
        if case in ('forward','reverse','preempt'):
            direction = -1 if case=='reverse' else 1
            sample = next(r for r in rows if r['ms']==2450)
            if not (move[0][2]==I and active and sample['active'] and all(
                    direction*sign*sample[f'slot{i}']>.20 for i,sign in enumerate((1,-1,1,1)))
                    and move[-1][3]==100 and rows[-1]['done_seq']>=1):
                raise RuntimeError(f'{case}: missing execution or terminal edge: {move}')
        elif active or any(r['done_seq'] for r in rows): raise RuntimeError(f'{case}: move unexpectedly executed')
        if case in ('disarmed','no_imu') and any(r[f'slot{i}'] for r in rows for i in range(8)):
            raise RuntimeError(f'{case}: output while disarmed')
        err_m,err_rad = wire_sensor_check(d,case,depth_samples,attitudes)
        progress = [a[3] for a in move if a[2]==I]
        results['cases'][case]={'move_acks_ms_result_progress':[(a[0],a[2],a[3]) for a in move],
                                'progress_regressed':any(b<a for a,b in zip(progress,progress[1:])),
                                'active_samples':len(active),'wire_depth_samples':len(depth_samples),
                                'wire_gyro_samples':len(attitudes),'max_depth_error_m':err_m,'max_rate_error_rad_s':err_rad}
        print(f'PASS {case}: {terminal}; active snapshots {len(active)}; depth/gyro packets {len(depth_samples)}/{len(attitudes)}')
    (run/'report.json').write_text(json.dumps(results, indent=2)+'\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('isolated_firmware', type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--pool-run', type=Path, help='replay Gazebo sensor capture through real board tasks')
    mode.add_argument('--live-shadow', type=Path, help='read live pool IMU and pressure for a bounded host move; outputs recorded only')
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    local = here.parents[1] / '.local'
    firmware = args.isolated_firmware.resolve()
    if not firmware.is_relative_to(local):
        parser.error('firmware must be an isolated checkout under this workspace .local')
    if Path(git(firmware, 'rev-parse', '--show-toplevel')).resolve() != firmware:
        parser.error('firmware argument must be the checkout root')
    if git(firmware, 'rev-parse', 'HEAD') != PIN or git(firmware, 'status', '--porcelain'):
        parser.error(f'expected a clean checkout at {PIN}')
    if args.pool_run or args.live_shadow:
        return exercise(here, firmware, local, args.pool_run or args.live_shadow, bool(args.live_shadow))
    run = Path(tempfile.mkdtemp(prefix='hengla-wire.', dir=local))
    print(f'Firmware {PIN}; artifacts: {run}', flush=True)
    binary = run / 'wire_probe'
    includes = [here / 'shim', firmware / 'include', firmware / 'src',
                firmware / 'shared', firmware / 'lib/mavlink']
    subprocess.run(['g++', '-std=c++17', '-O2', '-ffp-contract=off',
                    '-DMAVLINK_COMM_NUM_BUFFERS=2', *[f'-I{p}' for p in includes],
                    str(here / 'wire_probe.cpp'), str(firmware / 'src/comms/mavlink_bridge.cpp'),
                    str(firmware / 'src/drivers/thruster_link.cpp'), '-o', str(binary)],
                   check=True, cwd=run, timeout=60)
    encoder = mavlink.MAVLink(None, srcSystem=245, srcComponent=191)
    encoder.seq = 17
    # Command input, not a reply. No simulated ACK is forged for this lane.
    command = encoder.command_long_encode(1, 1, 31000, 0, 0, .75, .2, 0, 2.5, 0, 0)
    original = command.pack(encoder)
    infile, outfile = run / 'rx.dat', run / 'tx.dat'
    infile.write_bytes(original)
    subprocess.run([str(binary), str(infile), str(outfile)], check=True, cwd=run, timeout=10)
    recovered = outfile.read_bytes()
    decoded = encoder.decode(bytearray(recovered))
    if recovered != original or decoded.to_dict() != encoder.decode(bytearray(original)).to_dict():
        raise RuntimeError('independent pymavlink decode of firmware TX did not match input')
    print('PASS: independent pymavlink decode of the returned bytes')


if __name__ == '__main__':
    main()
