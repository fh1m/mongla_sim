#!/usr/bin/env python3
"""Check production ROS manager attach, optionally driving a private virtual pool."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import csv
import fcntl
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time


def load_board_adapter(root):
    path = root / 'src/mongla_sim_bringup/scripts/virtual_board.py'
    spec = importlib.util.spec_from_file_location('virtual_board', path)
    if spec is None or spec.loader is None:
        raise RuntimeError('cannot load the simulator board adapter')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('pool',type=Path)
    p.add_argument('--native-report', type=Path, help='opt in to virtual-only actuation using a checked allocator')
    p.add_argument('--out-and-back', action='store_true', help='run the shipped control mission instead of bounded verbs')
    a=p.parse_args()
    if a.out_and_back and not a.native_report:
        p.error('--out-and-back requires --native-report')
    root=Path(__file__).resolve().parents[2]; local=root/'.local'; pool=a.pool.resolve(strict=True)
    m=json.loads((pool/'connection.json').read_text()); health=json.loads((pool/'sensors.json').read_text())
    if not (pool.parent==local and m['profile']=='pool_drive' and m['state']=='sensors_fresh' and
            m['gz_partition']==pool.name==m['run'] and health['fresh'] and 0<=time.monotonic()-health['checked_monotonic_s']<.75):
        raise ValueError('fresh isolated pool required')
    from ament_index_python.packages import get_package_prefix
    prefix=Path(get_package_prefix('mongla_manager')).resolve(strict=True)
    if not prefix.is_relative_to(local): raise ValueError('manager must be installed under this workspace .local')
    out=Path(tempfile.mkdtemp(prefix='manager-attach.',dir=pool)); print(out,flush=True)
    os.environ.update(ROS_DOMAIN_ID=str(m['domain']),ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION=m['rmw'],
                      GZ_IP='127.0.0.1',GZ_PARTITION=pool.name,ROS_LOG_DIR=str(out/'ros-log'),SKIP_DEFAULT_XML='1',
                      MONGLA_RUN_DIR=str(out),MONGLA_BRINGUP='none')
    for key in ('ROS_DISCOVERY_SERVER','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'): os.environ.pop(key,None)
    import rclpy
    from mongla_interfaces.msg import MonglaState
    rclpy.init(); node=rclpy.create_node('attach_observer'); states=[]
    def observe_state(s: MonglaState):
        states.append((time.monotonic(),s.armed,s.depth_m))
    node.create_subscription(MonglaState,'/mongla/state',observe_state,10)
    manager=board=allocator=mission=None
    names=[]
    exe=None
    pump=None
    threads=ThreadPoolExecutor(max_workers=1) if a.native_report else None
    stack=ExitStack()
    try:
        adapter=load_board_adapter(root)
        if a.native_report:
            exe,names=adapter.checked_allocator(a.native_report,pool,m)
            lock=stack.enter_context((pool/'manual.lock').open('a'))
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            adapter.lease(pool,out,{})
        with socket.socket(socket.AF_INET,socket.SOCK_STREAM) as server, (out/'manager.log').open('x') as log:
            server.bind(('127.0.0.1',0)); server.listen(1); server.settimeout(10)
            endpoint=f'tcp:127.0.0.1:{server.getsockname()[1]}'
            manager=subprocess.Popen([prefix/'lib/mongla_manager/auv_manager_node','--ros-args','-p','mav_device:='+endpoint],
                                     stdout=log,stderr=subprocess.STDOUT,cwd=out,start_new_session=True)
            client,_=server.accept()
            with client:
                if threads and exe is not None:
                    (out/'virtual-interlock.txt').write_text('clear\n')
                    allocator=subprocess.Popen(['stdbuf','-oL',exe],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
                    board=subprocess.Popen([local/'host-task-build/host_tasks','virtual_board'],stdin=client.fileno(),
                                           stdout=subprocess.PIPE,cwd=out,text=True,env={**os.environ,'MONGLA_AXIS_PIPE':'1'})
                    pump=threads.submit(adapter.drive,board,allocator,names,pool,out)
                else:
                    board=subprocess.Popen([local/'host-task-build/host_tasks','manager'],stdin=client.fileno(),cwd=out)
            deadline=time.monotonic()+8
            while board.poll() is None and manager.poll() is None and time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.1)
                if sum(math.isfinite(d) and d<-.01 for _,_,d in states)>=80: break
            assert board.poll() is None and manager.poll() is None, 'board or manager failed; inspect receipts'
            # Exercise the same movement interface a mission uses. This lane is disarmed:
            # transport-level goal acceptance alone must never count as successful motion.
            from rclpy.action import ActionClient
            from mongla_interfaces.action import Move
            action=ActionClient(node,Move,'/mongla/move'); assert action.wait_for_server(timeout_sec=1.)
            goal=Move.Goal(cmd='move_forward',duration=.5,gain=20.,set_fields=['duration','gain'])
            sent=action.send_goal_async(goal); rclpy.spin_until_future_complete(node,sent,timeout_sec=2.)
            handle=sent.result() if sent.done() else None
            if handle is None:
                raise RuntimeError('no response to disarmed goal')
            refusal='goal rejected'
            if handle.accepted:
                future=handle.get_result_async(); rclpy.spin_until_future_complete(node,future,timeout_sec=3.)
                reply=future.result() if future.done() else None
                if reply is None or reply.result.success or 'disarmed' not in reply.result.message.lower():
                    raise RuntimeError('disarmed movement did not return the expected refusal')
                refusal=reply.result.message
            if pump:
                def command(verb, **fields):
                    if pump.done():
                        pump.result()
                        raise RuntimeError('virtual drive ended')
                    goal=Move.Goal(cmd=verb,set_fields=list(fields),**fields)
                    sent=action.send_goal_async(goal)
                    rclpy.spin_until_future_complete(node,sent,timeout_sec=3.)
                    goal_handle=sent.result() if sent.done() else None
                    if goal_handle is None or not goal_handle.accepted:
                        raise RuntimeError(f'{verb}: no accepted goal')
                    future=goal_handle.get_result_async()
                    rclpy.spin_until_future_complete(node,future,timeout_sec=10.)
                    response=future.result() if future.done() else None
                    if response is None or not response.result.success:
                        raise RuntimeError(f'{verb}: {response.result.message if response is not None else "timeout"}')
                start=time.monotonic()
                if a.out_and_back:
                    planner=Path(get_package_prefix('mongla_planner')).resolve(strict=True)
                    if not planner.is_relative_to(local):
                        raise ValueError('planner must be installed under this workspace .local')
                    with (out/'mission.log').open('x') as mission_log:
                        mission=subprocess.Popen([planner/'lib/mongla_planner/mission','out_and_back'],
                                                 stdout=mission_log,stderr=subprocess.STDOUT,cwd=out,start_new_session=True)
                        deadline=time.monotonic()+160
                        while mission.poll() is None and time.monotonic()<deadline:
                            rclpy.spin_once(node,timeout_sec=.1)
                            if pump.done() or board.poll() is not None or manager.poll() is not None:
                                raise RuntimeError('a supervised process stopped during the mission')
                        if mission.poll()!=0:
                            raise RuntimeError(f'mission failed or expired ({mission.poll()}), see {out / "mission.log"}')
                else:
                    command('arm')
                    command('move_forward',duration=1.,gain=35.)
                    command('stop')
                    reverse_start=time.monotonic()
                    command('move_back',duration=1.5,gain=40.)
                    command('stop')
                    command('disarm')
                for _ in range(8): rclpy.spin_once(node,timeout_sec=.1)
            # Manager sends stop/disarm during shutdown; keep the board alive for its replies.
            os.killpg(manager.pid,signal.SIGINT)
            mgr_rc=manager.wait(timeout=10); board_rc=board.wait(timeout=10)
            assert mgr_rc==0 and board_rc==4, f'unconfirmed detach: manager={mgr_rc}, board={board_rc}'
            from pymavlink.dialects.v20 import ardupilotmega as mav
            def decode(file):
                parser=mav.MAVLink(None)
                for line in (out/file).read_text().splitlines():
                    t,b=line.split()
                    for msg in parser.parse_buffer(bytes.fromhex(b)) or []: yield int(t),msg
            requests=[t for t,msg in decode('client-rx.tsv') if msg.get_type()=='COMMAND_LONG' and msg.command==400 and msg.param1==0]
            acks=[t for t,msg in decode('tx.tsv') if msg.get_type()=='COMMAND_ACK' and msg.command==400 and msg.result==0]
            end,transport,armed=(out/'disconnect.tsv').read_text().split()
            assert requests and acks and requests[-1]<=acks[-1]<=int(end) and armed=='0', 'no confirmed disarmed detach'
            with (out/'control.csv').open() as f: control=list(csv.DictReader(f))
            if pump:
                pump.result(timeout=3)
                with (pool/'drive.csv').open() as f:
                    rows=[r for r in csv.DictReader(f) if float(r['monotonic_s'])>=start]
                if a.out_and_back:
                    # Truth stays evaluator-only. Require powered translation in both
                    # headings, a real descent, and a surface leg before disarm.
                    forward=[r for r in rows if abs(float(r['yaw_rad']))<.35]
                    reverse=[r for r in rows if abs(float(r['yaw_rad']))>2.75]
                    min_z=min(float(r['z_m']) for r in rows)
                    yaw=[float(r['yaw_rad']) for r in rows]
                    first_turn=next((y for y in yaw if abs(y)>.25),0.)
                    if not (first_turn<0 and min_z<-.65 and float(rows[-1]['z_m'])>-.25
                            and any(r['mode']=='9' and r['armed']=='1' for r in control)
                            and max((float(r['axial_joint_rpm']) for r in reverse),default=0.)>50):
                        raise RuntimeError('mission did not demonstrate depth, half-turn propulsion and surfacing')
                else:
                    forward=[r for r in rows if float(r['monotonic_s'])<reverse_start]
                    reverse=[r for r in rows if float(r['monotonic_s'])>=reverse_start]
                peak=max(float(r['vx_world_m_s']) for r in forward)
                rpm=max(float(r['axial_joint_rpm']) for r in forward)
                reverse_speed=min(float(r['vx_world_m_s']) for r in reverse)
                reverse_rpm=min(float(r['axial_joint_rpm']) for r in reverse)
                if not (any(s[1] for s in states) and any(int(r['active']) for r in control)
                        and any(float(r['axial_demand_rpm'])>25 for r in rows)
                        and peak>.025 and rpm>50 and reverse_speed<-.025
                        and (a.out_and_back or reverse_rpm<-50)
                        and float(rows[-1]['axial_demand_rpm'])==0):
                    raise RuntimeError('accepted commands did not produce verified motion and released demand')
            else:
                assert control and all(not int(r['armed']) and all(float(r[f'slot{i}'])==0 for i in range(8)) for r in control)
            with (out/'pressure.tsv').open() as f: depths=[-(float(line.split()[1])-101325.)/9806.65 for line in f]
            finite=[d for _,armed,d in states if math.isfinite(d) and not armed and abs(d)>.01]; assert len(finite)>=5
            assert max(min(abs(d-v) for v in depths) for d in finite)<.015
            result={'disconnect':transport,'disarm_request_ack_end_ms':[requests[-1],acks[-1],int(end)],'endpoint':endpoint,'manager_prefix':str(prefix),'finite_disarmed_depth_samples':len(finite),
                    'min_depth_m':min(finite),'max_depth_m':max(finite),'control_samples':len(control),
                    'disarmed_refusal':refusal,'output':'trace_only'}
            if pump:
                result.update(output='virtual_plant', peak_world_vx_m_s=peak, peak_axial_rpm=rpm,
                              reverse_world_vx_m_s=reverse_speed, reverse_axial_rpm=reverse_rpm)
            (out/'result.json').write_text(json.dumps(result,indent=2)); print('PASS',result)
    finally:
        # Inhibit propulsion independently, but keep the board alive for manager cleanup.
        if pump:
            stage=out/'interlock.tmp'
            stage.write_text('tripped\n')
            stage.replace(out/'virtual-interlock.txt')
        if mission and mission.poll() is None:
            os.killpg(mission.pid,signal.SIGKILL)
            mission.wait(timeout=3)
        if manager and manager.poll() is None:
            os.killpg(manager.pid,signal.SIGINT)
            try: manager.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(manager.pid,signal.SIGKILL)
                manager.wait(timeout=3)
        if board and board.poll() is None: board.kill(); board.wait(timeout=3)
        if allocator and allocator.poll() is None: allocator.kill(); allocator.wait(timeout=3)
        if threads: threads.shutdown(wait=True)
        stack.close()
        node.destroy_node(); rclpy.shutdown()

if __name__=='__main__': main()
