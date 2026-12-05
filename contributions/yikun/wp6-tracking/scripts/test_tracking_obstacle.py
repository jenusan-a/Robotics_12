"""Insert and remove a temporary test obstacle in an already running tracking experiment."""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import time


def last_row(run):
    try:
        with (run/'trace.csv').open() as stream:rows=list(csv.DictReader(stream))
        return next(r for r in reversed(rows) if r.get('measured_speed') and r.get('x_m'))
    except (OSError,StopIteration):return None


def service(name,kind,request):
    result = subprocess.run(['gz','service','-s',name,'--reqtype',kind,'--reptype','gz.msgs.Boolean',
                             '--timeout','3000','--req',request],text=True,capture_output=True,check=True)
    if 'data: true' not in result.stdout:raise RuntimeError(result.stdout+result.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--at-sim-s',type=float,default=8.)
    parser.add_argument('--hold-s',type=float,default=5.)
    parser.add_argument('--latest',action='store_true')
    args = parser.parse_args()
    started = time.time()
    if args.latest:
        deadline = time.monotonic()+30.
        while time.monotonic() < deadline:
            candidates = [p for p in args.run.glob('*') if p.is_dir() and p.stat().st_mtime >= started-5
                          and (p/'trace.csv').exists() and not (p/'result.json').exists()]
            if candidates:
                args.run = max(candidates,key=lambda p:p.stat().st_mtime)
                break
            time.sleep(.1)
        else:raise RuntimeError('No fresh tracking run found')
    create,remove = '/world/parking_lot/create','/world/parking_lot/remove'
    deadline = time.monotonic()+30.
    while time.monotonic() < deadline:
        services = subprocess.check_output(['gz','service','-l'],text=True)
        if create in services and remove in services:break
        time.sleep(.2)
    else:raise RuntimeError('Expected Gazebo world services unavailable')
    deadline = time.monotonic()+90.
    while time.monotonic() < deadline:
        row = last_row(args.run)
        if row and float(row['time_s']) >= args.at_sim_s and float(row['measured_speed']) > .3:break
        time.sleep(.1)
    else:raise RuntimeError('Timed out waiting for forward motion')
    yaw = float(row['yaw_rad'])
    root = Path(__file__).resolve().parents[1]
    robot = json.loads((root/'config/limo.json').read_text())
    front = robot['footprint_center_offset_m'][0]+robot['footprint_size_m'][0]/2-robot['rear_axle_offset_m'][0]
    x = float(row['x_m'])+(front+.9)*math.cos(yaw)
    y = float(row['y_m'])+(front+.9)*math.sin(yaw)
    name = 'wp6_temporary_obstacle'
    xml = f'''<sdf version="1.9"><model name="{name}"><static>true</static><pose>{x} {y} .75 0 0 0</pose>
<link name="body"><collision name="collision"><geometry><box><size>.4 .4 1.5</size></box></geometry></collision>
<visual name="visual"><geometry><box><size>.4 .4 1.5</size></box></geometry></visual></link></model></sdf>'''
    service(create,'gz.msgs.EntityFactory','sdf: '+json.dumps(xml))
    inserted = float(row['time_s'])
    evidence = dict(inserted_sim_s=inserted,position_world=[x,y],hold_s=args.hold_s)
    print('Obstacle inserted',json.dumps(evidence),flush=True)
    try:
        while time.monotonic() < deadline:
            row = last_row(args.run)
            if row and float(row['time_s']) >= inserted+args.hold_s:break
            time.sleep(.1)
        else:raise RuntimeError('Simulation stopped before obstacle removal')
        evidence.update(before_removal_sim_s=float(row['time_s']),
                        before_removal_speed=float(row['measured_speed']))
    finally:
        service(remove,'gz.msgs.Entity',f'name: "{name}" type: MODEL')
        (args.run/'obstacle_intervention.json').write_text(json.dumps(evidence,indent=2))
        print('Obstacle removed',json.dumps(evidence),flush=True)


if __name__ == '__main__':main()
