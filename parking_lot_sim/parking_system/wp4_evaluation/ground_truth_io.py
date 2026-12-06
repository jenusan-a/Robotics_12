"""CSV schema and causal alignment for Gazebo poses recorded beside a run."""
import bisect
import csv
import json
import math
from pathlib import Path

FIELDS = ('stamp_s','received_sim_s','stamp_sec','stamp_nanosec','frame_id','child_frame_id',
          'x_m','y_m','z_m','qx','qy','qz','qw','world_rear_x','world_rear_y','world_heading')
POSE_FIELDS = ('world_rear_x','world_rear_y','world_heading')


def pose_record(sec, nanosec, received, frame, child, position, quaternion):
    values = (*position,*quaternion,received)
    if len(position) != 3 or len(quaternion) != 4 or not all(math.isfinite(x) for x in values):
        raise ValueError('Ground truth requires finite position, orientation and receipt time')
    if type(sec) is not int or type(nanosec) is not int or not 0 <= nanosec < 1_000_000_000:
        raise ValueError('Invalid ROS timestamp')
    norm = sum(x*x for x in quaternion)
    if abs(norm-1.) > 1e-3:raise ValueError('Expected a unit source quaternion')
    qx,qy,qz,qw = quaternion
    heading = math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
    return dict(zip(FIELDS,(sec+nanosec*1e-9,received,sec,nanosec,frame,child,
                            *position,*quaternion,position[0],position[1],heading)))


class GroundTruthWriter:
    def __init__(self, path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True,exist_ok=True)
        self.stream = self.path.open('x',newline='',encoding='utf-8')
        self.writer = csv.DictWriter(self.stream,fieldnames=FIELDS)
        self.writer.writeheader()
        self.stream.flush()
        self.count = 0

    def write(self, row):
        self.writer.writerow(row)
        self.stream.flush()
        self.count += 1

    def close(self):
        self.stream.close()


def read_ground_truth(path):
    metadata = Path(path).with_suffix('.metadata.json')
    if metadata.exists():
        info = json.loads(metadata.read_text(encoding='utf-8'))
        if not isinstance(info,dict):raise ValueError('Ground-truth metadata must be an object')
        if info.get('clock_reset_detected'):
            raise ValueError('Ground-truth recording crossed a simulation clock reset; start a new recording')
    with Path(path).open(newline='',encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        required = ('stamp_s','frame_id','child_frame_id',*POSE_FIELDS)
        if not set(required).issubset(reader.fieldnames or ()):
            raise ValueError('Ground-truth CSV has missing columns')
        rows = list(reader)
    previous = -math.inf
    for row in rows:
        stamp = float(row['stamp_s'])
        if not all(math.isfinite(float(row[k])) for k in ('stamp_s',*POSE_FIELDS)):
            raise ValueError('Ground-truth CSV contains a nonfinite pose or timestamp')
        if row['frame_id'] != 'world':raise ValueError('Evaluation requires world-frame ground truth')
        if row['child_frame_id'] != 'truth_rear_axle':raise ValueError('Evaluation requires rear-axle ground truth')
        if stamp <= previous:raise ValueError('Ground-truth timestamps must strictly increase')
        previous = stamp
    if not rows:raise ValueError('Ground-truth CSV contains no poses')
    return rows


def align_ground_truth(rows, truth, max_age_s=.5):
    """Use exact embedded source stamps or the latest causal pose, without interpolation."""
    if not math.isfinite(max_age_s) or max_age_s <= 0:raise ValueError('Invalid truth age limit')
    stamps = [float(row['stamp_s']) for row in truth]
    aligned = []
    matched = 0
    embedded = any(row.get('world_stamp_s') and all(row.get(k,'') for k in POSE_FIELDS) for row in rows)
    previous = -math.inf
    seen_embedded_pose = False
    for original in rows:
        row = dict(original)
        mission_time = float(row['sim_s'])
        if not math.isfinite(mission_time) or mission_time <= previous:
            raise ValueError('Mission timestamps must be finite and strictly increasing')
        previous = mission_time
        present = sum(bool(row.get(k,'')) for k in POSE_FIELDS)
        if 0 < present < len(POSE_FIELDS):raise ValueError('Incomplete embedded world pose')
        if embedded and not all(row.get(k,'') for k in POSE_FIELDS):
            if row.get('world_stamp_s') or seen_embedded_pose:
                raise ValueError('Missing embedded world pose inside an embedded-pose recording')
            aligned.append(row)
            continue
        if embedded:
            if not row.get('world_stamp_s'):raise ValueError('Missing embedded source timestamp')
            seen_embedded_pose = True
        reference = row.get('world_stamp_s','')
        if reference and not all(row.get(k,'') for k in POSE_FIELDS):
            reference = ''
        target = float(reference or mission_time)
        if not math.isfinite(target):raise ValueError('Nonfinite mission timestamp')
        i = bisect.bisect_right(stamps,target)-1
        if i < 0:
            if reference:raise ValueError(f'Missing exact embedded truth stamp {target}')
            aligned.append(row)
            continue
        if reference and stamps[i] != target:
            raise ValueError(f'Missing exact embedded truth stamp {target}')
        if target-stamps[i] > max_age_s:
            raise ValueError(f'Ground truth is stale at mission time {target}')
        row.update({k:truth[i][k] for k in POSE_FIELDS})
        row['world_stamp_s'] = truth[i]['stamp_s']
        aligned.append(row)
        matched += 1
    if not matched:raise ValueError('No overlapping mission and ground-truth samples')
    return aligned
