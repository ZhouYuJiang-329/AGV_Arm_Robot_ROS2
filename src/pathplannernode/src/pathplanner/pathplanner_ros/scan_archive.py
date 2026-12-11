"""Persist the frozen acquisition and each checked or executed route."""
from datetime import datetime, timezone
import json
from pathlib import Path
from tempfile import mkdtemp

import cv2
import numpy as np


def write_json(path, data):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2,
                                    allow_nan=False) + '\n', encoding='utf-8')
    temporary.replace(path)


def write_image(path, image):
    if not cv2.imwrite(str(path), image):
        raise OSError(f'无法写入 {path}')


def pose_data(pose):
    p, q = pose.position, pose.orientation
    return {'position_m': [p.x, p.y, p.z], 'quaternion_xyzw': [q.x, q.y, q.z, q.w]}


class ScanArchive:
    def __init__(self, directory, frame, transform):
        root = Path(directory).expanduser()
        root.mkdir(parents=True, exist_ok=True)
        self.directory = Path(mkdtemp(prefix='scan-' + datetime.now().strftime('%Y%m%d-%H%M%S-'),
                                       dir=root))
        rgb, depth, stamp = frame
        write_image(self.directory / 'rgb.png', rgb)
        np.save(self.directory / 'depth_mm.npy', np.asarray(depth, dtype=np.float32), allow_pickle=False)
        self.record = {
            'created_at': datetime.now(timezone.utc).isoformat(),
            'image_stamp': [stamp.sec, stamp.nanosec],
            'state': 'frozen', 'completed_objects': [], 'plans': [], 'attempts': [],
        }
        if transform is not None:
            p, q = transform.transform.translation, transform.transform.rotation
            self.record['camera_to_base'] = {
                'parent': transform.header.frame_id, 'child': transform.child_frame_id,
                'translation_m': [p.x, p.y, p.z], 'quaternion_xyzw': [q.x, q.y, q.z, q.w],
            }
        self.save()

    def save(self):
        write_json(self.directory / 'scan.json', self.record)

    def plan(self, prompts, results, preview, frame_id, *, settings=None):
        plan_name = f"plan-{len(self.record['plans'])+1:03d}"
        path = self.directory / plan_name
        path.mkdir()
        write_image(path / 'preview.jpg', preview)
        objects = []
        seeds = []
        for (points, labels), (selected, poses, error) in zip(prompts, results):
            seeds.append(next(point for point, label in zip(points, labels) if label == 1))
            item = {'id': selected.object_id, 'error': error, 'poses': [pose_data(pose) for pose in poses],
                    'prompts': {'points_px': points, 'labels': labels}}
            if hasattr(selected, 'mask'):
                mask_name = f'mask-{selected.object_id:02d}.png'
                write_image(path / mask_name, (selected.mask > .5).astype(np.uint8) * 255)
                item['mask'] = mask_name
            objects.append(item)
        plan = {'frame_id': frame_id, 'points_px': seeds, 'objects': objects}
        if settings is not None:
            plan['settings'] = settings
        write_json(path / 'objects.json', plan)
        self.record['plans'].append({'path': plan_name, 'objects': len(objects)})
        self.record.update(state='planned', preview=f'{plan_name}/preview.jpg')
        self.save()

    def checked_route(self, report, message):
        name = f"check-{self.record.get('check_count', 0) + 1:03d}.json"
        write_json(self.directory / name, dict(report, poses=[pose_data(pose) for pose in message.poses]))
        self.record.update(check_count=self.record.get('check_count', 0) + 1, latest_check=name)
        self.save()

    def attempt(self, route_id, order):
        self.record['attempts'].append(
            {'route_id': route_id, 'objects': order, 'state': 'submitted', 'done_points': 0,
             'started_at': datetime.now(timezone.utc).isoformat(),
             'route_check': self.record.get('latest_check')})
        self.record['state'] = 'submitted'
        self.save()

    def progress(self, state, message, completed, done):
        self.record.update(state=state, completed_objects=completed, message=message)
        if self.record['attempts']:
            self.record['attempts'][-1].update(state=state, message=message, done_points=done)
        self.save()
