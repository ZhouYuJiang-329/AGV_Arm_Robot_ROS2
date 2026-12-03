"""Offline, sampled MoveL feasibility checks using the arm2 URDF chain."""

from dataclasses import dataclass
from itertools import chain
import math
import xml.etree.ElementTree as ET

import numpy as np
import PyKDL as kdl
from scipy.spatial.transform import Rotation, Slerp


BASE_LINK = 'arm2_cartesionbase_link'
TOOL_LINK = 'arm2_tool_link'
SCAN_LINK = 'arm2_toolscan_link'
JOINT_NAMES = tuple(f'arm2_joint{i}' for i in range(1, 7))


def vector(values, size, label):
    value = np.asarray(values, dtype=float)
    if value.shape != (size,) or not np.isfinite(value).all():
        raise ValueError(f'{label} 需要 {size} 个有限数值')
    return value


@dataclass(frozen=True)
class Pose:
    position: np.ndarray
    rotation: Rotation

    @classmethod
    def from_json(cls, data, position_key='position_m'):
        position = vector(data[position_key], 3, position_key)
        quaternion = vector(data['quaternion_xyzw'], 4, 'quaternion_xyzw')
        if np.linalg.norm(quaternion) < 1e-12:
            raise ValueError('四元数长度为零')
        return cls(position, Rotation.from_quat(quaternion))

    def compose(self, other):
        return Pose(self.position + self.rotation.apply(other.position),
                    self.rotation * other.rotation)

    def inverse(self):
        rotation = self.rotation.inv()
        return Pose(-rotation.apply(self.position), rotation)

    def as_json(self):
        return {'position_m': self.position.tolist(),
                'quaternion_xyzw': self.rotation.as_quat().tolist()}

    def kdl_frame(self):
        return kdl.Frame(kdl.Rotation.Quaternion(*self.rotation.as_quat()),
                         kdl.Vector(*self.position))


def joint_origin(joint):
    origin = joint.find('origin')
    xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
    rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
    return Pose(vector(xyz.split(), 3, 'URDF xyz'),
                Rotation.from_euler('xyz', vector(rpy.split(), 3, 'URDF rpy')))


def joint_array(values):
    result = kdl.JntArray(len(values))
    for index, value in enumerate(values):
        result[index] = value
    return result


class Arm2Kinematics:
    def __init__(self, urdf):
        joints = {joint.find('child').attrib['link']: joint for joint in ET.fromstring(urdf).findall('joint')}
        self.chain = kdl.Chain()
        names, lower, upper = [], [], []
        for joint in self.chain_joints(joints, BASE_LINK, TOOL_LINK):
            name, kind = joint.attrib['name'], joint.attrib['type']
            origin = joint_origin(joint)
            segment_joint = kdl.Joint(name, kdl.Joint.Fixed)
            if kind == 'revolute':
                axis = vector(joint.find('axis').attrib['xyz'].split(), 3, 'URDF axis')
                if np.linalg.norm(axis) == 0:
                    raise ValueError(f'URDF 关节 {name} 的转轴长度为零')
                segment_joint = kdl.Joint(
                    name, kdl.Vector(*origin.position), kdl.Vector(*origin.rotation.apply(axis)),
                    kdl.Joint.RotAxis
                )
                limit = joint.find('limit')
                names.append(name)
                lower.append(float(limit.attrib['lower']))
                upper.append(float(limit.attrib['upper']))
            elif kind != 'fixed':
                raise ValueError(f'不支持关节 {name} 类型 {kind}')
            self.chain.addSegment(kdl.Segment(
                joint.find('child').attrib['link'], segment_joint, origin.kdl_frame()
            ))
        if tuple(names) != JOINT_NAMES:
            raise ValueError(f'URDF 的 arm2 关节链不匹配: {names}')
        self.lower, self.upper = np.array(lower), np.array(upper)
        if not np.isfinite([self.lower, self.upper]).all() or np.any(self.lower >= self.upper):
            raise ValueError('URDF 的 arm2 关节限位无效')
        tool_to_scan = Pose(np.zeros(3), Rotation.identity())
        for joint in self.chain_joints(joints, TOOL_LINK, SCAN_LINK):
            if joint.attrib['type'] != 'fixed':
                raise ValueError('工具与扫描坐标系之间必须是固定关节')
            tool_to_scan = tool_to_scan.compose(joint_origin(joint))
        self.scan_to_tool = tool_to_scan.inverse()
        self.fk = kdl.ChainFkSolverPos_recursive(self.chain)
        self.velocity_ik = kdl.ChainIkSolverVel_pinv(self.chain)
        self.ik = kdl.ChainIkSolverPos_NR_JL(
            self.chain, joint_array(lower), joint_array(upper), self.fk, self.velocity_ik
        )
        self.jacobian = kdl.ChainJntToJacSolver(self.chain)

    @staticmethod
    def chain_joints(joints, base, tip):
        path = []
        while tip != base:
            joint = joints.get(tip)
            if joint is None:
                raise ValueError(f'URDF 找不到从 {base} 到 {tip} 的关节链')
            path.append(joint)
            tip = joint.find('parent').attrib['link']
        return reversed(path)

    def forward(self, joints):
        frame = kdl.Frame()
        if self.fk.JntToCart(joint_array(joints), frame) < 0:
            raise ValueError('arm2 正运动学失败')
        return Pose(np.array([frame.p[i] for i in range(3)]),
                    Rotation.from_quat(frame.M.GetQuaternion()))

    def solve(self, pose, seed):
        result = kdl.JntArray(len(JOINT_NAMES))
        status = self.ik.CartToJnt(joint_array(seed), pose.kdl_frame(), result)
        if status < 0:
            return None, status
        joints = np.array([result[i] for i in range(len(JOINT_NAMES))])
        if not np.isfinite(joints).all():
            return None, status
        return joints, status

    def singularity_ratio(self, joints):
        jacobian = kdl.Jacobian(len(JOINT_NAMES))
        if self.jacobian.JntToJac(joint_array(joints), jacobian) < 0:
            raise ValueError('arm2 雅可比计算失败')
        matrix = np.array([[jacobian[i, j] for j in range(len(JOINT_NAMES))] for i in range(6)])
        # Normalize linear rows with a 0.5 m characteristic length before SVD.
        matrix[:3] /= 0.5
        values = np.linalg.svd(matrix, compute_uv=False)
        return float(values[-1] / values[0]) if values[0] else 0.0


@dataclass(frozen=True)
class Limits:
    step_m: float = 0.005
    step_rad: float = math.radians(3)
    jump_rad: float = math.radians(15)
    margin_rad: float = math.radians(5)
    singularity_ratio: float = 0.002

    def __post_init__(self):
        if any(not math.isfinite(value) or value <= 0 for value in (
            self.step_m, self.step_rad, self.jump_rad, self.margin_rad, self.singularity_ratio
        )):
            raise ValueError('采样步长和检查阈值必须为正的有限数值')
        if self.singularity_ratio > 1.0:
            raise ValueError('奇异性比值须小于等于 1')


def segment_samples(start, target, limits):
    delta = target.position - start.position
    angle = (start.rotation.inv() * target.rotation).magnitude()
    steps = max(1, math.ceil(np.linalg.norm(delta) / limits.step_m),
                math.ceil(angle / limits.step_rad))
    slerp = Slerp([0, 1], Rotation.concatenate([start.rotation, target.rotation]))
    for index in range(1, steps + 1):
        fraction = index / steps
        yield fraction, Pose(start.position + fraction * delta, slerp(fraction))


def load_objects(data, model, camera_transform=None, object_id=None):
    frame = data['frame_id']
    if frame not in (BASE_LINK, 'camera_color_frame'):
        raise ValueError(f'路径坐标系不受支持: {frame}')
    if frame != BASE_LINK and camera_transform is None:
        raise ValueError('相机坐标路径需要采集时的 camera→arm2 基座 TF（--camera-transform）')
    objects = []
    for item in data['objects']:
        if object_id is not None and item['object_id'] != object_id:
            continue
        # SDK targets already specify the tool pose. Batch results specify the scanning tip.
        is_sdk = 'sdk_poses' in item
        if is_sdk and frame != BASE_LINK:
            raise ValueError('SDK 目标必须使用 arm2 基座坐标系')
        rows = item['sdk_poses'] if is_sdk else item['scan_poses']
        targets = []
        for row in rows:
            if is_sdk and isinstance(row, list):
                values = vector(row, 6, 'SDK 位姿 [x,y,z,rx,ry,rz]')
                pose = Pose(values[:3], Rotation.from_euler('xyz', values[3:]))
            else:
                pose = Pose.from_json(row)
            if frame != BASE_LINK:
                pose = camera_transform.compose(pose)
            targets.append(pose if is_sdk else pose.compose(model.scan_to_tool))
        objects.append((item['object_id'], targets, item.get('error')))
    if not objects:
        raise ValueError('输入中没有选中的物体')
    return objects


def check_objects(model, objects, start_joints, limits=Limits(), *, state_validator=None):
    start_joints = vector(start_joints, len(JOINT_NAMES), '起始关节角')
    if np.any(start_joints < model.lower) or np.any(start_joints > model.upper):
        raise ValueError('起始关节角超出 URDF 关节限位')
    initial = model.forward(start_joints)
    output = []
    for object_id, targets, input_error in objects:
        seed, start = start_joints.copy(), initial
        failed = False
        segments = []
        for index, target in enumerate(targets, 1):
            segment = {
                'from_point': index - 1 or 'start',
                'to_point': index,
                'start_pose': start.as_json(),
                'target_pose': target.as_json(),
                'status': 'unchecked' if failed else 'pass',
                'samples_checked': 0,
                'issues': [],
            }
            segments.append(segment)
            if failed:
                start = target
                continue

            issues = {}
            samples = segment_samples(start, target, limits)
            if index == 1 and state_validator is not None:
                samples = chain(((0., start),), samples)
            for fraction, pose in samples:
                segment['samples_checked'] += 1

                def issue(code, **details):
                    if code not in issues:
                        issues[code] = {'code': code, 'fraction': fraction,
                                        'position_m': pose.position.tolist(), **details}

                solution, solver_status = model.solve(pose, seed) if fraction else (seed, 0)
                if solution is None:
                    issue('ik_failed', solver_status=solver_status)
                    failed = True
                    break
                margin = np.minimum(solution - model.lower, model.upper - solution)
                closest = int(np.argmin(margin))
                if margin[closest] < -1e-8:
                    issue('joint_limit_exceeded', joint=JOINT_NAMES[closest])
                    failed = True
                    break
                jump = np.abs(solution - seed)
                largest = int(np.argmax(jump))
                if jump[largest] > limits.jump_rad:
                    issue('joint_jump', joint=JOINT_NAMES[largest], delta_rad=float(jump[largest]))
                    failed = True
                    break
                if margin[closest] <= limits.margin_rad:
                    issue('near_joint_limit', joint=JOINT_NAMES[closest],
                          margin_rad=float(margin[closest]))
                ratio = model.singularity_ratio(solution)
                if ratio <= limits.singularity_ratio:
                    issue('near_singularity', ratio=ratio)
                if state_validator is not None:
                    scene_error = state_validator(solution)
                    if scene_error is not None:
                        issue('scene_state_invalid', **scene_error)
                        failed = True
                        break
                seed = solution
            segment['issues'] = list(issues.values())
            segment['status'] = 'failed' if failed else 'warning' if issues else 'pass'
            start = target

        if failed:
            status = 'failed'
        elif not segments:
            status = 'no_path'
        else:
            status = 'warning' if any(s['issues'] for s in segments) else 'pass'
        output.append({'object_id': object_id, 'status': status, 'input_error': input_error,
                       'segments': segments})
    return output
