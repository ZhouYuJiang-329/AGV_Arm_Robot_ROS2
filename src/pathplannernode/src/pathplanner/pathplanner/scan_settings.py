"""Values shared by the operator settings dialog and the batch planner."""

from dataclasses import dataclass, replace
from math import isfinite


@dataclass(frozen=True)
class ScanSettings:
    scan_mode: str = 'Short'
    spacing: int = 8
    interpolation_points: int = 5
    alternate_interpolation_points: int = 30
    shrink_factor: int = -1
    mask_safety_margin_mm: float = 10.0
    mask_min_area_ratio: float = 0.0005
    mask_max_area_ratio: float = 0.95
    mask_min_depth_valid_ratio: float = 0.5
    sam_confidence: float = 0.25
    sam_device: str = 'auto'
    transfer_lift_mm: float = 60.0
    transfer_clearance_mm: float = 40.0

    def __post_init__(self):
        if self.scan_mode not in ('Long', 'Short'):
            raise ValueError('扫描方向须为 Long 或 Short')
        for value, minimum in ((self.spacing, 1), (self.interpolation_points, 1),
                               (self.alternate_interpolation_points, 1), (self.shrink_factor, -1)):
            if type(value) is not int or value < minimum:
                raise ValueError('扫描线间距、插值点数或腐蚀半径无效')
        for value in (self.mask_min_area_ratio, self.mask_max_area_ratio,
                      self.mask_min_depth_valid_ratio, self.sam_confidence):
            if type(value) not in (int, float) or not 0 <= value <= 1:
                raise ValueError('面积、深度和置信度须在 0% 至 100% 之间')
        if self.mask_min_area_ratio > self.mask_max_area_ratio:
            raise ValueError('掩码面积下限不能大于上限')
        if (type(self.mask_safety_margin_mm) not in (int, float)
                or not isfinite(self.mask_safety_margin_mm) or self.mask_safety_margin_mm < 0):
            raise ValueError('边缘收缩量须为非负有限数')
        for value in (self.transfer_lift_mm, self.transfer_clearance_mm):
            if type(value) not in (int, float) or not isfinite(value) or value <= 0:
                raise ValueError('转场退离距离和巡航间隙须为正的有限数')
        if not isinstance(self.sam_device, str) or not self.sam_device.strip():
            raise ValueError('请输入 SAM2 推理设备')

    def override(self, values):
        if not isinstance(values, dict):
            raise ValueError('规划设置须为键值映射')
        return replace(self, **values)

    def mask_key(self):
        return (self.shrink_factor, self.mask_safety_margin_mm, self.mask_min_area_ratio,
                self.mask_max_area_ratio, self.mask_min_depth_valid_ratio, self.sam_confidence,
                self.sam_device)

    def transfer_options(self):
        return dict(up=[0., 0., 1.], lift_m=self.transfer_lift_mm / 1000,
                    clearance_m=self.transfer_clearance_mm / 1000)
