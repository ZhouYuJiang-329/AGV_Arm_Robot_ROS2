"""SAM2 image prompts and candidate selection for the RGB-D planner."""

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from .utils import postprocess_segmentation_mask


def validate_prompts(image_shape, points=None, labels=None, bbox=None):
    """Normalize prompts for one object and check their pixel coordinates."""
    height, width = image_shape[:2]
    points = np.asarray([] if points is None else points, dtype=float)
    if points.shape == (0,):
        points = points.reshape(0, 2)
    if points.ndim != 2 or points.shape[1] != 2:
        raise ValueError('points 必须是 [[x, y], ...]')
    labels = np.ones(len(points), dtype=int) if labels is None else np.asarray(labels, dtype=float)
    if labels.shape != (len(points),):
        raise ValueError('labels 数量须与点数相同')
    if not np.isin(labels, [0, 1]).all():
        raise ValueError('labels 只能是 0（负点）或 1（正点）')
    if not np.isfinite(points).all() or np.any(points < 0) or np.any(points >= [width, height]):
        raise ValueError('提示点超出图像范围')
    if bbox is not None:
        box = np.asarray(bbox, dtype=float)
        if box.shape != (4,):
            raise ValueError('bbox 必须是 [x1, y1, x2, y2]')
        x1, y1, x2, y2 = box
        if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
            raise ValueError('bbox 超出图像范围或面积为零')
        bbox = box.tolist()
    elif not np.any(labels == 1):
        raise ValueError('至少需要一个正提示点或目标框')
    return points.tolist(), labels.astype(int).tolist(), bbox


def resolve_checkpoint(model_path):
    if model_path:
        path = Path(model_path).expanduser()
        if path.is_file():
            return path
        raise FileNotFoundError(f'SAM2 权重不存在: {path}')

    package_dir = Path(__file__).resolve().parent
    directories = [package_dir / 'sam2model', package_dir.parent / 'sam2model']
    for name in ('sam2.1_b.pt', 'sam2.1_l.pt'):
        for directory in directories:
            path = directory / name
            if path.is_file():
                return path
    raise FileNotFoundError('找不到 SAM2 权重，请设置 model_path 或安装 sam2model/sam2.1_b.pt')


class SamSegmenter:
    def __init__(self, model_path=None, device='auto', confidence=0.25):
        self.model_path = model_path
        self.device = device
        self.confidence = confidence
        self.predictor = None
        self.encoded_image = None

    def _create_predictor(self):
        import torch
        from ultralytics.models.sam import SAM2Predictor

        path = resolve_checkpoint(self.model_path)
        device = self.device
        if device == 'auto':
            device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
        print(f'加载 SAM2 权重: {path}，设备: {device}')
        return SAM2Predictor(overrides={
            'model': str(path), 'device': device, 'task': 'segment',
            'mode': 'predict', 'imgsz': 1024, 'conf': self.confidence,
            'retina_masks': True, 'verbose': False, 'save': False,
        })

    def segment(self, image, points, labels, bbox, **mask_options):
        points, labels, bbox = validate_prompts(image.shape, points, labels, bbox)
        if self.predictor is None:
            self.predictor = self._create_predictor()
        if self.encoded_image is not image:
            import torch

            self.encoded_image = None
            self.predictor.reset_image()
            with torch.inference_mode():
                self.predictor.set_image(image)
            self.encoded_image = image

        prompts = {}
        if points:
            prompts.update(points=[points], labels=[labels])
        if bbox is not None:
            prompts['bboxes'] = bbox
        results = self.predictor(image, multimask_output=True, **prompts)
        if not results or results[0].masks is None:
            raise ValueError('SAM2 未返回有效掩码')

        result = results[0]
        masks = result.masks.data.detach().cpu().numpy()
        scores = getattr(getattr(result, 'boxes', None), 'conf', None)
        order = range(len(masks))
        if scores is not None and len(scores) == len(masks):
            order = np.argsort(-scores.detach().cpu().numpy(), kind='stable')
        positive = [point for point, label in zip(points, labels) if label == 1]
        negative = [point for point, label in zip(points, labels) if label == 0]
        failures = []
        for index in order:
            try:
                return postprocess_segmentation_mask(
                    masks[index], image.shape, positive_points=positive,
                    negative_points=negative, **mask_options
                )
            except ValueError as exc:
                failures.append(str(exc))
        raise ValueError('SAM2 候选均未通过质检: ' + ('；'.join(failures) or '没有候选'))


@dataclass
class SelectedObject:
    object_id: int
    points: list
    labels: list
    bbox: tuple | None
    mask: np.ndarray
    quality: dict


def object_color(object_id):
    """Return a BGR color shared by the selector and RViz."""
    colors = [(255, 180, 0), (0, 180, 255), (180, 75, 255), (60, 235, 100),
              (255, 115, 170), (180, 210, 245), (0, 210, 210), (255, 100, 50)]
    return colors[(object_id - 1) % len(colors)]


def select_interactive_mask(frame, segment, keep_running, *, latest_frame=None,
                            batch=False, on_freeze=None, initial_status=''):
    """Preview live RGB-D; keep the displayed pair fixed while editing prompts."""
    window = 'SAM2 - Select multiple objects' if batch else 'SAM2 - Select scan region'
    points, labels, history = [], [], []
    bbox = drag_start = preview_box = mask = None
    dirty = False
    objects = {}
    active_id = editing_id = None
    next_id = 1
    quality = None
    status_message = initial_status

    def clear_draft():
        nonlocal bbox, drag_start, preview_box, editing_id, mask, quality, dirty
        points.clear()
        labels.clear()
        history.clear()
        bbox = drag_start = preview_box = editing_id = mask = quality = None
        dirty = True

    def rectangle(start, end):
        return (min(start[0], end[0]), min(start[1], end[1]),
                max(start[0], end[0]), max(start[1], end[1]))

    def draw():
        canvas = frame[0].copy()
        coverage = np.zeros(canvas.shape[:2], dtype=np.uint16)
        for object_id, saved in objects.items():
            selected = saved.mask > 0.5
            coverage += selected
            tint = np.full_like(canvas, object_color(object_id))
            canvas[selected] = cv2.addWeighted(canvas, 0.55, tint, 0.45, 0)[selected]
            yy, xx = np.where(selected)
            label = f'#{object_id}' + (' *' if object_id == active_id else '')
            anchor = (int(np.median(xx)), int(np.median(yy)))
            cv2.putText(canvas, label, anchor, cv2.FONT_HERSHEY_SIMPLEX,
                        0.65, object_color(object_id), 2, cv2.LINE_AA)
        if mask is not None:
            selected = mask > 0.5
            tint = np.full_like(canvas, (0, 255, 0))
            canvas[selected] = cv2.addWeighted(canvas, 0.65, tint, 0.35, 0)[selected]
            for object_id, saved in objects.items():
                if object_id != editing_id:
                    canvas[selected & (saved.mask > 0.5)] = (255, 0, 255)
        canvas[coverage > 1] = (255, 0, 255)
        box = preview_box if preview_box is not None else bbox
        if box is not None:
            cv2.rectangle(canvas, box[:2], box[2:], (0, 255, 255), 2)
        for point, label in zip(points, labels):
            if label:
                cv2.circle(canvas, point, 5, (0, 255, 0), -1)
            else:
                cv2.drawMarker(canvas, point, (0, 0, 255), cv2.MARKER_TILTED_CROSS, 12, 2)
        cv2.putText(canvas, 'Left:+  Right:-  Drag:box  U:undo  R:reset  Enter:plan  Q:exit',
                    (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 1, cv2.LINE_AA)
        if latest_frame is not None:
            status = 'FROZEN' if objects or history or editing_id or drag_start is not None else 'LIVE'
            if batch:
                status += f' | {len(objects)} saved | A:save  Tab:select  E:edit  D:delete  C:clear draft'
            cv2.putText(canvas, status, (8, 46), cv2.FONT_HERSHEY_SIMPLEX,
                        0.52, (0, 255, 255), 1, cv2.LINE_AA)
        if status_message:
            cv2.putText(canvas, status_message, (8, 68), cv2.FONT_HERSHEY_SIMPLEX,
                        0.50, (0, 200, 255), 1, cv2.LINE_AA)
        cv2.imshow(window, canvas)

    def on_mouse(event, x, y, _flags, _param):
        nonlocal bbox, drag_start, preview_box, dirty
        if (event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_RBUTTONDOWN)
                and not objects and not history and on_freeze is not None):
            on_freeze(frame)
        if event == cv2.EVENT_LBUTTONDOWN:
            drag_start = (x, y)
        elif event == cv2.EVENT_MOUSEMOVE and drag_start is not None:
            preview_box = rectangle(drag_start, (x, y))
            draw()
        elif event == cv2.EVENT_LBUTTONUP and drag_start is not None:
            x1, y1, x2, y2 = rectangle(drag_start, (x, y))
            drag_start = preview_box = None
            if x2 - x1 >= 6 and y2 - y1 >= 6:
                history.append(('box', bbox))
                bbox = (x1, y1, x2, y2)
            else:
                history.append(('point', None))
                points.append((x, y))
                labels.append(1)
            dirty = True
        elif event == cv2.EVENT_RBUTTONDOWN:
            history.append(('point', None))
            points.append((x, y))
            labels.append(0)
            dirty = True

    cv2.namedWindow(window)
    try:
        draw()
        cv2.setMouseCallback(window, on_mouse)
        while keep_running():
            key = cv2.waitKey(30) & 0xff
            if not keep_running():
                break
            try:
                visible = cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE)
            except cv2.error:
                break
            if key in (27, ord('q'), ord('Q')) or visible < 1:
                break
            if key in (ord('u'), ord('U')) and history:
                action, previous = history.pop()
                if action == 'box':
                    bbox = previous
                else:
                    points.pop()
                    labels.pop()
                dirty = True
            elif key in (ord('r'), ord('R')):
                objects.clear()
                active_id = None
                status_message = ''
                clear_draft()
            elif batch and key in (ord('c'), ord('C')):
                status_message = ''
                clear_draft()
            elif batch and key == 9 and objects:
                ids = list(objects)
                active_id = ids[(ids.index(active_id) + 1) % len(ids)] if active_id in ids else ids[0]
                draw()
            elif batch and key in (ord('e'), ord('E')) and active_id in objects:
                saved = objects[active_id]
                clear_draft()
                editing_id = saved.object_id
                points.extend(saved.points)
                labels.extend(saved.labels)
                bbox = saved.bbox
                history.extend(('point', None) for _ in points)
                if bbox is not None:
                    history.append(('box', None))
                status_message = f'Editing #{editing_id}. A to save, C to cancel'
            elif batch and key in (ord('d'), ord('D')) and active_id in objects:
                del objects[active_id]
                if editing_id == active_id:
                    clear_draft()
                active_id = next(iter(objects), None)
                status_message = 'Object removed'
                draw()
            if latest_frame is not None and not objects and not history and drag_start is None:
                newest = latest_frame()
                if newest is not None and newest[0] is not frame[0]:
                    frame = newest
                    dirty = True
            if dirty:
                dirty = False
                mask = None
                if bbox is not None or 1 in labels:
                    try:
                        result = segment(frame, points, labels, bbox)
                        if batch:
                            mask, quality = result
                        else:
                            mask = result
                    except ValueError as exc:
                        print(f'SAM2 分割未通过: {exc}')
                        status_message = 'Mask rejected. Refine the prompts'
                draw()
            if batch and key in (ord('a'), ord('A')):
                if mask is None:
                    status_message = 'Select a valid mask before saving'
                else:
                    object_id = editing_id or next_id
                    if editing_id is None:
                        next_id += 1
                    overlap = [(other_id, np.count_nonzero((saved.mask > 0.5) & (mask > 0.5))
                                / min(saved.quality['area'], quality['area']))
                               for other_id, saved in objects.items() if other_id != object_id]
                    objects[object_id] = SelectedObject(
                        object_id, points.copy(), labels.copy(), bbox, mask, dict(quality)
                    )
                    active_id = object_id
                    warning = [f'#{other_id}' for other_id, ratio in overlap if ratio >= 0.2]
                    status_message = f'Saved #{object_id}'
                    if warning:
                        status_message += ' | Overlap: ' + ', '.join(warning)
                        print(f'物体 #{object_id} 与 {", ".join(warning)} 的掩码明显重叠')
                    clear_draft()
                draw()
            if key in (10, 13):
                if batch:
                    if objects and not (points or bbox or editing_id or drag_start is not None):
                        return frame, list(objects.values())
                    status_message = 'Save the draft with A before planning'
                    draw()
                    continue
                if mask is not None:
                    return mask
                print('请先添加提示，得到通过质检的掩码')
    finally:
        try:
            cv2.destroyWindow(window)
        except cv2.error:
            pass
    return None
