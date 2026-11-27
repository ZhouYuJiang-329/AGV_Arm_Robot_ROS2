"""SAM2 image prompts and candidate selection for the RGB-D planner."""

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


def select_interactive_mask(frame, segment, keep_running, *, latest_frame=None):
    """Preview live RGB-D; keep the displayed pair fixed while editing prompts."""
    window = 'SAM2 - Select scan region'
    points, labels, history = [], [], []
    bbox = drag_start = preview_box = mask = None
    dirty = False

    def rectangle(start, end):
        return (min(start[0], end[0]), min(start[1], end[1]),
                max(start[0], end[0]), max(start[1], end[1]))

    def draw():
        canvas = frame[0].copy()
        if mask is not None:
            selected = mask > 0.5
            tint = np.full_like(canvas, (0, 255, 0))
            canvas[selected] = cv2.addWeighted(canvas, 0.65, tint, 0.35, 0)[selected]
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
            status = 'FROZEN' if history or drag_start is not None else 'LIVE'
            cv2.putText(canvas, status, (8, 46), cv2.FONT_HERSHEY_SIMPLEX,
                        0.52, (0, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow(window, canvas)

    def on_mouse(event, x, y, _flags, _param):
        nonlocal bbox, drag_start, preview_box, dirty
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
                points.clear()
                labels.clear()
                history.clear()
                bbox = drag_start = preview_box = None
                dirty = True
            if latest_frame is not None and not history and drag_start is None:
                newest = latest_frame()
                if newest[0] is not frame[0]:
                    frame = newest
                    dirty = True
            if dirty:
                dirty = False
                mask = None
                if bbox is not None or 1 in labels:
                    try:
                        mask = segment(frame, points, labels, bbox)
                    except ValueError as exc:
                        print(f'SAM2 分割未通过: {exc}')
                draw()
            if key in (10, 13):
                if mask is not None:
                    return mask
                print('请先添加提示，得到通过质检的掩码')
    finally:
        try:
            cv2.destroyWindow(window)
        except cv2.error:
            pass
    return None
