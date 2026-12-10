"""URDF visuals rendered using the same TF transforms as RViz."""
import math
from pathlib import Path
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
import numpy as np
from PyQt5.QtWidgets import QLabel, QPushButton, QVBoxLayout, QWidget
from scipy.spatial.transform import Rotation


def origin_matrix(visual):
    origin = visual.find('origin')
    matrix = np.eye(4)
    if origin is not None:
        matrix[:3, 3] = list(map(float, origin.get('xyz', '0 0 0').split()))
        matrix[:3, :3] = Rotation.from_euler(
            'xyz', list(map(float, origin.get('rpy', '0 0 0').split()))).as_matrix()
    return matrix


def mesh_path(uri):
    if uri.startswith('package://'):
        package, relative = uri[len('package://'):].split('/', 1)
        return Path(get_package_share_directory(package)) / relative
    return Path(uri.removeprefix('file://'))


class RobotModel(QWidget):
    def __init__(self, enable_rendering):
        super().__init__()
        self.status = QLabel('等待机器人描述及 TF')
        self.layout = QVBoxLayout(self)
        self.layout.addWidget(self.status)
        self.actors = []
        self.description = None
        self.view = None
        self.last_poses = None
        self.reset_pending = True
        self.error = ''
        if not enable_rendering:
            return
        import vtkmodules.vtkInteractionStyle
        import vtkmodules.vtkRenderingOpenGL2
        from vtkmodules.qt.QVTKRenderWindowInteractor import QVTKRenderWindowInteractor
        from vtkmodules.vtkInteractionStyle import vtkInteractorStyleTrackballCamera
        from vtkmodules.vtkRenderingCore import vtkRenderer

        self.view = QVTKRenderWindowInteractor(self)
        self.view.setMinimumSize(360, 260)
        self.layout.insertWidget(0, self.view, 1)
        self.renderer = vtkRenderer()
        self.renderer.SetBackground(0.063, 0.098, 0.137)
        self.renderer.GetActiveCamera().SetViewUp(0, 0, 1)
        self.window = self.view.GetRenderWindow()
        self.window.AddRenderer(self.renderer)
        interactor = self.window.GetInteractor()
        interactor.SetInteractorStyle(vtkInteractorStyleTrackballCamera())
        self.view.Initialize()
        reset = QPushButton('复位视角')
        reset.clicked.connect(self.reset)
        self.layout.addWidget(reset)

    def build(self, description):
        from vtkmodules.vtkCommonMath import vtkMatrix4x4
        from vtkmodules.vtkFiltersSources import vtkCubeSource, vtkCylinderSource, vtkSphereSource
        from vtkmodules.vtkIOGeometry import vtkSTLReader
        from vtkmodules.vtkRenderingCore import vtkActor, vtkPolyDataMapper

        self.renderer.RemoveAllViewProps()
        self.actors.clear()
        self.last_poses = None
        self.reset_pending = True
        root = ElementTree.fromstring(description)
        materials = {material.get('name'): material.find('color') for material in root.findall('material')}
        for link in root.findall('link'):
            for visual in link.findall('visual'):
                geometry = visual.find('geometry')
                if geometry is None or not len(geometry):
                    continue
                shape = geometry[0]
                matrix = origin_matrix(visual)
                if shape.tag == 'mesh':
                    path = mesh_path(shape.attrib['filename'])
                    if not path.is_file() or path.suffix.lower() != '.stl':
                        raise ValueError(f'无法读取网格 {path}')
                    source = vtkSTLReader()
                    source.SetFileName(str(path))
                    scale = list(map(float, shape.get('scale', '1 1 1').split()))
                    matrix[:3, :3] = matrix[:3, :3] @ np.diag(scale)
                elif shape.tag == 'box':
                    source = vtkCubeSource()
                    x, y, z = map(float, shape.attrib['size'].split())
                    source.SetXLength(x)
                    source.SetYLength(y)
                    source.SetZLength(z)
                elif shape.tag == 'cylinder':
                    source = vtkCylinderSource(radius=float(shape.attrib['radius']),
                                               height=float(shape.attrib['length']), resolution=32)
                    matrix[:3, :3] = matrix[:3, :3] @ Rotation.from_euler('x', math.pi / 2).as_matrix()
                elif shape.tag == 'sphere':
                    source = vtkSphereSource(radius=float(shape.attrib['radius']), theta_resolution=24)
                else:
                    continue
                mapper = vtkPolyDataMapper()
                mapper.SetInputConnection(source.GetOutputPort())
                actor = vtkActor()
                actor.SetMapper(mapper)
                material = visual.find('material')
                color = material.find('color') if material is not None else None
                if color is None and material is not None:
                    color = materials.get(material.get('name'))
                rgba = tuple(map(float, color.attrib['rgba'].split())) if color is not None else (
                    0.65, 0.75, 0.84, 1.)
                actor.GetProperty().SetColor(*rgba[:3])
                actor.GetProperty().SetOpacity(rgba[3])
                actor.VisibilityOff()
                self.renderer.AddActor(actor)
                self.actors.append((link.attrib['name'], matrix, actor, vtkMatrix4x4()))

    def reset(self):
        if self.view is None or not self.last_poses:
            return
        camera = self.renderer.GetActiveCamera()
        camera.SetPosition(3, -4, 2.8)
        camera.SetFocalPoint(0, 0, 0)
        camera.SetViewUp(0, 0, 1)
        self.renderer.ResetCamera()
        self.window.Render()

    def update_model(self, description, model):
        if self.view is None or not self.isVisible():
            return
        if description and description != self.description:
            self.description = description
            try:
                self.build(description)
                self.error = ''
            except Exception as error:
                self.error = '模型加载失败：' + str(error)
        if self.error:
            self.status.setText(self.error)
            return
        poses = model.get('poses')
        if not poses:
            self.status.setText('等待机器人描述及 TF')
            return
        state = '实时反馈' if model['fresh'] else '数据不完整或过期'
        self.status.setText(f"坐标系 {model['frame']}  ·  {state}")
        if poses == self.last_poses:
            return
        self.last_poses = poses
        for link, origin, actor, rendered in self.actors:
            pose = poses.get(link)
            actor.SetVisibility(pose is not None)
            if pose is None:
                continue
            translation, quaternion = pose
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
            transform[:3, 3] = translation
            rendered.DeepCopy(tuple((transform @ origin).ravel()))
            actor.SetUserMatrix(rendered)
        if self.reset_pending:
            self.reset_pending = False
            self.reset()
        else:
            self.renderer.ResetCameraClippingRange()
            self.window.Render()

    def finalize(self):
        if self.view is not None:
            self.view.Finalize()
