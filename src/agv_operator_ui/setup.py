from glob import glob

from setuptools import find_packages, setup

setup(
    name='agv_operator_ui',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/agv_operator_ui']),
        ('share/agv_operator_ui', ['package.xml', 'README.md']),
        ('share/agv_operator_ui/config', glob('config/*.yaml')),
        ('share/agv_operator_ui/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zyj',
    maintainer_email='zhouyujiang73@gmail.com',
    description='Desktop operator station for the AGV, arm and RGB-D camera',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'operator_ui = agv_operator_ui.app:main',
        'manual_agv_gate = agv_operator_ui.manual_agv:main',
    ]},
)
