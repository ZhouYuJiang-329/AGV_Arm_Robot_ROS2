from setuptools import find_packages, setup

setup(
    name='handeye_calibration',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/handeye_calibration']),
        ('share/handeye_calibration', ['package.xml', 'README.md']),
        ('share/handeye_calibration/docs', ['docs/gui_preview.png']),
        ('share/handeye_calibration/launch', [
            'launch/arm2_manual_hardware.launch.py',
            'launch/arm2_pathplanner_debug.launch.py',
        ]),
        ('share/handeye_calibration/rviz', ['rviz/pathplanner_debug.rviz']),
        ('share/handeye_calibration/config', ['config/manual_controllers.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zyj',
    maintainer_email='zhouyujiang73@gmail.com',
    description='Manual eye-in-hand calibration for arm2 and Astra S',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'handeye_node = handeye_calibration.node:main',
        'handeye_solve = handeye_calibration.solver:main',
        'handeye_gui = handeye_calibration.gui:main',
    ]},
)
