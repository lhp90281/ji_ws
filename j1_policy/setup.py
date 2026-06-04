from setuptools import setup
from glob import glob
import os

package_name = 'j1_policy'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='J1 humanoid RL policy inference node (TWIST2-style, ONNX, 50Hz)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'policy_node = j1_policy.policy_node:main',
            'stub_motion_cmd = j1_policy.stub_motion_cmd:main',
            'motion_replay = j1_policy.motion_replay:main',
            'test_static_hold = j1_policy.test_static_hold:main',
        ],
    },
)
