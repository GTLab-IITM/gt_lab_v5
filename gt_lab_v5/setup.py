from setuptools import setup
from glob import glob
import os

package_name = 'gt_lab_v5'

setup(
    name=package_name,
    version='4.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'pyyaml', 'numpy'],
    zip_safe=True,
    maintainer='GT Lab',
    maintainer_email='gt_lab@example.com',
    description='GT Lab v5: lean multi-robot testbed with custom EKF + Spawn Controller + GUI orchestrator',
    license='MIT',
    entry_points={
        'console_scripts': [
            'backstepping_tracker = gt_lab_v5.backstepping_tracker:main',
            'block_g_safety = gt_lab_v5.block_g_safety:main',
            'spawn_controller = gt_lab_v5.spawn_controller:main',
        ],
    },
)
