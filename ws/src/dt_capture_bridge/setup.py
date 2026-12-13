import os
from glob import glob

from setuptools import setup

package_name = 'dt_capture_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # launch 디렉토리가 비어 있어도 glob 은 빈 리스트를 돌려주므로 빌드가 깨지지 않는다
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ros_sandbox',
    maintainer_email='noreply@example.com',
    description='Dual fisheye keyframe capture, dataset export and 3D reconstruction helpers',
    license='Apache-2.0',
    # scipy 는 필수 의존성이 아니다(numpy 만으로 동작해야 함)
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'keyframe_capture_node = dt_capture_bridge.keyframe_capture_node:main',
        'dataset_exporter = dt_capture_bridge.dataset_exporter:main',
        'reconstruct_runner = dt_capture_bridge.reconstruct_runner:main',
        'bag_recorder = dt_capture_bridge.bag_recorder:main',
    ]},
)
