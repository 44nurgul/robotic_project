from glob import glob

from setuptools import setup

package_name = 'itmr_fusion'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Zeynep Sude',
    maintainer_email='zeynepsudeakyuz@gmail.com',
    description='Hedef ground truth ve sensor sagligi izleme',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'target_ground_truth = itmr_fusion.target_ground_truth:main',
            'sensor_health_monitor = itmr_fusion.sensor_health_monitor:main',
            'local_tracker = itmr_fusion.local_tracker:main',
            'track_fusion = itmr_fusion.track_fusion:main',
            'world_localizer = itmr_fusion.world_localizer:main',
        ],
    },
)
