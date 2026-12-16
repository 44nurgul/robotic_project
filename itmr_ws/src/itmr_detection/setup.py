from glob import glob

from setuptools import setup

package_name = 'itmr_detection'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Zeynep Sude',
    maintainer_email='zeynepsudeakyuz@gmail.com',
    description='Sensor basina hedef tespitcileri',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'lidar_detector = itmr_detection.lidar_detector:main',
            'camera_detector = itmr_detection.camera_detector:main',
            'thermal_detector = itmr_detection.thermal_detector:main',
        ],
    },
)
