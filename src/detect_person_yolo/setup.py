from setuptools import setup
import os
from glob import glob

package_name = 'detect_person_yolo'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', ['models/yolov8n.pt']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aaron',
    maintainer_email='aaron@example.com',
    description='YOLO person detection node for Bantala robot',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'detect_person = detect_person_yolo.detect_person_yolo:main',
        ],
    },
)
