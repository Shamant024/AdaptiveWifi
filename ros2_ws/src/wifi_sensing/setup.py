from setuptools import setup
import os
from glob import glob

package_name = 'wifi_sensing'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), 
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shamant',
    maintainer_email='mallikarjunappa.s@northeastern.edu',
    description='WiFi CSI sensing for NLOS detection',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wifi_driver = wifi_sensing.wifi_driver_node:main',
            'wifi_features = wifi_sensing.wifi_features_node:main',
        ],
    },
)
