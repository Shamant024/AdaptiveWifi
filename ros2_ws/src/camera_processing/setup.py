from setuptools import setup

package_name = 'camera_processing'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Karan',
    maintainer_email='shah.karan@northeastern.edu',
    description='Camera processing for obstacle detection',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_driver = camera_processing.camera_driver_node:main',
            'obstacle_detector = camera_processing.obstacle_detector_node:main',
        ],
    },
)
