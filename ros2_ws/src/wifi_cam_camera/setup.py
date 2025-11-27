from setuptools import setup

package_name = 'wifi_cam_camera'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='karan',
    maintainer_email='shah.karan@northeastern.edu',
    description='Camera feature extraction node for WiFi+Camera sensor fusion project.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_feature_node = wifi_cam_camera.camera_feature_node:main',
        ],
    },
)
