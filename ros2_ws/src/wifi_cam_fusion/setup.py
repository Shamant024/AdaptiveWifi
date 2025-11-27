from setuptools import setup

package_name = 'wifi_cam_fusion'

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
    description='WiFi + Camera fusion stack with multi-level risk and BSE.',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fusion_node = wifi_cam_fusion.fusion_node:main',
            'decision_ui_node = wifi_cam_fusion.decision_ui_node:main',
            'wifi_adapter_node = wifi_cam_fusion.wifi_adapter_node:main',
            'fusion_dashboard_node = wifi_cam_fusion.fusion_dashboard_node:main',
        ],
    },
)
