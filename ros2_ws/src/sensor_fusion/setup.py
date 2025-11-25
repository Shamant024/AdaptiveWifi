from setuptools import setup

package_name = 'sensor_fusion'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shamant and Karan',
    maintainer_email='mallikarjunappa.s@northeastern.edu',
    description='Sensor fusion with BSE',
    license='MIT',
    entry_points={
        'console_scripts': [
            'fusion_bse = sensor_fusion.fusion_bse_node:main',
            'controller = sensor_fusion.controller_node:main',
        ],
    },
)
