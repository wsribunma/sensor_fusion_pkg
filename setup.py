from setuptools import find_packages, setup
from glob import glob
import os 


package_name = 'sensor_fusion_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wsribunma',
    maintainer_email='worawissribunma@gmail.com',
    description='ROS 2 Python package to perform basic sensor fusion between IMU and depth sensor data.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fused_data = sensor_fusion_pkg.fused_data:main',
        ],
    },
)
