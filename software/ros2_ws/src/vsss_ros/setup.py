from setuptools import find_packages, setup

package_name = 'vsss_ros'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RoBorregos VSSS Team 2',
    maintainer_email='todo@todo.com',
    description='ROS 2 strategy-to-control communication nodes for LARC VSSS 2027',
    license='MIT',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'strategy_node = vsss_ros.strategy_node:main',
            'control_node = vsss_ros.control_node:main',
        ],
    },
)
