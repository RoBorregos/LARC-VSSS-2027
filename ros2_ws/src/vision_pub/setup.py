from setuptools import find_packages, setup

package_name = 'vision_pub'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/vision_pub', ['vision_pub/thresholds-vision.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zayboushin',
    maintainer_email='leo.ar2025@gmail.com',
    description='Vision Publisher Package',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'vision_talker = vision_pub.vision_node:main',
        ],
    },
)
