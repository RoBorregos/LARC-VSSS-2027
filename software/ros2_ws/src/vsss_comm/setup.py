from setuptools import find_packages, setup

package_name = "vsss_comm"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="TODO",
    maintainer_email="todo@todo.com",
    description="UDP/Wi-Fi bridge between ROS 2 and the three VSSS robots (ESP32-S3).",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "udp_comm = vsss_comm.udp_comm:main",
        ],
    },
)
