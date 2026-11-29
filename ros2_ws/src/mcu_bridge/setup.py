from glob import glob

from setuptools import setup

package_name = "mcu_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "pyserial"],
    zip_safe=True,
    maintainer="Infantry_Robot",
    maintainer_email="robot@example.com",
    description="上位机与 STM32 固件之间的串口桥",
    license="MIT",
    entry_points={
        "console_scripts": [
            "mcu_bridge = mcu_bridge.node:main",
        ],
    },
)
