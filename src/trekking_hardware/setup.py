from setuptools import find_packages, setup

package_name = "trekking_hardware"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    maintainer="Equipe RoboCar",
    maintainer_email="robocar@localhost.localdomain",
    description="Tradução Ackermann, I2C e odometria de encoders",
    license="MIT",
    zip_safe=False,
    entry_points={"console_scripts": [
        "twist2ackermann = trekking_hardware.twist2ackermann:main",
        "esp32_bridge = trekking_hardware.bridge_node:main",
        "encoder_odometry = trekking_hardware.odometry_node:main",
    ]},
)
