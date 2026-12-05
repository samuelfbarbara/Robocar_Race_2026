from setuptools import find_packages, setup

package_name = "trekking_perception"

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
    description="Semáforo e placas por câmera RGB-D",
    license="MIT",
    zip_safe=False,
    entry_points={"console_scripts": [
        "perception = trekking_perception.node:main",
        "inspect_signs = trekking_perception.signs.cli:main",
        "inspect_light = trekking_perception.traffic_light_cli:main",
    ]},
    package_data={"trekking_perception.signs": ["LICENSE"]},
)
