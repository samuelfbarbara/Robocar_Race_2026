from setuptools import find_packages, setup

package_name = "trekking_mission"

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
    description="Máquina de estados da prova",
    license="MIT",
    zip_safe=False,
    entry_points={"console_scripts": [
        "mission = trekking_mission.node:main",
    ]},
)
