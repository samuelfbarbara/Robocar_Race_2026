from setuptools import find_packages, setup

package_name = "trekking_core"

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
    description="Geometria, cinemática e contratos internos",
    license="MIT",
    zip_safe=False,
)
