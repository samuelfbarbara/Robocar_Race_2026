from setuptools import find_packages, setup

package_name = "trekking_tools"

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
    description="Ferramentas de diagnóstico e regressão da simulação",
    license="MIT",
    zip_safe=False,
    entry_points={"console_scripts": [
        "run_scenario = trekking_tools.__main__:main",
        "gazebo_assets = trekking_tools.gazebo_harness:main",
        "gazebo_truth = trekking_tools.gazebo_truth:main",
        "traffic_sequence = trekking_tools.traffic_sequence:main",
        "sim_watchdog = trekking_tools.sim_watchdog:main",
    ]},
)
