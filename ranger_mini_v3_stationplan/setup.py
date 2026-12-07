from setuptools import find_packages, setup

package_name = "ranger_mini_v3_stationplan"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
         ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config",
         ["config/stationplan.yaml"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="navigation team",
    maintainer_email="nav@todo.todo",
    description="S2 station planning for Ranger Mini V3: TaskMap + robot pose -> ordered StationPlan.",
    license="BSD",
    entry_points={
        "console_scripts": [
            "stationplan_node = ranger_mini_v3_stationplan.node:main",
            "stationplan_cli = ranger_mini_v3_stationplan.cli:main",
        ],
    },
)
