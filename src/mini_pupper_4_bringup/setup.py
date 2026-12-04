from glob import glob
from setuptools import setup

package = "mini_pupper_4_bringup"
setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
        ("share/" + package + "/config", glob("config/*")),
        ("share/" + package + "/launch", glob("launch/*.py")),
        ("share/" + package + "/scripts", glob("scripts/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    license="Apache-2.0",
    entry_points={"console_scripts": ["odometry = mini_pupper_4_bringup.odometry_node:main",
                                      "check = mini_pupper_4_bringup.check:main",
                                      "behavior_footprint = mini_pupper_4_bringup.behavior_footprint:main"]},
)
