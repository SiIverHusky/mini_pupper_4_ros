from glob import glob

from setuptools import setup

package = "mini_pupper_4_mujoco"
setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
        ("share/" + package + "/config", glob("config/*")),
        ("share/" + package + "/launch", glob("launch/*")),
        ("share/" + package + "/urdf", glob("urdf/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Kenneth LKH",
    maintainer_email="86786290+ugsfume@users.noreply.github.com",
    description="Mini Pupper 4 SKU2 and the maze simulated in MuJoCo for ROS 2.",
    license="Apache-2.0",
    entry_points={"console_scripts": ["bridge = mini_pupper_4_mujoco.bridge_node:main",
                                      "course_run = mini_pupper_4_mujoco.course_run:main",
                                      "scan_tilt_filter = mini_pupper_4_mujoco.scan_tilt_filter:main"]},
)
