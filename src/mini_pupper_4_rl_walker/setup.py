from setuptools import setup

package = "mini_pupper_4_rl_walker"
setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package]),
        ("share/" + package, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Kenneth LKH",
    maintainer_email="86786290+ugsfume@users.noreply.github.com",
    description="The RL walking policy for Mini Pupper 4 SKU2 as a ROS 2 locomotion node.",
    license="Apache-2.0",
    entry_points={"console_scripts": ["walker = mini_pupper_4_rl_walker.walker_node:main"]},
)
