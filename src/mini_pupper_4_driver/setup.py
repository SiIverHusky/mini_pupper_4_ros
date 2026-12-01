from setuptools import setup

package = "mini_pupper_4_driver"
setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package]),
                ("share/" + package, ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    license="Apache-2.0",
    entry_points={"console_scripts": ["driver = mini_pupper_4_driver.driver_node:main"]},
)
