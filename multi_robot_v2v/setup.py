from glob import glob

from setuptools import setup

package_name = "multi_robot_v2v"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Melani Arakkal Lazar",
    description="Multi-robot V2V communication, SLAM and leader-follower convoy for TurtleBot3",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["v2v_agent = multi_robot_v2v.v2v_agent:main"]},
)
