from glob import glob

from setuptools import find_packages, setup

package_name = "racing_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    zip_safe=True,
    maintainer="ZJUT UAV Racing Team",
    maintainer_email="486rem22@users.noreply.github.com",
    description="Gate and obstacle perception for autonomous racing.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "gate_snapshot = racing_perception.gate_snapshot_node:main",
            "square_gate_detector = racing_perception.square_gate_node:main",
        ],
    },
)
