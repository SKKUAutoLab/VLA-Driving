from glob import glob
from setuptools import find_packages, setup

package_name = "vla_pkg"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "smolvla_node = vla_pkg.smolvla_node:main",
            "safety_node = vla_pkg.safety_node:main",
        ],
    },
)
