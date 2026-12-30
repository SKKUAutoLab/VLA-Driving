from glob import glob
from setuptools import find_packages, setup

package_name = "data_collection_pkg"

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
            "episode_recorder = data_collection_pkg.recorder_node:main",
            "dataset_summary = data_collection_pkg.dataset:main",
        ],
    },
)
