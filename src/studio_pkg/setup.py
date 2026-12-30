from glob import glob
from setuptools import find_packages, setup

package_name = "studio_pkg"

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
            "collect_studio = studio_pkg.collect_studio:main",
            "drive_studio = studio_pkg.drive_studio:main",
            "train_studio = studio_pkg.train_studio:main",
            "label_studio = studio_pkg.label_studio:main",
        ],
    },
)
