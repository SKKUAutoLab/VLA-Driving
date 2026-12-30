import os
from glob import glob

from setuptools import setup

package_name = "simulation_pkg"


def tree(directory):
    """models/ 아래 파일을 폴더 구조 그대로 share/ 로 복사한다."""
    out = []
    for root, _dirs, files in os.walk(directory):
        # 지운 파일의 끊어진 링크가 예전 build/ 에 남아 있으면 빌드가 실패하므로 건너뛴다
        files = [f for f in files if os.path.isfile(os.path.join(root, f))]
        if files:
            out.append((os.path.join("share", package_name, root),
                        [os.path.join(root, f) for f in files]))
    return out


setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/worlds", glob("worlds/*")),
        ("share/" + package_name + "/gui", glob("gui/*")),
        ("share/" + package_name + "/config", glob("config/*")),
        *tree("models"),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "clock_throttle_node = simulation_pkg.clock_throttle_node:main",
            "ackermann_cmd_adapter_node = simulation_pkg.ackermann_cmd_adapter_node:main",
        ],
    },
)
