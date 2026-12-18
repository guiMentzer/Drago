from glob import glob
import os
from setuptools import find_packages, setup

package_name = "drago_scene_pkg"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Guy",
    maintainer_email="guilhermepaivacrispim@gmail.com",
    description="MoveIt 2 Planning Scene publisher and cell launch for Drago + Elegoo Neptune 4",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "neptune4_scene_node = drago_scene_pkg.neptune4_scene_node:main",
        ],
    },
)
