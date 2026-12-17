import os
from glob import glob

from setuptools import find_packages, setup

package_name = "hixron_sim"


def tree(folder: str) -> list[tuple[str, list[str]]]:
    """All files below a folder, for ``share/<package>/``."""
    return [(os.path.join("share", package_name, path), [os.path.join(path, f) for f in files])
            for path, _, files in os.walk(folder) if files]


setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/worlds", glob("worlds/*.sdf")),
        *tree("behavior_trees"), *tree("config"), *tree("map"), *tree("models"),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Amar Halilovic",
    maintainer_email="amar.halilovic@uni-ulm.de",
    description="An office with people for the explanation framework HiXRoN, in simulation.",
    license="MIT",
    extras_require={"test": ["pytest"]},
    entry_points={"console_scripts": [
        "model_poses = hixron_sim.model_poses:main",
        "scenario = hixron_sim.scenario:main",
    ]},
)
