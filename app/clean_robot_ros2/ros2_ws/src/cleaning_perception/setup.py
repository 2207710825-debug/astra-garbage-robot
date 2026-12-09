from glob import glob
import os

from setuptools import find_packages, setup


package_name = "cleaning_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="clean_robot maintainer",
    maintainer_email="maintainer@example.com",
    description="RGB-D target perception for the cleaning robot.",
    license="Proprietary",
    entry_points={
        "console_scripts": [
            "rgbd_target_node = cleaning_perception.rgbd_target_node:main",
            "sim_dataset_generator = cleaning_perception.sim_dataset_generator:main",
        ],
    },
)
