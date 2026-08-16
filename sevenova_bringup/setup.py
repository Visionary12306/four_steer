from glob import glob
import os

from setuptools import setup

package_name = "sevenova_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob(os.path.join("launch", "*launch.py"))),
        (os.path.join("share", package_name, "docs"), glob(os.path.join("docs", "*.md"))),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="pvandervelde",
    maintainer_email="petrik@example.com",
    description="Launch and teleoperation helpers for the Sevenova swerve robot.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "keyboard_teleop = sevenova_bringup.keyboard_teleop:main",
        ],
    },
)
