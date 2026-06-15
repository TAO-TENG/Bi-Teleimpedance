from setuptools import find_packages, setup
from glob import glob
import os

package_name = "minder1_main_control"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test*", "scripts/__pycache__"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [
                "resource/" + package_name,
                "resource/" + "Teko-Regular.ttf",
                "resource/" + "mission_start.mp3",
                "resource/" + "mission_stop.mp3",
                "resource/" + "online.mp3",
                "resource/" + "offline.mp3",
            ],
        ),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("lib", package_name), glob("scripts/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="sota",
    maintainer_email="zhipengdongneu@gmail.com",
    description="TODO: Package description",
    license="TODO: License declaration",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "minder1_mission_center = scripts.minder1_mission_center:main",
            "minder1_llm_interaction = scripts.minder1_llm_interaction:main",
        ],
    },
)
