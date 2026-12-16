from glob import glob
import os
from setuptools import find_packages, setup

package_name = "openarm_bimanual_traj"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools", "numpy", "scipy", "PyYAML"],
    zip_safe=True,
    maintainer="Carson",
    maintainer_email="carson@localhost",
    description="Bimanual coordinated trajectory planning for OpenArm v2.0.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "bimanual_scene_manager = openarm_bimanual_traj.scene_manager:main",
            "trajectory_visualizer = openarm_bimanual_traj.trajectory_visualizer:main",
            "demo_sync_test = openarm_bimanual_traj.tasks.demo_sync_test:main",
            "pick_place_left = openarm_bimanual_traj.tasks.pick_place_left:main",
        ],
    },
)
