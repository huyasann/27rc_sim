import os
from glob import glob

from setuptools import setup

package_name = "rc27_l2_orbit"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        (os.path.join("share", package_name, "docs"), glob("docs/*.md")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="RC27",
    maintainer_email="rc27@example.com",
    description="L2 中心圆柱的二维雷达识别与贴边绕行演示",
    license="MIT",
    entry_points={
        "console_scripts": [
            "circle_detector = rc27_l2_orbit.circle_detector:main",
            "orbit_controller = rc27_l2_orbit.orbit_controller:main",
            "scoped_adapter = rc27_l2_orbit.scoped_adapter:main",
            "virtual_rig = rc27_l2_orbit.virtual_rig:main",
        ],
    },
)