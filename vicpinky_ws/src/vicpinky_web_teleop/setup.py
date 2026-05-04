from setuptools import setup
from setuptools import find_packages
import os
import glob


package_name = "vicpinky_web_teleop"


setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob.glob(os.path.join("launch", "*launch.*"))),
        ("share/" + package_name + "/www", glob.glob(os.path.join("www", "*"))),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="vic",
    maintainer_email="vic@example.com",
    description="Web UI teleop with rosbridge + camera preview",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "serve_www=vicpinky_web_teleop.serve_www:main",
        ],
    },
)

