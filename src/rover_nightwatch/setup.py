from glob import glob

from setuptools import find_packages, setup

package_name = "rover_nightwatch"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="Royi Grossman",
    maintainer_email="178909010+royi-grossman@users.noreply.github.com",
    description="Photographs every stop and marks what changed since the previous visit.",
    license="MIT",
    entry_points={"console_scripts": ["nightwatch_node = rover_nightwatch.node:main"]},
)
