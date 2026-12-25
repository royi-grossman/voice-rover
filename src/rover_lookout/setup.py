from glob import glob

from setuptools import find_packages, setup

package_name = "rover_lookout"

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
    maintainer="Voice Rover",
    maintainer_email="noreply@example.com",
    description="Reports objects that stand where the floor was empty before.",
    license="MIT",
    entry_points={"console_scripts": ["lookout_node = rover_lookout.node:main"]},
)
