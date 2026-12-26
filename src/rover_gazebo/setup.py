from glob import glob
from os.path import isfile

from setuptools import setup

package = "rover_gazebo"


def files(pattern):
    """A build directory from before a model was removed still has a dead link to it."""
    return [path for path in glob(pattern) if isfile(path)]


setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package}"]),
        (f"share/{package}", ["package.xml"]),
        (f"share/{package}/config", glob("config/*.yaml") + glob("config/*.json")),
        (f"share/{package}/models/meshes", files("models/meshes/*")),
        (f"share/{package}/models/textures", files("models/textures/*")),
        (f"share/{package}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sensor_model = rover_gazebo.sensor_model:main",
            "motor_drive = rover_gazebo.motor_drive:main",
            "lamps = rover_gazebo.lamps:main",
            "battery = rover_gazebo.battery:main",
            "people_driver = rover_gazebo.people_driver:main",
            "sensor_fail = rover_gazebo.sensor_fail:main",
            "box_placer = rover_gazebo.box_placer:main",
            "kidnap = rover_gazebo.kidnap:main",
            "film_kidnap = rover_gazebo.film_kidnap:main",
            "generate_world = rover_gazebo.world_gen:main",
            "figures = rover_gazebo.figures:main",
            "film_chase = rover_gazebo.film_chase:main",
            "film_record = rover_gazebo.film_record:main",
            "film_render = rover_gazebo.film_render:main",
            "film_sound = rover_gazebo.film_sound:main",
        ],
    },
)
