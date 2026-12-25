from glob import glob

from setuptools import setup

package = "rover_gazebo"

setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package}"]),
        (f"share/{package}", ["package.xml"]),
        (f"share/{package}/config", glob("config/*.yaml") + glob("config/*.json")),
        (f"share/{package}/models/meshes", glob("models/meshes/*")),
        (f"share/{package}/models/textures", glob("models/textures/*")),
        (f"share/{package}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sensor_model = rover_gazebo.sensor_model:main",
            "battery = rover_gazebo.battery:main",
            "people_driver = rover_gazebo.people_driver:main",
            "box_placer = rover_gazebo.box_placer:main",
            "generate_world = rover_gazebo.world_gen:main",
            "film_chase = rover_gazebo.film_chase:main",
            "film_record = rover_gazebo.film_record:main",
            "film_render = rover_gazebo.film_render:main",
            "film_sound = rover_gazebo.film_sound:main",
        ],
    },
)
