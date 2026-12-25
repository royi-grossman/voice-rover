from glob import glob

from setuptools import find_packages, setup

package_name = "rover_voice"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test", "evaluation"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    tests_require=["pytest"],
    maintainer="Royi Grossman",
    maintainer_email="178909010+royi-grossman@users.noreply.github.com",
    description="Offline voice stack for Voice Rover.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "stt_node = rover_voice.nodes.stt_node:main",
            "intent_node = rover_voice.nodes.intent_node:main",
            "tts_node = rover_voice.nodes.tts_node:main",
            "stop_node = rover_voice.nodes.stop_node:main",
            "play_wav = rover_voice.play_wav:main",
        ],
    },
)
