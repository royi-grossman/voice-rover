from setuptools import setup

package = "rover_benchmark"

setup(
    name=package,
    version="0.1.0",
    packages=[package],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package}"]),
        (f"share/{package}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "arm_check = rover_benchmark.arm_check:main",
            "follow_check = rover_benchmark.follow_check:main",
            "link_check = rover_benchmark.link_check:main",
            "lane_check = rover_benchmark.lane_check:main",
            "smooth_check = rover_benchmark.smooth_check:main",
            "nav_check = rover_benchmark.nav_check:main",
            "dock_check = rover_benchmark.dock_check:main",
            "explore_check = rover_benchmark.explore_check:main",
            "roam_check = rover_benchmark.roam_check:main",
            "people_check = rover_benchmark.people_check:main",
            "people_cpu = rover_benchmark.people_cpu:main",
            "scenario = rover_benchmark.scenario:main",
            "wheel_check = rover_benchmark.wheel_check:main",
            "tour_check = rover_benchmark.tour_check:main",
        ]
    },
)
