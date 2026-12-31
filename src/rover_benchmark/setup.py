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
            "arm_surprise = rover_benchmark.arm_surprise:main",
            "arm_check = rover_benchmark.arm_check:main",
            "check_round = rover_benchmark.check_round:main",
            "box_check = rover_benchmark.box_check:main",
            "pile_check = rover_benchmark.pile_check:main",
            "yard_check = rover_benchmark.pile_check:yard_check",
            "place_check = rover_benchmark.place_check:main",
            "four_ways = rover_benchmark.four_ways:main",
            "fleet_check = rover_benchmark.fleet_check:main",
            "fleet_explore_check = rover_benchmark.fleet_explore_check:main",
            "follow_check = rover_benchmark.follow_check:main",
            "confidence_check = rover_benchmark.confidence_check:main",
            "calibration_check = rover_benchmark.calibration_check:main",
            "order_check = rover_benchmark.order_check:main",
            "bumper_check = rover_benchmark.bumper_check:main",
            "link_check = rover_benchmark.link_check:main",
            "lookout_check = rover_benchmark.lookout_check:main",
            "lane_check = rover_benchmark.lane_check:main",
            "trace_check = rover_benchmark.trace_check:main",
            "goal_check = rover_benchmark.goal_check:main",
            "one_take = rover_benchmark.one_take:main",
            "smooth_check = rover_benchmark.smooth_check:main",
            "nav_check = rover_benchmark.nav_check:main",
            "dock_check = rover_benchmark.dock_check:main",
            "kidnap_check = rover_benchmark.kidnap_check:main",
            "sensor_check = rover_benchmark.sensor_check:main",
            "sweep_check = rover_benchmark.sweep_check:main",
            "explore_check = rover_benchmark.explore_check:main",
            "roam_check = rover_benchmark.roam_check:main",
            "people_check = rover_benchmark.people_check:main",
            "people_cpu = rover_benchmark.people_cpu:main",
            "scenario = rover_benchmark.scenario:main",
            "wheel_check = rover_benchmark.wheel_check:main",
            "time_split = rover_benchmark.time_split:main",
            "tour_check = rover_benchmark.tour_check:main",
        ]
    },
)
