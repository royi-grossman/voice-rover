"""A costmap says nothing about points it drops, so what the sensors see is checked here."""

import math
import runpy
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

CONFIG = Path(__file__).parents[1] / "config/nav2.yaml"
TREES = Path(__file__).parents[1] / "behavior_trees"
LIDAR_HEIGHT = 0.26  # m above the floor, see rover_description/urdf/sensors.xacro
CAMERA_HEIGHT = 1.15
BODY_BEYOND_LEGS = 0.13  # m, what a person reaches beyond the legs that the lidar sees


class StrictLoader(yaml.SafeLoader):
    """Refuses a key given twice, of which yaml would silently take the last."""


def mapping(loader: StrictLoader, node: yaml.MappingNode) -> dict:
    keys = [loader.construct_object(key) for key, _ in node.value]
    twice = {key for key in keys if keys.count(key) > 1}
    if twice:
        raise yaml.constructor.ConstructorError(
            None, None, f"given twice: {', '.join(sorted(twice))}", node.start_mark
        )
    return loader.construct_mapping(node, deep=True)


StrictLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, mapping)


def lidar_sources(costmap: str) -> dict:
    """What a costmap uses of the lidars, each with the limit of its layer and its own values."""
    parameters = yaml.safe_load(CONFIG.read_text())[costmap][costmap]["ros__parameters"]
    layers = [parameters[name] for name in parameters["plugins"]]
    return {
        name: (layer.get("max_obstacle_height", 2.0), layer[name])
        for layer in layers
        for name in layer.get("observation_sources", "").split()
        if layer[name]["topic"].startswith(("/scan", "/lidar"))
    }


def test_no_value_is_given_twice() -> None:
    yaml.load(CONFIG.read_text(), StrictLoader)


def test_a_value_given_twice_is_found() -> None:
    with pytest.raises(yaml.YAMLError, match="given twice: height"):
        yaml.load("scan: {height: 0.0, marking: true, height: 2.0}", StrictLoader)


@pytest.mark.parametrize("costmap", ["local_costmap", "global_costmap"])
def test_the_costmap_uses_what_the_lidar_sees(costmap: str) -> None:
    sources = lidar_sources(costmap)
    assert sources, "no lidar at all"
    for name, (layer_limit, source) in sources.items():
        # Nav2's default for a source is 0 for both.
        lowest, highest = (source.get(f"{end}_obstacle_height", 0.0) for end in ("min", "max"))
        assert lowest <= LIDAR_HEIGHT < min(highest, layer_limit), f"{name} drops every point"
        assert source.get("clearing", False), name
        # Only the merged scan marks: the lidars themselves also see the robot's own arm.
        assert source.get("marking", True) == (source["topic"] == "/scan"), name


@pytest.mark.parametrize("costmap", ["local_costmap", "global_costmap"])
def test_no_layer_listens_to_two_laser_scans(costmap: str) -> None:
    """Of different shapes they corrupt the memory of Nav2's obstacle layer."""
    scans = [s for _, s in lidar_sources(costmap).values() if s["data_type"] == "LaserScan"]
    assert len(scans) == 1


def test_the_lidars_clear_the_global_costmap_from_their_own_places() -> None:
    """The merged scan has gaps beside somebody, where the map's traces stopped the robot."""
    topics = {source["topic"] for _, source in lidar_sources("global_costmap").values()}
    assert topics == {"/scan", "/lidar_front/points", "/lidar_rear/points"}


@pytest.mark.parametrize("costmap", ["local_costmap", "global_costmap"])
def test_the_camera_is_inside_the_voxels(costmap: str) -> None:
    """From above them Nav2 clears nothing, and says so only in the log."""
    layer = yaml.safe_load(CONFIG.read_text())[costmap][costmap]["ros__parameters"]["voxel_layer"]
    assert layer["z_voxels"] <= 16, "more than Nav2 can store"
    top = layer["origin_z"] + layer["z_voxels"] * layer["z_resolution"]
    assert CAMERA_HEIGHT < layer["max_obstacle_height"] <= top


def test_an_occupied_start_does_not_end_the_goal() -> None:
    # nav2_msgs/action/ComputePathToPose: START_OCCUPIED = 205, beyond help for Nav2's own tree.
    tree = ET.parse(TREES / "navigate.xml")
    checks = [c for c in tree.iter("ScriptCondition") if c.get("code", "").endswith("== 205")]
    assert len(checks) == 2, "once to ask the planner again, once for the recoveries"
    plan_again = next(
        node
        for node in tree.iter("RecoveryNode")
        if node[0].tag == "Fallback" and checks[0] in list(node[1])
    )
    assert plan_again[1][-1].tag == "Wait"


def test_no_turn_on_the_spot_into_somebody() -> None:
    config = yaml.safe_load(CONFIG.read_text())
    spin = config["behavior_server"]["ros__parameters"]["spin"]
    assert spin["plugin"] == "rover_navigation::CarefulSpin"
    costmap = config["local_costmap"]["local_costmap"]["ros__parameters"]
    corner = max(math.hypot(*point) for point in yaml.safe_load(costmap["footprint"]))
    assert spin["turning_room"] >= corner + BODY_BEYOND_LEGS
    follow = config["controller_server"]["ros__parameters"]["FollowPath"]
    assert follow["plugin"] == "rover_navigation::CarefulTurn"
    assert follow["turning_room"] >= spin["turning_room"]


def test_a_path_is_kept_only_while_it_is_free_and_for_the_same_goal() -> None:
    keep = next(ET.parse(TREES / "navigate.xml").iter("ReactiveSequence"))
    assert [n.tag for n in keep.iter()][1:] == [
        "Inverter", "PathExpiringTimer", "Inverter", "GlobalUpdatedGoal", "IsPathValid"
    ]  # fmt: skip
    assert float(next(keep.iter("PathExpiringTimer")).get("seconds")) <= 3


def test_a_refused_turn_becomes_a_wait() -> None:
    recoveries = next(ET.parse(TREES / "navigate.xml").iter("RoundRobin"))
    names = [node.tag for node in recoveries]
    assert names[names.index("Spin") + 1] == "Wait", "RoundRobin goes on to the next one"


@pytest.mark.parametrize("costmap", ["local_costmap", "global_costmap"])
def test_low_things_stay_in_the_costmap(costmap: str) -> None:
    layer = yaml.safe_load(CONFIG.read_text())[costmap][costmap]["ros__parameters"]["voxel_layer"]
    assert "low_things" in layer["observation_sources"].split()
    source = layer["low_things"]
    assert source["marking"] and not source["clearing"]
    assert source["min_obstacle_height"] < 0.1 < source["max_obstacle_height"], "its height"


@pytest.mark.parametrize("tree", ["navigate.xml", "follow.xml"])
def test_the_grid_planner_is_asked_when_the_any_angle_one_finds_nothing(tree: str) -> None:
    fallbacks = ET.parse(TREES / tree).iter("Fallback")
    fallback = next(f for f in fallbacks if "ElseOnTheGrid" in f.get("name"))
    second = list(fallback.iter("ComputePathToPose"))[1]
    assert second.get("planner_id") == "Grid"
    plugins = yaml.safe_load(CONFIG.read_text())["planner_server"]["ros__parameters"]
    assert plugins["planner_plugins"] == ["GridBased", "Grid", "Near"]
    assert plugins["GridBased"]["plugin"].endswith("ThetaStarPlanner")


@pytest.mark.parametrize("tree", ["navigate.xml", "follow.xml"])
def test_no_planner_is_waited_for_without_a_limit(tree: str) -> None:
    root = ET.parse(TREES / tree)
    guarded = [node[0] for node in root.iter("AnswerInTime")]
    assert guarded and guarded == list(root.iter("ComputePathToPose"))
    planners = yaml.safe_load(CONFIG.read_text())["planner_server"]["ros__parameters"]
    slowest = max(planners[name].get("max_planning_time", 0.0) for name in ("Grid", "Near"))
    for node in root.iter("AnswerInTime"):
        assert float(node.get("seconds")) >= 5 * slowest and int(node.get("times")) > 1


def test_a_goal_that_is_blocked_on_the_map_is_looked_at_from_nearby() -> None:
    # Marks of somebody who has left stay on the map until the lidars see the place from nearby.
    tree = ET.parse(TREES / "navigate.xml")
    config = yaml.safe_load(CONFIG.read_text())
    planners = config["planner_server"]["ros__parameters"]
    planning = next(f for f in tree.iter("Fallback") if "ElseGoNearer" in f.get("name"))
    assert planning[-1][0].get("planner_id") == "Near", "asked last"
    layers = config["global_costmap"]["global_costmap"]["ros__parameters"]
    seen = [
        layers[layer][source]["raytrace_max_range"]
        for layer in ("obstacle_layer", "voxel_layer")
        for source in layers[layer]["observation_sources"].split()
        if layers[layer][source]["clearing"]
    ]
    tolerance = planners["Near"]["tolerance"]
    assert tolerance < min(seen), "it stops where the sensors do not clear the goal yet"
    # The place it stops at must not pass for the goal, but the one that "Grid" finds has to.
    reached = config["bt_navigator"]["ros__parameters"]["goal_reached_tol"]
    controller = config["controller_server"]["ros__parameters"]
    at_the_goal = planners["Grid"]["tolerance"] + controller["goal_checker"]["xy_goal_tolerance"]
    assert at_the_goal < reached < tolerance
    pipeline = next(tree.iter("PipelineSequence"))
    assert pipeline[-1].tag == "GoalReached", "checked after the path is driven"


def test_the_robot_gives_way_to_somebody_on_its_goal() -> None:
    tree = ET.parse(TREES / "navigate.xml")
    config = yaml.safe_load(CONFIG.read_text())
    assert "rover_tree_nodes" in config["bt_navigator"]["ros__parameters"]["plugin_lib_names"]
    assert "drive_on_heading" in config["behavior_server"]["ros__parameters"]["behavior_plugins"]
    pipeline = next(tree.iter("PipelineSequence"))
    assert pipeline[0][0].tag == "IsSomebodyOnGoal", "asked at every tick, also while it drives"
    give_way = next(tree.iter("IfThenElse"))
    asks = give_way[0][0]
    assert asks.attrib == pipeline[0][0].attrib, "stops and gives way for the same reason"
    ask = {k: float(asks.get(k)) for k in ("radius", "within", "hold")}
    # People stop 0.9 m before the robot. By then they have to be off the goal, or both wait.
    left = ask["radius"] + 0.1
    assert left + 0.9 < ask["hold"] < ask["within"]
    wait = next(give_way.iter("WaitUntilGoalIsFree"))
    assert float(wait.get("radius")) == ask["radius"]
    room = next(give_way.iter("HasPersonRoom"))
    # Waiting helps only from where they walk on, and does not end at once.
    assert 0.9 < float(wait.get("least")) < float(room.get("least")) < ask["hold"] - ask["radius"]
    assert not [*give_way[0].iter("Spin"), *give_way[1].iter("Spin")], "no turning beside somebody"
    forgotten = [
        n.get("service_name").split("/")[0] for n in give_way[1].iter("ClearEntireCostmap")
    ]
    assert forgotten == ["global_costmap", "local_costmap"]


def test_whoever_asks_for_a_path_names_a_planner() -> None:
    # With more than one planner the server refuses a request that names none.
    clients = [
        source
        for source in CONFIG.parents[2].glob("*/rover_*/*.py")
        if "ComputePathToPose.Goal(" in source.read_text()
    ]
    assert clients
    for source in clients:
        for request in source.read_text().split("ComputePathToPose.Goal(")[1:]:
            assert 'planner_id="Grid"' in request[:200], source


def test_the_switches_for_people_reach_both_costmaps() -> None:
    """A path that is misspelt in the launch file would change nothing, without a word."""
    launch = pytest.importorskip("launch")
    pytest.importorskip("nav2_common")
    file = runpy.run_path(str(CONFIG.parents[1] / "launch/navigation.launch.py"))
    declared = {a.name for a in file["generate_launch_description"]().get_launch_arguments()}
    switches = ("predict_people", "forget_traces")
    assert declared.issuperset(switches)

    untouched = yaml.safe_load(CONFIG.read_text())
    for costmap in ("local_costmap", "global_costmap"):
        layers = untouched[costmap][costmap]["ros__parameters"]
        del layers["people_layer"]["enabled"], layers["voxel_layer"]["forget_traces"]

    for value in ("true", "false"):
        switched = []
        context = launch.LaunchContext()
        context.launch_configurations.update(dict.fromkeys(switches, value))
        parameters = yaml.safe_load(Path(file["nav2_parameters"]().perform(context)).read_text())
        for costmap in ("local_costmap", "global_costmap"):
            layers = parameters[costmap][costmap]["ros__parameters"]
            assert layers["people_layer"]["enabled"] is (value == "true")
            assert layers["voxel_layer"]["forget_traces"] is (value == "true")
            # Inflation spreads obstacles only; what is painted before it would be painted over.
            assert layers["plugins"].index("people_layer") > layers["plugins"].index(
                "inflation_layer"
            )
            switched.append((layers["people_layer"], "enabled"))
            switched.append((layers["voxel_layer"], "forget_traces"))
        for layer, switch in switched:
            del layer[switch]
        assert parameters == untouched, "something else changed too"
