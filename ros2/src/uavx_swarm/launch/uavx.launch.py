"""UAV-X Stage 2 - one launch file for every level.

    ros2 launch uavx_swarm uavx.launch.py scenario:=level4 [gui:=true] [run_dir:=...]

Reads the scenario (uavx_swarm/config/<scenario>.yaml) and starts:
  * Gazebo Harmonic server (+ GUI if gui:=true) with the uavx_disaster world
  * /clock from Gazebo (throttled to 100 Hz) - ArduPilot and every node run on sim time
  * per UAV: ArduPilot SITL (lock-step JSON), MAVProxy, the uavx_quad model, its
    ros_gz bridge (camera, rangefinder, GPS, baro, mag, ground truth) - via
    ardupilot_gz_bringup robots/robot.launch.py; one shared micro-ROS agent
  * the uavx_swarm nodes listed under `components:` in the scenario (pov:=false skips the
    drone point-of-view window, pov_viewer)
The run ends when the referee (mission_monitor) or bench_check exits.
"""
import os
import re
import sys
import yaml
from datetime import datetime

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from uavx_swarm.common import load_scenario, origin, resolve_scenario
from uavx_swarm.practice_world import (lighten_scenery, practice_landing_feet, simplify_tree_visuals,
                                       tune_ground_friction, tune_vehicle_sensors)
from uavx_swarm.radio_model import r_comm_override
from uavx_swarm.sitl_storage import prepare_namespaces
from uavx_swarm.world_map import WorldMap

PRACTICE_SCENARIOS = ("level5", "gc1")

PER_UAV = {"bench_check", "companion", "poi_detector"}
SINGLETONS = ["radio_net", "gcs", "scenario_manager", "control_panel", "pov_viewer", "mission_monitor"]
ENDS_RUN = {"bench_check", "mission_monitor"}


def _prepare_run_dir(run_dir: str, scenario: dict) -> str:
    if not run_dir:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        run_dir = os.path.join(os.path.expanduser("~/uavx_runs"), f"level{scenario['level']}_{stamp}")
    run_dir = os.path.abspath(os.path.expanduser(run_dir))
    os.makedirs(os.path.join(run_dir, "models"), exist_ok=True)
    return run_dir


def _vehicle_sdf(uav: dict, run_dir: str, base_model: str, sensors: dict | None = None) -> str:
    src = os.path.join(get_package_share_directory("uavx_gazebo"), "models", "uavx_quad", "model.sdf")
    with open(src, encoding="utf-8") as fh:
        sdf = fh.read()
    # sdformat_urdf cannot resolve package:// in an SDF include. Use the installed
    # ROS package path so robot_state_publisher and Gazebo load the same airframe.
    sdf = sdf.replace("package://ardupilot_gazebo/models/iris_with_standoffs", base_model, 1)
    rgba = " ".join(f"{c:.3f}" for c in list(uav["color"])[:3]) + " 1"
    sdf = sdf.replace("0.1 0.6 1.0 1", rgba)
    sdf = tune_vehicle_sensors(sdf, sensors)          # scenario `sensors:` block
    if not uav.get("camera", True):
        sdf = re.sub(r'<sensor name="survey_camera".*?</sensor>', "", sdf, flags=re.S)
    if not uav.get("rangefinder", True):
        sdf = re.sub(r'<sensor name="rangefinder".*?</sensor>', "", sdf, flags=re.S)
    path = os.path.join(run_dir, "models", f"{uav['id']}.sdf")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(sdf)
    return path


def _ap_params_file(scenario: dict, run_dir: str) -> str | None:
    """A scenario's own ArduPilot parameters, written as one extra .parm loaded last.

    The organisers recommend 10 m/s rather than fixing it (Q12), and the early levels are
    scored against 5 m/s, so the speed cannot be a constant in uavx_quad.parm. A scenario
    says what it needs - `ap_params: {WP_SPD: 10, LOIT_SPEED_MS: 10}` - and SITL loads it
    after the shared file, so the last word belongs to the scenario being run.
    """
    params = scenario.get("ap_params") or {}
    if not params:
        return None
    path = os.path.join(run_dir, "scenario.parm")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(f"# ArduPilot parameters from scenario '{scenario['name']}' (ap_params:)\n")
        for key, value in params.items():
            fh.write(f"{key} {value}\n")
    return path


def _world_file(scenario: dict, run_dir: str) -> str:
    """The world to load: the base world, plus the scenario's 3-D map, plus a physics override."""
    world = os.path.join(get_package_share_directory("uavx_gazebo"), "worlds", f"{scenario['world']}.sdf")
    step = scenario.get("physics_step_s")
    if not step and not scenario.get("map"):
        return world
    path = os.path.join(run_dir, f"{scenario['world']}.sdf")
    if scenario.get("map"):
        WorldMap.load(scenario["map"]).write_world(world, path)
    else:
        with open(world, encoding="utf-8") as fh, open(path, "w", encoding="utf-8") as out:
            out.write(fh.read())
    if step:
        with open(path, encoding="utf-8") as fh:
            text = fh.read()
        text = re.sub(r"<max_step_size>[^<]*</max_step_size>", f"<max_step_size>{step}</max_step_size>", text)
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(text)
    return path


def _launch(context):
    scenario_arg = LaunchConfiguration("scenario").perform(context)
    scenario_path = resolve_scenario(scenario_arg)
    scenario = load_scenario(scenario_path)
    run_dir = _prepare_run_dir(LaunchConfiguration("run_dir").perform(context), scenario)
    base_model = os.path.join(get_package_share_directory("ardupilot_gazebo"), "models", "iris_with_standoffs")
    practice = LaunchConfiguration("realtime_practice").perform(context).lower() in ("1", "true")
    flat_contacts = practice and scenario_arg == "gc1"
    spare = LaunchConfiguration("practice_spare").perform(context).lower() in ("1", "true")
    if spare and not practice:
        raise ValueError("The reserve aircraft requires realtime_practice")
    if practice:
        if scenario_arg not in PRACTICE_SCENARIOS:
            raise ValueError(f"Real-time practice requires scenario:= one of {PRACTICE_SCENARIOS}")
        scenario["physics_step_s"] = 0.004
        scenario["ap_params"]["SCHED_LOOP_RATE"] = 125
        # Practice keeps the scenario's pad charge (90 s on the launch pad).
        if spare:
            if scenario_arg != "level5":
                raise ValueError("The reserve aircraft is a Level 5 practice option")
            scenario["name"] = "forest_5_uavs_with_reserve"
            scenario["uavs"].append({
                "id": "uav6", "sysid": 6, "instance": 5, "pad_m": [-380.0, 32.0],
                "cruise_alt_m": 50.0, "color": [0.45, 0.65, 0.95], "reserve": True,
            })
        base_model = practice_landing_feet(base_model, run_dir, flat_contact=flat_contacts)
    r_comm = r_comm_override()
    if r_comm is not None:
        # Every node reads R_COMM from the environment too; this records it with the run.
        scenario["radio"] = dict(scenario.get("radio") or {}, max_range_m=r_comm)
    if practice or r_comm is not None:
        scenario_path = os.path.join(run_dir, "practice.yaml" if practice else "scenario.yaml")
        with open(scenario_path, "w", encoding="utf-8") as fh:
            yaml.safe_dump(scenario, fh, sort_keys=False)
    gui = LaunchConfiguration("gui").perform(context).lower() in ("1", "true", "yes")
    headless = LaunchConfiguration("headless_rendering").perform(context).lower() in ("1", "true", "yes")
    pov = LaunchConfiguration("pov").perform(context).lower() in ("1", "true", "yes")
    # SITL writes eeprom.bin / logs into its working directory: keep each run separate,
    # so parameters from an earlier run never leak into this one.
    os.chdir(run_dir)

    pkg_bringup = get_package_share_directory("ardupilot_gz_bringup")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    pkg_sitl = get_package_share_directory("ardupilot_sitl")
    pkg_gazebo = get_package_share_directory("uavx_gazebo")
    prepare_namespaces(os.path.join(get_package_prefix("ardupilot_sitl"), "bin", "arducopter"),
                       run_dir, scenario["uavs"])

    world_path = _world_file(scenario, run_dir)
    if flat_contacts:
        tune_ground_friction(world_path)
    scenery = scenario.get("scenery") or {}
    light = {}
    if scenery and scenario.get("map"):
        # Thin, flatten and merge the forest scenery to the same forest every node plans with.
        forest = WorldMap.for_scenario(scenario)
        light = lighten_scenery(world_path, keep_trees=forest.canopy.trees if scenery.get("max_trees") else None,
                                single_grass_tile=bool(scenery.get("single_grass_tile", True)),
                                merge_posts=bool(scenery.get("merge_posts", True)))
    if practice or scenery.get("simple_trees"):
        simplify_tree_visuals(world_path)
    actions = [
        LogInfo(msg=f"UAV-X level {scenario['level']} '{scenario['name']}' -> run dir {run_dir}"),
        SetEnvironmentVariable("UAVX_RUN_DIR", run_dir),
    ]
    if light:
        actions.append(LogInfo(msg=f"light scenery: {light}"))
    if r_comm is not None:
        actions.append(LogInfo(msg=f"R_COMM = {r_comm:g} m (environment override)"))

    gz_args = f"-s -r -v2 {world_path}" + (" --headless-rendering" if headless else "")
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items()))
    if gui:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": "-g -v1"}.items()))

    if practice:
        actions.append(ExecuteProcess(
            cmd=[sys.executable, "-m", "uavx_swarm.practice_pacing", scenario["world"]], output="log"))

    # Sim clock: Gazebo publishes every 1 ms step; 100 Hz is plenty for ROS timers.
    actions.append(Node(package="ros_gz_bridge", executable="parameter_bridge", name="clock_bridge",
                        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
                        remappings=[("/clock", "/gz_clock")], output="log"))
    actions.append(Node(package="topic_tools", executable="throttle", name="clock_throttle",
                        arguments=["messages", "/gz_clock", "100", "/clock"], output="log"))

    parm_files = [
        os.path.join(pkg_sitl, "config", "default_params", "copter.parm"),
        os.path.join(pkg_sitl, "config", "default_params", "dds_udp.parm"),
        os.path.join(pkg_sitl, "config", "default_params", "dds_use_ns.parm"),
        os.path.join(pkg_gazebo, "config", "uavx_quad.parm"),
    ]
    scenario_parm = _ap_params_file(scenario, run_dir)
    if scenario_parm:
        parm_files.append(scenario_parm)
        actions.append(LogInfo(msg=f"scenario ArduPilot parameters: {scenario['ap_params']}"))
    defaults = ",".join(parm_files)
    # The JSON backend reports each pad as a displacement from the world origin.
    # SITL must use that same origin when converting it to a simulated GPS fix.
    frame = origin()
    sitl_home = f"{frame['latitude_deg']},{frame['longitude_deg']},{frame['elevation_m']},0"
    bridge_cfg = os.path.join(pkg_gazebo, "config", "uavx_quad_bridge.yaml")
    for uav in scenario["uavs"]:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_bringup, "launch", "robots", "robot.launch.py")),
            launch_arguments={
                "namespace": uav["id"],
                "robot_name": uav["id"],
                "world_name": scenario["world"],
                "sdf_file": _vehicle_sdf(uav, run_dir, base_model, scenario.get("sensors")),
                "bridge_config_file": bridge_cfg,
                "defaults": defaults,
                "home": sitl_home,
                "instance": str(uav["instance"]),
                "sysid": str(uav["sysid"]),
                "use_instance_dir": "True",
                "use_dds_agent": "True" if uav["instance"] == 0 else "False",
                "use_gz_tf": "false",
                "x": str(uav["pad_m"][0]),
                "y": str(uav["pad_m"][1]),
                "z": "0.195",
                "Y": "0.0",
            }.items()))

    common = {"use_sim_time": True, "scenario": scenario_path, "run_dir": run_dir,
              "seed": int(LaunchConfiguration("seed").perform(context))}
    components = scenario["components"]
    enders = []
    for comp in components:
        if comp in PER_UAV:
            for uav in scenario["uavs"]:
                node = Node(package="uavx_swarm", executable=comp, name=comp, namespace=uav["id"],
                            parameters=[dict(common, uav_id=uav["id"])], output="screen",
                            emulate_tty=True)
                actions.append(node)
                if comp in ENDS_RUN:
                    enders.append(node)
    for comp in SINGLETONS:
        if comp == "pov_viewer" and not pov:
            continue                      # pov:=false
        if comp in components:
            node = Node(package="uavx_swarm", executable=comp, name=comp,
                        parameters=[common], output="screen", emulate_tty=True)
            actions.append(node)
            if comp in ENDS_RUN:
                enders.append(node)
    for node in enders:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=node,
            on_exit=[LogInfo(msg=f"UAV-X run finished - results in {run_dir}"),
                     EmitEvent(event=Shutdown(reason="level finished"))])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="level0",
                              description="Scenario name in uavx_swarm/config (level0..level4) or a YAML path"),
        DeclareLaunchArgument("gui", default_value="false", description="Open the Gazebo GUI"),
        DeclareLaunchArgument("realtime_practice", default_value="false",
                              description="Use the Level 5 real-time practice physics and scenery"),
        DeclareLaunchArgument("practice_spare", default_value="false",
                              description="Stage a reserve UAV for Level 5 practice"),
        DeclareLaunchArgument("pov", default_value="true",
                              description="Open the drone point-of-view window (scenarios that list pov_viewer)"),
        DeclareLaunchArgument("headless_rendering", default_value="false",
                              description="EGL rendering without a display (Docker / CI)"),
        DeclareLaunchArgument("run_dir", default_value="",
                              description="Where logs go (default ~/uavx_runs/level<N>_<time>)"),
        DeclareLaunchArgument("seed", default_value="-1",
                              description="Seed for the PoI field / radio fading (-1 = scenario's seed, "
                                          "or a fresh random one if it says 'random')"),
        OpaqueFunction(function=_launch),
    ])
