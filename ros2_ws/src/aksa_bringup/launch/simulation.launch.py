import math
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


LEFTOVER_NAMES = {"ruby": "Gazebo", "px4": "PX4", "MicroXRCEAgent": "the XRCE-DDS agent"}


def refuse_if_running(context):
    """A second simulation beside a leftover one shares Gazebo's transport name: PX4 then loses its sensors
    and floods the terminal. So do not start while parts of an earlier run are alive."""
    found = []
    for line in subprocess.run(["ps", "-eo", "pid,comm", "--no-headers"], capture_output=True, text=True).stdout.splitlines():
        pid, _, name = line.strip().partition(" ")
        if name.strip() in LEFTOVER_NAMES:
            found.append(f"{pid} ({LEFTOVER_NAMES[name.strip()]})")
    if found:
        raise RuntimeError(
            "A simulation is still running: " + ", ".join(found) + ". Stop it first, otherwise both runs share "
            "one Gazebo and PX4 loses its sensors. Try: pkill -INT -f 'ros2 launch aksa_bringup', then "
            "kill any of these pids that remain (kill -9 for ruby).")
    return []


def generate_launch_description():
    # Path to PX4 Autopilot directory
    px4_dir = "/root/workspace/PX4-Autopilot"
    px4_rootfs = px4_dir + "/build/px4_sitl_default/rootfs"

    # Spawn the plane facing the first waypoint, otherwise it ground-rolls through a long turn
    # (through the trees) before it heads there. WP0 is the (x_min, y_min) corner of
    # coverage_planner's search area, NED (north, east) relative to the spawn point; keep in sync.
    # Gazebo is ENU, so the yaw is measured from east (+x) toward north (+y). The z of 0.246 m is
    # rc_cessna's own ground clearance, which PX4_GZ_MODEL_POSE would otherwise replace.
    first_wp_north, first_wp_east = 100.0, -150.0
    spawn_yaw = math.atan2(first_wp_north, first_wp_east)
    spawn_pose = f"0,0,0.246,0,0,{spawn_yaw:.4f}"

    def site_value(field):
        return PythonExpression(["__import__('aksa_ground_station.geo', fromlist=['g']).home_value('",
                                 LaunchConfiguration("site"), "', '", field, "')"])

    gui_args_arg = DeclareLaunchArgument(
        "gui_args",
        default_value="",
        description="Extra options for the Gazebo window (gz sim -g), e.g. '--render-engine-gui ogre'",
    )

    site_arg = DeclareLaunchArgument(
        "site",
        default_value="campus_lawn",
        description="Real place of the spawn point near Yildiz Technical University (aksa_ground_station/"
        "sites.json: campus_lawn, campus_stadium, teknopark_slope, north_campus); 'none' = PX4's default "
        "home and no map background. The Gazebo forest is not the real terrain there.",
    )

    # Set default airframe to fixed-wing (gz_rc_cessna)
    vehicle_arg = DeclareLaunchArgument(
        "vehicle",
        default_value="gz_rc_cessna",
        description="PX4 airframe model to simulate in Gazebo",
    )
    world_arg = DeclareLaunchArgument(
        "world",
        default_value="aksa_forest",
        description="Scenario in aksa_bringup/worlds: aksa_forest (default), aksa_forest_unseen (people the"
        " classifier never saw), aksa_forest_mixed (6 people incl. a prone survivor, 10 animals),"
        " aksa_forest_hills, aksa_campus (<world>.sdf, .scenario.json and .terrain.json)",
    )
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Skip the Gazebo GUI",
    )
    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="true",
        description="Start RViz with the AKSA config (coverage path + both camera views)",
    )
    area_arg = DeclareLaunchArgument(
        "area",
        default_value="",
        description="Search polygon as 'x,y;x,y;...' in NED metres from the spawn point "
        "(north, east); empty = the default rectangle. It can also be drawn in RViz.",
    )
    gimbal_arg = DeclareLaunchArgument(
        "gimbal",
        default_value="nadir",
        description="Camera gimbal mode: nadir (stabilised, looks straight down) or fixed (as the old body-fixed camera)",
    )
    perception_arg = DeclareLaunchArgument(
        "perception",
        default_value="true",
        description="Start perception_node (finds and classifies people and animals)",
    )
    ground_station_arg = DeclareLaunchArgument(
        "ground_station",
        default_value="auto",
        description="Operator ground station window (PyQt5, aksa_ground_station): auto = start it unless "
        "headless:=true, true = always, false = never",
    )
    gcs_heartbeat_arg = DeclareLaunchArgument(
        "gcs_heartbeat",
        default_value="true",
        description="Send stand-in ground-station heartbeats to PX4 (it does not arm without a ground station); "
        "uses PX4's offboard link, so QGroundControl can run at the same time",
    )
    world = LaunchConfiguration("world")
    world_sdf = PathJoinSubstitution([FindPackageShare("aksa_bringup"), "worlds", [world, ".sdf"]])
    models_dir = PathJoinSubstitution([FindPackageShare("aksa_bringup"), "models"])
    scenario = PathJoinSubstitution(
        [FindPackageShare("aksa_bringup"), "worlds", [world, ".scenario.json"]]
    )

    terrain = PathJoinSubstitution(
        [FindPackageShare("aksa_bringup"), "worlds", [world, ".terrain.json"]]
    )

    # PX4's own Gazebo and our gz-transport clients must share one interface, otherwise they
    # do not discover each other (PX4's gz_bridge runs with GZ_IP=127.0.0.1).
    gz_ip = SetEnvironmentVariable("GZ_IP", "127.0.0.1")

    # 1. MicroXRCE-DDS Agent
    xrce_agent = ExecuteProcess(
        cmd=["MicroXRCEAgent", "udp4", "-p", "8888"], output="screen"
    )

    # 2. Gazebo server with our world. PX4's gz_env.sh provides the model/plugin paths and PX4's
    #    server.config (sensors/ogre2, imu, ...). The worlds in PX4's own folder are loaded by
    #    PX4 itself; ours lives in this package, so PX4 runs in standalone mode and attaches.
    gazebo = ExecuteProcess(
        cmd=[
            "bash",
            "-c",
            [
                ". ", px4_rootfs, "/gz_env.sh && export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:", models_dir,
                " && exec gz sim -r -s --verbose=1 ", world_sdf,
            ],
        ],
        cwd=px4_rootfs,
        output="screen",
    )
    # The GUI opens only after PX4 has spawned the plane: one that is still loading the forest at
    # that moment never receives the new model, so the plane is missing from its view. It opens
    # anyway after 120 tries so that a failed spawn can still be inspected.
    gazebo_gui = ExecuteProcess(
        cmd=[
            "bash",
            "-c",
            [
                "for i in $(seq 120); do timeout 5 gz model --list 2>/dev/null | grep -q rc_cessna_0"
                " && break; sleep 1; done; exec gz sim -g ",
                LaunchConfiguration("gui_args"),
            ],
        ],
        condition=UnlessCondition(LaunchConfiguration("headless")),
        output="log",
    )

    # Third-person chase camera in the Gazebo GUI. PX4's own one-off follow request is disabled below
    # (PX4_GZ_NO_FOLLOW) so that it cannot override this one.
    gui_follow = Node(
        package="aksa_bringup",
        executable="gui_follow",
        name="gui_follow",
        condition=UnlessCondition(LaunchConfiguration("headless")),
        output="screen",
    )

    # 3. PX4 SITL: waits for the running Gazebo world, spawns the vehicle into it.
    px4_sitl = ExecuteProcess(
        cmd=["make", "px4_sitl", LaunchConfiguration("vehicle")],
        cwd=px4_dir,
        additional_env={
            "PX4_GZ_STANDALONE": "1",
            "PX4_GZ_NO_FOLLOW": "1",
            # the name inside the file, which is the same in every generated world
            "PX4_GZ_WORLD": "aksa_forest",
            "PX4_GZ_MODEL_POSE": spawn_pose,
            "PX4_GZ_MODELS": px4_dir + "/Tools/simulation/gz/models",
            "PX4_GZ_WORLDS": px4_dir + "/Tools/simulation/gz/worlds",
            # While the planner flies the plane (Offboard, bit 2), ignore the loss of manual
            # control and of the ground station link: both come from QGroundControl, which can
            # go silent for 10 s on this machine and then set off a return-to-launch.
            # PX4 keeps these values in its saved parameters.
            "PX4_PARAM_COM_RCL_EXCEPT": "4",
            "PX4_PARAM_COM_DLL_EXCEPT": "4",
            # Where the spawn point lies on the real Earth (px4-rc.gzsim moves Gazebo's world origin there;
            # all three must be set, empty = PX4's default). Sites: aksa_ground_station/sites.json.
            "PX4_HOME_LAT": site_value("lat"),
            "PX4_HOME_LON": site_value("lon"),
            "PX4_HOME_ALT": site_value("alt"),
        },
        output="screen",
    )

    # 4. Moves the human/animal models along the scenario schedule (ground truth)
    entity_mover = Node(
        package="aksa_bringup",
        executable="entity_mover",
        name="entity_mover",
        parameters=[{"scenario": scenario}],
        output="screen",
    )

    # 5. Gazebo camera topics -> ROS 2 images (ros_gz_bridge is the wrong Gazebo release here)
    camera_bridge = Node(
        package="aksa_bringup",
        executable="gz_camera_bridge",
        name="gz_camera_bridge",
        output="screen",
    )

    # 6. RViz: coverage path, waypoint, drone and both camera views.
    #    The planner's markers use frame "odom" but nothing publishes it; an identity map->odom
    #    transform makes the frame exist so RViz's Global Status stays OK.
    odom_frame = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="odom_frame",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="log",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", PathJoinSubstitution([FindPackageShare("aksa_bringup"), "config", "aksa.rviz"])],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="log",
    )

    # 7. Custom AKSA Core Telemetry Node
    telemetry_node = Node(
        package="aksa_core",
        executable="vehicle_telemetry",
        name="vehicle_telemetry_node",
        output="screen",
    )

    # Look for the node definition for the old controller and replace it:
    coverage_planner_node = Node(
        package="aksa_core",
        executable="mission_manager",
        name="mission_manager",
        parameters=[{"area": LaunchConfiguration("area")}],
        output="screen",
    )
    # 8. Detections from the cameras on /aksa/detections. aksa_perception depends on this
    #    package (terrain), so package.xml does not list it: that would be a dependency cycle.
    gimbal_controller = Node(
        package="aksa_bringup",
        executable="gimbal_controller",
        name="gimbal_controller",
        parameters=[{"mode": LaunchConfiguration("gimbal"), "terrain": terrain}],
        output="screen",
    )
    perception_node = Node(
        package="aksa_perception",
        executable="perception_node",
        name="perception_node",
        parameters=[{"terrain": terrain}],
        condition=IfCondition(LaunchConfiguration("perception")),
        output="screen",
    )

    ground_station = Node(
        package="aksa_ground_station",
        executable="ground_station",
        name="ground_station_window",
        arguments=["--site", LaunchConfiguration("site")],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration("ground_station"), "' == 'true' or ('",
            LaunchConfiguration("ground_station"), "' == 'auto' and '",
            LaunchConfiguration("headless"), "' != 'true')"])),
        output="screen",
    )

    gcs_heartbeat = Node(
        package="aksa_bringup",
        executable="gcs_heartbeat",
        name="gcs_heartbeat",
        condition=IfCondition(LaunchConfiguration("gcs_heartbeat")),
        output="screen",
    )

    return LaunchDescription(
        [
            vehicle_arg,
            world_arg,
            headless_arg,
            rviz_arg,
            area_arg,
            perception_arg,
            ground_station_arg,
            gcs_heartbeat_arg,
            site_arg,
            gui_args_arg,
            gimbal_arg,
            OpaqueFunction(function=refuse_if_running),
            gz_ip,
            xrce_agent,
            gazebo,
            gazebo_gui,
            gui_follow,
            px4_sitl,
            entity_mover,
            camera_bridge,
            odom_frame,
            rviz,
            telemetry_node,
            coverage_planner_node,
            gimbal_controller,
            perception_node,
            ground_station,
            gcs_heartbeat,
        ]
    )
