"""
main.py - CARLA autonomous lane following, step 3

This version fixes the Stanley steering behavior:
1. Corrected cross-track steering sign.
2. Uses a target waypoint ahead of the nearest waypoint.
3. Limits and smooths steering.
4. Lower default target speed for controller testing.

Recommended first run:
python main.py --town Town03 --spawn-index 0 --target-speed 20 --duration 60
"""

import argparse
import math
import random
import time

import carla

from controllers.pid_controller import PIDSpeedController
from controllers.stanley_controller import StanleyController
from sensors.collision_sensor import CollisionSensor
from sensors.lane_invasion_sensor import LaneInvasionSensor
from evaluation.driving_metrics import DrivingMetrics
from evaluation.csv_logger import CSVExperimentLogger
from planning.turn_speed_planner import TurnSpeedPlanner
from perception.obstacle_detector import ObstacleDetector
from perception.traffic_spawner import spawn_vehicle_ahead
from perception.background_traffic_spawner import spawn_background_vehicles, destroy_background_vehicles
from perception.traffic_light_handler import TrafficLightHandler


def get_speed_kmh(vehicle):
    velocity = vehicle.get_velocity()
    speed_mps = math.sqrt(velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2)
    return speed_mps * 3.6


def normalize_angle_degrees(angle):
    while angle > 180.0:
        angle -= 360.0

    while angle < -180.0:
        angle += 360.0

    return angle


def preview_branch_endpoint(candidate_waypoint, preview_distance=18.0, step_meters=2.0):
    """
    Follow a candidate branch for a short distance and return the preview endpoint.

    This helps classify left/right/straight at junctions more reliably than using
    only the immediate next waypoint.
    """
    current = candidate_waypoint
    steps = int(preview_distance / step_meters)

    for _ in range(steps):
        next_points = current.next(step_meters)

        if not next_points:
            break

        # After choosing a branch, continue as straight as possible.
        current_yaw = current.transform.rotation.yaw

        def yaw_difference(candidate):
            candidate_yaw = candidate.transform.rotation.yaw
            return abs(normalize_angle_degrees(candidate_yaw - current_yaw))

        current = min(next_points, key=yaw_difference)

    return current


def choose_next_waypoint_by_command(
    current_waypoint,
    next_waypoints,
    junction_command,
    preview_distance=18.0,
    step_meters=2.0,
    route_debug=False
):
    """
    Choose the next waypoint according to a high-level junction command.

    Improvement over Step 12:
    Instead of deciding left/right only by yaw delta of the immediate waypoint,
    this function previews each candidate branch forward, then checks where that
    branch ends relative to the current waypoint's right vector.

    In CARLA/Unreal coordinates the sign conventions can be confusing, so this
    geometric method is usually more reliable:

    - left branch: most negative projection on current right vector
    - right branch: most positive projection on current right vector
    - straight branch: smallest absolute yaw change
    """
    if not next_waypoints:
        return None

    current_location = current_waypoint.transform.location
    current_yaw = current_waypoint.transform.rotation.yaw
    right_vector = current_waypoint.transform.get_right_vector()

    candidates = []

    for index, waypoint in enumerate(next_waypoints):
        endpoint = preview_branch_endpoint(
            waypoint,
            preview_distance=preview_distance,
            step_meters=step_meters
        )

        endpoint_location = endpoint.transform.location
        dx = endpoint_location.x - current_location.x
        dy = endpoint_location.y - current_location.y

        # Projection on the waypoint right vector.
        # Negative = left side, positive = right side.
        lateral_score = dx * right_vector.x + dy * right_vector.y

        yaw_delta = normalize_angle_degrees(endpoint.transform.rotation.yaw - current_yaw)

        candidates.append({
            "index": index,
            "waypoint": waypoint,
            "endpoint": endpoint,
            "lateral_score": lateral_score,
            "yaw_delta": yaw_delta
        })

    if route_debug:
        print("")
        print("JUNCTION CANDIDATES:")
        print("current road_id={} lane_id={} yaw={:.2f}".format(
            current_waypoint.road_id,
            current_waypoint.lane_id,
            current_yaw
        ))

        for candidate in candidates:
            print(
                "  candidate={} road_id={} lane_id={} yaw_delta={:+.2f} lateral_score={:+.2f}".format(
                    candidate["index"],
                    candidate["waypoint"].road_id,
                    candidate["waypoint"].lane_id,
                    candidate["yaw_delta"],
                    candidate["lateral_score"]
                )
            )

    if junction_command == "left":
        chosen = min(candidates, key=lambda item: item["lateral_score"])

    elif junction_command == "right":
        chosen = max(candidates, key=lambda item: item["lateral_score"])

    else:
        chosen = min(candidates, key=lambda item: abs(item["yaw_delta"]))

    if route_debug:
        print(
            "Selected junction command='{}' -> candidate={} yaw_delta={:+.2f} lateral_score={:+.2f}".format(
                junction_command,
                chosen["index"],
                chosen["yaw_delta"],
                chosen["lateral_score"]
            )
        )
        print("")

    return chosen["waypoint"]


def generate_forward_route(
    start_waypoint,
    route_length_meters=150.0,
    step_meters=2.0,
    junction_command="straight",
    max_junction_decisions=1,
    branch_preview_distance=18.0,
    route_debug=False
):
    """
    Generate a forward route from the starting waypoint.

    At the first real junction branch, choose according to:
    - straight
    - left
    - right

    This route planner is still simple, but it is better for controlled project
    scenarios than always choosing the smallest yaw change.
    """
    route = [start_waypoint]
    current_waypoint = start_waypoint
    junction_decisions_used = 0

    number_of_steps = int(route_length_meters / step_meters)

    for step_index in range(number_of_steps):
        next_waypoints = current_waypoint.next(step_meters)

        if not next_waypoints:
            break

        command_to_use = "straight"

        # In CARLA, a branching junction is visible when next() returns several options.
        if (
            len(next_waypoints) > 1
            and junction_command in ("left", "right")
            and junction_decisions_used < max_junction_decisions
        ):
            command_to_use = junction_command
            junction_decisions_used += 1

            if route_debug:
                print(
                    "Junction branch found at route step {}. Applying command '{}'.".format(
                        step_index,
                        command_to_use
                    )
                )

        elif len(next_waypoints) > 1 and route_debug:
            print(
                "Junction branch found at route step {}, using straight.".format(
                    step_index
                )
            )

        current_waypoint = choose_next_waypoint_by_command(
            current_waypoint,
            next_waypoints,
            command_to_use,
            preview_distance=branch_preview_distance,
            step_meters=step_meters,
            route_debug=route_debug and len(next_waypoints) > 1
        )

        route.append(current_waypoint)

    print(
        "Route generated with junction_command={} and junction_decisions_used={}.".format(
            junction_command,
            junction_decisions_used
        )
    )

    if junction_command in ("left", "right") and junction_decisions_used == 0:
        print(
            "WARNING: No junction branch was found for command '{}'. Try another spawn index or longer route.".format(
                junction_command
            )
        )

    return route


def draw_route(world, route, life_time=120.0):
    for index, waypoint in enumerate(route):
        location = carla.Location(
            x=waypoint.transform.location.x,
            y=waypoint.transform.location.y,
            z=waypoint.transform.location.z + 0.3
        )

        size = 0.08
        if index == 0:
            size = 0.25

        world.debug.draw_point(
            location,
            size=size,
            life_time=life_time
        )


def update_spectator_camera(world, vehicle):
    spectator = world.get_spectator()
    vehicle_transform = vehicle.get_transform()

    forward_vector = vehicle_transform.get_forward_vector()

    camera_location = vehicle_transform.location - forward_vector * 8.0
    camera_location.z += 4.0

    camera_rotation = carla.Rotation(
        pitch=-18.0,
        yaw=vehicle_transform.rotation.yaw,
        roll=0.0
    )

    spectator.set_transform(
        carla.Transform(camera_location, camera_rotation)
    )


def force_all_traffic_lights_red(world):
    """
    Force all traffic lights in the current CARLA world to red.

    This is a testing helper.
    It makes traffic light behavior deterministic so we can verify that
    the ego vehicle slows down and stops before a red light.
    """
    traffic_lights = world.get_actors().filter("traffic.traffic_light*")

    for traffic_light in traffic_lights:
        traffic_light.set_state(carla.TrafficLightState.Red)
        traffic_light.set_red_time(999.0)
        traffic_light.set_yellow_time(0.1)
        traffic_light.set_green_time(0.1)

        # freeze() exists in common CARLA versions, but keep try/except
        # so the project remains compatible with more builds.
        try:
            traffic_light.freeze(True)
        except Exception:
            pass

    print("Forced {} traffic lights to RED.".format(len(traffic_lights)))


def unfreeze_all_traffic_lights(world):
    """
    Unfreeze traffic lights at cleanup if they were frozen for testing.
    """
    traffic_lights = world.get_actors().filter("traffic.traffic_light*")

    for traffic_light in traffic_lights:
        try:
            traffic_light.freeze(False)
        except Exception:
            pass

    print("Unfroze {} traffic lights.".format(len(traffic_lights)))

def choose_vehicle_blueprint(world):
    blueprint_library = world.get_blueprint_library()

    preferred = blueprint_library.filter("vehicle.tesla.model3")
    if preferred:
        vehicle_blueprint = preferred[0]
    else:
        vehicle_blueprints = blueprint_library.filter("vehicle.*")
        vehicle_blueprints = [
            blueprint for blueprint in vehicle_blueprints
            if int(blueprint.get_attribute("number_of_wheels")) == 4
        ]
        vehicle_blueprint = random.choice(vehicle_blueprints)

    if vehicle_blueprint.has_attribute("role_name"):
        vehicle_blueprint.set_attribute("role_name", "ego")

    return vehicle_blueprint


def spawn_ego_vehicle(world, spawn_index=None):
    carla_map = world.get_map()
    spawn_points = carla_map.get_spawn_points()

    if not spawn_points:
        raise RuntimeError("No spawn points found in the current map.")

    if spawn_index is None:
        spawn_transform = random.choice(spawn_points)
    else:
        if spawn_index < 0 or spawn_index >= len(spawn_points):
            raise ValueError(
                "Invalid spawn index. Valid range is 0 to {}.".format(len(spawn_points) - 1)
            )
        spawn_transform = spawn_points[spawn_index]

    vehicle_blueprint = choose_vehicle_blueprint(world)

    spawn_transform = carla.Transform(
        carla.Location(
            x=spawn_transform.location.x,
            y=spawn_transform.location.y,
            z=spawn_transform.location.z + 0.5
        ),
        spawn_transform.rotation
    )

    vehicle = world.try_spawn_actor(vehicle_blueprint, spawn_transform)

    if vehicle is None:
        raise RuntimeError(
            "Failed to spawn ego vehicle. Try another spawn index or clear the map."
        )

    vehicle.set_simulate_physics(True)

    return vehicle, spawn_transform


def set_synchronous_mode(world, traffic_manager, enabled, fixed_delta_seconds=0.05):
    settings = world.get_settings()
    settings.synchronous_mode = enabled
    settings.fixed_delta_seconds = fixed_delta_seconds if enabled else None
    world.apply_settings(settings)

    if traffic_manager is not None:
        traffic_manager.set_synchronous_mode(enabled)


def wait_for_world(world, frames=5):
    for _ in range(frames):
        if world.get_settings().synchronous_mode:
            world.tick()
        else:
            world.wait_for_tick()


def align_vehicle_to_driving_waypoint(world, carla_map, vehicle):
    start_waypoint = carla_map.get_waypoint(
        vehicle.get_location(),
        project_to_road=True,
        lane_type=carla.LaneType.Driving
    )

    aligned_transform = carla.Transform(
        carla.Location(
            x=start_waypoint.transform.location.x,
            y=start_waypoint.transform.location.y,
            z=start_waypoint.transform.location.z + 0.5
        ),
        start_waypoint.transform.rotation
    )

    vehicle.set_transform(aligned_transform)
    vehicle.set_target_velocity(carla.Vector3D(0.0, 0.0, 0.0))
    vehicle.set_target_angular_velocity(carla.Vector3D(0.0, 0.0, 0.0))

    wait_for_world(world, frames=5)

    return start_waypoint


def apply_scenario_preset(args):
    """
    Apply predefined scenario presets.

    The preset sets several arguments automatically, but keeps user overrides
    for common values if the user explicitly supplied them in the command line.

    Known useful spawn points in Town03:
    - 0: starts before a roundabout, right lane
    - 1: straight road that reaches a T-intersection
    - 10: starts before a traffic-light intersection; next junction was used for left turn
    """
    if args.scenario == "manual":
        if args.scenario_name == "manual_test":
            args.scenario_name = "manual"
        return args

    if args.town is None:
        args.town = "Town03"

    if args.scenario == "lane_following":
        args.spawn_index = 1
        args.target_speed = 20.0
        args.duration = 60.0
        args.route_length = 150.0
        args.junction_command = "straight"
        args.scenario_name = "lane_following"

    elif args.scenario == "roundabout":
        args.spawn_index = 0
        args.target_speed = 12.0
        args.duration = 90.0
        args.route_length = 180.0
        args.junction_command = "straight"
        args.scenario_name = "roundabout_lane_following"

    elif args.scenario == "static_obstacle":
        args.spawn_index = 1
        args.target_speed = 30.0
        args.duration = 90.0
        args.route_length = 180.0
        args.enable_obstacle_detection = True
        args.spawn_test_obstacle = True
        args.obstacle_index = 35
        args.scenario_name = "static_obstacle"

    elif args.scenario == "red_light":
        args.spawn_index = 10
        args.target_speed = 20.0
        args.duration = 90.0
        args.route_length = 180.0
        args.enable_traffic_lights = True
        args.force_red_lights = True
        args.scenario_name = "red_light"

    elif args.scenario == "combined_safety":
        args.spawn_index = 10
        args.target_speed = 20.0
        args.duration = 90.0
        args.route_length = 220.0
        args.enable_obstacle_detection = True
        args.enable_traffic_lights = True
        args.force_red_lights = True
        args.spawn_test_obstacle = True
        args.obstacle_index = 35
        args.scenario_name = "combined_safety"

    elif args.scenario == "left_turn":
        args.spawn_index = 10
        args.target_speed = 20.0
        args.duration = 90.0
        args.route_length = 250.0
        args.junction_command = "left"
        args.enable_traffic_lights = True
        args.log_interval = 20
        args.scenario_name = "left_turn"

    elif args.scenario == "left_turn_conservative":
        args.spawn_index = 10
        args.target_speed = 20.0
        args.duration = 90.0
        args.route_length = 250.0
        args.junction_command = "left"
        args.enable_traffic_lights = True
        args.log_interval = 20
        args.sharp_turn_speed = 6.0
        args.medium_turn_speed = 9.0
        args.turn_lookahead = 0
        args.turn_stanley_k = 0.85
        args.turn_stanley_smoothing = 0.45
        args.scenario_name = "left_turn_conservative"

    elif args.scenario == "left_turn_red_light":
        args.spawn_index = 10
        args.target_speed = 12.0
        args.duration = 90.0
        args.route_length = 250.0
        args.junction_command = "left"
        args.enable_traffic_lights = True
        args.force_red_lights = True
        args.log_interval = 20
        args.scenario_name = "left_turn_red_light"

    elif args.scenario == "traffic":
        args.spawn_index = 1
        args.target_speed = 20.0
        args.duration = 90.0
        args.route_length = 220.0
        args.junction_command = "straight"
        args.enable_obstacle_detection = True
        args.spawn_background_traffic = True
        args.background_vehicles = 15
        args.scenario_name = "traffic"

    elif args.scenario == "traffic_red_light":
        args.spawn_index = 10
        args.target_speed = 20.0
        args.duration = 90.0
        args.route_length = 220.0
        args.junction_command = "straight"
        args.enable_obstacle_detection = True
        args.enable_traffic_lights = True
        args.force_red_lights = True
        args.spawn_background_traffic = True
        args.background_vehicles = 15
        args.scenario_name = "traffic_red_light"

    print("")
    print("Applied scenario preset: {}".format(args.scenario))
    print("Scenario name for CSV: {}".format(args.scenario_name))
    print("town={}, spawn_index={}, target_speed={}, route_length={}, junction_command={}".format(
        args.town,
        args.spawn_index,
        args.target_speed,
        args.route_length,
        args.junction_command
    ))
    print("features: obstacle_detection={}, traffic_lights={}, force_red_lights={}, spawn_test_obstacle={}, background_traffic={}, background_vehicles={}".format(
        args.enable_obstacle_detection,
        args.enable_traffic_lights,
        args.force_red_lights,
        args.spawn_test_obstacle,
        args.spawn_background_traffic,
        args.background_vehicles
    ))
    print("")

    return args


def print_available_scenarios():
    """
    Print scenario preset documentation.
    """
    print("")
    print("Available scenario presets:")
    print("")
    print("  manual")
    print("    No preset. Use command-line flags manually.")
    print("")
    print("  lane_following")
    print("    Spawn 1, straight road / T-intersection approach, basic lane following.")
    print("")
    print("  roundabout")
    print("    Spawn 0, starts before a roundabout in the right lane.")
    print("")
    print("  static_obstacle")
    print("    Spawn 1, obstacle detection enabled, static vehicle ahead.")
    print("")
    print("  red_light")
    print("    Spawn 10, traffic-light handling enabled, all lights forced red.")
    print("")
    print("  combined_safety")
    print("    Spawn 10, obstacle + traffic-light handling, forced red lights, static obstacle.")
    print("")
    print("  left_turn")
    print("    Spawn 10, route command left, traffic-light handling, turn speed planning + turn-aware Stanley.")
    print("")
    print("  left_turn_conservative")
    print("    Spawn 10, left turn with traffic-light handling and conservative steering/speed parameters.")
    print("")
    print("  left_turn_red_light")
    print("    Spawn 10, left turn route with forced red lights.")
    print("")
    print("  traffic")
    print("    Spawn 1, background Traffic Manager vehicles, obstacle detection enabled.")
    print("")
    print("  traffic_red_light")
    print("    Spawn 10, background traffic + traffic-light handling + forced red lights.")
    print("")

def main():
    parser = argparse.ArgumentParser(
        description="CARLA lane following with PID speed control and Stanley steering control."
    )

    parser.add_argument("--host", default="127.0.0.1", help="CARLA server host.")
    parser.add_argument("--port", type=int, default=2000, help="CARLA server port.")
    parser.add_argument("--town", default=None, help="Optional town to load, for example: Town03.")
    parser.add_argument("--spawn-index", type=int, default=None, help="Optional spawn point index.")
    parser.add_argument("--route-length", type=float, default=150.0, help="Route length in meters.")
    parser.add_argument("--route-step", type=float, default=2.0, help="Distance between route waypoints.")
    parser.add_argument("--junction-command", choices=["straight", "left", "right"], default="straight", help="High-level command for the first junction branch in the generated route.")
    parser.add_argument("--max-junction-decisions", type=int, default=1, help="How many junctions should use the requested command before returning to straight behavior.")
    parser.add_argument("--branch-preview-distance", type=float, default=18.0, help="Preview distance used to classify left/right junction branches.")
    parser.add_argument("--route-debug", action="store_true", help="Print detailed route branch selection information.")
    parser.add_argument("--dry-run-route", action="store_true", help="Generate and draw route, then exit before driving.")
    parser.add_argument("--log-interval", type=int, default=10, help="Print driving log every N simulation ticks.")
    parser.add_argument("--disable-turn-speed-control", action="store_true", help="Disable automatic speed reduction before sharp turns.")
    parser.add_argument("--turn-lookahead-waypoints", type=int, default=18, help="How many route waypoints to look ahead for turn speed planning.")
    parser.add_argument("--medium-turn-angle", type=float, default=18.0, help="Heading change threshold for medium turn speed reduction.")
    parser.add_argument("--sharp-turn-angle", type=float, default=35.0, help="Heading change threshold for sharp turn speed reduction.")
    parser.add_argument("--medium-turn-speed", type=float, default=12.0, help="Target speed cap for medium turns in km/h.")
    parser.add_argument("--sharp-turn-speed", type=float, default=8.0, help="Target speed cap for sharp turns in km/h.")
    parser.add_argument("--disable-turn-aware-stanley", action="store_true", help="Disable adaptive Stanley parameters for turns.")
    parser.add_argument("--turn-lookahead", type=int, default=1, help="Stanley lookahead waypoints during sharp turns.")
    parser.add_argument("--medium-turn-lookahead", type=int, default=2, help="Stanley lookahead waypoints during medium turns.")
    parser.add_argument("--turn-stanley-k", type=float, default=0.65, help="Stanley cross-track gain during sharp turns.")
    parser.add_argument("--medium-turn-stanley-k", type=float, default=0.50, help="Stanley cross-track gain during medium turns.")
    parser.add_argument("--turn-stanley-smoothing", type=float, default=0.55, help="Steering smoothing during turns. Lower means faster response.")
    parser.add_argument("--duration", type=float, default=60.0, help="Run duration in seconds.")
    parser.add_argument("--target-speed", type=float, default=20.0, help="Target speed in km/h.")
    parser.add_argument("--scenario", choices=["manual", "lane_following", "roundabout", "static_obstacle", "red_light", "combined_safety", "left_turn", "left_turn_conservative", "left_turn_red_light", "traffic", "traffic_red_light"], default="manual", help="Run a predefined scenario preset.")
    parser.add_argument("--list-scenarios", action="store_true", help="Print available scenario presets and exit.")
    parser.add_argument("--scenario-name", default="manual_test", help="Name of the experiment scenario for CSV logging.")
    parser.add_argument("--results-dir", default="results", help="Directory for CSV experiment results.")
    parser.add_argument("--no-csv-log", action="store_true", help="Disable saving experiment summary to CSV.")
    parser.add_argument("--sync", action="store_true", help="Run CARLA in synchronous mode.")
    parser.add_argument("--no-spectator", action="store_true", help="Disable spectator camera follow.")
    parser.add_argument("--stop-on-collision", action="store_true", help="Stop the run when a collision is detected.")
    parser.add_argument("--enable-obstacle-detection", action="store_true", help="Enable front obstacle detection and safe speed reduction.")
    parser.add_argument("--spawn-test-obstacle", action="store_true", help="Spawn a static vehicle ahead on the route for testing.")
    parser.add_argument("--spawn-background-traffic", action="store_true", help="Spawn additional Traffic Manager vehicles for a dynamic traffic scenario.")
    parser.add_argument("--background-vehicles", type=int, default=15, help="Number of background vehicles to spawn when background traffic is enabled.")
    parser.add_argument("--background-min-distance", type=float, default=12.0, help="Minimum spawn distance from ego vehicle for background traffic.")
    parser.add_argument("--obstacle-index", type=int, default=25, help="Route waypoint index for spawning the test obstacle.")
    parser.add_argument("--slow-distance", type=float, default=18.0, help="Start slowing down when obstacle is closer than this distance in meters.")
    parser.add_argument("--stop-distance", type=float, default=8.0, help="Stop when obstacle is closer than this distance in meters.")
    parser.add_argument("--enable-traffic-lights", action="store_true", help="Enable traffic light handling for red/yellow lights.")
    parser.add_argument("--traffic-light-slow-distance", type=float, default=35.0, help="Start slowing down for red/yellow traffic lights within this distance.")
    parser.add_argument("--traffic-light-stop-distance", type=float, default=6.0, help="Stop for red/yellow traffic lights within this distance from the traffic light trigger volume.")
    parser.add_argument("--traffic-light-detection-distance", type=float, default=60.0, help="Maximum distance for active traffic light detection.")
    parser.add_argument("--traffic-light-angle", type=float, default=35.0, help="Maximum forward angle for active traffic light detection.")
    parser.add_argument("--traffic-light-creep-speed", type=float, default=3.0, help="Creep speed near red/yellow traffic light stop area in km/h.")
    parser.add_argument("--green-confirm-time", type=float, default=1.0, help="Seconds to wait after green is detected before moving again.")
    parser.add_argument("--force-red-lights", action="store_true", help="Force all traffic lights to red and freeze them for testing.")

    parser.add_argument("--stanley-k", type=float, default=0.35, help="Stanley cross-track gain.")
    parser.add_argument("--max-steer", type=float, default=0.45, help="Max normalized steering command.")
    parser.add_argument("--lookahead-waypoints", type=int, default=4, help="Target waypoint offset ahead of nearest waypoint.")

    args = parser.parse_args()

    if args.list_scenarios:
        print_available_scenarios()
        return

    args = apply_scenario_preset(args)

    ego_vehicle = None
    test_obstacle_vehicle = None
    background_vehicles = []
    collision_sensor = None
    lane_invasion_sensor = None
    original_settings = None
    traffic_lights_were_forced = False

    try:
        client = carla.Client(args.host, args.port)
        client.set_timeout(10.0)

        if args.town:
            print("Loading map: {}".format(args.town))
            world = client.load_world(args.town)
        else:
            world = client.get_world()

        original_settings = world.get_settings()

        traffic_manager = client.get_trafficmanager()

        if args.sync:
            set_synchronous_mode(world, traffic_manager, True)

        carla_map = world.get_map()
        print("Connected to CARLA.")
        print("Current map: {}".format(carla_map.name))
        print("Available spawn points: {}".format(len(carla_map.get_spawn_points())))

        ego_vehicle, spawn_transform = spawn_ego_vehicle(world, args.spawn_index)

        print("Spawned ego vehicle: {}".format(ego_vehicle.type_id))
        print("Raw spawn location: x={:.2f}, y={:.2f}, z={:.2f}, yaw={:.2f}".format(
            spawn_transform.location.x,
            spawn_transform.location.y,
            spawn_transform.location.z,
            spawn_transform.rotation.yaw
        ))

        start_waypoint = align_vehicle_to_driving_waypoint(world, carla_map, ego_vehicle)
        current_transform = ego_vehicle.get_transform()

        print("Aligned vehicle location: x={:.2f}, y={:.2f}, z={:.2f}, yaw={:.2f}".format(
            current_transform.location.x,
            current_transform.location.y,
            current_transform.location.z,
            current_transform.rotation.yaw
        ))

        print("Start waypoint: road_id={}, lane_id={}, s={:.2f}, yaw={:.2f}".format(
            start_waypoint.road_id,
            start_waypoint.lane_id,
            start_waypoint.s,
            start_waypoint.transform.rotation.yaw
        ))

        route = generate_forward_route(
            start_waypoint,
            route_length_meters=args.route_length,
            step_meters=args.route_step,
            junction_command=args.junction_command,
            max_junction_decisions=args.max_junction_decisions,
            branch_preview_distance=args.branch_preview_distance,
            route_debug=args.route_debug
        )

        print("Generated route with {} waypoints.".format(len(route)))
        draw_route(world, route)

        if args.dry_run_route:
            print("Dry run route mode enabled. Route was generated and drawn. Exiting before driving.")
            return

        if not args.no_spectator:
            update_spectator_camera(world, ego_vehicle)

        collision_sensor = CollisionSensor(world, ego_vehicle)
        lane_invasion_sensor = LaneInvasionSensor(world, ego_vehicle)
        metrics = DrivingMetrics()

        obstacle_detector = ObstacleDetector(
            world,
            ego_vehicle,
            max_distance=max(args.slow_distance, 55.0),
            max_angle_degrees=25.0
        )

        traffic_light_handler = TrafficLightHandler(
            world,
            stop_distance=args.traffic_light_stop_distance,
            slow_distance=args.traffic_light_slow_distance,
            max_detection_distance=args.traffic_light_detection_distance,
            max_angle_degrees=args.traffic_light_angle,
            creep_speed_kmh=args.traffic_light_creep_speed,
            green_confirm_time=args.green_confirm_time
        )

        if args.spawn_test_obstacle:
            test_obstacle_vehicle = spawn_vehicle_ahead(
                world,
                route,
                ego_vehicle,
                waypoint_index=args.obstacle_index,
                autopilot=False
            )

        if args.spawn_background_traffic:
            background_vehicles = spawn_background_vehicles(
                client,
                world,
                ego_vehicle,
                number_of_vehicles=args.background_vehicles,
                min_distance_from_ego=args.background_min_distance
            )

        pid_controller = PIDSpeedController(dt=0.05)

        stanley_controller = StanleyController(
            k=args.stanley_k,
            softening=2.0,
            max_normalized_steer=args.max_steer,
            lookahead_waypoints=args.lookahead_waypoints,
            smoothing=0.75
        )

        turn_speed_planner = TurnSpeedPlanner(
            enabled=not args.disable_turn_speed_control,
            lookahead_waypoints=args.turn_lookahead_waypoints,
            sharp_turn_angle_deg=args.sharp_turn_angle,
            medium_turn_angle_deg=args.medium_turn_angle,
            sharp_turn_speed_kmh=args.sharp_turn_speed,
            medium_turn_speed_kmh=args.medium_turn_speed
        )

        print("Controllers enabled.")
        print("Target speed: {:.1f} km/h".format(args.target_speed))
        print("Stanley k: {:.2f}, max steer: {:.2f}, lookahead waypoints: {}".format(
            args.stanley_k,
            args.max_steer,
            args.lookahead_waypoints
        ))

        start_time = time.time()
        tick_count = 0

        while time.time() - start_time < args.duration:
            if args.sync:
                world.tick()
            else:
                world.wait_for_tick()

            tick_count += 1

            if not args.no_spectator:
                update_spectator_camera(world, ego_vehicle)

            current_speed_kmh = get_speed_kmh(ego_vehicle)

            turn_speed_info = {
                "target_speed": args.target_speed,
                "state": "not_calculated",
                "max_heading_change_deg": 0.0
            }

            obstacle = None
            safety_state = "disabled"
            active_target_speed = args.target_speed

            if args.enable_obstacle_detection:
                obstacle = obstacle_detector.detect_front_obstacle()
                active_target_speed, safety_state, dynamic_slow_distance, dynamic_stop_distance = ObstacleDetector.calculate_safe_target_speed(
                    base_target_speed=args.target_speed,
                    current_speed_kmh=current_speed_kmh,
                    obstacle=obstacle,
                    slow_distance=args.slow_distance,
                    stop_distance=args.stop_distance
                )
            else:
                dynamic_slow_distance = args.slow_distance
                dynamic_stop_distance = args.stop_distance

            traffic_light_info = {
                "has_light": False,
                "state": "None",
                "distance_m": None
            }
            traffic_light_action = "disabled"

            if args.enable_traffic_lights:
                traffic_light_info = traffic_light_handler.get_traffic_light_info(ego_vehicle)
                traffic_target_speed, traffic_light_action = traffic_light_handler.apply_policy(
                    active_target_speed,
                    traffic_light_info
                )
                active_target_speed = min(active_target_speed, traffic_target_speed)

            throttle, brake = pid_controller.run_step(
                active_target_speed,
                current_speed_kmh
            )

            # Estimate nearest route index before steering, so turn-speed and
            # turn-aware Stanley can react before the vehicle enters the turn.
            _, _, estimated_nearest_index = stanley_controller.find_nearest_waypoint(
                ego_vehicle.get_location(),
                route
            )

            turn_speed_info = turn_speed_planner.calculate_turn_speed(
                active_target_speed,
                route,
                estimated_nearest_index
            )

            dynamic_lookahead = None
            dynamic_k = None
            dynamic_smoothing = None

            if not args.disable_turn_aware_stanley:
                if turn_speed_info["state"] == "sharp_turn":
                    dynamic_lookahead = args.turn_lookahead
                    dynamic_k = args.turn_stanley_k
                    dynamic_smoothing = args.turn_stanley_smoothing
                elif turn_speed_info["state"] == "medium_turn":
                    dynamic_lookahead = args.medium_turn_lookahead
                    dynamic_k = args.medium_turn_stanley_k
                    dynamic_smoothing = args.turn_stanley_smoothing

            steering, debug_data = stanley_controller.run_step(
                ego_vehicle,
                route,
                dynamic_lookahead=dynamic_lookahead,
                dynamic_k=dynamic_k,
                dynamic_smoothing=dynamic_smoothing
            )

            active_target_speed = min(active_target_speed, turn_speed_info["target_speed"])

            # Recalculate PID after obstacle, traffic-light and turn-speed constraints.
            throttle, brake = pid_controller.run_step(
                active_target_speed,
                current_speed_kmh
            )

            # Stronger braking near obstacle stop zone.
            if args.enable_obstacle_detection and obstacle is not None:
                if safety_state == "stop":
                    throttle = 0.0
                    brake = max(brake, 1.0)

            control = carla.VehicleControl(
                throttle=throttle,
                steer=steering,
                brake=brake,
                hand_brake=False,
                reverse=False,
                manual_gear_shift=False
            )

            ego_vehicle.apply_control(control)

            if tick_count % args.log_interval == 0:
                obstacle_text = "none"
                if obstacle is not None:
                    obstacle_text = "{} {:.1f}m {:.1f}deg".format(
                        obstacle["actor_type"],
                        obstacle["distance_m"],
                        obstacle["angle_deg"]
                    )

                print(
                    "speed={:6.2f} km/h | target={:4.1f} | throttle={:.2f} | brake={:.2f} | steer={:+.2f} | "
                    "idx={:3d}->{:3d}/{:3d} | nearest={:.2f} m | cte={:+.2f} m | "
                    "head={:+.2f} deg | safety={} | obstacle={} | collisions={} | lane_inv={}".format(
                        current_speed_kmh,
                        active_target_speed,
                        throttle,
                        brake,
                        steering,
                        debug_data["nearest_index"],
                        debug_data["target_index"],
                        len(route) - 1,
                        debug_data["nearest_distance_m"],
                        debug_data["cross_track_error_m"],
                        debug_data["heading_error_deg"],
                        safety_state,
                        obstacle_text,
                        collision_sensor.collision_count,
                        (lane_invasion_sensor.invasion_count if lane_invasion_sensor is not None else 0)
                    )
                )            

            if tick_count % args.log_interval == 0:
                print(
                    "turn={} | turn_heading_change={:.1f} deg | active_target_speed={:.1f} km/h | stanley_lookahead={} | stanley_k={:.2f}".format(
                        turn_speed_info["state"],
                        turn_speed_info["max_heading_change_deg"],
                        active_target_speed,
                        debug_data["dynamic_lookahead"],
                        debug_data["dynamic_k"]
                    )
                )

            metrics.update(
                current_speed_kmh,
                debug_data["cross_track_error_m"],
                debug_data["nearest_index"],
                len(route)
            )

            if args.stop_on_collision and collision_sensor.collision_count > 0:
                print("Stopping because a collision was detected.")
                break

            if debug_data["nearest_index"] >= len(route) - 3:
                print("Reached the end of the generated route.")
                break

        ego_vehicle.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
        print("Finished controller test run.")
        summary = metrics.summary(
            collision_sensor.collision_count,
            (lane_invasion_sensor.invasion_count if lane_invasion_sensor is not None else 0)
        )
        DrivingMetrics.print_summary(summary)

        if not args.no_csv_log:
            csv_logger = CSVExperimentLogger(results_dir=args.results_dir)
            csv_logger.append_summary(args, summary)

    except KeyboardInterrupt:
        print("\nStopped by user.")

    finally:
        if test_obstacle_vehicle is not None:
            test_obstacle_vehicle.destroy()
            print("Destroyed test obstacle vehicle.")

        if background_vehicles:
            destroy_background_vehicles(background_vehicles)

        if lane_invasion_sensor is not None:
            lane_invasion_sensor.destroy()
            if getattr(lane_invasion_sensor, "enabled", False):
                print("Destroyed lane invasion sensor.")

        if collision_sensor is not None:
            collision_sensor.destroy()
            print("Destroyed collision sensor.")

        if ego_vehicle is not None:
            ego_vehicle.destroy()
            print("Destroyed ego vehicle.")

        if original_settings is not None:
            world.apply_settings(original_settings)
            print("Restored original world settings.")


if __name__ == "__main__":
    main()
