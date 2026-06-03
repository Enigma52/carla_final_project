"""
traffic_spawner.py

Optional helper for spawning a slow/static vehicle ahead of the ego route.
This is useful for testing obstacle detection.

The main project can run without this file.
"""

import random

import carla


def spawn_vehicle_ahead(world, route, ego_vehicle, waypoint_index=25, autopilot=False):
    if len(route) <= waypoint_index:
        print("Cannot spawn test obstacle: route is too short.")
        return None

    blueprint_library = world.get_blueprint_library()
    vehicle_blueprints = blueprint_library.filter("vehicle.*")
    vehicle_blueprints = [
        bp for bp in vehicle_blueprints
        if bp.has_attribute("number_of_wheels")
        and int(bp.get_attribute("number_of_wheels")) == 4
    ]

    if not vehicle_blueprints:
        print("Cannot spawn test obstacle: no vehicle blueprints found.")
        return None

    blueprint = random.choice(vehicle_blueprints)
    transform = route[waypoint_index].transform
    transform.location.z += 0.5

    obstacle_vehicle = world.try_spawn_actor(blueprint, transform)

    if obstacle_vehicle is None:
        print("Failed to spawn test obstacle vehicle.")
        return None

    obstacle_vehicle.set_autopilot(autopilot)

    if not autopilot:
        obstacle_vehicle.apply_control(
            carla.VehicleControl(throttle=0.0, brake=1.0)
        )

    print(
        "Spawned test obstacle vehicle: {} at route index {}".format(
            obstacle_vehicle.type_id,
            waypoint_index
        )
    )

    return obstacle_vehicle
