"""
background_traffic_spawner.py

Helper for spawning additional CARLA vehicles controlled by Traffic Manager.

This is used for more realistic evaluation scenarios:
- traffic
- traffic_red_light
"""

import random

import carla


def spawn_background_vehicles(
    client,
    world,
    ego_vehicle,
    number_of_vehicles=15,
    min_distance_from_ego=12.0,
    autopilot_speed_difference=15.0
):
    """
    Spawn background vehicles at map spawn points.

    Args:
        client: CARLA client, used to get Traffic Manager.
        world: CARLA world.
        ego_vehicle: Ego vehicle actor. Background vehicles are not spawned too close to it.
        number_of_vehicles: Number of vehicles to attempt spawning.
        min_distance_from_ego: Avoid spawning traffic too close to ego vehicle.
        autopilot_speed_difference: Positive value makes traffic drive slower than speed limit.

    Returns:
        list of spawned vehicle actors.
    """
    traffic_manager = client.get_trafficmanager()
    traffic_manager.set_global_distance_to_leading_vehicle(2.5)

    blueprint_library = world.get_blueprint_library()
    vehicle_blueprints = blueprint_library.filter("vehicle.*")
    vehicle_blueprints = [
        bp for bp in vehicle_blueprints
        if bp.has_attribute("number_of_wheels")
        and int(bp.get_attribute("number_of_wheels")) == 4
    ]

    spawn_points = list(world.get_map().get_spawn_points())
    random.shuffle(spawn_points)

    ego_location = ego_vehicle.get_location()
    spawned_vehicles = []

    for spawn_transform in spawn_points:
        if len(spawned_vehicles) >= number_of_vehicles:
            break

        if spawn_transform.location.distance(ego_location) < min_distance_from_ego:
            continue

        blueprint = random.choice(vehicle_blueprints)

        if blueprint.has_attribute("role_name"):
            blueprint.set_attribute("role_name", "background")

        # Try to give each vehicle a random color when possible.
        if blueprint.has_attribute("color"):
            recommended_colors = blueprint.get_attribute("color").recommended_values
            if recommended_colors:
                blueprint.set_attribute("color", random.choice(recommended_colors))

        vehicle = world.try_spawn_actor(blueprint, spawn_transform)

        if vehicle is None:
            continue

        vehicle.set_autopilot(True, traffic_manager.get_port())

        # Positive percentage = slower than speed limit.
        try:
            traffic_manager.vehicle_percentage_speed_difference(
                vehicle,
                autopilot_speed_difference
            )
        except Exception:
            pass

        spawned_vehicles.append(vehicle)

    print(
        "Spawned {} background vehicles using CARLA Traffic Manager.".format(
            len(spawned_vehicles)
        )
    )

    return spawned_vehicles


def destroy_background_vehicles(vehicles):
    """
    Destroy background vehicles safely.
    """
    destroyed_count = 0

    for vehicle in vehicles:
        if vehicle is not None:
            try:
                vehicle.destroy()
                destroyed_count += 1
            except Exception:
                pass

    print("Destroyed {} background vehicles.".format(destroyed_count))
