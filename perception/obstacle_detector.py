"""
obstacle_detector.py

Simple front obstacle detector for CARLA.

This module implements a basic perception layer:
- Looks for vehicles and pedestrians in front of the ego vehicle.
- Uses distance and angle relative to the ego vehicle heading.
- Returns the closest front obstacle.

Step 7 update:
- Adds dynamic safe-speed calculation based on current speed.
- Higher speed means earlier slowing and earlier braking.
"""

import math

import carla


def distance_2d(location_a, location_b):
    dx = location_a.x - location_b.x
    dy = location_a.y - location_b.y
    return math.sqrt(dx ** 2 + dy ** 2)


class ObstacleDetector:
    def __init__(self, world, ego_vehicle, max_distance=45.0, max_angle_degrees=25.0):
        self.world = world
        self.ego_vehicle = ego_vehicle
        self.max_distance = max_distance
        self.max_angle_degrees = max_angle_degrees

    def _is_actor_relevant(self, actor):
        if actor.id == self.ego_vehicle.id:
            return False

        actor_type = actor.type_id

        return (
            actor_type.startswith("vehicle.")
            or actor_type.startswith("walker.pedestrian.")
        )

    def detect_front_obstacle(self):
        """
        Returns:
            dict or None

        Example dict:
        {
            "actor_id": 123,
            "actor_type": "vehicle.tesla.model3",
            "distance_m": 12.5,
            "angle_deg": 3.2
        }
        """
        ego_transform = self.ego_vehicle.get_transform()
        ego_location = ego_transform.location
        ego_forward = ego_transform.get_forward_vector()

        closest_obstacle = None
        closest_distance = float("inf")

        actors = self.world.get_actors()

        for actor in actors:
            if not self._is_actor_relevant(actor):
                continue

            actor_location = actor.get_location()
            distance = distance_2d(ego_location, actor_location)

            if distance > self.max_distance:
                continue

            vector_to_actor = actor_location - ego_location
            vector_to_actor.z = 0.0

            vector_length = math.sqrt(
                vector_to_actor.x ** 2 +
                vector_to_actor.y ** 2
            )

            if vector_length < 0.001:
                continue

            direction_x = vector_to_actor.x / vector_length
            direction_y = vector_to_actor.y / vector_length

            dot = ego_forward.x * direction_x + ego_forward.y * direction_y

            if dot <= 0:
                continue

            dot = max(-1.0, min(1.0, dot))
            angle_deg = math.degrees(math.acos(dot))

            if angle_deg > self.max_angle_degrees:
                continue

            if distance < closest_distance:
                closest_distance = distance
                closest_obstacle = {
                    "actor_id": actor.id,
                    "actor_type": actor.type_id,
                    "distance_m": distance,
                    "angle_deg": angle_deg
                }

        return closest_obstacle

    @staticmethod
    def calculate_dynamic_distances(current_speed_kmh, base_slow_distance, base_stop_distance):
        """
        Calculate speed-dependent slow/stop distances.

        The fixed values worked at ~15 km/h, but at 30 km/h the vehicle needs
        more distance. This function increases the distances as speed rises.

        The values are intentionally conservative for a student project:
        - reaction buffer grows with speed
        - stop distance grows with speed
        """
        speed_mps = current_speed_kmh / 3.6

        # Conservative dynamic stop distance.
        # At 15 km/h: about 9-10m
        # At 30 km/h: about 16-18m
        dynamic_stop_distance = max(
            base_stop_distance,
            6.0 + speed_mps * 1.4
        )

        # Slow distance must be significantly larger than stop distance.
        # At 30 km/h this becomes roughly 30-35m.
        dynamic_slow_distance = max(
            base_slow_distance,
            dynamic_stop_distance + 16.0 + speed_mps * 0.8
        )

        return dynamic_slow_distance, dynamic_stop_distance

    @staticmethod
    def calculate_safe_target_speed(
        base_target_speed,
        current_speed_kmh,
        obstacle,
        slow_distance,
        stop_distance
    ):
        """
        Reduce target speed according to obstacle distance and current speed.

        - No obstacle: keep base speed.
        - Distance <= dynamic stop distance: target speed = 0.
        - stop < distance < slow: interpolate speed.
        - Distance >= slow: keep base speed.
        """
        dynamic_slow_distance, dynamic_stop_distance = ObstacleDetector.calculate_dynamic_distances(
            current_speed_kmh,
            slow_distance,
            stop_distance
        )

        if obstacle is None:
            return base_target_speed, "clear", dynamic_slow_distance, dynamic_stop_distance

        distance = obstacle["distance_m"]

        if distance <= dynamic_stop_distance:
            return 0.0, "stop", dynamic_slow_distance, dynamic_stop_distance

        if distance < dynamic_slow_distance:
            ratio = (distance - dynamic_stop_distance) / (dynamic_slow_distance - dynamic_stop_distance)
            ratio = max(0.0, min(1.0, ratio))

            safe_speed = base_target_speed * ratio

            # At high speed, don't keep a minimum speed too high.
            # This lets the vehicle approach the obstacle slowly.
            safe_speed = max(2.0, safe_speed)

            return safe_speed, "slow", dynamic_slow_distance, dynamic_stop_distance

        return base_target_speed, "clear", dynamic_slow_distance, dynamic_stop_distance
