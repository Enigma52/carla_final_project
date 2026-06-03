"""
stanley_controller.py

Stanley lateral controller for path tracking.

Step 15 update:
- Supports dynamic lookahead and dynamic cross-track gain.
- This helps at intersections where too much lookahead can make the vehicle cut the turn.
"""

import math


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def get_yaw_radians(transform):
    return math.radians(transform.rotation.yaw)


def distance_2d(location_a, location_b):
    dx = location_a.x - location_b.x
    dy = location_a.y - location_b.y
    return math.sqrt(dx ** 2 + dy ** 2)


class StanleyController:
    def __init__(
        self,
        k=0.35,
        softening=2.0,
        max_steer_degrees=70.0,
        max_normalized_steer=0.45,
        lookahead_waypoints=4,
        smoothing=0.75
    ):
        self.k = k
        self.softening = softening
        self.max_steer_radians = math.radians(max_steer_degrees)
        self.max_normalized_steer = max_normalized_steer
        self.lookahead_waypoints = lookahead_waypoints
        self.smoothing = smoothing
        self.previous_steer = 0.0

    def reset(self):
        self.previous_steer = 0.0

    def find_nearest_waypoint(self, vehicle_location, route):
        nearest_waypoint = None
        nearest_distance = float("inf")
        nearest_index = -1

        for index, waypoint in enumerate(route):
            current_distance = distance_2d(vehicle_location, waypoint.transform.location)
            if current_distance < nearest_distance:
                nearest_distance = current_distance
                nearest_waypoint = waypoint
                nearest_index = index

        return nearest_waypoint, nearest_distance, nearest_index

    def calculate_signed_crosstrack_error(self, vehicle_transform, waypoint_transform):
        vehicle_location = vehicle_transform.location
        waypoint_location = waypoint_transform.location
        dx = vehicle_location.x - waypoint_location.x
        dy = vehicle_location.y - waypoint_location.y
        right_vector = waypoint_transform.get_right_vector()
        return dx * right_vector.x + dy * right_vector.y

    def run_step(self, vehicle, route, dynamic_lookahead=None, dynamic_k=None, dynamic_smoothing=None):
        vehicle_transform = vehicle.get_transform()
        vehicle_location = vehicle_transform.location

        nearest_waypoint, nearest_distance, nearest_index = self.find_nearest_waypoint(
            vehicle_location,
            route
        )

        lookahead = self.lookahead_waypoints if dynamic_lookahead is None else dynamic_lookahead
        lookahead = max(0, int(lookahead))

        controller_k = self.k if dynamic_k is None else dynamic_k
        smoothing = self.smoothing if dynamic_smoothing is None else dynamic_smoothing

        target_index = min(nearest_index + lookahead, len(route) - 1)
        target_waypoint = route[target_index]

        vehicle_yaw = get_yaw_radians(vehicle_transform)
        path_yaw = get_yaw_radians(target_waypoint.transform)
        heading_error = normalize_angle(path_yaw - vehicle_yaw)

        velocity = vehicle.get_velocity()
        speed_mps = math.sqrt(velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2)

        cross_track_error = self.calculate_signed_crosstrack_error(
            vehicle_transform,
            target_waypoint.transform
        )

        crosstrack_correction = math.atan2(
            controller_k * cross_track_error,
            speed_mps + self.softening
        )

        steering_angle = normalize_angle(heading_error - crosstrack_correction)

        raw_steer = steering_angle / self.max_steer_radians
        raw_steer = max(-self.max_normalized_steer, min(self.max_normalized_steer, raw_steer))

        steer = smoothing * self.previous_steer + (1.0 - smoothing) * raw_steer
        self.previous_steer = steer

        debug_data = {
            "nearest_index": nearest_index,
            "target_index": target_index,
            "nearest_distance_m": nearest_distance,
            "heading_error_deg": math.degrees(heading_error),
            "cross_track_error_m": cross_track_error,
            "crosstrack_correction_deg": math.degrees(crosstrack_correction),
            "steering_angle_deg": math.degrees(steering_angle),
            "raw_steer": raw_steer,
            "dynamic_lookahead": lookahead,
            "dynamic_k": controller_k
        }

        return steer, debug_data
