"""
turn_speed_planner.py

Speed planning for turns.
Looks ahead on the route and reduces target speed before sharp turns.
"""


def normalize_angle_degrees(angle):
    while angle > 180.0:
        angle -= 360.0

    while angle < -180.0:
        angle += 360.0

    return angle


class TurnSpeedPlanner:
    def __init__(
        self,
        enabled=True,
        lookahead_waypoints=18,
        sharp_turn_angle_deg=35.0,
        medium_turn_angle_deg=18.0,
        sharp_turn_speed_kmh=8.0,
        medium_turn_speed_kmh=12.0
    ):
        self.enabled = enabled
        self.lookahead_waypoints = lookahead_waypoints
        self.sharp_turn_angle_deg = sharp_turn_angle_deg
        self.medium_turn_angle_deg = medium_turn_angle_deg
        self.sharp_turn_speed_kmh = sharp_turn_speed_kmh
        self.medium_turn_speed_kmh = medium_turn_speed_kmh

    def calculate_turn_speed(self, base_target_speed, route, nearest_index):
        if not self.enabled:
            return {
                "target_speed": base_target_speed,
                "state": "disabled",
                "max_heading_change_deg": 0.0
            }

        if not route or nearest_index < 0:
            return {
                "target_speed": base_target_speed,
                "state": "straight",
                "max_heading_change_deg": 0.0
            }

        start_index = nearest_index
        end_index = min(len(route) - 1, nearest_index + self.lookahead_waypoints)

        if end_index <= start_index:
            return {
                "target_speed": base_target_speed,
                "state": "straight",
                "max_heading_change_deg": 0.0
            }

        start_yaw = route[start_index].transform.rotation.yaw
        max_abs_heading_change = 0.0

        for index in range(start_index + 1, end_index + 1):
            yaw = route[index].transform.rotation.yaw
            heading_change = normalize_angle_degrees(yaw - start_yaw)
            max_abs_heading_change = max(max_abs_heading_change, abs(heading_change))

        if max_abs_heading_change >= self.sharp_turn_angle_deg:
            return {
                "target_speed": min(base_target_speed, self.sharp_turn_speed_kmh),
                "state": "sharp_turn",
                "max_heading_change_deg": max_abs_heading_change
            }

        if max_abs_heading_change >= self.medium_turn_angle_deg:
            return {
                "target_speed": min(base_target_speed, self.medium_turn_speed_kmh),
                "state": "medium_turn",
                "max_heading_change_deg": max_abs_heading_change
            }

        return {
            "target_speed": base_target_speed,
            "state": "straight",
            "max_heading_change_deg": max_abs_heading_change
        }
