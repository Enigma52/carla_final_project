"""
traffic_light_handler.py

Traffic light helper for CARLA.

Step 18 update:
- Use traffic light trigger volume location when possible instead of the pole location.
- Allow slow approach / creep toward the stop area.
- Add green confirmation delay so the ego vehicle does not start moving
  immediately when red disappears or just before the light visibly turns green.
"""

import math
import time


class TrafficLightHandler:
    def __init__(
        self,
        world,
        stop_distance=6.0,
        slow_distance=35.0,
        max_detection_distance=60.0,
        max_angle_degrees=35.0,
        creep_speed_kmh=3.0,
        green_confirm_time=1.0
    ):
        self.world = world
        self.stop_distance = stop_distance
        self.slow_distance = slow_distance
        self.max_detection_distance = max_detection_distance
        self.max_angle_degrees = max_angle_degrees
        self.creep_speed_kmh = creep_speed_kmh
        self.green_confirm_time = green_confirm_time

        self.last_blocking_light_id = None
        self.green_since_time = None

    @staticmethod
    def _state_to_text(state):
        return str(state).split(".")[-1]

    @staticmethod
    def _distance_2d(location_a, location_b):
        dx = location_a.x - location_b.x
        dy = location_a.y - location_b.y
        return math.sqrt(dx ** 2 + dy ** 2)

    def _get_reference_location(self, traffic_light):
        """
        Prefer the trigger volume center as the stop-area reference.
        If not available, fall back to the traffic light actor location.
        """
        try:
            trigger_location = traffic_light.trigger_volume.location
            return traffic_light.get_transform().transform(trigger_location)
        except Exception:
            return traffic_light.get_location()

    def _angle_to_location(self, vehicle, target_location):
        ego_transform = vehicle.get_transform()
        ego_location = ego_transform.location
        ego_forward = ego_transform.get_forward_vector()

        vector_to_target = target_location - ego_location
        vector_to_target.z = 0.0

        length = math.sqrt(vector_to_target.x ** 2 + vector_to_target.y ** 2)

        if length < 0.001:
            return None

        direction_x = vector_to_target.x / length
        direction_y = vector_to_target.y / length

        dot = ego_forward.x * direction_x + ego_forward.y * direction_y

        if dot <= 0:
            return None

        dot = max(-1.0, min(1.0, dot))
        return math.degrees(math.acos(dot))

    def _build_info(self, vehicle, traffic_light, method):
        reference_location = self._get_reference_location(traffic_light)

        return {
            "has_light": True,
            "id": traffic_light.id,
            "state": self._state_to_text(traffic_light.get_state()),
            "distance_m": self._distance_2d(vehicle.get_location(), reference_location),
            "angle_deg": self._angle_to_location(vehicle, reference_location),
            "method": method
        }

    def get_traffic_light_info(self, vehicle):
        """
        Return info about a relevant traffic light ahead.

        Uses CARLA direct association if available, otherwise active scans
        traffic light actors ahead of the ego vehicle.
        """
        if vehicle.is_at_traffic_light():
            traffic_light = vehicle.get_traffic_light()

            if traffic_light is not None:
                return self._build_info(vehicle, traffic_light, "carla_api")

        ego_location = vehicle.get_location()

        closest_light = None
        closest_distance = float("inf")

        traffic_lights = self.world.get_actors().filter("traffic.traffic_light*")

        for light in traffic_lights:
            reference_location = self._get_reference_location(light)
            distance = self._distance_2d(ego_location, reference_location)

            if distance > self.max_detection_distance:
                continue

            angle = self._angle_to_location(vehicle, reference_location)

            if angle is None:
                continue

            if angle > self.max_angle_degrees:
                continue

            if distance < closest_distance:
                closest_light = light
                closest_distance = distance

        if closest_light is None:
            self.green_since_time = None
            return {
                "has_light": False,
                "id": None,
                "state": "None",
                "distance_m": None,
                "angle_deg": None,
                "method": "none"
            }

        return self._build_info(vehicle, closest_light, "active_scan")

    def apply_policy(self, base_target_speed, traffic_light_info):
        """
        Decide target speed based on traffic light state and distance.

        Red/Yellow behavior:
        - Far: approach slowly.
        - In slow zone: interpolate down.
        - Near stop area: stop.
        - If stopped too far, allow very slow creep until stop area.

        Green behavior:
        - If this was previously a blocking light, wait until green is stable
          for green_confirm_time seconds.
        """
        if not traffic_light_info["has_light"]:
            self.green_since_time = None
            return base_target_speed, "none"

        state = traffic_light_info["state"]
        distance = traffic_light_info["distance_m"]
        light_id = traffic_light_info["id"]

        if state in ("Red", "Yellow"):
            self.last_blocking_light_id = light_id
            self.green_since_time = None

            if distance is not None and distance <= self.stop_distance:
                return 0.0, "stop"

            if distance is not None and distance <= self.stop_distance + 4.0:
                return min(base_target_speed, self.creep_speed_kmh), "creep"

            if distance is not None and distance <= self.slow_distance:
                ratio = (distance - self.stop_distance) / (self.slow_distance - self.stop_distance)
                ratio = max(0.0, min(1.0, ratio))
                target_speed = base_target_speed * ratio
                return max(self.creep_speed_kmh, target_speed), "slow"

            return min(base_target_speed, 10.0), "approach"

        if state == "Green":
            if self.last_blocking_light_id == light_id:
                now = time.time()

                if self.green_since_time is None:
                    self.green_since_time = now
                    return 0.0, "green_wait"

                if now - self.green_since_time < self.green_confirm_time:
                    return 0.0, "green_wait"

                self.last_blocking_light_id = None
                return base_target_speed, "green_confirmed"

            return base_target_speed, "green"

        return base_target_speed, "unknown"
