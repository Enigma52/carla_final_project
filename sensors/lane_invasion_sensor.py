"""
lane_invasion_sensor.py

Optional lane invasion sensor wrapper for CARLA.

Some CARLA versions or builds may not expose the lane invasion blueprint.
In that case, the project should continue running without this sensor.
"""


class LaneInvasionSensor:
    def __init__(self, world, vehicle):
        self.world = world
        self.vehicle = vehicle

        self.invasion_count = 0
        self.last_crossed_markings = []
        self.enabled = False
        self.sensor = None

        blueprint_library = world.get_blueprint_library()

        # Try known CARLA blueprint names / filters.
        lane_blueprint = None

        possible_names = [
            "sensor.other.lane_invasion",
            "sensor.other_lane_invasion"
        ]

        for name in possible_names:
            blueprints = blueprint_library.filter(name)
            if blueprints:
                lane_blueprint = blueprints[0]
                break

        if lane_blueprint is None:
            lane_candidates = blueprint_library.filter("*lane*")
            if lane_candidates:
                print("Available lane-related blueprints:")
                for candidate in lane_candidates:
                    print("  {}".format(candidate.id))

                # Use the first candidate only if it is clearly a lane invasion sensor.
                for candidate in lane_candidates:
                    if "lane_invasion" in candidate.id:
                        lane_blueprint = candidate
                        break

        if lane_blueprint is None:
            print("WARNING: Lane invasion sensor blueprint was not found in this CARLA version.")
            print("WARNING: Continuing without lane invasion sensor.")
            self.enabled = False
            return

        self.sensor = world.spawn_actor(
            lane_blueprint,
            vehicle.get_transform(),
            attach_to=vehicle
        )

        self.sensor.listen(self._on_lane_invasion)
        self.enabled = True

        print("Lane invasion sensor enabled: {}".format(lane_blueprint.id))

    def _on_lane_invasion(self, event):
        self.invasion_count += 1
        self.last_crossed_markings = [
            str(marking.type) for marking in event.crossed_lane_markings
        ]

        print(
            "LANE INVASION detected! count={} markings={}".format(
                self.invasion_count,
                self.last_crossed_markings
            )
        )

    def destroy(self):
        if self.sensor is not None:
            self.sensor.stop()
            self.sensor.destroy()
            self.sensor = None
