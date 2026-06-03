"""
collision_sensor.py

Collision sensor wrapper for CARLA.

This sensor does not change the vehicle behavior by default.
It only counts collisions so we can evaluate the driving performance.
"""


class CollisionSensor:
    def __init__(self, world, vehicle):
        self.world = world
        self.vehicle = vehicle

        self.collision_count = 0
        self.last_collision_actor = None
        self.last_collision_frame = None

        blueprint_library = world.get_blueprint_library()
        collision_blueprint = blueprint_library.find("sensor.other.collision")

        self.sensor = world.spawn_actor(
            collision_blueprint,
            vehicle.get_transform(),
            attach_to=vehicle
        )

        self.sensor.listen(self._on_collision)

    def _on_collision(self, event):
        self.collision_count += 1
        self.last_collision_frame = event.frame

        if event.other_actor is not None:
            self.last_collision_actor = event.other_actor.type_id
        else:
            self.last_collision_actor = "unknown"

        print(
            "COLLISION detected! count={} actor={}".format(
                self.collision_count,
                self.last_collision_actor
            )
        )

    def destroy(self):
        if self.sensor is not None:
            self.sensor.stop()
            self.sensor.destroy()
            self.sensor = None
