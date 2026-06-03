"""
driving_metrics.py

Simple metrics collector for the CARLA project.

The metrics are intentionally simple and explainable:
- average speed
- maximum speed
- average absolute cross-track error
- maximum absolute cross-track error
- collision count
- lane invasion count
- route progress
"""


class DrivingMetrics:
    def __init__(self):
        self.sample_count = 0

        self.total_speed_kmh = 0.0
        self.max_speed_kmh = 0.0

        self.total_abs_cte_m = 0.0
        self.max_abs_cte_m = 0.0

        self.last_route_index = 0
        self.last_route_size = 0

    def update(self, speed_kmh, cross_track_error_m, route_index, route_size):
        self.sample_count += 1

        self.total_speed_kmh += speed_kmh
        self.max_speed_kmh = max(self.max_speed_kmh, speed_kmh)

        abs_cte = abs(cross_track_error_m)
        self.total_abs_cte_m += abs_cte
        self.max_abs_cte_m = max(self.max_abs_cte_m, abs_cte)

        self.last_route_index = route_index
        self.last_route_size = route_size

    def summary(self, collision_count, lane_invasion_count):
        avg_speed = 0.0
        avg_abs_cte = 0.0

        if self.sample_count > 0:
            avg_speed = self.total_speed_kmh / self.sample_count
            avg_abs_cte = self.total_abs_cte_m / self.sample_count

        route_progress_percent = 0.0
        if self.last_route_size > 1:
            route_progress_percent = 100.0 * self.last_route_index / (self.last_route_size - 1)

        return {
            "samples": self.sample_count,
            "avg_speed_kmh": avg_speed,
            "max_speed_kmh": self.max_speed_kmh,
            "avg_abs_cte_m": avg_abs_cte,
            "max_abs_cte_m": self.max_abs_cte_m,
            "collisions": collision_count,
            "lane_invasions": lane_invasion_count,
            "route_progress_percent": route_progress_percent
        }

    @staticmethod
    def print_summary(summary):
        print("")
        print("========== Driving Metrics Summary ==========")
        print("Samples: {}".format(summary["samples"]))
        print("Average speed: {:.2f} km/h".format(summary["avg_speed_kmh"]))
        print("Max speed: {:.2f} km/h".format(summary["max_speed_kmh"]))
        print("Average absolute CTE: {:.2f} m".format(summary["avg_abs_cte_m"]))
        print("Max absolute CTE: {:.2f} m".format(summary["max_abs_cte_m"]))
        print("Collisions: {}".format(summary["collisions"]))
        print("Lane invasions: {}".format(summary["lane_invasions"]))
        print("Route progress: {:.1f}%".format(summary["route_progress_percent"]))
        print("============================================")
        print("")
