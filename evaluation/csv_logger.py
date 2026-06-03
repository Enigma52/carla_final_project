"""
csv_logger.py

CSV experiment logger for the CARLA final project.

Each run appends one row to:
results/experiments_summary.csv

This makes it easier to compare scenarios in the final report/presentation.
"""

import csv
import os
from datetime import datetime


class CSVExperimentLogger:
    FIELDNAMES = [
        "timestamp",
        "scenario",
        "scenario_preset",
        "town",
        "spawn_index",
        "target_speed_kmh",
        "duration_sec",
        "route_length_m",
        "route_step_m",
        "junction_command",
        "max_junction_decisions",
        "branch_preview_distance",
        "turn_speed_control_enabled",
        "medium_turn_speed",
        "sharp_turn_speed",
        "turn_aware_stanley_enabled",
        "turn_lookahead",
        "turn_stanley_k",
        "obstacle_detection_enabled",
        "traffic_lights_enabled",
        "force_red_lights",
        "spawn_test_obstacle",
        "background_traffic_enabled",
        "background_vehicles",
        "obstacle_index",
        "slow_distance_m",
        "stop_distance_m",
        "traffic_light_slow_distance_m",
        "traffic_light_stop_distance_m",
        "traffic_light_creep_speed",
        "green_confirm_time",
        "samples",
        "avg_speed_kmh",
        "max_speed_kmh",
        "avg_abs_cte_m",
        "max_abs_cte_m",
        "collisions",
        "lane_invasions",
        "route_progress_percent",
        "result"
    ]

    def __init__(self, results_dir="results", filename="experiments_summary.csv"):
        self.results_dir = results_dir
        self.filename = filename
        self.file_path = os.path.join(results_dir, filename)

        os.makedirs(results_dir, exist_ok=True)

    def append_summary(self, args, summary):
        file_exists = os.path.exists(self.file_path)

        result = self._calculate_result(summary)

        row = {
            "timestamp": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "scenario": args.scenario_name,
            "scenario_preset": args.scenario,
            "town": args.town if args.town else "current_world",
            "spawn_index": args.spawn_index if args.spawn_index is not None else "random",
            "target_speed_kmh": args.target_speed,
            "duration_sec": args.duration,
            "route_length_m": args.route_length,
            "route_step_m": args.route_step,
            "junction_command": args.junction_command,
            "max_junction_decisions": args.max_junction_decisions,
            "branch_preview_distance": args.branch_preview_distance,
            "turn_speed_control_enabled": not args.disable_turn_speed_control,
            "medium_turn_speed": args.medium_turn_speed,
            "sharp_turn_speed": args.sharp_turn_speed,
            "turn_aware_stanley_enabled": not args.disable_turn_aware_stanley,
            "turn_lookahead": args.turn_lookahead,
            "turn_stanley_k": args.turn_stanley_k,
            "obstacle_detection_enabled": args.enable_obstacle_detection,
            "traffic_lights_enabled": args.enable_traffic_lights,
            "force_red_lights": args.force_red_lights,
            "spawn_test_obstacle": args.spawn_test_obstacle,
            "background_traffic_enabled": args.spawn_background_traffic,
            "background_vehicles": args.background_vehicles,
            "obstacle_index": args.obstacle_index,
            "slow_distance_m": args.slow_distance,
            "stop_distance_m": args.stop_distance,
            "traffic_light_slow_distance_m": args.traffic_light_slow_distance,
            "traffic_light_stop_distance_m": args.traffic_light_stop_distance,
            "traffic_light_creep_speed": args.traffic_light_creep_speed,
            "green_confirm_time": args.green_confirm_time,
            "samples": summary["samples"],
            "avg_speed_kmh": round(summary["avg_speed_kmh"], 2),
            "max_speed_kmh": round(summary["max_speed_kmh"], 2),
            "avg_abs_cte_m": round(summary["avg_abs_cte_m"], 2),
            "max_abs_cte_m": round(summary["max_abs_cte_m"], 2),
            "collisions": summary["collisions"],
            "lane_invasions": summary["lane_invasions"],
            "route_progress_percent": round(summary["route_progress_percent"], 1),
            "result": result
        }

        with open(self.file_path, mode="a", newline="", encoding="utf-8") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=self.FIELDNAMES)

            if not file_exists:
                writer.writeheader()

            writer.writerow(row)

        print("Saved experiment summary to: {}".format(self.file_path))
        print("Experiment result: {}".format(result))

    @staticmethod
    def _calculate_result(summary):
        """
        Simple pass/fail classification for the experiment.

        This is intentionally simple and explainable:
        - Fail if collision happened.
        - Fail if lane keeping was very poor.
        - Fail if there were no samples.
        - Otherwise pass.
        """
        if summary["samples"] <= 0:
            return "FAIL_NO_DATA"

        if summary["collisions"] > 0:
            return "FAIL_COLLISION"

        if summary["max_abs_cte_m"] > 4.0:
            return "FAIL_LANE_DEVIATION"

        if summary["route_progress_percent"] < 30.0:
            return "PARTIAL_LOW_PROGRESS"

        return "PASS"
