"""Generate 20 seeded YAML mission scenarios in scenarios/."""

from pathlib import Path
import random
import yaml


def generate_scenarios(count: int = 20, out_dir: str = "scenarios") -> None:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    rng = random.Random(42)

    for i in range(1, count + 1):
        fault_dur = round(rng.uniform(0.5, 2.0), 2)
        obstacle_dist = round(rng.uniform(2.5, 8.0), 2)
        battery = round(rng.uniform(35.0, 95.0), 1)
        scenario = {
            "id": f"scenario_{i:02d}",
            "seed": 1000 + i,
            "start_ned": [0.0, 0.0, -5.0],
            "waypoints_ned": [
                [10.0, 0.0, -5.0],
                [10.0, 10.0, -5.0],
                [0.0, 10.0, -5.0],
                [0.0, 0.0, -5.0],
            ],
            "nfz_polygons": [
                [[20.0, 20.0], [30.0, 20.0], [30.0, 30.0], [20.0, 30.0]]
            ],
            "obstacle_distance_m": obstacle_dist,
            "fault_injection": {
                "type": "camera_frame_drop",
                "trigger_step": rng.randint(2, 5),
                "duration_s": fault_dur,
            },
            "initial_battery_pct": battery,
        }
        (out / f"scenario_{i:02d}.yaml").write_text(
            yaml.safe_dump(scenario, sort_keys=False), encoding="utf-8"
        )


if __name__ == "__main__":
    generate_scenarios()
    print("Generated 20 scenarios in scenarios/")
