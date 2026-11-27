"""Run the paper's simulation design and save one CSV row per trial.

The full sweep is large (153,000 trials). Use --quick for a short check.
Results are written to generated_runs/ so the retained paper data stays intact.
"""

import argparse
import csv
from pathlib import Path

from experiment import MAX_STEPS, METHODS, run_trial


HERE = Path(__file__).resolve().parent
FIELDS = (
    "run_seed",
    "arena_side_m",
    "swarm_size",
    "case_id",
    "num_active_drones",
    "success",
    "drone_seconds",
    "elapsed_time_s",
)


def cases_for(swarm_size):
    """Use zero as a label for methods that change their camera count during the run; test each
    fixed camera count for the other methods.
    """
    for method in METHODS:
        if method in ("carousel", "canopy_iter60"):
            camera_counts = (0,)
        else:
            max_camera_count = min(20, swarm_size)
            camera_counts = range(2, max_camera_count + 1)

        for cameras in camera_counts:
            yield method, cameras


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quick", action="store_true", help="Run one seed for five time steps")
    parser.add_argument("--seeds", type=int, default=300, help="Use seeds 0 through N-1 (default: 300)")
    parser.add_argument("--arenas", type=int, nargs="+", default=[500, 1000, 2000])
    parser.add_argument("--swarm-sizes", type=int, nargs="+", default=[10, 15, 20, 25, 30])
    parser.add_argument("--output", type=Path, help="Output CSV path")
    args = parser.parse_args()
    if (
        args.seeds < 1
        or any(swarm_size < 2 for swarm_size in args.swarm_sizes)
        or any(arena_side < 1 for arena_side in args.arenas)
    ):
        parser.error("seeds, swarm sizes, and arena sides must be positive (swarm size >= 2)")

    if args.quick:
        seed_count = 1
        steps = 5
        default_filename = "quick.csv"
    else:
        seed_count = args.seeds
        steps = MAX_STEPS
        default_filename = "results.csv"

    output = args.output or HERE / "generated_runs" / default_filename
    output.parent.mkdir(parents=True, exist_ok=True)

    cases_per_arena = 0
    for swarm_size in args.swarm_sizes:
        cases_per_arena += len(list(cases_for(swarm_size)))

    total = seed_count * len(args.arenas) * cases_per_arena
    print(f"Running {total:,} trials; writing {output}", flush=True)

    # Write rows as they finish so a large run does not need to hold all results in memory.
    with output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        rows_written = 0
        for seed in range(seed_count):
            for arena in args.arenas:
                for swarm_size in args.swarm_sizes:
                    for method, cameras in cases_for(swarm_size):
                        row = run_trial(method, cameras, seed, arena, swarm_size, steps)
                        writer.writerow(row)
                        rows_written += 1

            print(f"Seed {seed + 1}/{seed_count}: {rows_written:,} rows", flush=True)

    print(f"Finished: {output}")


if __name__ == "__main__":
    main()
