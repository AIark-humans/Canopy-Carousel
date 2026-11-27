"""Rebuild the paper's five figures from the retained trial CSV.

Each configuration has 300 trials with shared seed IDs. Costs are medians
among successful runs. A baseline's camera count K is chosen separately for
each arena and swarm size: it must acquire at least as often as Carousel,
then the lowest median cost wins (ties go to lower K).
"""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


HERE = Path(__file__).resolve().parent
ARENAS = (500, 1000, 2000)
SWARMS = (10, 15, 20, 25, 30)
METHODS = ("carousel", "canopy_iter60", "belief_diffusion", "olfati_saber")
COMPARISONS = ("belief_diffusion", "olfati_saber", "canopy_iter60")
LABEL = {
    "carousel": "Carousel",
    "canopy_iter60": "Canopy",
    "belief_diffusion": "Belief Diffusion",
    "olfati_saber": "Olfati-Saber",
}
COLOR = {
    "carousel": "#176b87",
    "canopy_iter60": "#81919d",
    "belief_diffusion": "#ca6b26",
    "olfati_saber": "#714dac",
}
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
SEEDS = 300
BOOTSTRAPS = 5000


def configurations():
    for arena in ARENAS:
        for swarm in SWARMS:
            for method in METHODS:
                if method in METHODS[:2]:
                    counts = (0,)
                else:
                    max_camera_count = min(20, swarm)
                    counts = range(2, max_camera_count + 1)

                for cameras in counts:
                    yield arena, swarm, method, cameras


def read_trials(path):
    data = {}
    for configuration in configurations():
        data[configuration] = {
            "success": np.zeros(SEEDS, bool),
            "cost": np.full(SEEDS, np.nan),
            "time": np.full(SEEDS, np.inf),
            "seen": np.zeros(SEEDS, bool),
        }

    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != FIELDS:
            raise ValueError("Unexpected results.csv columns")
        for row in reader:
            key = (
                int(row["arena_side_m"]),
                int(row["swarm_size"]),
                row["case_id"],
                int(row["num_active_drones"]),
            )
            seed = int(row["run_seed"])

            if (
                key not in data
                or not 0 <= seed < SEEDS
                or data[key]["seen"][seed]
            ):
                raise ValueError(f"Unexpected or duplicate trial: {key}, seed {seed}")

            if row["success"] not in ("True", "False"):
                raise ValueError(f"Invalid success value: {row['success']}")

            trial = data[key]
            trial["seen"][seed] = True
            acquired = row["success"] == "True"
            trial["success"][seed] = acquired
            trial["time"][seed] = float(row["elapsed_time_s"])
            # Leave failed runs as NaN costs so cost comparisons only use successful trials.
            if acquired:
                trial["cost"][seed] = float(row["drone_seconds"])

    missing = [key for key, trial in data.items() if not trial["seen"].all()]
    if missing:
        raise ValueError(f"Incomplete 300-seed design; first missing group: {missing[0]}")
    return data


def save_table(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def original_baseline(data, arena, swarm, method, carousel_count):
    choices = []
    for cameras in range(2, min(20, swarm) + 1):
        trial = data[arena, swarm, method, cameras]
        acquired = int(trial["success"].sum())
        if acquired >= carousel_count:
            median_cost = float(np.nanmedian(trial["cost"]))
            choices.append((median_cost, cameras))

    if not choices:
        raise ValueError(f"No qualifying K for {arena} m, N={swarm}, {method}")

    _, selected_camera_count = min(choices)
    return selected_camera_count


def select_and_plot_cost(data, out, rng):
    chosen = {}
    summary = []
    for arena in ARENAS:
        for swarm in SWARMS:
            carousel_trials = data[arena, swarm, "carousel", 0]
            carousel_count = int(carousel_trials["success"].sum())

            for method in METHODS:
                cameras = 0
                if method in METHODS[2:]:
                    cameras = original_baseline(data, arena, swarm, method, carousel_count)

                trial = data[arena, swarm, method, cameras]
                costs = trial["cost"][trial["success"]]
                if len(costs) == 0:
                    raise ValueError(f"No acquisitions for {arena}, {swarm}, {method}")

                samples = rng.choice(costs, size=(BOOTSTRAPS, len(costs)), replace=True)
                sample_medians = np.median(samples, axis=1)
                low, high = np.percentile(sample_medians, (2.5, 97.5))
                chosen[arena, swarm, method] = cameras

                selected_k = ""
                if cameras != 0:
                    selected_k = cameras

                summary_row = {
                    "arena_side_m": arena,
                    "swarm_size": swarm,
                    "case_id": method,
                    "selected_k": selected_k,
                    "n_runs": SEEDS,
                    "n_acquired": int(trial["success"].sum()),
                    "acquisition_rate": float(trial["success"].mean()),
                    "median_drone_seconds": float(np.median(costs)),
                    "median_ci95_low": float(low),
                    "median_ci95_high": float(high),
                }
                summary.append(summary_row)

    save_table(out / "selected_models_and_summary.csv", summary)

    for arena in ARENAS:
        figure, axis = plt.subplots(figsize=(10, 6.8), layout="constrained")
        for method in METHODS:
            rows = [
                row for row in summary
                if row["arena_side_m"] == arena and row["case_id"] == method
            ]
            median_costs = np.array([row["median_drone_seconds"] for row in rows])
            lower_bounds = np.array([row["median_ci95_low"] for row in rows])
            upper_bounds = np.array([row["median_ci95_high"] for row in rows])
            error_bars = np.vstack((median_costs - lower_bounds, upper_bounds - median_costs))
            axis.errorbar(
                SWARMS,
                median_costs,
                yerr=error_bars,
                label=LABEL[method],
                color=COLOR[method],
                marker="o",
                capsize=4)

        axis.set(
            title=f"{arena} m arena: acquisition-matched sensing cost",
            xlabel="Swarm size (UAVs)",
            ylabel="Median active-drone-seconds per successful run")
        axis.set_xticks(SWARMS)
        axis.grid(axis="y", alpha=.3)
        axis.legend(frameon=False)
        figure.savefig(out / f"{arena}m_median_drone_seconds.png", dpi=220)
        figure.savefig(out / f"{arena}m_median_drone_seconds.pdf")
        plt.close(figure)

    return chosen


def plot_acquisition_times(data, chosen, out, rng):
    """Combine results across all five swarm sizes, keeping runs with the same seed together when
    estimating uncertainty.
    """
    times = np.arange(0, 901, 5)
    figure, axes = plt.subplots(1, 3, figsize=(18, 6.5), sharey=True, layout="constrained")
    rows = []
    for axis, arena in zip(axes, ARENAS):
        for method in METHODS:
            elapsed_by_swarm_size = []
            for swarm in SWARMS:
                cameras = chosen[arena, swarm, method]
                trial = data[arena, swarm, method, cameras]
                elapsed_times = np.where(trial["success"], trial["time"], np.inf)
                elapsed_by_swarm_size.append(elapsed_times)

            elapsed = np.column_stack(elapsed_by_swarm_size)

            # Resample whole seeds so the five swarm outcomes for a seed stay together.
            counts_at_times = []
            for time_s in times:
                acquired = elapsed <= time_s
                counts_at_times.append(acquired.sum(axis=1))

            counts_by_seed = np.array(counts_at_times, dtype=np.int16).T
            total_acquisitions = counts_by_seed.sum(axis=0)
            draws = rng.integers(0, SEEDS, size=(BOOTSTRAPS, SEEDS))
            resampled = np.empty((BOOTSTRAPS, len(times)), dtype=np.int16)

            # Process the resamples in batches to avoid creating one huge array in memory.
            for start in range(0, BOOTSTRAPS, 250):
                end = min(start + 250, BOOTSTRAPS)
                seed_indices = draws[start:end]
                resampled_acquisitions = counts_by_seed[seed_indices].sum(axis=1)
                resampled[start:end] = resampled_acquisitions

            low, high = np.percentile(resampled, (2.5, 97.5), axis=0)
            axis.plot(times, total_acquisitions, color=COLOR[method], label=LABEL[method])
            axis.fill_between(times, low, high, color=COLOR[method], alpha=.12)

            for time_s, total, lower_bound, upper_bound in zip(
                times, total_acquisitions, low, high):
                row = {
                    "arena_side_m": arena,
                    "case_id": method,
                    "time_s": int(time_s),
                    "cumulative_acquisitions": int(total),
                    "ci95_low": float(lower_bound),
                    "ci95_high": float(upper_bound),
                }
                rows.append(row)

        axis.set(
            title=f"{arena} m",
            xlabel="Time to first acquisition (s)",
            xlim=(0, 900),
            ylim=(0, 1550))
        axis.grid(axis="y", alpha=.3)

    axes[0].set_ylabel("Cumulative acquisitions out of 1,500 runs")
    axes[0].legend(frameon=False)
    figure.savefig(out / "time_vs_number_of_acquisitions.png", dpi=220)
    figure.savefig(out / "time_vs_number_of_acquisitions.pdf")
    plt.close(figure)
    save_table(out / "time_vs_number_of_acquisitions.csv", rows)


def sampled_medians(cost, draws):
    """Failed runs have NaN costs so they do not affect the median."""
    sample = cost[draws]
    with np.errstate(all="ignore"):
        median_costs = np.nanmedian(sample, axis=1)
        acquisition_counts = np.isfinite(sample).sum(axis=1)

    return median_costs, acquisition_counts


def bootstrap_baseline(data, arena, swarm, method, draws, carousel_counts):
    """Repeat the baseline camera-count selection for every resample rather than treating the
    original winner as fixed.
    """
    counts_by_camera = []
    medians_by_camera = []
    for cameras in range(2, min(20, swarm) + 1):
        trial_costs = data[arena, swarm, method, cameras]["cost"]
        median_costs, acquisitions = sampled_medians(trial_costs, draws)
        medians_by_camera.append(median_costs)
        counts_by_camera.append(acquisitions)

    counts = np.array(counts_by_camera)
    medians = np.array(medians_by_camera)
    qualified = counts >= carousel_counts[None, :]

    # If none of the camera counts matches Carousel's success count, use the most successful
    # count(s) instead.
    no_match = ~qualified.any(axis=0)
    highest_counts = counts.max(axis=0)
    fallback_eligible = counts == highest_counts
    eligible = np.where(no_match[None, :], fallback_eligible, qualified)

    candidate_cost = np.where(eligible, medians, np.inf)
    winner = np.argmin(candidate_cost, axis=0)  # Counts are ordered from smallest to largest, so fewer cameras win a cost tie.
    selected_costs = candidate_cost[winner, np.arange(BOOTSTRAPS)]
    two_camera_counts = counts[0]
    return selected_costs, two_camera_counts


def plot_savings(data, chosen, out):
    """Estimate the uncertainty in percentage savings by resampling runs and averaging across the
    five swarm sizes.
    """
    rng = np.random.default_rng(20261001)
    bootstrap_savings = {}
    point_estimates = {}
    for arena in ARENAS:
        for method in COMPARISONS:
            bootstrap_savings[arena, method] = []
            point_estimates[arena, method] = []

    reliability = []
    for arena in ARENAS:
        for swarm in SWARMS:
            # Use the same seed draws for all methods in this arena and swarm size.
            draws = rng.integers(0, SEEDS, size=(BOOTSTRAPS, SEEDS), dtype=np.int16)
            carousel = data[arena, swarm, "carousel", 0]
            carousel_bootstrap_costs, carousel_counts = sampled_medians(carousel["cost"], draws)
            carousel_median_cost = float(np.nanmedian(carousel["cost"]))

            for method in COMPARISONS:
                if method == "canopy_iter60":
                    comparison = data[arena, swarm, method, 0]
                    comparison_bootstrap_costs, _ = sampled_medians(comparison["cost"], draws)
                else:
                    comparison_bootstrap_costs, two_camera_counts = bootstrap_baseline(
                        data,
                        arena,
                        swarm,
                        method,
                        draws,
                        carousel_counts)
                    two_camera_trials = data[arena, swarm, method, 2]
                    sample_differences = (carousel_counts - two_camera_counts) / SEEDS
                    low, high = np.percentile(sample_differences, (2.5, 97.5))
                    carousel_probability = carousel["success"].mean()
                    baseline_probability = two_camera_trials["success"].mean()
                    reliability_row = {
                        "arena_side_m": arena,
                        "swarm_size": swarm,
                        "baseline": LABEL[method],
                        "baseline_id": method,
                        "carousel_probability": float(carousel_probability),
                        "baseline_probability": float(baseline_probability),
                        "delta_p": float(carousel_probability - baseline_probability),
                        "ci95_low": float(low),
                        "ci95_high": float(high),
                    }
                    reliability.append(reliability_row)

                    selected_camera_count = chosen[arena, swarm, method]
                    comparison = data[arena, swarm, method, selected_camera_count]

                comparison_median_cost = float(np.nanmedian(comparison["cost"]))
                sample_savings = (
                    100 * (comparison_bootstrap_costs - carousel_bootstrap_costs)
                    / comparison_bootstrap_costs
                )
                point_savings = (
                    100 * (comparison_median_cost - carousel_median_cost)
                    / comparison_median_cost
                )
                bootstrap_savings[arena, method].append(sample_savings)
                point_estimates[arena, method].append(point_savings)

    save_table(out / "reliability_k2.csv", reliability)
    savings = []
    for arena in ARENAS:
        for method in COMPARISONS:
            distribution = np.mean(bootstrap_savings[arena, method], axis=0)
            if not np.isfinite(distribution).all():
                raise ValueError(f"Undefined bootstrap cost for {arena} m, {method}")
            low, high = np.percentile(distribution, (2.5, 97.5))
            savings_row = {
                "comparison": LABEL[method],
                "comparison_id": method,
                "arena_side_m": arena,
                "saving_pct": float(np.mean(point_estimates[arena, method])),
                "ci95_low_pct": float(low),
                "ci95_high_pct": float(high),
            }
            savings.append(savings_row)

    save_table(out / "cost_savings.csv", savings)

    figure, axis = plt.subplots(figsize=(10.7, 6.3), layout="constrained")
    positions = (10, 9, 8, 6, 5, 4, 2, 1, 0)
    axis.axvline(0, color="gray", linestyle="--")
    for row_position, row in zip(positions, savings):
        point = row["saving_pct"]
        lower_error = point - row["ci95_low_pct"]
        upper_error = row["ci95_high_pct"] - point
        axis.errorbar(
            point,
            row_position,
            xerr=[[lower_error], [upper_error]],
            fmt="o",
            color=COLOR[row["comparison_id"]],
            capsize=4)

    labels = [
        f"{row['arena_side_m']:,} m   {row['comparison']}"
        for row in savings
    ]
    axis.set_yticks(positions, labels)
    axis.set(
        xlabel="Reduction in active-drone-seconds vs comparison method (%)",
        title="Carousel sensing-cost saving",
        ylim=(-.7, 10.7))
    axis.grid(axis="x", alpha=.3)
    figure.savefig(out / "cost_savings_ci.png", dpi=300)
    figure.savefig(out / "cost_savings_ci.pdf")
    plt.close(figure)
    return savings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, default=HERE / "results.csv")
    parser.add_argument("--output-dir", type=Path, default=HERE / "figures")
    args = parser.parse_args()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    data = read_trials(args.results)
    rng = np.random.default_rng(20260930)
    chosen = select_and_plot_cost(data, output, rng)
    plot_acquisition_times(data, chosen, output, rng)
    savings = plot_savings(data, chosen, output)
    print(f"Rebuilt five figures from {len(data) * SEEDS:,} trials in {output}")
    for row in savings:
        print(f"{row['arena_side_m']} m, {row['comparison']}: {row['saving_pct']:.2f}%")


if __name__ == "__main__":
    main()
