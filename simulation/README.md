# Carousel and Canopy: Simulation Evaluation

Version 1.0.0. This folder contains the code and retained trial data behind the paper's five figures. The 153,000-row `results.csv` is included so the figures can be rebuilt without rerunning the long simulation.

## What is needed

| Purpose | Files |
| --- | --- |
| Rebuild the paper figures from the retained trials | `make_figures.py`, `results.csv`, `requirements.txt` |
| Rerun the trials | `run_simulations.py`, `experiment.py`, `agent.py`, `belief_agent.py`, `canopy_agent.py`, `canopy_simulation.py`, `carousel.py`, `simulation.py`, `target.py`, `requirements.txt` |
| Cite and reuse the release | `CITATION.cff`, `LICENSE`, `LICENSE-DATA.md` |

The controller modules hold the motion, sensing, and target rules. They are separate because the four methods share parts of the simulator. Generated figures, caches, run chunks, diagnostics, weight logs, and a copy of the draft manuscript are not required in the archive.

## Rebuild the figures

Use Python 3.10 or newer and install the two dependencies:

```sh
python -m pip install -r requirements.txt
python make_figures.py
```

This writes five PNG and PDF figures plus their numeric tables to `figures/`:

- Figures 1–3: `{500,1000,2000}m_median_drone_seconds`
- Figure 4: `cost_savings_ci`
- Figure 5: `time_vs_number_of_acquisitions`
- Tables: `selected_models_and_summary.csv`, `cost_savings.csv`, `reliability_k2.csv`, and `time_vs_number_of_acquisitions.csv`

The script checks that every one of the 510 configurations contains seeds 0–299 exactly once. The two static-camera baselines sweep K=2 through `min(20,N)`. For each arena and swarm size, the baseline with the lowest successful-run median sensing cost is selected among those with at least as many acquisitions as Carousel; ties go to smaller K. Carousel and Canopy use their dynamic camera schedules. Figures 1–3 use 5,000 successful-run bootstrap resamples. Figure 5 resamples shared seeds across swarm sizes. Figure 4 repeats baseline selection within each of 5,000 shared-seed bootstrap samples, then averages percentage savings across five swarm sizes. Shared seeds are approximate scenario pairs because controllers initialize headings differently.

To analyze another *complete* 300-seed trial CSV:

```sh
python make_figures.py --results generated_runs/results.csv --output-dir generated_analysis
```

## Rerun the simulation

Start with a short execution check:

```sh
python run_simulations.py --quick --arenas 500 --swarm-sizes 10
```

Run the full design (510 configurations × 300 seeds = 153,000 trials):

```sh
python run_simulations.py
```

The runner is deliberately sequential and writes one CSV row at a time. A full rerun takes substantial compute time. It writes `generated_runs/results.csv`, leaving the retained `results.csv` untouched. Use `--output` to choose another file. This simple runner does not resume an interrupted run; rerun it with a fresh output path if needed.

Each trial lasts at most 900 seconds of simulated time. Success is the first actual target observation within 1 m. Sensing cost is the sum of active cameras × 0.05 seconds until acquisition or timeout. The selected Canopy iteration 60 weights are stated in `experiment.py`. The baseline bond length is 4.8317902627656535 m; the corrected manuscript rounds it to 4.83 m.

## Verification and reuse

The simplified trial function matched nine selected retained rows exactly, and the sequential quick run matched all 20 rows of the previous quick run. The complete 153,000-trial simulation was not rerun during packaging. The figure script was checked against the retained paper values and tables.

Ishaan Kumar releases the code and documentation under the [MIT License](../LICENSE). The retained trial data and generated tables and figures are under [CC BY 4.0](../LICENSE-DATA.md). Cite this software using [CITATION.cff](../CITATION.cff).
