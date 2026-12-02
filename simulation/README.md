<a name="carousel-and-canopy-simulation-evaluation"></a>

# Canopy & Carousel: Simulation Evaluation

This folder contains the controller code and **153,000 retained trials** behind the paper's five figures. See the [comparative results](../README.md#comparative-results) for the saved figures and summary tables.

## Files

| Area | Files |
| --- | --- |
| Controllers | [`agent.py`](agent.py), [`belief_agent.py`](belief_agent.py), [`canopy_agent.py`](canopy_agent.py), [`canopy_simulation.py`](canopy_simulation.py), [`carousel.py`](carousel.py) |
| Simulation and trial design | [`simulation.py`](simulation.py), [`target.py`](target.py), [`experiment.py`](experiment.py), [`run_simulations.py`](run_simulations.py) |
| Retained trials and analysis | [`results.csv`](results.csv), [`make_figures.py`](make_figures.py) |

The controller modules hold the motion and sensing rules. The four methods share parts of the simulator.

## Evaluation

The trial design covers **510 configurations with 300 seeds each**. Each trial lasts at most 900 seconds of simulated time. Sensing cost is the sum of active cameras × 0.05 seconds until acquisition or timeout.

The two static-camera baselines sweep K=2 through `min(20,N)`. For each arena and swarm size, the analysis selects the baseline with the lowest successful-run median sensing cost among those with at least as many acquisitions as Carousel; ties go to smaller K. Carousel and Canopy use their dynamic camera schedules.

The arena-specific median-cost comparisons use 5,000 successful-run bootstrap resamples. The acquisition curves resample shared seeds across swarm sizes. The savings comparison repeats baseline selection within each of 5,000 shared-seed bootstrap samples, then averages percentage savings across five swarm sizes. Shared seeds are approximate scenario pairs because controllers initialize headings differently.

The selected Canopy iteration 60 weights are stated in `experiment.py`. The baseline bond length is 4.8317902627656535 m; the manuscript rounds it to 4.83 m.

## Quick verification

From the repository root, with the simulation's Python dependencies installed:

```sh
python simulation/run_simulations.py --quick
python simulation/make_figures.py --results simulation/results.csv --output-dir simulation/generated_figures
```

The first command exercises all 510 configurations for five time steps with one seed; it is a smoke test, not a full experiment. The second rebuilds figures and summaries using the archived trials. Generated output is kept separate from the retained results.
