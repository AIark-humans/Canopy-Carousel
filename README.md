# Canopy & Carousel: Distributed Sensing for Autonomous UAV Swarms

## Overview

Canopy and Carousel are Ishaan Kumar’s original 2D swarm controllers for acquiring a moving target with bearing-only cameras. The study compares their sensing cost and acquisition rate with the Olfati–Saber and Belief Diffusion baselines.

In the 2,000 m arena, Carousel reduced successful-run median sensing cost by **44.07% versus Olfati–Saber** and **29.65% versus Belief Diffusion**, averaged across swarm sizes. Both selected baselines acquired the target in more trials in that arena.

## Motivation

Motion control determines how drones move. Sensing coordination determines which cameras collect bearings. Triangulation needs bearings from multiple positions, so the design problem is to keep enough cameras active for acquisition while limiting redundant camera-on time.

## Canopy

Canopy steers drones with separation, alignment, and cohesion on a local Delaunay graph. Elected roots exchange motion information, and members align with their root. Root cameras stay on. Five consecutive similar bearings at a root activate its tree’s cameras, and five consecutive misses switch the member cameras off.

## Carousel

Carousel uses the same initial network and steers at fixed speed by adjusting drone headings. It passes the *parcel*, a bearing-based estimate of the target’s position and velocity, among roots. Up to eight roots search before a parcel exists. Once a root holds the parcel, its camera and, when available, the camera of the reachable tree member with the greatest cross-track separation form the sensing pair.

## Algorithm Architecture

Both controllers form local links with an empty-circumcircle test, elect roots by degree, and assign members to roots with a breadth-first traversal.

![Canopy topology with local links and circled roots in three shaded tree groups](docs/figures/canopy_root_group_assignment.png)

![Carousel architecture showing the parcel holder, its active cross-track member, and the handoff to the next root](docs/figures/carousel_architecture_overview.png)

| Comparison baseline | Steering rule |
| --- | --- |
| Olfati–Saber | Uses an alpha-lattice for flocking and a virtual leader steered by the shared triangulated fix. |
| Belief Diffusion | Uses the same alpha-lattice and steers each drone toward a local estimate averaged with its neighbors’ estimates. |

## Simulation Environment

| Setting | Value |
| --- | --- |
| Square arena side | 500 m, 1,000 m, or 2,000 m |
| Swarm size | 10, 15, 20, 25, or 30 drones |
| Trial design | 153,000 trials across 510 configurations, with 300 seeds per configuration |
| Time step and trial limit | 0.05 s and 900 s |
| Camera model | 80° forward field of view, range-dependent Johnson detection probability, noisy bearings, and false positives |

A run counts as an acquisition at the first fresh fix triangulated solely from true detections and within 1 m of the target. Sensing cost is measured in active-drone-seconds, the sum of camera-on time across the swarm through acquisition or timeout.

## Comparative Results

For each baseline, arena, and swarm size, the comparison selects the fixed camera count with the lowest successful-run median cost among counts that acquired in at least as many trials as Carousel.

**Carousel sensing-cost savings.** The table averages percentage reductions in successful-run median active-drone-seconds across the five swarm sizes. Brackets show 95% bootstrap confidence intervals. Negative values indicate higher cost for Carousel. [Saved savings and intervals](results/data/cost_savings.csv)

| Arena side | vs. Olfati–Saber | vs. Belief Diffusion | vs. Canopy |
| --- | ---: | ---: | ---: |
| 500 m | −20.31% [−34.58%, −11.52%] | −17.00% [−31.38%, −10.75%] | 54.99% [50.41%, 59.71%] |
| 1,000 m | 31.10% [21.51%, 36.08%] | 4.77% [−7.26%, 9.83%] | 47.98% [42.15%, 54.00%] |
| 2,000 m | **44.07%** [35.88%, 51.61%] | **29.65%** [20.93%, 36.36%] | 39.16% [30.89%, 45.13%] |

![Carousel sensing-cost savings by arena and comparison method, with 95% bootstrap confidence intervals](results/figures/cost_savings_ci.png)

**Acquisition rate by 900 s.** Each rate uses the saved counts from 1,500 trials per method and arena, pooled across the five swarm sizes. [Saved acquisition counts](results/data/time_vs_number_of_acquisitions.csv)

| Arena side | Carousel | Canopy | Olfati–Saber | Belief Diffusion |
| --- | ---: | ---: | ---: | ---: |
| 500 m | 100% | 100% | 100% | 100% |
| 1,000 m | 99.40% | 99.53% | 99.60% | 100% |
| 2,000 m | 72.47% | 68.27% | 75.13% | 81.00% |

Both baselines used less sensing time than Carousel at 500 m. The 1,000 m interval against Belief Diffusion includes zero. The intervals use shared seed IDs as approximate scenario pairs because initial headings differ across controllers. [Per-configuration results](results/data/selected_models_and_summary.csv)

![Cumulative first acquisitions and confidence bands over 900 seconds in the three arenas](results/figures/time_vs_number_of_acquisitions.png)

## Repository Guide

The release scripts use sibling imports and look for data in `simulation/`. The controller modules, runners, and analysis script share that directory. [Simulation directory](simulation/)

| Area | What to read | Files |
| --- | --- | --- |
| Canopy | Local graph construction, root election, motion, and tree camera activation | [`canopy_agent.py`](simulation/canopy_agent.py), [`canopy_simulation.py`](simulation/canopy_simulation.py) |
| Carousel | Heading control, parcel updates and handoff, and camera selection | [`carousel.py`](simulation/carousel.py) |
| Baselines | Olfati–Saber flocking, local belief diffusion, and the reference Reynolds boids controller | [`agent.py`](simulation/agent.py), [`belief_agent.py`](simulation/belief_agent.py), [`reynolds.py`](simulation/reynolds.py) |
| Simulation | Shared bearing triangulation and Olfati–Saber loop, target motion, trial scoring, and the batch runner | [`simulation.py`](simulation/simulation.py), [`target.py`](simulation/target.py), [`experiment.py`](simulation/experiment.py), [`run_simulations.py`](simulation/run_simulations.py) |
| Analysis | Existing analysis and plotting entry point and its input data | [`make_figures.py`](simulation/make_figures.py), [retained trial CSV](simulation/results.csv) |
| Results | Saved comparison summaries and figures | [Data](results/data/), [Figures](results/figures/) |
| Documentation | Architecture figures and the 2D evaluation guide | [Architecture figures](docs/figures/), [Simulation guide](simulation/README.md), [Python dependencies](simulation/requirements.txt) |

## Author

**Ishaan Kumar** developed Canopy’s root-and-tree sensing policy and Carousel’s rotating camera assignment and parcel-based coordination. [Software citation](CITATION.cff), [code license](LICENSE), [data and figure license](LICENSE-DATA.md)
