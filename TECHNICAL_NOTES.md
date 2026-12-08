# Canopy & Carousel: Camera Scheduling for Drone Swarms

I developed Canopy and Carousel so drones could share the work of locating an object without keeping every camera active. Canopy keeps a lead camera active within each group; Carousel rotates that responsibility. I wrote the 2D simulator and tested both designs in **153,000 trials across 510 configurations**.

**Up to 44% less camera time on successful runs.** In the 2 km simulated arena, Carousel cut median camera-on time by **44% versus Olfati–Saber** and **30% versus Belief Diffusion** among successful runs. It located the object in **72%** of trials, versus **75%** and **81%**, respectively. Including timed-out trials, Carousel used **1,600 camera-on seconds per acquisition** across the swarm, versus **2,598** and **1,748**, respectively.

**Recognition:** Poster accepted for the 2026 Southwest Robotics Symposium at Arizona State University (Tempe, Arizona).

**Status:** Ongoing research; simulation benchmark completed and poster accepted for presentation.

[Comparative results](#comparative-results) · [Algorithm architecture](#algorithm-architecture) · [Simulation environment](#simulation-environment) · [Repository guide](#repository-guide)

## Comparative results

In the 2,000 m arena, Carousel reduced successful-run median sensing cost by **44.07% versus Olfati–Saber** and **29.65% versus Belief Diffusion**, averaged across swarm sizes. Carousel acquired in 72.47% of trials, versus 75.13% for Olfati–Saber and 81.00% for Belief Diffusion.

A run counts as an acquisition at the first fresh fix triangulated solely from true detections and within 1 m of the target. Sensing cost is measured in active-drone-seconds, the sum of camera-on time across the swarm through acquisition or timeout.

For Olfati–Saber and Belief Diffusion, in each arena and at each swarm size, the comparison selects the fixed camera count with the lowest successful-run median cost among counts that acquired in at least as many trials as Carousel.

### Carousel sensing-cost savings

The table averages percentage reductions in successful-run median active-drone-seconds across the five swarm sizes. Brackets show 95% bootstrap confidence intervals. Negative values indicate higher cost for Carousel. [Saved savings and intervals](results/data/cost_savings.csv)

| Arena side | vs. Olfati–Saber | vs. Belief Diffusion | vs. Canopy |
| --- | ---: | ---: | ---: |
| 500 m | −20.31% [−34.58%, −11.52%] | −17.00% [−31.38%, −10.75%] | 54.99% [50.41%, 59.71%] |
| 1,000 m | 31.10% [21.51%, 36.08%] | 4.77% [−7.26%, 9.83%] | 47.98% [42.15%, 54.00%] |
| 2,000 m | **44.07%** [35.88%, 51.61%] | **29.65%** [20.93%, 36.36%] | 39.16% [30.89%, 45.13%] |

<p align="center">
  <a href="results/figures/cost_savings_ci.png"><img src="results/figures/cost_savings_ci.png" alt="Carousel sensing-cost savings by arena and comparison method, with 95% bootstrap confidence intervals" width="640"></a>
  <br>
  <em>Error bars mark the 95% bootstrap confidence intervals from the table.</em>
</p>

### Acquisition rate by 900 s

Each rate uses the saved counts from 1,500 trials per method and arena, pooled across the five swarm sizes. [Saved acquisition counts](results/data/time_vs_number_of_acquisitions.csv)

| Arena side | Carousel | Canopy | Olfati–Saber | Belief Diffusion |
| --- | ---: | ---: | ---: | ---: |
| 500 m | 100% | 100% | 100% | 100% |
| 1,000 m | 99.40% | 99.53% | 99.60% | 100% |
| 2,000 m | 72.47% | 68.27% | 75.13% | 81.00% |

Both baselines used less sensing time than Carousel at 500 m. The 1,000 m interval against Belief Diffusion includes zero. The intervals use shared seed identifiers as approximate scenario pairs because initial headings differ across controllers. [Per-configuration results](results/data/selected_models_and_summary.csv)

<p align="center">
  <a href="results/figures/time_vs_number_of_acquisitions.png"><img src="results/figures/time_vs_number_of_acquisitions.png" alt="Cumulative first acquisitions and confidence bands over 900 seconds in the three arenas" width="640"></a>
  <br>
  <em>Cumulative first acquisitions provide context for the sensing-cost comparison.</em>
</p>

### Supplementary all-run cost

Including camera-on time from timed-out trials, the archived 2,000 m configurations yield the following descriptive comparison (total active-drone-seconds divided by acquisitions, pooled across swarm sizes). This is distinct from the successful-run median above.

| Controller | Acquisitions / 1,500 | Active-drone-seconds per acquisition |
| --- | ---: | ---: |
| Carousel | 1,087 | 1,600 |
| Belief Diffusion | 1,215 | 1,748 |
| Olfati–Saber | 1,127 | 2,598 |

## Motivation

A camera can tell a drone which direction to look, but a single bearing does not tell it how far away the target is. Bearings from several drones can narrow down that position, provided their viewpoints are sufficiently separated.

I wanted to coordinate how the drones sense as well as how they move. Keeping every camera active adds sensing time, but switching cameras off can remove the viewpoints needed for triangulation. Canopy and Carousel explore that trade-off.

## Algorithm architecture

Both controllers form local links with an empty-circumcircle test, elect roots by degree, and assign members to roots with a breadth-first traversal.

### Canopy

I developed Canopy to organize drones into tree-like groups, with continuously sensing roots deciding when their members should activate their cameras. Five consecutive similar bearings at a root activate its tree’s cameras; five consecutive misses switch the member cameras off.

The drones move using separation, alignment, and cohesion on a local Delaunay graph. Roots exchange motion information, while members align with their root.

<p align="center">
  <a href="docs/figures/canopy_root_group_assignment.png"><img src="docs/figures/canopy_root_group_assignment.png" alt="Canopy topology with local links and circled roots in three shaded tree groups" width="640"></a>
  <br>
  <em>Canopy divides the local network into tree-like groups. Circled drones are the roots, and the shaded regions show their assigned members.</em>
</p>

### Carousel

I took this one step further with Carousel, rotating sensing responsibility among the roots themselves. A transferable *parcel* carries a bearing-based estimate of the target’s position and velocity from one root to the next.

Up to eight roots search before a parcel exists. Once a root holds the parcel, its camera and, when available, the camera of the reachable tree member with the greatest cross-track separation form the sensing pair. This adds a second viewpoint while limiting camera activation.

Carousel uses the same initial network as Canopy and steers at fixed speed by adjusting drone headings.

<p align="center">
  <a href="docs/figures/carousel_architecture_overview.png"><img src="docs/figures/carousel_architecture_overview.png" alt="Carousel architecture showing the parcel holder, its active cross-track member, and the handoff to the next root" width="640"></a>
  <br>
  <em>Carousel passes the target-state parcel between roots. The parcel holder and its selected cross-track member provide separated sensing viewpoints.</em>
</p>

### Comparison baselines

| Comparison baseline | Steering rule |
| --- | --- |
| Olfati–Saber | Uses an alpha-lattice for flocking and a virtual leader steered by the shared triangulated fix. |
| Belief Diffusion | Uses the same alpha-lattice and steers each drone toward a local estimate averaged with its neighbors’ estimates. |

## Simulation environment

| Setting | Value |
| --- | --- |
| Square arena side | 500 m, 1,000 m, or 2,000 m |
| Swarm size | 10, 15, 20, 25, or 30 drones |
| Trial design | 153,000 trials across 510 configurations, with 300 seeds per configuration |
| Time step and trial limit | 0.05 s and 900 s |
| Camera model | 80° forward field of view, range-dependent Johnson detection probability, noisy bearings, and false positives |

The benchmark compares complete controllers, including their motion policies, rather than holding motion fixed to isolate camera scheduling. Groups and network links are formed at initialization. Camera assignments and handoffs are simulated with a shared target-state tracker and idealized coordination; the default benchmark does not measure network latency or packet loss. The offline acquisition scorer uses simulation ground truth. Camera-on time excludes propulsion, computation, and communication energy.

## Future work

A natural next step would be to test camera coordination with communication delays and packet loss, then evaluate the approach on physical drones.

## Repository guide

The controller modules, trial runners, and analysis scripts are in [simulation/](simulation/).

| Area | What to read | Files |
| --- | --- | --- |
| Canopy | Local graph construction, root election, motion, and tree camera activation | [`canopy_agent.py`](simulation/canopy_agent.py), [`canopy_simulation.py`](simulation/canopy_simulation.py) |
| Carousel | Heading control, parcel updates and handoff, and camera selection | [`carousel.py`](simulation/carousel.py) |
| Baselines | Olfati–Saber flocking, local belief diffusion, and the reference Reynolds boids controller | [`agent.py`](simulation/agent.py), [`belief_agent.py`](simulation/belief_agent.py), [`reynolds.py`](simulation/reynolds.py) |
| Simulation | Shared bearing triangulation and Olfati–Saber loop, target motion, trial scoring, and the batch runner | [`simulation.py`](simulation/simulation.py), [`target.py`](simulation/target.py), [`experiment.py`](simulation/experiment.py), [`run_simulations.py`](simulation/run_simulations.py) |
| Analysis | Existing analysis and plotting entry point and its input data | [`make_figures.py`](simulation/make_figures.py), [trial comma-separated values (CSV) file](simulation/results.csv) |
| Results | Saved comparison summaries and figures | [Data](results/data/), [Figures](results/figures/) |
| Documentation | Architecture figures and evaluation notes | [Architecture figures](docs/figures/), [Evaluation notes](simulation/README.md) |

[Software license](LICENSE) · [Data and figure license](LICENSE-DATA.md)
