# Canopy & Carousel

I developed two algorithms for scheduling cameras in drone swarms and independently wrote a 2D simulator to test them. In the 2 km arena, Carousel reduced median camera-on time on successful runs by 44% compared with Olfati–Saber and 30% compared with Belief Diffusion. Carousel located the target in 72% of trials, compared with 75% and 81% for the two baselines.

**Status:** Ongoing research.

## Problem

One camera can measure a bearing to an object, but two separated viewpoints are needed to triangulate its position. I wanted drones to share this sensing work without keeping every camera active.

## What I did

Both controllers use local Delaunay links and select group leaders (roots) by the number of connections each drone has.

- **Canopy:** Each group's root keeps its camera on and activates its members when it detects consistent bearings.
- **Carousel:** Roots pass a target position and velocity estimate between groups. Once an estimate exists, the current holder and an available member with a separated viewpoint do the sensing.

<p align="center">
  <img src="docs/figures/canopy_root_group_assignment.png" alt="Canopy group assignment" width="640">
</p>

<p align="center">
  <img src="docs/figures/carousel_architecture_overview.png" alt="Carousel camera assignment and handoff" width="640">
</p>

I ran 153,000 trials across 510 configurations, varying the arena (500–2,000 m), swarm size (10–30 drones), and controller. A trial succeeded if true detections produced a triangulated position within 1 m of the target before the 900-second trial ended.

## Results

The table shows Carousel’s percentage savings in median camera-on time on successful runs, averaged across swarm sizes. Brackets give 95% bootstrap confidence intervals. Negative values mean Carousel used more camera time.

| Arena side | vs. Olfati–Saber | vs. Belief Diffusion | vs. Canopy |
| --- | ---: | ---: | ---: |
| 500 m | −20.31% [−34.58%, −11.52%] | −17.00% [−31.38%, −10.75%] | 54.99% [50.41%, 59.71%] |
| 1,000 m | 31.10% [21.51%, 36.08%] | 4.77% [−7.26%, 9.83%] | 47.98% [42.15%, 54.00%] |
| 2,000 m | 44.07% [35.88%, 51.61%] | 29.65% [20.93%, 36.36%] | 39.16% [30.89%, 45.13%] |

<p align="center">
  <img src="results/figures/cost_savings_ci.png" alt="Camera-on time savings" width="640">
</p>

### Acquisition rate by 900 seconds

| Arena side | Carousel | Canopy | Olfati–Saber | Belief Diffusion |
| --- | ---: | ---: | ---: | ---: |
| 500 m | 100% | 100% | 100% | 100% |
| 1,000 m | 99.40% | 99.53% | 99.60% | 100% |
| 2,000 m | 72.47% | 68.27% | 75.13% | 81.00% |

<p align="center">
  <img src="results/figures/time_vs_number_of_acquisitions.png" alt="Acquisitions over time" width="640">
</p>

### Camera-on time including timeouts

For the 2 km arena, the table divides total camera-on time from all trials by the number of acquisitions.

| Controller | Acquisitions / 1,500 | Camera-on seconds per acquisition |
| --- | ---: | ---: |
| Carousel | 1,087 | 1,600 |
| Belief Diffusion | 1,215 | 1,748 |
| Olfati–Saber | 1,127 | 2,598 |

Carousel performed best relative to the baselines in the largest arena, but both baselines used less camera time at 500 m. The controllers differ in both movement and camera scheduling, so either can affect the results. Camera-on time measures sensing activity. The simulations assume ideal communication and do not measure flight energy.

[Simulation code](simulation/) · [Data](results/data/) · [Evaluation notes](simulation/README.md) · [Technical notes](TECHNICAL_NOTES.md) · [Software license](LICENSE) · [Data and figure license](LICENSE-DATA.md)

## Recognition

Poster accepted for the 2026 Southwest Robotics Symposium at Arizona State University (Tempe, Arizona).
