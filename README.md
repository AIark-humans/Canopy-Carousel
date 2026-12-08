# Canopy & Carousel

**Summary:** I developed two algorithms for scheduling cameras in drone swarms and wrote a 2D simulator to test them. In a 2 km arena, Carousel used 44% less camera time than Olfati–Saber and 30% less than Belief Diffusion on successful runs, with a lower acquisition rate.

**Status:** Ongoing research.

## Problem

One camera can measure a bearing to an object, but two separated viewpoints are needed to triangulate its position. I wanted drones to share this sensing work without keeping every camera active.

## What I did

I wrote the simulator and developed two controllers based on local Delaunay links and degree-based root election:

- **Canopy:** Each group's root keeps its camera on and activates its members when it detects consistent bearings.
- **Carousel:** Roots pass a target position and velocity estimate between groups. Once an estimate exists, the current holder and an available member with a separated viewpoint do the sensing.

![Canopy group assignment](https://github.com/AIark-humans/Canopy-Carousel/blob/main/docs/figures/canopy_root_group_assignment.png)

![Carousel camera assignment and handoff](https://github.com/AIark-humans/Canopy-Carousel/blob/main/docs/figures/carousel_architecture_overview.png)

I ran 153,000 trials across 510 configurations, varying the arena (500–2,000 m), swarm size (10–30 drones) and controller. A successful acquisition required a triangulated fix within 1 m of the target, using true detections, within 900 seconds.

## Results

Savings in median camera-on time on successful runs, averaged across swarm sizes (95% bootstrap confidence intervals):

| Arena side | vs. Olfati–Saber | vs. Belief Diffusion | vs. Canopy |
| --- | ---: | ---: | ---: |
| 500 m | −20.31% [−34.58%, −11.52%] | −17.00% [−31.38%, −10.75%] | 54.99% [50.41%, 59.71%] |
| 1,000 m | 31.10% [21.51%, 36.08%] | 4.77% [−7.26%, 9.83%] | 47.98% [42.15%, 54.00%] |
| 2,000 m | 44.07% [35.88%, 51.61%] | 29.65% [20.93%, 36.36%] | 39.16% [30.89%, 45.13%] |

![Camera-on time savings](https://github.com/AIark-humans/Canopy-Carousel/blob/main/results/figures/cost_savings_ci.png)

Acquisition rates by 900 seconds:

| Arena side | Carousel | Canopy | Olfati–Saber | Belief Diffusion |
| --- | ---: | ---: | ---: | ---: |
| 500 m | 100% | 100% | 100% | 100% |
| 1,000 m | 99.40% | 99.53% | 99.60% | 100% |
| 2,000 m | 72.47% | 68.27% | 75.13% | 81.00% |

![Acquisitions over time](https://github.com/AIark-humans/Canopy-Carousel/blob/main/results/figures/time_vs_number_of_acquisitions.png)

Including timed-out trials in the 2 km arena:

| Controller | Acquisitions / 1,500 | Camera-on seconds per acquisition |
| --- | ---: | ---: |
| Carousel | 1,087 | 1,600 |
| Belief Diffusion | 1,215 | 1,748 |
| Olfati–Saber | 1,127 | 2,598 |

Carousel performed best relative to the baselines in the largest arena, but both baselines used less camera time at 500 m. The benchmark compares complete controllers, not camera scheduling alone. Camera-on time is not total energy consumption; communication delays and physical flight were not tested.

[Simulation code](https://github.com/AIark-humans/Canopy-Carousel/blob/main/simulation/) · [Data](https://github.com/AIark-humans/Canopy-Carousel/blob/main/results/data/) · [Evaluation notes](https://github.com/AIark-humans/Canopy-Carousel/blob/main/simulation/README.md) · [Technical notes](TECHNICAL_NOTES.md) · [Licenses](https://github.com/AIark-humans/Canopy-Carousel/blob/main/LICENSE) / [Data license](https://github.com/AIark-humans/Canopy-Carousel/blob/main/LICENSE-DATA.md)

## Recognition

Poster accepted for the 2026 Southwest Robotics Symposium at Arizona State University (Tempe, Arizona).