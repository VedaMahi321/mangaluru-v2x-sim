# mangaluru-v2x-sim

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25416838.svg)](https://doi.org/10.5281/zenodo.25416838)

City-scale MATLAB simulation asking one question: **for a two-wheeler, how many traffic conflicts does a forward radar warn about, and how many more does V2X add?**

**Simulation only.** Several sensor, link and GNSS parameters are assumed (listed below). Read the results as trends, not field performance.

## Setup
- Real Mangaluru road network and building footprints from OpenStreetMap (3.1 x 3.1 km), fetched by `mg_fetch_osm.m`
- 400 vehicles (cars, two-wheelers, buses), IDM car-following, left-hand traffic
- Ego vehicles: the two-wheelers. A "conflict" is a predicted centre-to-centre distance below 3 m within 8 s
- Radar warning: range <= 15 m and closing >= 0.5 m/s, 40 m range, +/-60 deg field of view, occlusion by nearer vehicles
- V2X warning: periodic safety messages through path loss and building blockage; the receiver predicts the closest approach and warns if it is small enough
- Link models: an 802.11p-style table and an LTE-V2X sidelink (PSSCH) table, optional MAC layer (half-duplex and same-resource collisions)

## Main results (10 seeds, 3 m GNSS error)
| Case | Conflicts warned (mean +/- 95% CI) |
|---|---|
| Radar alone | 76.8 +/- 6.3 % |
| Radar + V2X (C-V2X sidelink, fading) | 91.5 +/- 2.3 % |
| ... with MAC collisions, 5 subchannels | 90.0 +/- 2.4 % |

Findings that held across the sweeps:
- **GNSS error decides the result.** The V2X gain is about +23 points at 1 m error, about +2 points at 5 m, and negative at 8 m.
- **Message rate matters.** About 10 Hz is needed; at 1 Hz the gain disappears.
- Transmit power and building blockage changes had little effect; MAC collisions cost about 1.5 points at this density.

## Assumed (not measured)
Radar detection probability vs range, V2X transmit power and antenna gain, blockage loss, channel profile, GNSS error model. The radar warning gate and camera field of view come from a real test rig.

## Run
MATLAB R2024b with Automated Driving / Mapping toolboxes. Start with `mg_fetch_osm.m`, `mg_build_network.m`, `mg_traffic_sim.m`, then the layers (`mg_adas_layer.m`, `mg_v2x_layer.m`, `mg_fusion2_layer.m`) and the `mg_batch_*.m` / `mg_merge_*.m` scripts.

## Credits
- Map data (c) OpenStreetMap contributors, ODbL. The data is not included; the fetch script downloads it.
- Measured packet-error-vs-distance floor from the TiHAN-V2X dataset (TiHAN, IIT Hyderabad; IEEE DataPort, DOI 10.21227/f2kd-9g03), used as a comparison.
- Link-table cross-check against Gonzalez-Martin et al., "Analytical models of the performance of C-V2X Mode 4 vehicular communications", IEEE TVT, 2019.

## Licence
MIT (code only)
