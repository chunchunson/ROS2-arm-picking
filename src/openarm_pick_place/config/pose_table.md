# Pose table (relative to `openarm_right_base_link`)

| Name | x [m] | y [m] | z [m] | roll | pitch | yaw | Notes |
|------|------:|------:|------:|-----:|------:|-----:|-------|
| approach_a | 0.35 | -0.22 | 0.28 | π | 0 | 0 | Above pick A |
| pick_a | 0.35 | -0.22 | 0.16 | π | 0 | 0 | Grasp at fixture |
| approach_b | 0.35 | 0.18 | 0.28 | π | 0 | 0 | Above place B |
| place_b | 0.35 | 0.18 | 0.16 | π | 0 | 0 | Release at place |
| home | — | — | — | — | — | — | SRDF named state `home` |

Stations (structure, same frame):

| Object | x | y | z | size (xyz) |
|--------|--:|--:|--:|------------|
| pick_station | 0.35 | -0.22 | 0.02 | 0.20×0.20×0.04 |
| place_station | 0.35 | 0.18 | 0.02 | 0.20×0.20×0.04 |
| fixture_rack | 0.35 | -0.22 | 0.10 | 0.08×0.08×0.12 |
| sample_block | 0.35 | -0.22 | 0.19 | 0.04×0.04×0.06 |

Edit `config/stations.yaml` to match your SolidWorks/Creo measured offsets.
