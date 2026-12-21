# scripts/ - hardware flight steps (as flown on 27 Nov)

Run from anywhere (`bash scripts/<n>_....sh`); settings in `env.sh` (marker map, drones, parameter file).

| Step | Script |
|---|---|
| 0 | `0_relay_start.sh` - phone -> PC relay |
| 1 | `1_bridge_start.sh` - Shape Cam -> ROS poses |
| 2 | `2_links_start.sh` - one link per drone (poses, status, parameters) |
| 3 | `3_check.sh` - every drone READY? (clock, pose age, position, battery) |
| 4 | `4_hover.sh` - all drones hover on their own spots |
| 8 | `8_line_wave.sh` - **Task 1**: line wave (`DRY=1` = plan + checks only) |
| 9 | `9_circle_wave.sh` - circle wave, one drone |
| 10 | `10_circle4_wave.sh` - **Task 2**: 4-drone circle, fixed slots, 5 waves per lap, landing one by one (`DRY=1` = plan only) |
| 11 | `11_views.sh preview / live / stop` - RViz views |
| 12 | `12_place.sh` - where to put each drone before the circle |
| 5 / 6 / 7 | `5_land.sh` land now, `6_disarm_NOW.sh` motors off, `7_stop_all.sh` stop links and bridge |

`setup.sh` checks a non-Docker PC for everything these need.
