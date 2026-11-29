# Betaflight Search and Rescue Drone Simulation

## Project Overview
This project demonstrates simulated drone flight for
a search and rescue application using Betaflight SITL.

## Hover Demonstration
- betaflight_sitl_hover.py
- betaflight_hover_3d.mp4

The hover demonstration focuses on basic flight stability.

## Autonomous Waypoint Demonstration
- sitl_demo_record.py
- render_waypoint_demo.py
- flight_trajectory.csv
- betaflight_autonomous_final.mp4

The autonomous mission uses Betaflight's closed-loop
SITL motion model. Recorded flight telemetry is used
to generate the 3D demonstration video.

## Verified Mission Results
- Mission status: PASS
- Autonomous navigation through two waypoints
- Hover altitude: 10.1 meters
- Successful autonomous landing and disarming
- Reported landing error: 0.0 meters
- Recorded telemetry samples: 495
- Flight recording duration: 49.776 seconds

## Adding More Waypoints
Additional waypoints can be configured in the
SCENARIOS section of sitl_demo_record.py using
waypoint insert and waypoint update commands.

Modified missions require updated test assertions,
a new simulation run, and new recorded telemetry.
The existing successful mission is preserved.

## Dependencies
- Betaflight SITL firmware
- Python 3
- FFmpeg for video generation

The included harness requires the Betaflight SITL
environment and is not a standalone flight controller.

## Simulation Scope
The autonomous video is a 3D visualization of recorded
simulation data, not a physical drone flight or a
Gazebo recording.

## License
The modified SITL harness is based on Betaflight.
See LICENSE for the applicable licensing terms.
