# Kakute H7 Mini — Gazebo HITL

Repurposes this board (STM32H743) as a Hardware-In-The-Loop target driven by
**new Gazebo (`gz sim` / Harmonic)**.

## Links (set by `init/rc.board_defaults`, airframe 1001)
- **USB-CDC** (`/dev/ttyACMx`) — the sim link: `HIL_SENSOR`/`HIL_GPS`/`DISTANCE_SENSOR` in, `HIL_ACTUATOR_CONTROLS` out.
- **TEL1** (MAV_0, 57600) — physical QGroundControl.
- **TEL2** (MAV_1, 921600) — companion computer.

## The bridge (out of tree)
PX4 has no built-in `gz sim` HITL (the in-tree `gz_bridge` is SITL-only; see
PX4/PX4-Autopilot#21258, #22431). The bridge lives in DroneStack:
`DroneStack/tools/gz_hitl_bridge.py`. It forwards gz sensor topics to the board
as MAVLink over USB, drives the model's rotors from `HIL_ACTUATOR_CONTROLS`, and
re-exposes the link on UDP for **QGC (14550)** and the **offboard SDK (14540)**.

## Run it
Recommended (DroneStack launcher):
```
Appli/DroneAutonomyStack/start_simulation.sh --hitl [--lidar]
```
Standalone:
```
export GZ_SIM_RESOURCE_PATH=$PWD/Tools/simulation/gz/models
gz sim -r <DroneStack>/tools/gz/hitl_walls_lidar.sdf   # or hitl_x500.sdf
<DroneStack>/tools/gz_hitl_bridge.py -d /dev/serial/by-id/usb-Holybro_PX4_KakuteH7Mini-nand_0-if00 -b 921600 -v
```
The bridge now defaults to that `by-id` path already, so `-d` can usually be omitted --
it's spelled out here because raw `/dev/ttyACMx` numbering is *not* stable: it depends
on USB enumeration order, so a debugger's virtual COM port (e.g. ST-Link) can end up
at `ttyACM0` and silently take the slot the board had last boot.

## Lidar model
The `x500_lidar_multi_front` model comes from the `Tools/simulation/gz`
submodule, pinned on this branch to the Robetronica fork
(`git@github.com:Robetronica/PX4-gazebo-models.git`, branch
`x500-lidar-multi-front`). Fresh clone: `git submodule update --init Tools/simulation/gz`.

## Offboard demo
`Tools/HIL/kakuteh7mini_offboard_flight.py` connects on UDP 14540 (via the bridge).
