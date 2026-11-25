# Robot_mitsu - Mitsubishi robot cell (FX5U + Simple Motion), ROS 2 Humble

## Layout

| Path | What it is |
|---|---|
| `src/robot_mitsu_core/` | **The control system in use** (C++ core + web UI). Docs: `src/robot_mitsu_core/docs/` - start with `HANDOVER_TH.md` (Thai) and `BUILD.md`. |
| `src/robot_mitsu_plcsim/` | PLC simulator of `plc/plc_v3_4.st` behind Modbus TCP (tests, SIM mode). |
| `src/robot_mitsu_description/` | Robot URDF and meshes. |
| `src/robot_mitsu_moveit_config/` | MoveIt 2 configuration (also the old system's launch). |
| `src/upstream_deps.repos` | Upstream packages cloned separately (vcs import). |
| `plc/` | The FX5U ladder in use: `plc_v3_4.st`, the GX Works3 label lists and the on-machine test checklist. |
| `gui/` | The OLD PyQt GUI - kept only as the fallback (HANDOVER_TH.md section 9). |
| `programs/`, `variable/` | **Live data** of the cell (robot programs, points, variables). The core reads and writes them here (`paths.data_dir = ~/Robot_mitsu`) - do not move. |

Not in git: `build/`, `install/`, `log/` (colcon), `logs/` (runtime event / audit logs).
`install/` holds the built description + moveit_config that the new system sources - do not delete it.

## Build and run

See `src/robot_mitsu_core/docs/BUILD.md` and `HANDOVER_TH.md` (install on the cell PC, start / stop,
fallback to the old GUI). The cell PC starts the new system at login (`~/.config/autostart/robot_mitsu_core.desktop`).
