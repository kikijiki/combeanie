# restocker_bringup

Owns complete launch compositions and runtime profile validation. It is a composition root and may depend on runtime packages; runtime packages must never depend on it. The simulation launch delegates simulator details to `restocker_gazebo`.

`baseline.launch.py` enables persistent planning-scene projection and the fail-closed manipulation
coordinator by default. It also starts the inspection station (`inspect_station:=true`) and diverts
an `IDENTITY_UNRESOLVED` tray front there before the run-long human mark; `inspect_station:=false`
restores the previous behaviour and leaves the station passive. The projector publishes `/planning_scene_projection/status`;
planning consumers require `STATE_APPLIED` and an `applied_revision` covering their world-state
snapshot. The coordinator publishes `/restock_action_coordinator/status` and rejects goals until a
strict snapshot proves clean startup authority, required services are live, and `world -> shelf`
and `tool0 <- grasp_center` are stable and match description-owned geometry. An accepted action can
plan and execute the complete grasp, carry, insert, release, verification, and retreat sequence
through MoveIt, `ros2_control`, Gazebo attachment, and authoritative world state. Set
`planning_scene_projection:=false` or `task_coordinator:=false` only for isolated subsystem
diagnostics.

## Demo scenes

`just demo` drives `baseline.launch.py` with the autonomous campaign on one of three scenes
(`scripts/demo.bash`): the showcase (default; ground-truth evidence pins, the dressed
`restocking_showcase.sdf` world), `gt:=true` (the dense plain-coloured fixture, same pins) and
`sensor:=true` (no evidence pins at all, the shipped sensor-driven configuration, on the sensor
acceptance fixture). `test/test_showcase_restock_runtime.py` runs the showcase composition headless
for two campaign cycles; `test/test_autonomous_restock_demo_runtime.py` runs the dense one to a full
shelf.
