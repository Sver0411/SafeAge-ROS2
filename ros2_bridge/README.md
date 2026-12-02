# Commissioned mode-one route transport

The ROS 2 gateway and actuator share the native route map, authority ledger and independent programmed reference actuator exercised in the Unix and lwIP harnesses. The gateway offers one typed route transaction every 40 ms. The actuator binds the commissioned route tag and robot epoch, validates the clock witness, and publishes a committed ramp, hold and brake schedule only when the whole program fits the admitted endpoint. A separate absolute timer records host wake observations. The schedule itself defines model brake onset at its programmed cut.

## Local build and probe

From the repository root, build and replay the release fixture.

```sh
python3 scripts/test_route_release.py --output build/route-release/route-release.json
python3 scripts/test_bridge.py --output build/route-release/legacy-transport.json
```

The four-actor fixture exercises independent motion, one-sided loss, stale commands and occupied restart. A separate multi-process Unix fixture kills the running gateway with SIGKILL while all four drives are moving and checks that every host reference actuator stops. The dense fixture runs 64 actuator objects and the complete codec and callback path in one process. The archive records the reference programs, reconstructed clearance, install timing, software wake lateness and native storage. [Route measurement record](../results/champion/route-release.json) · [Timing and physical contract](../docs/ACTUATION.md)

## ROS 2 entry points

Build both packages on a host with ROS 2, colcon and the desired ROS middleware.

```sh
python3 scripts/commission_route.py build/crossing.map --scene crossing --seed 4
colcon build --base-paths ros2_bridge
. install/setup.sh
ros2 run safeage_bridge gateway --ros-args -p "route_map:=$PWD/build/crossing.map" -p "incarnation_file:=$PWD/build/crossing.incarnation"
```

Run four actuator processes, with `robot_id` 0 through 3, and supply the same map to each.

```sh
ros2 run safeage_bridge actuator --ros-args -p robot_id:=0 -p "route_map:=$PWD/build/crossing.map"
```

Pass an optional `trace_file` per actuator to write install events, motion programs and final reference state at graceful shutdown. The gateway journals its controller incarnation before polling, waits for all previous authority and brake time to elapse, and quarantines every route until observations confirm resting footprints. Preserve the journal and map as commissioning state. Advance the robot epoch under the same commissioning procedure before reusing an actuator namespace. The `fixture_*` parameters are for emulated loss and reordering in the integration runner. The stale-frame injection uses an extra publish in the affected test transaction.

The optional runner builds both nodes and probes installed DDS and Zenoh implementations using a mode-one commissioned crossing, lost and reordered messages, process restart and SIGKILL. Kernel IPv4 bind was denied on the archived host. The ROS middleware was unavailable. The default artifact audit accepts Unix and pinned lwIP evidence. Use `--require-host-udp --require-rmw` to require all carriers and the modeled deadline checks. Motor response and the physical stopping envelope require separate capture on the release platform. [Middleware runner](tests/run_middleware.py) · [Audit entry point](../scripts/audit_all.py)
