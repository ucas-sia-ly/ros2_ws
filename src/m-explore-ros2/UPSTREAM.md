# Upstream and local adaptation

Source: https://github.com/robo-friends/m-explore-ros2
Pinned revision: e40e857b6af6e64f82514efdcd2cb9844ea77dc4 (2023-03-22).
Only the `explore_lite` package is used. BSD notices and the upstream LICENSE are retained; `map_merge` is not included.

The upstream FrontierSearch BFS, frontier clustering, ranking structure, blacklist and Nav2 action client are reused. There is no replacement exploration algorithm.

Local changes for this Foxy/Cartographer robot:

- Default to paused (`autostart=false`) and publish a small JSON status packet for the existing console/lease supervisor.
- Cancel late goal acceptances and ignore stale result callbacks after pause/preemption.
- Stand back from the upstream frontier into known free space using upstream's nearest-cell BFS with Nav2's footprint collision checker, the live Nav2 goal costmap and the shared robot footprint; preserve the omni robot's current yaw.
- Interpret Cartographer occupancy probabilities as a trinary exploration map (unknown preserved, occupied >=65). Frontier detection uses the uninflated `/map`; Nav2 keeps its separate inflation/collision maps.
- Use the latest valid robot TF with an identity input quaternion.
- Correct the upstream frontier distance term's duplicate resolution factor; distance is already in metres.
- Keep an accepted Nav2 goal stable until its result or progress timeout.
- Ask the existing Foxy ComputePathToPose planner for a nonempty finite path before navigation. Temporarily defer failed observation points (5/10/20/30 seconds), try alternate standpoints for the same upstream frontier, and re-evaluate expired deferrals. Explicit resume clears old deferrals.
- Report waiting instead of finishing when candidates are temporarily unreachable. Require ten seconds with no raw frontiers before completion.
- Apply clipped partial costmap updates with the original source row stride and validate incoming full-map shape/geometry before mutation.
- Remove unused sample launch/config, ROS1 dead fragments, automatic return-to-initial-pose code, and obsolete distro build branches; preserve BSD notices and current regression tests.

The accompanying `car_control/exploration_supervisor.py` handles existing motion permission and leases only. It does not detect or rank frontiers.
