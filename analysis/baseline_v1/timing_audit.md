# Timing audit (baseline v1, item 4)

Question: do our nodes (estimator, controller, supervisor) use timers on the node clock (sim time) and handle `dt <= 0` explicitly?
All sim nodes run with `use_sim_time:=true`. Nothing was changed for this audit; the list below is what does not meet the rule.

| node | timer | on node clock? | dt <= 0 handled? |
|---|---|---|---|
| `controller_node` (50 Hz) | `create_wall_timer` | **no, wall** | yes since Stage 3c: a cycle with `t - last_t <= 1e-4` returns without side effects. Caveat: `last_t_` is not updated on such a cycle, so after a sim clock jump backwards the node would skip every cycle until the clock passes the old time (it never resets). |
| `safety_supervisor` (50 Hz) | `create_wall_timer` | **no, wall** | **no**: `dt = min(t - last_t, 0.2)` is used as is. dt = 0 only stalls the acceleration limiter for one cycle (harmless); dt < 0 (clock jump back) makes `-a_max*dt > a_max*dt`, so the clamp returns the wrong bound and `out_v_` moves backwards by `a_max*|dt|`. |
| `treadmill_ekf` (100 Hz) | `create_wall_timer` | **no, wall** | yes: `if (dt > 0)` propagate, `else if (dt < -1)` reset (sim clock reset); -1 < dt <= 0 is ignored. |
| `lidar_localizer` | `create_wall_timer` 0.5 s, auto-capture tick only | no, wall | not applicable (no dt). Also uses `steady_clock` for processing time / latency (intended, wall) and for the 0.5 s freshness of the estimate used as ICP guess (`est_wall_`): that one is wall time compared against a sim-time estimate stream, i.e. 0.5 s wall = 0.4 s sim at RTF 0.8. |
| sim helpers (`oracle_estimate`, `treadmill_tf`, `treadmill_viz`, `treadmill_interface`) | `create_timer` | yes (node clock) | not audited for dt |

Consequence: with RTF < 1 the three wall timers fire at 50/100 Hz of wall time, i.e. about 40/80 Hz of sim time, and two firings can land in one sim clock tick (found in Stage 3c: ~4 % of controller cycles had dt = 0). Switching them to `create_timer` (node clock) would make the rates sim-time rates and remove most dt = 0 cases, but it is a behaviour change (RTF-dependent callback load) and was not made here.
