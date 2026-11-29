# Kinematic RL kickoff — 2026-11-28

Ran inside `digital-twin-aquatic` (Kiwanis world container). These are the
existing kinematic plants (not live Gazebo swims): rendezvous residual PPO,
hoop search PPO, dock last-metre PPO.

| Experiment | Baseline reward | Learned reward | Notes |
|---|---|---|---|
| `rdv_rl` | 122.68 | 125.19 | latches 7→7; chase↑ to 0.527 |
| `hoop_rl` | 74.0 | 80.75 | speed 0.358, cell 1.83 |
| `dock_last_rl` | 105.49 | 106.73 | climb↓ to 0.114 |

JSON reports in this directory. Live Gazebo CEM (Table III / promotion test)
is the next campaign on the same container.
