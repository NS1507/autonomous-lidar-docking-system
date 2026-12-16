# Real-robot result: docking run of 25 Nov 2026

Source: terminal recording of the Pi (`v_best`, `v_nav`, `motor_controller`) and RViz. The run log was `dock_20261125_180802.csv` (CSV not included here). One run, so this is a demonstration, not a statistic.

| Item | Value |
|---|---|
| Dock | 120 deg V, wings 260 mm, opening 450 mm |
| Start | lidar-to-apex 2.521 m along the axis, lateral +309 mm, heading about -4 deg (auto start) |
| Port-to-apex | 2.401 m at start, 0.305 m at stop (goal 0.30 m in this run; the shipped default is 0.50 m) |
| Final lidar check | lidar-to-apex 0.410 m, lateral +5 mm, heading -3.1 deg, V angle 121.2 deg, wings 0.29 / 0.28 m, rms 2 mm |
| Fine correction 1 | sideways +5.1 mm, angle -3.1 deg, distance -9.9 mm, flagged "outside the MiR tolerance"; the recording ends during it |

Phase timeline (seconds from start): scan 30x (0), turn towards docking region (5.2), drive to region (13.3), turn to face dock (23.1), scan 30x again (31.2), turn to face dock (36.5), drive into dock at 0.20 m/s (44.5), stopped and final lidar check (48.1), fine correction scan (49.2).

V estimate quality against distance (60 estimates): 2.5 m angle 123.2 deg (119.8 to 125.7), rms 4 to 15 mm; 0.9 m angle 122.1 deg, rms 2 to 4 mm; 0.4 m angle 121.1 deg, rms 2 mm. The wings measure 0.29 / 0.28 m against the 260 mm design value.

Motor controller: ramp + feed-forward + PI + braking. Turn pulses are `cmd w = +/-1.17 rad/s` at 15 % duty (= 2 x 0.2 / 0.342). In the last frames the wheels read 0.0 at 15 % duty (dead-band), which is why the code uses pulse-and-settle rotation.
