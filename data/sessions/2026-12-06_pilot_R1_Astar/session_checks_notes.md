# Session checks, 2026-12-06 (room_mj_s308)

## Session sess_20261206_052542 (first session, before Pi reboot)
- Gyro 30 s: PASS (drift 0.000 deg)
- Localization: PASS (laser fit 100%)
- Odom 1 m: PASS (odom 1.059 m, tape 1.000 m, error 5.9 cm, limit 8 cm)
  - An earlier odom attempt in this session FAILED (odom 0.000 m, robot had moved before the check window started). Re-run passed.
- Spin 360: PASS (gyro 366.9 deg, AMCL 356.9 deg, target 360 deg)

## Session sess_20261206_075050 (after Pi reboot)
- Gyro 30 s: PASS (drift 0.000 deg)
- Localization: PASS (laser fit 99.4%)
- Odom 1 m: PASS (odom 1.032 m, tape 1.000 m, error 3.2 cm, limit 8 cm). Robot at S1 facing east, localized 96%.
- Spin 360: PASS (gyro 364.8 deg, AMCL 360.3 deg). A first attempt FAILED only because /tmp/spin360.py was missing after reboot (robot did not spin); re-run passed.
- Failed odom attempt (0.685 m, robot stopped by obstacle ~0.6 m south) is recorded in the Pi check log; it was not counted as final.

## Notes
- Motor tune changed to 16.62 V (PWM min 35, kick 57, limit 61), frozen. Odom/spin passes above were under the earlier 14.0 V tune.
- Pi rebooted twice; the failed Theta* trial 20261206_074051 was not saved and is not in the data.
