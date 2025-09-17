Multi-Wheel Odometry with Fixed-Point Kalman (ESP32)
---------------------------------------------------

What:
- Real-time odometry for 4-wheel differential drive using 4 Hall sensors.
- Interrupt-driven encoder counting (debounced).
- 2-state Kalman filter (v, omega) in Q16 fixed-point.
- Pose integrated in firmware and output via UART @50Hz.

Quick start:
1. Edit pin definitions and wheel parameters at top of odometry.ino.
2. Set PPR, WHEEL_DIAMETER_M and WHEEL_BASE_M to match your robot.
3. Upload to ESP32 (Arduino framework).
4. Open serial monitor at 115200 baud.

Output format:
ODOM,x_m,y_m,theta_deg,v_mps,omega_rads
All values printed with 3 decimal places.

Notes & challenges:
- Kalman implemented in integer Q16 math. Matrix inversion used Cramer's rule in fixed-point — works but needs careful tuning for numerical stability.
- Debounce set to 800us; increase for noisy sensors, reduce for high RPM.
- ISR kept intentionally tiny to avoid losing counts when multiple interrupts occur.
- Sin/cos LUT computed at setup; if runtime FP is not allowed, precompute and paste integer table.

Tuning tips:
- Start with wheels off-ground: rotate and verify tick counts vs expected revolutions.
- Print raw measured v/w before KF to understand noise levels.
- Increase R (measurement noise) if KF trusts noisy measurements too quickly; increase Q if KF is too sluggish.

Files:
- odometry.ino : firmware
- README.md    : this file

License: MIT


# CHALLENGES_AND_NOTES.md

1) Fixed-point KF numeric stability
- Using integer math for inversion (Cramer's rule) is sensitive to covariance scaling and under/overflow.
- Recommendation: clamp P entries to reasonable bounds; use 64-bit intermediates as done in code.

2) ISR & concurrency
- Use very short ISRs and atomic copy+reset of counters in main loop (portENTER_CRITICAL/EXIT used).

3) Debounce vs max RPM
- Debounce removes bounces but also limits the maximum detectable pulse frequency. Choose DEBOUNCE_US accordingly.

4) Validation
- Unit test the tick->distance conversion and Q16 arithmetic in a host-side script (python) before deployment.


