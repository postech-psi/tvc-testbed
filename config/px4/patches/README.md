# TVC contact guard candidate

The December 3 incident ULog records an ordinary DISARM from source `255/190` while PX4
reported landed during hover. This candidate adds a motor-output and range gate to the
multicopter land detector and to Commander's ordinary disarm check.

The base is PX4 v1.17.0, commit `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`.
The patch is specific to the recorded Pixhawk 6C TVC wiring, with motors on AUX 1 and 2,
1000–2000 µs PWM, `actuator_outputs` instance 1 and a downward range sensor on instance 0.
Changing that routing requires adapting the patch and its verification.

Apply to an existing checkout from the TVC repository root.

```sh
python3 tools/px4/apply_contact_patch.py /path/to/PX4-Autopilot
```

The helper checks the exact commit and patch applicability, and supports repeated execution.
Build using PX4's documented dependencies and its `px4_fmu-v6c_default` target for the board.
The native software target is `px4_sitl_default`.

The candidate parameters are defined in the custom firmware.

| Parameter | Default | Meaning |
|---|---|---|
| `COM_TVC_GUARD` | 0 | Enables the TVC gate when set to 1 |
| `TVC_LND_PWM` | 1100 µs | Maximum permitted PWM on each motor for contact evidence |
| `TVC_LND_DIST` | 0.15 m | Maximum downward range for contact evidence |

Both thresholds are bench candidates selected during implementation. Measure installed ESC
idle and sensor-to-floor distance with the landing gear on the ground before relying on them
to permit ordinary DISARM after contact.
The contact gate requires positive sensor signal quality, downward orientation, an in-range
finite distance and motor PWM within 1000 µs and the configured maximum. Both data sources
must be at most 300 ms old. The detector also applies its existing movement and hysteresis
checks. Commander requires a fresh, fully landed result, allowing 1.5 s for its 1 Hz publication,
and independently rechecks the PWM and range at the time of the ordinary disarm request.
Commander uses a separate subscription to preserve the normal takeoff/landing event consumer.

The current vehicle has no downward range sensor. The deployed setting is
`COM_TVC_GUARD=1`, saved and read back after reboot on December 4. Missing range makes
ordinary disarm fail closed while armed, including on the ground. The operator observes
touchdown and uses STOP or RC KILL to finish. The existing explicit STOP,
RC kill, tilt stop and link-loss emergency paths continue through forced disarm. The Pi's
runtime LAND descends at its configured rate and leaves touchdown confirmation to the operator.

Verification must include hover PWM with falsely landed input, missing/stale/invalid range,
fresh stationary contact with both motors at idle, unchanged command behavior with the guard
disabled, and the explicit emergency paths. Check source/target IDs and ACKs. Run the existing
isolated ROS/PX4 suite and props-off physical checks before accepting flight use.

The contact predicate host test is `tests/test_px4_contact_patch.py`. Its native C++ compilation
and boundary cases cover the helper used by both firmware modules. Native helper tests and
recorded-PWM replay cover the contact gate. Commander runtime behavior and physical contact
detection require integrated checks. Current validation is recorded in
[the incident ledger](../../../docs/bringup_log.md#2026-12-03-tvc-contact-guard-candidate).

References are the installed-version [land detector](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/land_detector/MulticopterLandDetector.cpp),
[Commander](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/commander/Commander.cpp),
and [Offboard direct actuator interface](https://docs.px4.io/v1.17/en/flight_modes/offboard#generic-vehicle).
