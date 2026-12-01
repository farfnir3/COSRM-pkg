# COSRM arm control

Nine-motor arm: four two-motor joints plus one wrist motor.

- `jetson_code/COSRM-pkg-master/`: ROS 2 host packages.
- `stm32_code/main_ver/fdcan_h730/`: STM32H730 firmware, HAL/CMSIS dependencies and Keil project.
- `CONTROL_FREQUENCY.md`: bottlenecks, changes, build instructions and hardware acceptance checks (Chinese).
- `tests/`: host-side regression tests using mocked IO; no hardware motion.

The control-frequency changes preserve the active FDCAN command builders and bus timings.
The target feedback rate is up to 50 Hz; this has not been measured on hardware.
Firmware syntax checks and mocked regression tests passed. Full ARM/ROS builds and hardware validation remain required.
The old four-value experiment example must be replaced with verified nine-motor trajectories before use.

```sh
python tests/test_control_pipeline.py
python tests/test_host_serial.py
```

These tests require Python and GCC/G++. Build artifacts and source archives are excluded.
