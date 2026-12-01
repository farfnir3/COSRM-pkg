# COSRM arm control

ROS 2 / STM32H730 controller with a motor GUI and runtime motor-count configuration.
The default arm has nine motors: four two-motor joints plus one wrist motor.

- `jetson_code/COSRM-pkg-master/`: ROS 2 host packages, including `arm_gui`.
- `stm32_code/main_ver/fdcan_h730/`: STM32H730 firmware, HAL/CMSIS dependencies and Keil project.
- [GUI_GUIDE.md](GUI_GUIDE.md): current build, startup, runtime configuration, stop controls and measured rates (Chinese).
- [CONTROL_FREQUENCY.md](CONTROL_FREQUENCY.md): original frequency optimization history.
- `tests/`: host-side regression tests using mocked IO; no hardware motion.

Flash the updated firmware **once**. Thereafter, select 1–31 motors in the GUI while
motion is locked; STM32 must acknowledge the count before control is enabled.
Motor IDs must be contiguous, 1 through N. Runtime configuration is held in RAM;
the bridge reapplies `config.yaml` at startup. Count changes do not write Flash.

FDCAN command builders and bus timings are preserved. Nine motors retain the existing
broadcast; other counts use the existing addressed position command. The GUI displays
actual command Hz, complete feedback Hz, GUI receipt Hz and data age. Software brake
and torque-off controls depend on communication; they are not a physical emergency stop.

From the repository root on Jetson / ROS 2 Humble:

```sh
source /opt/ros/humble/setup.bash
sudo apt install python3-tk
colcon build --base-paths jetson_code/COSRM-pkg-master --packages-up-to arm_gui --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch arm_gui control_gui.launch.py config_file:="$(pwd)/jetson_code/COSRM-pkg-master/stm32_serial/config/config.yaml"
```

Firmware syntax checks, mocked regression tests and hidden-window GUI checks pass.
Full ARM/ROS builds and hardware validation remain required. Up to 50 Hz feedback is
a target for the default arm, not a measured guarantee; larger counts take longer.
Replace the old four-value experiment rows with verified trajectories of the configured length.

```sh
python tests/test_control_pipeline.py
python tests/test_host_serial.py
python tests/test_gui.py
```

Tests require Python, GCC/G++, and Tk with a display for the GUI test. Build artifacts and source archives are excluded.
