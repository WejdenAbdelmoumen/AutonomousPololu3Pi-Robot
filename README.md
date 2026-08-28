# CPS 2025 Mini-Hackathon: Autonomous Pololu 3Pi+ Robot

This repository is a public portfolio copy of the direct C implementation developed by our team for the Cyber-Physical Systems (CPS) 2025 Mini-Hackathon at ENSI, University of Manouba.

The project was completed as an academic team project. It is shared publicly with the agreement of the team members. This repository is not an official ENSI course repository and is not intended to replace the original private course repository.

## Challenge

The objective was to develop an autonomous control program for a Pololu 3pi+ 2040 robot. The challenge combined:

- Line-sensor calibration
- PID-based line following
- IMU-assisted bridge detection and balance control
- Encoder-based distance measurement
- IMU-based turning and autonomous navigation
- Embedded C development for the RP2040

### Challenge Arena

The robot was tested on the arena provided for the mini-hackathon:

![CPS 2025 Mini-Hackathon arena](img/Arena2.jpg)

The implementation in this repository follows the direct Pico SDK and Pololu-library approach. The original hackathon repository also contained a separate Lingua Franca starter path; that unrelated starter path is intentionally not included here.

## Team and Contributions

This was collaborative work by:

- **Wejden Abdelmoumen**: autonomous driving, PIO encoder integration, IMU-based turning, parameter tuning, and final integration/testing.
- **Meriem Sakka**: line-following implementation, PID improvements, and line-following parameter tuning.
- **Chihebeddine Zaddam**: calibration work and documentation of the initial solution.

The contribution descriptions are summarized from the team's development history. The repository should be read as a team project; the list above identifies my contribution without claiming sole authorship.

## Project Structure

- `code/` - Firmware source code and build configuration.
	- `main.c` - Initializes the robot, performs calibration, presents the operating-mode menu, and launches the selected behavior.
	- `calibration.c/.h` - Calibrates the five line sensors and displays calibration status.
	- `line_follower.c/.h` - Provides PID control, line-position estimation, line following, and motion helpers.
	- `balance.c/.h` - Detects the bridge, follows the line across it, holds position for five seconds, and exits the bridge.
	- `autonomous_drive.c/.h` - Measures distance with PIO quadrature encoders and turns using integrated IMU gyro data.
	- `quadrature_encoder.pio` - Raspberry Pi PIO program for quadrature encoder counting.
	- `CMakeLists.txt` and `Makefile` - Build and flashing configuration.
- `img/` - Project and challenge images.
- `README.md` - Project context, setup, architecture, and usage documentation.
- `LICENSE` and `THIRD_PARTY_NOTICES.md` - License and attribution information.

## Hardware

- Pololu 3pi+ 2040 robot
- RP2040 microcontroller
- Five line sensors
- IMU/gyro
- Wheel encoders
- OLED display and RGB/yellow LEDs

## Environment Setup

The project expects the Raspberry Pi Pico SDK and a compatible C Pololu 3pi+ 2040 Robot library to be available locally. The full SDK and external libraries are intentionally not vendored into this repository.

Set these environment variables before building:

```bash
export PICO_SDK_PATH=/path/to/pico-sdk
export POLOLU_LIB_PATH=/path/to/pololu-3pi-2040-robot
```

The Pololu library path should provide the headers and sources expected by `CMakeLists.txt`, including `pololu_3pi_2040_robot.h`, `imu.c`, and `imu.h`.

Install the Pico SDK, CMake, a C compiler/toolchain for the RP2040, and `picotool` according to the official documentation:

- [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk)
- [Pololu 3pi+ 2040 Robot documentation](https://www.pololu.com/docs/0J86)
- [Pololu 3pi 2040 Robot library](https://github.com/pololu/pololu-3pi-2040-robot)

## Build

From the `code/` directory:

```bash
cd code
make build
```

The build creates generated files under `code/build/`. These files are ignored by Git and should not be committed to the public repository.

To rebuild without deleting the existing build directory:

```bash
cd code
make remake
```

To clean generated files:

```bash
cd code
make clean
```

## Flashing

Connect the robot in the appropriate bootloader mode and run:

```bash
cd code
make flash
```

The exact flashing process depends on the robot and local `picotool` installation. Test firmware on the physical robot only when the motors are safely positioned.

## Control Sequence

The main program initializes the display, motors, LEDs, and sensors, then calibrates the line sensors. It offers these operating modes through the robot buttons:

- **A**: timed line following followed by autonomous driving
- **B**: calibrated sensor-value display
- **C**: autonomous driving
- **Hold C**: balance-bridge mode

The autonomous sequence uses encoder distance estimates for forward motion and gyro integration for the left turn. The balance sequence uses a complementary angle estimate, line following, encoder distances, and a five-second balance hold.

## Limitations

The control parameters were tuned for the team's robot, arena, surface, and test conditions. Performance can change with battery level, lighting, sensor calibration, wheel traction, mechanical differences, and bridge geometry. The project should therefore be treated as an educational prototype rather than production-ready robotics software.

## Academic Context and Acknowledgments

This work was developed during the CPS 2025 Mini-Hackathon for II3 SLE students at ENSI, University of Manouba, under the instruction of **Dr. Chadlia Jerad**. The challenge and starter material were provided in an academic setting.

The implementation depends on and/or adapts third-party material from the Raspberry Pi Pico SDK and Pololu 3pi+ libraries. Their copyright and license notices are preserved in [LICENSE](LICENSE). See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for additional attribution and upstream links.

The Lingua Franca starter material was part of the original academic repository but is not copied into this standalone project.

## License

The repository's applicable license and third-party notices are included in [LICENSE](LICENSE) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). Preserve these files when redistributing the project.
