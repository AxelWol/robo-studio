# Braccio Studio

A simple 3D simulation and programming tool for a robot arm (Braccio) in Rust.

Build programs from blocks, try them on a 3D model, then run them on a real TinkerKit Braccio arm. The app runs on Windows x64. The same code also builds for the browser.

**Early version.** The simulation, program core, arm protocol and firmware are covered by tests that need no hardware. On the real arm, power-on, joint directions, control with the Xbox controller and the speed limits of each joint have been tested. Whole programs have no recorded test on it yet.

## Safety

**Read this before you connect an arm.**

- The arm can move suddenly. Clamp the base and keep people clear.
- The servos have no position sensors. At power-on they jump to the pose shown in the 3D view, so match the two first.
- The arm drops when it loses power or the board resets. Support it.
- **The arm stays powered when the app closes.** It freezes and holds its pose. Use **Power off…** before you close the app, or hold the arm and unplug its power supply.
- The STOP button is software, not a safety-rated emergency stop. Keep a hand near the power plug.
- Try every program in simulation first, then at 1x.

## Features

- **Programming:** blocks for joint, linear and circular moves, gripper, loops, conditions, variables, subprograms, waits, messages, frames and tools, with undo and breakpoints.
- **Simulation:** 3D view, reach and limit checks, collisions with the table and parts, gripping, cycle time.
- **Teaching:** jog joints or the tool tip with the mouse or an Xbox controller, then save points.
- **Live control:** soft start, guided power off, slow test mode, automatic mode, pause and stop.
- **Monitoring:** charts for joint angles, tool speed and lag, plus signals, variables and a log.

## Hardware

- Arduino Mega 2560 with the Braccio shield, connected by USB
- TinkerKit Braccio arm with its own power supply
- Xbox controller (optional), by Bluetooth or USB

### Installing the firmware

The arm needs the firmware in `firmware.asm`. It **replaces the sketch on the board**, so back that up first. Unplug the arm's power supply, then run this in PowerShell 7:

    .\build.ps1
    .\flash.ps1 firmware.bin -Port COM11

Use your own port number. The script verifies what it has written.

## Building the app

You need Windows with PowerShell 7, and Ubuntu in WSL. In Ubuntu, install [Rust](https://rustup.rs), then:

    rustup target add x86_64-pc-windows-gnu
    sudo apt install build-essential gcc-mingw-w64-x86-64-win32

Then run this in PowerShell. It runs the tests and creates `robot-ide\BraccioStudio.exe`:

    .\robot-ide\build.ps1

The app is unsigned, so Smart App Control may block it. `robot-ide\sign.ps1` signs it with your own code-signing certificate.

For the browser version, also add the target `wasm32-unknown-unknown`, run `cargo install wasm-bindgen-cli --version 0.2.131`, build with `-Web`, and start it with `robot-ide\start.ps1`. It is limited to 1x speed.

## First steps

1. Start the app and press **Run** to watch the demo in simulation.
2. Press **Connect**. If the port shown does not exist, the app looks for the Arduino itself.
3. Hold the arm upright and plug in its power supply.
4. Press **Power on…**, choose **Home (upright)**, confirm that the arm matches the 3D view, then press **Power on**. The app goes live after about three seconds.
5. Move one joint at a time and compare its direction with the 3D view. If one is wrong, tick **Reversed** for it in **Setup**.
6. When you are done, press **Power off…**. The arm stops. Hold it, confirm, and it loses power after 3 seconds. Then lower it onto the table.

## Speed

**Arm speed** goes up to 8x: 18°/s per joint at 1x, 144°/s at 8x. The firmware allows 155°/s at most. Joints that move a lot of weight stop earlier:

| Joint | Highest speed | Highest acceleration |
|---|---|---|
| Base, shoulder | 90°/s (5x) | 150°/s² |
| Elbow | 108°/s (6x) | 200°/s² |
| Wrist pitch, wrist roll, gripper | 144°/s (8x) | 480°/s² |

These limits come from filmed tests on one real arm, moving one joint at a time without a load. Above them, shoulder and elbow made the arm swing. The base was tested only with the arm upright. Clamp the base, raise the speed step by step, and go slower with a load or a stretched-out arm.
**T1 slow** limits programs to 30 % and jogging to 60 %, and never goes faster than it does at 3x.

Older firmware still works. The app recognises it and limits the speed to 1x or 3x.
## Xbox controller

| Control | Action |
|---|---|
| LB (hold) | Allows the real arm to move |
| B | STOP |
| A | Run or pause |
| X | Save a point |
| Y | Switch between joint and Cartesian jogging |
| Left stick | Base and shoulder (Y and X in Cartesian mode) |
| Right stick | Wrist roll and elbow (roll and Z) |
| D-pad up/down | Wrist pitch |
| D-pad left/right | Jog speed |
| RB (hold) | Fine jogging |
| RT / LT | Close / open the gripper |

If Windows lists the controller but the app does not detect it, switch the controller off and on, or restart Windows.

## Project layout

| Path | Content |
|---|---|
| `firmware.asm`, `build.ps1`, `flash.ps1` | Firmware, its assembler and the installer |
| `braccio.ps1` | Arm control from PowerShell, without the app |
| `tests/` | Firmware tests in a small emulator |
| `robot-ide/core/` | Kinematics, planning, program execution, arm protocol |
| `robot-ide/app/` | User interface, 3D view, Windows and browser access |
| `robot-ide/app/icon.ico`, `robot-ide/app/make-icon.ps1` | App icon in 16 sizes from 16 to 256 pixels, and the script that draws it |
| `robot-ide/web/`, `robot-ide/start.ps1` | Browser version and its local server |

## Contributing

Contributions are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) and the [code of conduct](CODEOFCONDUCT.md).

## Author

Created and maintained by Axel Wolters ([@AxelWol](https://github.com/AxelWol)).

## License

MIT, see [LICENSE.md](LICENSE.md). This project is not affiliated with or endorsed by Arduino or Microsoft.
