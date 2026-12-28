# Braccio Studio

A simple 3D simulation and programming tool for a robot arm (Braccio) in Rust.

Build programs from blocks, try them on a 3D model, then run them on a real TinkerKit Braccio arm. The app runs on Windows x64. A [web version](https://axelwol.github.io/robo-studio/), for simulation only, runs in the browser.

![Braccio Studio stacking four boxes in the simulation](docs/images/overview.png)

**[Try it live in your browser](https://axelwol.github.io/robo-studio/)**, with nothing to install and no robot arm needed. See [Web version](#web-version).

**[Watch the 5-minute intro video](https://youtu.be/FTxsQK9qiQQ)** for a tour of the app, recorded in the simulation.

**[Read the manual](MANUAL.md)** to learn the app, every command and how to write your own programs, with 16 examples.

**Early version.** The simulation, program core, arm protocol and firmware are covered by tests that need no hardware. On the real arm, power-on, joint directions, control with the Xbox controller and the speed limits of each joint have been tested. All 3 demos and 16 example programs have been run on it too.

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
- **Examples:** 3 demos and 16 short example programs, ready to run and explained in the [manual](MANUAL.md).
- **Simulation:** 3D view, reach and limit checks, collisions with the table and parts, gripping, cycle time.
- **Teaching:** jog joints or the tool tip with the mouse or an Xbox controller, then save points.
- **Calibration:** a guided search for the straight position and the limits of each servo, with export and import.
- **Live control:** soft start, guided power off, slow test mode, automatic mode, pause and stop.
- **Monitoring:** charts for joint angles, tool speed and lag, plus signals, variables and a log.

## Web version

**https://axelwol.github.io/robo-studio/**

The web version is the same app, running completely in your browser. Use it to try Braccio Studio, learn programming with the examples or prepare a program without an arm.

1. Open the page and press **Run** to watch the pick-and-place demo.
2. Open more demos and examples under **File > Demos**.
3. Change the blocks or build your own program. The [manual](MANUAL.md#2-your-first-program) shows how.

| | Web version | Windows app |
|---|---|---|
| Block programming, demos and examples | Yes | Yes |
| 3D simulation with reach, limit and collision checks | Yes | Yes |
| Saving and opening project files | Yes | Yes |
| Controlling a real arm | No | Yes |

There is no account, and your project is not uploaded. The browser remembers it on your computer. Use **File > Save project** to keep a copy or to continue in the Windows app.

The page is updated automatically with every change to the `main` branch.

## Screenshots

| | |
|---|---|
| ![A selected block with its settings](docs/images/block.png) Edit a block | ![A program waiting for an input signal](docs/images/signals.png) Decide by input signals |
| ![One square drawn at three places](docs/images/bases.png) Run one task at several places | ![A house drawn in one line](docs/images/house.png) Draw with a pen as a tool |
| ![Cubes and a tray in the Cell tab](docs/images/cell.png) Set up parts and obstacles | ![The list of demos and examples](docs/images/demos.png) Open demos and examples |

## Hardware

- Arduino Mega 2560 with the Braccio shield, connected by USB
- TinkerKit Braccio arm with its own power supply
- Xbox controller (optional), by Bluetooth or USB

### Installing the firmware

The arm needs the firmware in `firmware.asm`. It **replaces the sketch on the board**, so back that up first. Unplug the arm's power supply, then run this in PowerShell 7:

    .\build.ps1
    .\flash.ps1 firmware.bin -Port COM11

Use your own port number. The script verifies what it has written.

## Getting the app

- **Windows x64:** download the zip file from the [latest release](https://github.com/AxelWol/robo-studio/releases/latest), unpack it and start `BraccioStudio.exe`. It is not signed yet, so Windows may warn about it or Smart App Control may block it.
- **Browser:** open the [web version](https://axelwol.github.io/robo-studio/). It has the full simulation but cannot control a real arm. See [Web version](#web-version).

## Building the app

You need Windows with PowerShell 7, and Ubuntu in WSL. In Ubuntu, install [Rust](https://rustup.rs), then:

    rustup target add x86_64-pc-windows-gnu
    sudo apt install build-essential gcc-mingw-w64-x86-64-win32

Then run this in PowerShell. It runs the tests and creates `robot-ide\BraccioStudio.exe`:

    .\robot-ide\build.ps1

The app is unsigned, so Smart App Control may block it. `robot-ide\sign.ps1` signs it with your own code-signing certificate.

For the browser version, also add the target `wasm32-unknown-unknown`, run `cargo install wasm-bindgen-cli --version 0.2.131`, build with `-Web`, and start it with `robot-ide\start.ps1`. It is limited to 1x speed.

## First steps

1. Start the app and press **Run** to watch the pick-and-place demo in simulation. More demos are under **File > Demos**. The [manual](MANUAL.md#2-your-first-program) shows how to build your own program.
2. Press **Connect**. If the port shown does not exist, the app looks for the Arduino itself.
3. Hold the arm upright and plug in its power supply.
4. Press **Power on…**, choose **Home (upright)**, confirm that the arm matches the 3D view, then press **Power on**. The app goes live after about three seconds.
5. Move one joint at a time and compare its direction with the 3D view. If one is wrong, tick **Reversed** for it in **Setup**.
6. Optional: [calibrate the servos](MANUAL.md#calibrate-the-servos).
7. When you are done, press **Power off…**. The arm stops. Hold it, confirm, and it loses power after 3 seconds. Then lower it onto the table.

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

## Demos

**File > Demos** opens a demo in place of the current project. **Undo** brings your project back, and your robot settings are kept.

| Demo | What it does |
|---|---|
| Pick and place | Moves two cubes onto a tray |
| Stack four boxes | Picks up four different boxes and stacks them, the largest at the bottom |
| 20 random points | Visits 20 random points in space, with new points every time you open it |

The same menu holds 16 short examples, one for each idea: straight lines, circles, smooth corners, loops, decisions, subprograms, signals, bases, tools and more. The [manual](MANUAL.md#5-commands) explains them.

The random points cover the arm's whole reach, about 44 cm to every side. The app only checks for the table, the arm itself and the objects listed under **Cell**. Before running it on the real arm, clear that space completely and start slowly.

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
| `MANUAL.md`, `docs/images/` | Manual and its screenshots |
| `firmware.asm`, `build.ps1`, `flash.ps1` | Firmware, its assembler and the installer |
| `braccio.ps1` | Arm control from PowerShell, without the app |
| `tests/` | Firmware tests in a small emulator |
| `robot-ide/core/` | Kinematics, planning, program execution, arm protocol |
| `robot-ide/app/` | User interface, 3D view, Windows and browser access |
| `robot-ide/app/icon.ico`, `robot-ide/app/make-icon.ps1` | App icon in 16 sizes from 16 to 256 pixels, and the script that draws it |
| `.github/` | Workflows that test, build and publish the app |
| `robot-ide/web/`, `robot-ide/start.ps1` | Browser version and its local server |

## Contributing

Contributions are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) and the [code of conduct](CODEOFCONDUCT.md).

## Author

Created and maintained by Axel Wolters ([@AxelWol](https://github.com/AxelWol)).

## License

MIT, see [LICENSE.md](LICENSE.md). This project is not affiliated with or endorsed by Arduino or Microsoft.
