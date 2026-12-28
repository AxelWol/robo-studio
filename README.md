# Braccio Studio

A simple 3D simulation and programming tool for a robot arm (Braccio) in Rust.

It is a visual programming environment for the TinkerKit Braccio robot arm, written in Rust: block programs, 3D view, simulation, teaching points, jogging, charts and live control. It runs as a Windows x64 app; the same code also builds for the browser.

**Early version.** The simulation and program core are covered by tests. The Windows app's USB link and Xbox controller support have not yet been tested on real hardware.

## Safety
The arm can move suddenly and drops when power is lost or the board resets. Clamp the base, keep people clear, try every program in simulation first, and keep a hand near the power plug. The software STOP button is not a safety-rated emergency stop.

## Hardware
Arduino Mega 2560 with the Braccio shield. The arm needs the firmware in `firmware.asm`, which **replaces the sketch on the board**, so back that up first.

- `build.ps1` assembles the firmware to `firmware.bin`.
- `flash.ps1` writes it to the board.
- `braccio.ps1` controls the arm from PowerShell.

## Building the app
You need Windows with Ubuntu in WSL. In Ubuntu, install Rust, then:

    rustup target add wasm32-unknown-unknown x86_64-pc-windows-gnu
    sudo apt install build-essential gcc-mingw-w64-x86-64-win32
    cargo install wasm-bindgen-cli --version 0.2.131

Then run `robot-ide\build.ps1` in PowerShell. It runs the tests and creates `robot-ide\BraccioStudio.exe`.

The app is unsigned. Smart App Control may block it; `robot-ide\sign.ps1` signs it with your own code-signing certificate.

## Author
Created and maintained by Axel Wolters.

## License
MIT, see `LICENSE`. This project is not affiliated with or endorsed by Arduino or Microsoft.
