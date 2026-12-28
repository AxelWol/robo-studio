# Contributing to Braccio Studio

Thank you for helping. Bug reports, ideas, documentation and code are all welcome. Please follow the [code of conduct](CODEOFCONDUCT.md).

## Reporting a problem

Open an [issue](https://github.com/AxelWol/robo-studio/issues) with:

- what you did, what you expected and what happened
- the lines from the app's **Log** tab
- whether it happened in simulation or on the real arm
- your Windows version, board and arm speed setting

If the arm moved unexpectedly, unplug its power first and put **Safety** at the start of the title. Remove private data from screenshots and project files.

## Changing code

1. Fork the repository and create a branch from `develop`, for example `feature/my-change` or `fix/my-bug`.
2. Set up the tools as described in the [README](README.md#building-the-app).
3. Keep each change small and about one thing. Add a test for new behaviour and for every bug you fix.
4. Run the tests.
5. Open a pull request to `develop`. Say what changed, why, and how you tested it.

`develop` collects finished work. `main` holds the stable version and only receives merges from `develop`.

## Tests

None of these need an arm. In PowerShell 7, from the project folder:

    .\robot-ide\build.ps1

This runs the core tests and builds the Windows app. For firmware changes, also run:

    .\build.ps1
    wsl python3 tests/firmware_test.py

GitHub runs all of these tests and builds the Windows app and the web version for every pull request. The built files are attached to the run under **Actions** for 14 days.

## Publishing

- **Web version:** every merge into `main` publishes it at https://axelwol.github.io/robo-studio/.
- **Windows app:** set the new version in `robot-ide/app/Cargo.toml`, build once so that `Cargo.lock` follows, and merge it into `main`. Then create a release on GitHub with a new tag of the same number on `main`, for example `v0.1.0`, or push that tag. GitHub builds the app and adds it to the release after a few minutes.

## Safety rules for code

Changes that affect real motion need extra care:

- The firmware enforces the joint limits and the top speed. The app must not be the only protection.
- Full power is only allowed after a soft start.
- The arm must freeze when the app goes quiet, closes or loses the connection.
- Jogging the real arm with the controller needs LB to be held.
- Opening the serial port must not raise DTR, because that resets the board and the arm drops.

Test in simulation first, then on the arm at 1x with a hand near the power plug. State in the pull request whether you tested on a real arm. If you could not, say so. That is fine.

## Style

- Put logic that needs no window or device in `robot-ide/core`, where it can be tested.
- Match the surrounding code. Comments explain why, not what.
- Use short, plain English in the user interface.
- Do not commit build output, backups of other people's sketches, passwords or certificates.

## License

By contributing, you agree that your work is published under the [MIT license](LICENSE.md).
