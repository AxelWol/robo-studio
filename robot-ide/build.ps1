# Tests the core and builds both apps in Ubuntu (WSL): dist\ for the browser, BraccioStudio.exe for Windows x64.
$ErrorActionPreference='Stop'
$u=(wsl.exe -d Ubuntu -- wslpath -a ($PSScriptRoot -replace '\\','/')).Trim()
@"
set -e
. ~/.cargo/env; export CARGO_TARGET_DIR=~/robot-target CARGO_TERM_COLOR=never RUSTFLAGS="--remap-path-prefix=`$HOME=/build"; cd '$u'
cargo test -q -p robot-core & T=`$!
export PATH=~/mingw/root/usr/bin:`$PATH CARGO_TARGET_X86_64_PC_WINDOWS_GNU_LINKER=x86_64-w64-mingw32-gcc-win32
cargo build -q --release -p robot-ide --target wasm32-unknown-unknown --target x86_64-pc-windows-gnu
wait `$T
mkdir -p dist
wasm-bindgen --target web --no-typescript --out-dir dist ~/robot-target/wasm32-unknown-unknown/release/robot-ide.wasm
cp web/* dist/
x86_64-w64-mingw32-strip -o BraccioStudio.exe ~/robot-target/x86_64-pc-windows-gnu/release/robot-ide.exe
x86_64-w64-mingw32-objdump -p BraccioStudio.exe | grep 'DLL Name' | sort -u | tr -d '\n'; echo
ls -l dist BraccioStudio.exe
#
"@ -replace "`r",'' | wsl.exe -d Ubuntu -- bash -s 2>&1
if($LASTEXITCODE){ throw 'Build failed' }
'BraccioStudio.exe is unsigned. Run sign.ps1 before starting it.'
