//! Puts icon.ico into the Windows program as resource 1, for Explorer and the taskbar.
use std::{env, fs, path::Path, process::Command};

fn main() {
    println!("cargo:rerun-if-changed=icon.ico");
    if env::var("CARGO_CFG_WINDOWS").is_err() { return; }
    let out = env::var("OUT_DIR").expect("set by cargo");
    let (rc, obj) = (Path::new(&out).join("icon.rc"), Path::new(&out).join("icon.o"));
    fs::write(&rc, "1 ICON \"icon.ico\"\n").expect("cannot write icon.rc");
    // The file needs no preprocessing, and "cat" avoids depending on the compiler's exact name.
    let done = Command::new("x86_64-w64-mingw32-windres").args(["--preprocessor=cat", "-O", "coff"]).arg(&rc).arg(&obj).status();
    assert!(done.is_ok_and(|s| s.success()), "x86_64-w64-mingw32-windres could not build the icon. Install gcc-mingw-w64-x86-64-win32.");
    println!("cargo:rustc-link-arg-bins={}", obj.display());
}
