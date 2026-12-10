//! The `.text` page-alignment linker fragment, and the version check.
//!
//! This image builds `examples/esp32-ncp/src/main.rs`, whose firmware
//! version (`FW_*`, `SYS_GET_INFO`, the application descriptor) is this
//! package's `CARGO_PKG_VERSION`; it must stay the H2/C6 NCP's version.

use std::{env, fs, path::Path};

fn main() {
    // `.text` on its own flash MMU page (text-page.x explains why).
    let manifest = env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR is set by Cargo");
    println!("cargo:rerun-if-changed=text-page.x");
    println!("cargo:rustc-link-search={manifest}");
    println!("cargo:rustc-link-arg-bins=-Ttext-page.x");

    let shared = Path::new(&manifest).join("../esp32-ncp/Cargo.toml");
    println!("cargo:rerun-if-changed={}", shared.display());
    let text = fs::read_to_string(&shared).expect("read examples/esp32-ncp/Cargo.toml");
    let version = text
        .lines()
        .skip_while(|line| line.trim() != "[package]")
        .find_map(|line| {
            let (key, value) = line.split_once('=')?;
            (key.trim() == "version").then(|| value.trim().trim_matches('"').to_owned())
        })
        .expect("examples/esp32-ncp/Cargo.toml has a package version");
    let own = env::var("CARGO_PKG_VERSION").expect("CARGO_PKG_VERSION is set by Cargo");
    assert_eq!(
        own, version,
        "examples/esp32s31-ncp must carry the NCP version of examples/esp32-ncp"
    );
}
