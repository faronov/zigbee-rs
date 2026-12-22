//! Copy the selected board's NCP memory map
//! (`products/nrf52840-ncp/link/memory-<board>.x`) to `OUT_DIR/memory.x`.

use std::{env, fs, path::PathBuf};

fn main() {
    let boards = [
        ("CARGO_FEATURE_DK", "dk"),
        ("CARGO_FEATURE_DK_USB", "dk"),
        ("CARGO_FEATURE_GTW360", "gtw360"),
        ("CARGO_FEATURE_GTW360_MCUBOOT", "gtw360-mcuboot"),
        ("CARGO_FEATURE_PCA10059", "pca10059"),
        ("CARGO_FEATURE_MDK_DONGLE", "mdk-dongle"),
        ("CARGO_FEATURE_MDK_DONGLE_OPEN", "mdk-dongle-open"),
        ("CARGO_FEATURE_PROMICRO", "promicro"),
    ];
    let selected: Vec<_> = boards
        .iter()
        .filter(|(feature, _)| env::var_os(feature).is_some())
        .map(|(_, board)| *board)
        .collect();
    assert_eq!(
        selected.len(),
        1,
        "select exactly one board feature (dk, dk-usb, gtw360, gtw360-mcuboot, \
         pca10059, mdk-dongle, mdk-dongle-open, promicro)"
    );
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    let link = manifest.join("../../products/nrf52840-ncp/link");
    let source = link.join(format!("memory-{}.x", selected[0]));
    for (_, board) in boards {
        println!(
            "cargo:rerun-if-changed={}",
            link.join(format!("memory-{board}.x")).display()
        );
    }
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    fs::copy(&source, out.join("memory.x")).expect("copy the product memory map");
    println!("cargo:rustc-link-search={}", out.display());
}
