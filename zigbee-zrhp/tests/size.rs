//! RAM budget of the link profiles (spec 3.3, 3.4, 8.9): the payload store
//! (`Slots`: 640 B per slot, or an `Arena`), ≤ 48 B of metadata per slot,
//! the 656-byte accumulator and ≤ 1 KiB of fixed state.

use zigbee_zrhp::link::{Arena, Link};

#[test]
fn link_ram_budget() {
    let sizes = [
        ("16/16", size_of::<Link<16, 16>>(), 16 + 16, 32 * 640),
        ("embedded 8/8", size_of::<Link<8, 8>>(), 8 + 8, 16 * 640),
        ("minimal 4/4", size_of::<Link<4, 4>>(), 4 + 4, 8 * 640),
        (
            "desktop 32/32",
            size_of::<Link<32, 32>>(),
            32 + 32,
            64 * 640,
        ),
        (
            "ncp 16/16 arenas",
            size_of::<Link<16, 16, Arena<4096>, Arena<1280>>>(),
            16 + 16,
            4096 + 1280,
        ),
        (
            "ncp compact 8/8 arenas",
            size_of::<Link<8, 8, Arena<2560>, Arena<1280>>>(),
            8 + 8,
            2560 + 1280,
        ),
    ];
    for (name, size, slots, store) in sizes {
        println!("{name}: {size} B");
        assert!(size <= store + slots * 48 + 656 + 1024, "{name}: {size} B");
    }
}
