//! ESP32-S31 radio lab on ESP-IDF v6.1.1: `esp-idf-radio`'s `IdfRadioPhy`
//! (zigbee-mac's `RadioPhy` over the ESP-IDF 802.15.4 driver) behind the
//! text protocol of `tools/nrf52840-radio-lab` and `tools/esp32s31-radio-lab`
//! (`radio-lab-protocol`), so the same host scripts drive it.
//!
//! A test instrument, not a shipped image and not a Zigbee stack
//! (README.md).

#[macro_use]
mod console;
mod executor;
mod lab;
mod selftest;

use radio_lab_protocol::{self as proto, LineAssembler, Push};

/// Stack of the lab thread (the async PHY futures and the command buffers).
const LAB_STACK_BYTES: usize = 16 * 1024;

/// Console input: the line being typed.
pub struct Input {
    line: LineAssembler<{ proto::MAX_LINE_LEN }>,
    complete: bool,
}

impl Input {
    const fn new() -> Self {
        Self {
            line: LineAssembler::new(),
            complete: false,
        }
    }

    /// Feed the received bytes into the line; `true` once a line is complete.
    pub fn poll(&mut self, echo: bool) -> bool {
        while !self.complete {
            let Some(byte) = console::read_byte() else {
                break;
            };
            match self.line.push(byte) {
                Push::Line => self.complete = true,
                Push::Overflow => outln!("error: line longer than {} octets", proto::MAX_LINE_LEN),
                Push::Pending if echo && (0x20..0x7f).contains(&byte) => {
                    console::out(core::str::from_utf8(&[byte]).unwrap_or(""))
                }
                Push::Pending => {}
            }
        }
        self.complete
    }

    /// A complete line waits (aborts a `transmit ... repeat` burst).
    pub fn line_pending(&mut self) -> bool {
        self.poll(false)
    }

    fn take(&mut self) -> String {
        self.complete = false;
        self.line.line().to_owned()
    }
}

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    let lab = std::thread::Builder::new()
        .name("radio-lab".into())
        .stack_size(LAB_STACK_BYTES)
        .spawn(run)
        .expect("lab thread");
    let _ = lab.join();
}

fn run() {
    if let Err(error) = esp_idf_radio::time_driver::init() {
        outln!("error: time driver: esp_timer_create: {}", error.0);
    }
    let mut lab = lab::Lab::new();
    let mut input = Input::new();
    loop {
        if input.poll(lab.echo()) {
            if lab.echo() {
                outln!();
            }
            let line = input.take();
            lab.execute(&line, &mut input);
            continue;
        }
        // Print received frames for 20 ms (the console's poll interval), or
        // sleep that long when the radio is asleep.
        lab.listen(20_000);
    }
}
