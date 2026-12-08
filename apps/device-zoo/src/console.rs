//! The zoo's line console: commands to drive the simulated devices from a
//! serial terminal (or a test harness), parsed without allocation.

/// What a console line asks for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Command {
    Help,
    Status,
    /// Re-arm network steering now (after a Leave, instead of waiting).
    Join,
    /// The demo timeline (alarms, remote presses, air quality) on or off.
    Auto(bool),
    /// The stack's INFO logs too (frames, steering), or WARN and up only.
    Verbose(bool),
    Remote(Press),
    Smoke(bool),
    CoAlarm(bool),
    Lock(bool),
    /// Local temperature, 0.01 °C.
    Temperature(i16),
    /// Heating (or cooling) setpoint, 0.01 °C.
    Setpoint {
        cool: bool,
        centi: i16,
    },
    /// Thermostat system mode (ZCL `SystemMode`).
    Mode(u8),
    /// Window covering: go to lift/tilt percent closed.
    Cover {
        lift: Option<u8>,
        tilt: Option<u8>,
    },
    CoverStop,
    /// Fan mode (ZCL `FanMode`: 0 off, 1 low, 2 medium, 3 high).
    Fan(u8),
    Plug(bool),
    /// The plug's load when on, W.
    Load(f32),
    /// A gas or particle reading in the console's unit (ppm CO2, µg/m³
    /// PM, ppb TVOC and formaldehyde).
    Air(Gas, f32),
}

/// A remote's button actions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Press {
    On,
    Off,
    Toggle,
    /// Brightness step up (Level Control Step with On/Off).
    Up,
    Down,
}

impl Press {
    pub const CYCLE: [Press; 5] = [Press::Toggle, Press::On, Press::Off, Press::Up, Press::Down];

    pub const fn name(self) -> &'static str {
        match self {
            Press::On => "on",
            Press::Off => "off",
            Press::Toggle => "toggle",
            Press::Up => "up",
            Press::Down => "down",
        }
    }
}

/// The air quality sensor's readings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Gas {
    Co2,
    Pm25,
    Pm10,
    Tvoc,
    Formaldehyde,
}

impl Gas {
    pub const ALL: [Gas; 5] = [Gas::Co2, Gas::Pm25, Gas::Pm10, Gas::Tvoc, Gas::Formaldehyde];

    pub const fn name(self) -> &'static str {
        match self {
            Gas::Co2 => "co2",
            Gas::Pm25 => "pm25",
            Gas::Pm10 => "pm10",
            Gas::Tvoc => "tvoc",
            Gas::Formaldehyde => "hcho",
        }
    }

    /// The console's unit.
    pub const fn unit(self) -> &'static str {
        match self {
            Gas::Co2 => "ppm",
            Gas::Pm25 | Gas::Pm10 => "ug/m3",
            Gas::Tvoc | Gas::Formaldehyde => "ppb",
        }
    }

    /// Console unit → the cluster's (a fraction of one for gases).
    pub fn to_zcl(self, value: f32) -> f32 {
        match self {
            Gas::Co2 => value * 1.0e-6,
            Gas::Pm25 | Gas::Pm10 => value,
            Gas::Tvoc | Gas::Formaldehyde => value * 1.0e-9,
        }
    }

    pub fn from_zcl(self, value: f32) -> f32 {
        match self {
            Gas::Co2 => value * 1.0e6,
            Gas::Pm25 | Gas::Pm10 => value,
            Gas::Tvoc | Gas::Formaldehyde => value * 1.0e9,
        }
    }
}

pub const HELP: &str = "zoo commands: status | join | auto on|off | verbose on|off | remote on|off|toggle|up|down | \
smoke 0|1 | co 0|1 | lock | unlock | temp <C> | heat <C> | cool <C> | mode off|heat|cool|auto | \
cover <lift%> [tilt%] | cover open|close|stop | fan off|low|medium|high | plug on|off | load <W> | \
co2 <ppm> | pm25 <ug> | pm10 <ug> | tvoc <ppb> | hcho <ppb>";

/// Why a line is not a command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParseError {
    Unknown,
    BadArgument,
}

pub fn parse(line: &str) -> Result<Command, ParseError> {
    let mut words = line.split_ascii_whitespace();
    let Some(verb) = words.next() else {
        return Err(ParseError::Unknown);
    };
    let arg = words.next();
    let arg2 = words.next();
    let on_off = |a: Option<&str>| match a {
        Some("1" | "on") => Ok(true),
        Some("0" | "off") => Ok(false),
        _ => Err(ParseError::BadArgument),
    };
    let number = |a: Option<&str>| {
        a.and_then(|s| s.parse::<f32>().ok())
            .filter(|v| v.is_finite())
            .ok_or(ParseError::BadArgument)
    };
    let centi = |a: Option<&str>| {
        let c = number(a)? * 100.0;
        if (-27_315.0..=32_767.0).contains(&c) {
            Ok(round(c) as i16)
        } else {
            Err(ParseError::BadArgument)
        }
    };
    let percent = |a: &str| {
        a.parse::<u8>()
            .ok()
            .filter(|p| *p <= 100)
            .ok_or(ParseError::BadArgument)
    };
    Ok(match verb {
        "help" | "?" => Command::Help,
        "status" => Command::Status,
        "join" => Command::Join,
        "auto" => Command::Auto(on_off(arg)?),
        "verbose" => Command::Verbose(on_off(arg)?),
        "remote" => Command::Remote(match arg {
            Some("on") => Press::On,
            Some("off") => Press::Off,
            Some("toggle") => Press::Toggle,
            Some("up") => Press::Up,
            Some("down") => Press::Down,
            _ => return Err(ParseError::BadArgument),
        }),
        "smoke" => Command::Smoke(on_off(arg)?),
        "co" => Command::CoAlarm(on_off(arg)?),
        "lock" => Command::Lock(true),
        "unlock" => Command::Lock(false),
        "temp" => Command::Temperature(centi(arg)?),
        "heat" => Command::Setpoint {
            cool: false,
            centi: centi(arg)?,
        },
        "cool" => Command::Setpoint {
            cool: true,
            centi: centi(arg)?,
        },
        "mode" => Command::Mode(match arg {
            Some("off") => 0,
            Some("auto") => 1,
            Some("cool") => 3,
            Some("heat") => 4,
            _ => return Err(ParseError::BadArgument),
        }),
        "cover" => match arg {
            Some("open") => Command::Cover {
                lift: Some(0),
                tilt: Some(0),
            },
            Some("close") => Command::Cover {
                lift: Some(100),
                tilt: Some(100),
            },
            Some("stop") => Command::CoverStop,
            Some(l) => Command::Cover {
                lift: Some(percent(l)?),
                tilt: arg2.map(percent).transpose()?,
            },
            None => return Err(ParseError::BadArgument),
        },
        "fan" => Command::Fan(match arg {
            Some("off") => 0,
            Some("low") => 1,
            Some("medium") => 2,
            Some("high") => 3,
            _ => return Err(ParseError::BadArgument),
        }),
        "plug" => Command::Plug(on_off(arg)?),
        "load" => {
            let w = number(arg)?;
            if !(0.0..=3_000.0).contains(&w) {
                return Err(ParseError::BadArgument);
            }
            Command::Load(w)
        }
        _ => {
            let Some(gas) = Gas::ALL.into_iter().find(|g| g.name() == verb) else {
                return Err(ParseError::Unknown);
            };
            let v = number(arg)?;
            if !(0.0..=100_000.0).contains(&v) {
                return Err(ParseError::BadArgument);
            }
            Command::Air(gas, v)
        }
    })
}

fn round(v: f32) -> i32 {
    if v < 0.0 {
        (v - 0.5) as i32
    } else {
        (v + 0.5) as i32
    }
}

/// Bytes in, lines out (CR or LF ends one; a line too long is dropped).
#[derive(Default)]
pub struct LineBuffer {
    buf: heapless::Vec<u8, 64>,
    overflow: bool,
    returned: bool,
}

impl LineBuffer {
    pub fn feed(&mut self, byte: u8) -> Option<&str> {
        // The line returned last time borrowed the buffer until now.
        if core::mem::take(&mut self.returned) {
            self.buf.clear();
        }
        match byte {
            b'\r' | b'\n' => {
                if core::mem::take(&mut self.overflow) {
                    self.buf.clear();
                    return None;
                }
                if self.buf.is_empty() {
                    return None;
                }
                self.returned = true;
                core::str::from_utf8(&self.buf)
                    .ok()
                    .map(str::trim)
                    .filter(|l| !l.is_empty())
            }
            _ => {
                if self.buf.push(byte).is_err() {
                    self.overflow = true;
                }
                None
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_parse_to_commands() {
        assert_eq!(parse("remote toggle"), Ok(Command::Remote(Press::Toggle)));
        assert_eq!(parse("smoke 1"), Ok(Command::Smoke(true)));
        assert_eq!(parse("  co off "), Ok(Command::CoAlarm(false)));
        assert_eq!(parse("temp 21.55"), Ok(Command::Temperature(2155)));
        assert_eq!(parse("temp -0.5"), Ok(Command::Temperature(-50)));
        assert_eq!(
            parse("cool 25"),
            Ok(Command::Setpoint {
                cool: true,
                centi: 2500
            })
        );
        assert_eq!(parse("mode heat"), Ok(Command::Mode(4)));
        assert_eq!(
            parse("cover 40 75"),
            Ok(Command::Cover {
                lift: Some(40),
                tilt: Some(75)
            })
        );
        assert_eq!(parse("cover stop"), Ok(Command::CoverStop));
        assert_eq!(parse("fan medium"), Ok(Command::Fan(2)));
        assert_eq!(parse("load 60"), Ok(Command::Load(60.0)));
        assert_eq!(parse("tvoc 250"), Ok(Command::Air(Gas::Tvoc, 250.0)));
        assert_eq!(parse("auto off"), Ok(Command::Auto(false)));
        assert_eq!(parse("verbose on"), Ok(Command::Verbose(true)));
        assert_eq!(parse("cover 101"), Err(ParseError::BadArgument));
        assert_eq!(parse("temp nan"), Err(ParseError::BadArgument));
        assert_eq!(parse("load 5000"), Err(ParseError::BadArgument));
        assert_eq!(parse("dance"), Err(ParseError::Unknown));
    }

    #[test]
    fn the_buffer_splits_lines_and_drops_long_ones() {
        let mut lb = LineBuffer::default();
        let mut got = heapless::Vec::<heapless::String<64>, 4>::new();
        let input = b"status\r\n\nsmoke 1\n";
        for &b in input.iter() {
            if let Some(l) = lb.feed(b) {
                got.push(heapless::String::try_from(l).unwrap()).unwrap();
            }
        }
        assert_eq!(got, ["status", "smoke 1"]);
        for _ in 0..100 {
            assert!(lb.feed(b'x').is_none());
        }
        assert!(lb.feed(b'\n').is_none());
        for &b in b"join\r" {
            if let Some(l) = lb.feed(b) {
                assert_eq!(l, "join");
                return;
            }
        }
        panic!("no line after an overlong one");
    }
}
