//! A zoo of simulated Zigbee devices of the rarer kinds — window covering,
//! thermostat, door lock, fan, metering plug, smoke and CO alarms, air
//! quality sensor, remote — each on its own endpoint of one node, with
//! standard ZCL clusters, default reporting and believable behaviour:
//!
//! - the covering's motor travels to its target (10 %/s lift, 20 %/s tilt);
//! - the thermostat heats or cools its local temperature towards the
//!   setpoints (0.1 °C per 10 s) and drifts back to the room's otherwise;
//! - the plug draws its load when on (voltage, current, power, energy);
//! - the IAS zones enrol with the CIE that writes their `IAS_CIE_Address`
//!   and notify alarm changes;
//! - the air quality readings follow a slow wave;
//! - the remote sends On/Off and Level Control commands to its bindings
//!   (the coordinator without any).
//!
//! An optional demo timeline raises the alarms and presses the remote's
//! buttons now and then; a [`console`] and two buttons drive them too.
//!
//! The crate is board-independent and allocation-free: [`Zoo`] is the
//! node's [`ApplicationProfile`], ticked with the monotonic time; commands
//! the node sends come out of [`Zoo::pop_outgoing`] for the firmware to
//! hand to `ZigbeeDevice::send_bound_cluster_command` or, for an IAS zone's
//! CIE, `ZigbeeDevice::send_cluster_command_to` ([`To`]).

#![no_std]

pub mod concentration;
pub mod console;
pub mod cover;

use heapless::{Deque, Vec};
use zigbee_mac::MacDriver;
use zigbee_runtime::builder::EndpointBuilder;
use zigbee_runtime::ias_zone_store::IasZoneSlot;
use zigbee_runtime::profile::{
    ApplicationClusters, ApplicationProfile, ElectricalReading, ExpectedReportClusters,
    MAX_APPLICATION_CLUSTERS, ProfileComponent, ProfileError, SmartPlug, SmartPlugReporting,
};
use zigbee_runtime::role::DeviceRole;
use zigbee_runtime::{ClusterRef, MAX_ENDPOINTS, ZigbeeDevice};
use zigbee_zcl::clusters::Cluster;
use zigbee_zcl::clusters::door_lock::{
    ATTR_LOCK_STATE, DoorLockCluster, LOCK_STATE_LOCKED, LOCK_STATE_UNLOCKED, LOCK_TYPE_DEAD_BOLT,
};
use zigbee_zcl::clusters::electrical::AcScaling;
use zigbee_zcl::clusters::fan_control::{
    ATTR_FAN_MODE, ATTR_FAN_MODE_SEQUENCE, FAN_MODE_OFF, FAN_SEQ_LOW_MED_HIGH, FanControlCluster,
};
use zigbee_zcl::clusters::ias_zone::{
    ATTR_ZONE_STATUS, IasZoneCluster, IasZoneEnrollment, ZONE_TYPE_CO_SENSOR, ZONE_TYPE_FIRE_SENSOR,
};
use zigbee_zcl::clusters::thermostat::{
    ATTR_LOCAL_TEMPERATURE, ATTR_OCCUPIED_COOLING_SETPOINT, ATTR_OCCUPIED_HEATING_SETPOINT,
    ATTR_SYSTEM_MODE, ATTR_THERMOSTAT_RUNNING_MODE, SYSTEM_MODE_COOL, SYSTEM_MODE_HEAT,
    ThermostatCluster,
};
use zigbee_zcl::clusters::window_covering::{
    ATTR_CURRENT_POSITION_LIFT_PERCENTAGE, ATTR_CURRENT_POSITION_TILT_PERCENTAGE,
};
use zigbee_zcl::data_types::{ZclDataType, ZclValue};
use zigbee_zcl::foundation::reporting::{ReportDirection, ReportingConfig};
use zigbee_zcl::{AttributeId, ClusterId, DeviceId};

use concentration::Concentration;
use console::{Command, Gas, Press};
use cover::MotorCover;

/// Home Automation.
pub const PROFILE_HA: u16 = 0x0104;

/// A kind of device the zoo simulates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// Window Covering (0x0102), lift and tilt.
    Cover,
    /// Thermostat (0x0201), heating and cooling.
    Thermostat,
    /// Door Lock (0x0101), no PIN codes.
    Lock,
    /// Fan Control (0x0202), off/low/medium/high.
    Fan,
    /// On/Off plug with Electrical Measurement (0x0B04) and Metering
    /// (0x0702).
    Plug,
    /// IAS Zone (0x0500), fire sensor.
    Smoke,
    /// IAS Zone (0x0500), CO sensor.
    CoAlarm,
    /// CO2, PM2.5, PM10, TVOC and formaldehyde concentrations.
    AirQuality,
    /// On/Off and Level Control client (a remote's buttons).
    Remote,
}

impl Kind {
    pub const ALL: [Kind; 9] = [
        Kind::Cover,
        Kind::Thermostat,
        Kind::Lock,
        Kind::Fan,
        Kind::Plug,
        Kind::Smoke,
        Kind::CoAlarm,
        Kind::AirQuality,
        Kind::Remote,
    ];

    pub const fn name(self) -> &'static str {
        match self {
            Kind::Cover => "cover",
            Kind::Thermostat => "thermostat",
            Kind::Lock => "lock",
            Kind::Fan => "fan",
            Kind::Plug => "plug",
            Kind::Smoke => "smoke",
            Kind::CoAlarm => "co",
            Kind::AirQuality => "air",
            Kind::Remote => "remote",
        }
    }

    /// The HA profile's device ID of its endpoint.
    pub const fn device_id(self) -> DeviceId {
        DeviceId(match self {
            Kind::Cover => 0x0202,
            Kind::Thermostat => 0x0301,
            Kind::Lock => 0x000A,
            // No HA fan device: a heating/cooling unit has Fan Control.
            Kind::Fan => 0x0300,
            Kind::Plug => 0x0051,
            Kind::Smoke | Kind::CoAlarm => 0x0402,
            Kind::AirQuality => 0x000C,
            Kind::Remote => 0x0006,
        })
    }

    /// Its server clusters besides Basic and Identify.
    pub const fn servers(self) -> &'static [ClusterId] {
        match self {
            Kind::Cover => &[ClusterId::WINDOW_COVERING],
            Kind::Thermostat => &[ClusterId::THERMOSTAT],
            Kind::Lock => &[ClusterId::DOOR_LOCK],
            Kind::Fan => &[ClusterId::FAN_CONTROL],
            Kind::Plug => &[
                ClusterId::ON_OFF,
                ClusterId::ELECTRICAL_MEASUREMENT,
                ClusterId::METERING,
            ],
            Kind::Smoke | Kind::CoAlarm => &[ClusterId::IAS_ZONE],
            Kind::AirQuality => &[
                ClusterId::CARBON_DIOXIDE,
                ClusterId::PM25_MEASUREMENT,
                concentration::PM10,
                concentration::TVOC,
                concentration::FORMALDEHYDE,
            ],
            Kind::Remote => &[],
        }
    }

    pub const fn clients(self) -> &'static [ClusterId] {
        match self {
            Kind::Remote => &[ClusterId::ON_OFF, ClusterId::LEVEL_CONTROL],
            _ => &[],
        }
    }
}

/// Five actuators (7 clusters).
pub const ACTUATORS: [Kind; 5] = [
    Kind::Cover,
    Kind::Thermostat,
    Kind::Lock,
    Kind::Fan,
    Kind::Plug,
];
/// The alarms, the air quality sensor and the remote (7 clusters).
pub const SENSORS: [Kind; 4] = [Kind::Smoke, Kind::CoAlarm, Kind::AirQuality, Kind::Remote];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZooError {
    Empty,
    Duplicate(Kind),
    TooManyEndpoints,
    TooManyClusters,
}

/// A cluster command for the node to send from `endpoint`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Outgoing {
    pub endpoint: u8,
    pub cluster: u16,
    pub server_to_client: bool,
    pub command: u8,
    pub payload: Vec<u8, 8>,
    pub to: To,
}

/// Where an [`Outgoing`] command goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum To {
    /// The bindings of its cluster; the coordinator without any (a
    /// remote's presses).
    Bound,
    /// Unicast to an IAS zone's CIE: its Enroll Request and Status Change
    /// Notifications go to the node of `IAS_CIE_Address`, whatever its
    /// bindings, at the endpoint the CIE wrote it or answered the enrolment
    /// from ([`CIE_ENDPOINT`] until known).
    Cie { ieee: u64, endpoint: u8 },
    /// The coordinator at [`CIE_ENDPOINT`]: a zone's notifications while no
    /// CIE has written `IAS_CIE_Address`.
    Coordinator,
}

/// The CIE's endpoint for the zones' frames until the CIE's own is known
/// (`IAS_CIE_Address` has no endpoint; `IasZonePersistence::observe` learns
/// it from the CIE's write and enroll response), and the coordinator's
/// while no CIE is set: CIEs (zigbee-rs-hub, Zigbee2MQTT, ZHA) take them
/// on 1.
pub const CIE_ENDPOINT: u8 = 1;

struct Slot<T> {
    ep: u8,
    c: T,
}

struct Thermo {
    cluster: ThermostatCluster,
    /// The room's temperature without heating or cooling, 0.01 °C.
    ambient: i16,
}

struct Plug {
    p: SmartPlug,
    /// Load when on, 0.1 W.
    load_dw: u32,
    /// Energy not yet a whole Wh, 0.1 W·s.
    pending_dws: u32,
}

struct Zone {
    cluster: IasZoneCluster,
    alarm: bool,
    /// The status last notified, to whom and with which ZoneID (a CIE that
    /// becomes known, or enrolls the zone, is told the current status).
    notified: Option<(u16, To, u8)>,
    enroll_in_ms: u32,
}

struct Air {
    gases: [Concentration; 5],
}

/// The state the zoo logs changes of.
#[derive(Clone, Copy, PartialEq, Eq, Default)]
struct Seen {
    cover: (u8, u8, bool),
    thermostat: (u8, u8, i16, i16),
    lock: u8,
    fan: u8,
    plug: bool,
    enrolled: (bool, bool),
}

/// Remote presses and alarms of the demo timeline, every 5 minutes.
const DEMO_PERIOD_S: u64 = 300;
/// Air quality's wave period.
const AIR_PERIOD_S: u64 = 1_200;
const ENROLL_RETRY_MS: u32 = 10_000;
/// Default manufacturer code of the enrol request.
const MANUFACTURER_CODE: u16 = 0x0000;

/// The node's devices: an [`ApplicationProfile`] over several endpoints.
pub struct Zoo {
    endpoints: Vec<(u8, Kind), MAX_ENDPOINTS>,
    cover: Option<Slot<MotorCover>>,
    thermostat: Option<Slot<Thermo>>,
    lock: Option<Slot<DoorLockCluster>>,
    fan: Option<Slot<FanControlCluster>>,
    plug: Option<Slot<Plug>>,
    smoke: Option<Slot<Zone>>,
    co: Option<Slot<Zone>>,
    air: Option<Slot<Air>>,
    remote: Option<u8>,
    outgoing: Deque<Outgoing, 8>,
    auto: bool,
    now_ms: Option<u64>,
    second_ms: u32,
    seconds: u64,
    seen: Seen,
}

impl Zoo {
    /// `kinds` on endpoints 1, 2, … in that order.
    pub fn new(kinds: &[Kind]) -> Result<Self, ZooError> {
        if kinds.is_empty() {
            return Err(ZooError::Empty);
        }
        if kinds.len() > MAX_ENDPOINTS {
            return Err(ZooError::TooManyEndpoints);
        }
        let clusters: usize = kinds.iter().map(|k| k.servers().len()).sum();
        if clusters > MAX_APPLICATION_CLUSTERS {
            return Err(ZooError::TooManyClusters);
        }
        let mut zoo = Self {
            endpoints: Vec::new(),
            cover: None,
            thermostat: None,
            lock: None,
            fan: None,
            plug: None,
            smoke: None,
            co: None,
            air: None,
            remote: None,
            outgoing: Deque::new(),
            auto: true,
            now_ms: None,
            second_ms: 0,
            seconds: 0,
            seen: Seen::default(),
        };
        for (i, &kind) in kinds.iter().enumerate() {
            if kinds[..i].contains(&kind) {
                return Err(ZooError::Duplicate(kind));
            }
            let ep = i as u8 + 1;
            let _ = zoo.endpoints.push((ep, kind));
            match kind {
                Kind::Cover => {
                    zoo.cover = Some(Slot {
                        ep,
                        c: MotorCover::new(),
                    })
                }
                Kind::Thermostat => {
                    zoo.thermostat = Some(Slot {
                        ep,
                        c: thermostat(),
                    })
                }
                Kind::Lock => {
                    let mut c = DoorLockCluster::new(LOCK_TYPE_DEAD_BOLT);
                    c.set_lock_state(LOCK_STATE_LOCKED);
                    zoo.lock = Some(Slot { ep, c })
                }
                Kind::Fan => {
                    let mut c = FanControlCluster::new();
                    c.set_fan_mode(FAN_MODE_OFF);
                    let _ = c.attributes_mut().set_raw(
                        ATTR_FAN_MODE_SEQUENCE,
                        ZclValue::Enum8(FAN_SEQ_LOW_MED_HIGH),
                    );
                    zoo.fan = Some(Slot { ep, c })
                }
                Kind::Plug => zoo.plug = Some(Slot { ep, c: plug() }),
                Kind::Smoke => {
                    zoo.smoke = Some(Slot {
                        ep,
                        c: zone(ZONE_TYPE_FIRE_SENSOR),
                    })
                }
                Kind::CoAlarm => {
                    zoo.co = Some(Slot {
                        ep,
                        c: zone(ZONE_TYPE_CO_SENSOR),
                    })
                }
                Kind::AirQuality => {
                    let mut air = Air {
                        gases: [
                            Concentration::new(ClusterId::CARBON_DIOXIDE, 0.01),
                            Concentration::new(ClusterId::PM25_MEASUREMENT, 1_000.0),
                            Concentration::new(concentration::PM10, 1_000.0),
                            Concentration::new(concentration::TVOC, 0.000_1),
                            Concentration::new(concentration::FORMALDEHYDE, 0.000_01),
                        ],
                    };
                    air_wave(&mut air, 0);
                    zoo.air = Some(Slot { ep, c: air })
                }
                Kind::Remote => zoo.remote = Some(ep),
            }
        }
        zoo.seen = zoo.snapshot();
        Ok(zoo)
    }

    /// `(endpoint, kind)`, ascending.
    pub fn endpoints(&self) -> Vec<(u8, Kind), MAX_ENDPOINTS> {
        self.endpoints.clone()
    }

    pub fn has(&self, kind: Kind) -> bool {
        self.endpoints.iter().any(|&(_, k)| k == kind)
    }

    /// The simple descriptor of `endpoint`: Basic, Identify and its kind's
    /// clusters.
    pub fn configure(&self, endpoint: u8, b: EndpointBuilder) -> EndpointBuilder {
        let Some(&(_, kind)) = self.endpoints.iter().find(|(e, _)| *e == endpoint) else {
            return b;
        };
        let mut b = b
            .cluster_server(ClusterId::BASIC)
            .cluster_server(ClusterId::IDENTIFY);
        for &c in kind.servers() {
            b = b.cluster_server(c);
        }
        for &c in kind.clients() {
            b = b.cluster_client(c);
        }
        b
    }

    /// The demo timeline (alarms, remote presses, air quality's wave).
    pub fn set_auto(&mut self, on: bool) {
        self.auto = on;
    }

    pub fn auto(&self) -> bool {
        self.auto
    }

    pub fn pop_outgoing(&mut self) -> Option<Outgoing> {
        self.outgoing.pop_front()
    }

    /// The IAS zones (smoke, CO) with their endpoints, for
    /// `zigbee_runtime::ias_zone_store::IasZonePersistence`, which keeps
    /// their enrolment across resets.
    pub fn ias_zones_mut(&mut self) -> Vec<IasZoneSlot<'_>, 2> {
        let mut zones = Vec::new();
        for z in [&mut self.smoke, &mut self.co].into_iter().flatten() {
            let _ = zones.push((z.ep, &mut z.c.cluster));
        }
        zones
    }

    /// Advance the simulation to `now_ms` (monotonic).
    pub fn tick(&mut self, now_ms: u64) {
        let last = *self.now_ms.get_or_insert(now_ms);
        let dt = now_ms.saturating_sub(last).min(60_000) as u32;
        self.now_ms = Some(now_ms);
        if let Some(s) = &mut self.cover {
            s.c.advance(dt);
        }
        if let Some(s) = &mut self.plug {
            s.c.p.tick_on_off_by(dt / 100);
        }
        self.second_ms += dt;
        while self.second_ms >= 1_000 {
            self.second_ms -= 1_000;
            self.seconds += 1;
            self.each_second();
        }
        self.zones(dt);
        self.log_changes();
    }

    fn each_second(&mut self) {
        let t = self.seconds;
        if let Some(s) = &mut self.lock {
            s.c.tick();
        }
        if let Some(s) = &mut self.plug {
            plug_second(&mut s.c, t);
        }
        if t.is_multiple_of(10)
            && let Some(s) = &mut self.thermostat
        {
            thermostat_step(&mut s.c);
        }
        if !self.auto {
            return;
        }
        if t.is_multiple_of(10)
            && let Some(s) = &mut self.air
        {
            air_wave(&mut s.c, t);
        }
        let phase = t % DEMO_PERIOD_S;
        if phase % 60 == 30 && self.remote.is_some() {
            let press = Press::CYCLE[((t / 60) % Press::CYCLE.len() as u64) as usize];
            self.press(press);
        }
        let alarm = match phase {
            120 => Some((Kind::Smoke, true)),
            150 => Some((Kind::Smoke, false)),
            240 => Some((Kind::CoAlarm, true)),
            270 => Some((Kind::CoAlarm, false)),
            _ => None,
        };
        if let Some((kind, on)) = alarm {
            self.set_alarm(kind, on);
        }
    }

    /// A remote's button: its On/Off or Level Control command.
    pub fn press(&mut self, press: Press) -> bool {
        let Some(endpoint) = self.remote else {
            return false;
        };
        let (cluster, command, payload): (ClusterId, u8, &[u8]) = match press {
            Press::Off => (ClusterId::ON_OFF, 0x00, &[]),
            Press::On => (ClusterId::ON_OFF, 0x01, &[]),
            Press::Toggle => (ClusterId::ON_OFF, 0x02, &[]),
            // Step with On/Off: mode, size 32, 0.5 s.
            Press::Up => (ClusterId::LEVEL_CONTROL, 0x06, &[0x00, 32, 5, 0]),
            Press::Down => (ClusterId::LEVEL_CONTROL, 0x06, &[0x01, 32, 5, 0]),
        };
        log::info!("[zoo] remote: {}", press.name());
        self.send(Outgoing {
            endpoint,
            cluster: cluster.0,
            server_to_client: false,
            command,
            payload: Vec::from_slice(payload).unwrap_or_default(),
            to: To::Bound,
        });
        true
    }

    pub fn set_alarm(&mut self, kind: Kind, on: bool) -> bool {
        let slot = match kind {
            Kind::Smoke => &mut self.smoke,
            Kind::CoAlarm => &mut self.co,
            _ => return false,
        };
        let Some(s) = slot else {
            return false;
        };
        if s.c.alarm != on {
            s.c.alarm = on;
            log::info!(
                "[zoo] {} alarm {}",
                kind.name(),
                if on { "on" } else { "off" }
            );
        }
        true
    }

    /// Button 0: the remote's toggle, else the plug's relay. Button 1: the
    /// smoke alarm, else the lock.
    pub fn button(&mut self, index: u8) {
        match index {
            0 if self.remote.is_some() => {
                self.press(Press::Toggle);
            }
            0 => {
                let on = !self.plug.as_ref().is_some_and(|s| s.c.p.is_on());
                self.apply(Command::Plug(on));
            }
            _ if self.smoke.is_some() => {
                let on = !self.smoke.as_ref().is_some_and(|s| s.c.alarm);
                self.set_alarm(Kind::Smoke, on);
            }
            _ => {
                let locked = self
                    .lock
                    .as_ref()
                    .is_some_and(|s| s.c.lock_state() == LOCK_STATE_LOCKED);
                self.apply(Command::Lock(!locked));
            }
        }
    }

    /// LED 0: the plug's relay or an alarm; LED 1: locked or moving.
    pub fn indicators(&self) -> (bool, bool) {
        let alarm = |z: &Option<Slot<Zone>>| z.as_ref().is_some_and(|s| s.c.alarm);
        (
            self.plug.as_ref().is_some_and(|s| s.c.p.is_on())
                || alarm(&self.smoke)
                || alarm(&self.co),
            self.lock
                .as_ref()
                .is_some_and(|s| s.c.lock_state() == LOCK_STATE_LOCKED)
                || self.cover.as_ref().is_some_and(|s| s.c.is_moving()),
        )
    }

    /// Apply a console command; `false`: no device of that kind here (or
    /// a command the firmware handles: help, status, join, verbose).
    pub fn apply(&mut self, cmd: Command) -> bool {
        match cmd {
            Command::Help | Command::Status | Command::Join | Command::Verbose(_) => false,
            Command::Auto(on) => {
                self.auto = on;
                true
            }
            Command::Remote(p) => self.press(p),
            Command::Smoke(on) => self.set_alarm(Kind::Smoke, on),
            Command::CoAlarm(on) => self.set_alarm(Kind::CoAlarm, on),
            Command::Lock(on) => self.lock.as_mut().is_some_and(|s| {
                s.c.set_lock_state(if on {
                    LOCK_STATE_LOCKED
                } else {
                    LOCK_STATE_UNLOCKED
                });
                true
            }),
            Command::Temperature(c) => self.thermostat.as_mut().is_some_and(|s| {
                s.c.ambient = c;
                s.c.cluster.set_local_temperature(c);
                s.c.cluster.tick(0x01, 0);
                true
            }),
            Command::Setpoint { cool, centi } => self.thermostat.as_mut().is_some_and(|s| {
                let a = if cool {
                    ATTR_OCCUPIED_COOLING_SETPOINT
                } else {
                    ATTR_OCCUPIED_HEATING_SETPOINT
                };
                let ok =
                    s.c.cluster
                        .attributes_mut()
                        .set(a, ZclValue::I16(centi))
                        .is_ok();
                s.c.cluster.tick(0x01, 0);
                ok
            }),
            Command::Mode(m) => self.thermostat.as_mut().is_some_and(|s| {
                let ok =
                    s.c.cluster
                        .attributes_mut()
                        .set(ATTR_SYSTEM_MODE, ZclValue::Enum8(m))
                        .is_ok();
                s.c.cluster.tick(0x01, 0);
                ok
            }),
            Command::Cover { lift, tilt } => self.cover.as_mut().is_some_and(|s| {
                s.c.go_to(lift, tilt);
                true
            }),
            Command::CoverStop => self.cover.as_mut().is_some_and(|s| {
                s.c.stop();
                true
            }),
            Command::Fan(m) => self.fan.as_mut().is_some_and(|s| {
                s.c.set_fan_mode(m);
                true
            }),
            Command::Plug(on) => self.plug.as_mut().is_some_and(|s| {
                let _ =
                    s.c.p
                        .on_off_mut()
                        .handle_command(zigbee_zcl::CommandId(on as u8), &[]);
                true
            }),
            Command::Load(w) => self.plug.as_mut().is_some_and(|s| {
                s.c.load_dw = (w * 10.0) as u32;
                true
            }),
            Command::Air(gas, v) => self.air.as_mut().is_some_and(|s| {
                s.c.gases[gas as usize].set(gas.to_zcl(v));
                true
            }),
        }
    }

    /// One line per device.
    pub fn log_status(&self) {
        log::info!(
            "[zoo] {} endpoint(s), demo {}",
            self.endpoints.len(),
            if self.auto { "on" } else { "off" }
        );
        if let Some(s) = &self.cover {
            let (l, t) = s.c.targets();
            log::info!(
                "[zoo] ep{} cover lift {}% tilt {}% (to {l}% {t}%)",
                s.ep,
                s.c.lift(),
                s.c.tilt()
            );
        }
        if let Some(s) = &self.thermostat {
            let (mode, running, local, heat, cool) = thermostat_state(&s.c.cluster);
            log::info!(
                "[zoo] ep{} thermostat mode {mode} running {running} local {local} heat {heat} cool {cool} (0.01 C)",
                s.ep
            );
        }
        if let Some(s) = &self.lock {
            log::info!("[zoo] ep{} lock state {}", s.ep, s.c.lock_state());
        }
        if let Some(s) = &self.fan {
            log::info!("[zoo] ep{} fan mode {}", s.ep, s.c.fan_mode());
        }
        if let Some(s) = &self.plug {
            log::info!(
                "[zoo] ep{} plug {} load {} dW energy {} Wh",
                s.ep,
                if s.c.p.is_on() { "on" } else { "off" },
                s.c.load_dw,
                s.c.p.total_energy_delivered_wh().unwrap_or(0)
            );
        }
        for (kind, z) in [(Kind::Smoke, &self.smoke), (Kind::CoAlarm, &self.co)] {
            if let Some(s) = z {
                let e = s.c.cluster.enrollment();
                log::info!(
                    "[zoo] ep{} {} alarm {} enrolled {} zone id {:?} cie {:016x} ep {:?} zone status {:#06x}",
                    s.ep,
                    kind.name(),
                    s.c.alarm,
                    s.c.cluster.is_enrolled(),
                    e.zone_id,
                    e.cie_address,
                    e.cie_endpoint,
                    s.c.cluster.get_zone_status()
                );
            }
        }
        if let Some(s) = &self.air {
            for g in Gas::ALL {
                log::info!(
                    "[zoo] ep{} {} {:.1} {}",
                    s.ep,
                    g.name(),
                    g.from_zcl(s.c.gases[g as usize].value()),
                    g.unit()
                );
            }
        }
        if let Some(ep) = self.remote {
            log::info!("[zoo] ep{ep} remote");
        }
    }

    fn send(&mut self, out: Outgoing) {
        if self.outgoing.is_full() {
            self.outgoing.pop_front();
        }
        let _ = self.outgoing.push_back(out);
    }

    /// Enrolment (a request until the CIE answers) and alarm
    /// notifications, to the CIE; the notifications to the coordinator
    /// while no CIE is known. The current status goes out again whenever
    /// its destination or the ZoneID changes, so an alarm raised before the
    /// enrolment reaches the CIE with the assigned ZoneID.
    fn zones(&mut self, dt: u32) {
        let mut out: Vec<Outgoing, 4> = Vec::new();
        for z in [&mut self.smoke, &mut self.co].into_iter().flatten() {
            let zone = &mut z.c;
            let status = u16::from(zone.alarm);
            zone.cluster.set_zone_status(status);
            let cie = zone.cluster.get_cie_address();
            let to = if IasZoneEnrollment::is_valid_cie(cie) {
                To::Cie {
                    ieee: cie,
                    endpoint: zone.cluster.cie_endpoint().unwrap_or(CIE_ENDPOINT),
                }
            } else {
                To::Coordinator
            };
            if to != To::Coordinator && !zone.cluster.is_enrolled() {
                zone.enroll_in_ms = zone.enroll_in_ms.saturating_sub(dt);
                if zone.enroll_in_ms == 0 {
                    zone.enroll_in_ms = ENROLL_RETRY_MS;
                    let _ = out.push(Outgoing {
                        endpoint: z.ep,
                        cluster: ClusterId::IAS_ZONE.0,
                        server_to_client: true,
                        command: 0x01,
                        payload: Vec::from_slice(
                            &zone.cluster.build_zone_enroll_request(MANUFACTURER_CODE),
                        )
                        .unwrap_or_default(),
                        to,
                    });
                }
            }
            let notified = (status, to, zone.cluster.get_zone_id());
            if zone.notified != Some(notified) {
                zone.notified = Some(notified);
                let _ = out.push(Outgoing {
                    endpoint: z.ep,
                    cluster: ClusterId::IAS_ZONE.0,
                    server_to_client: true,
                    command: 0x00,
                    payload: Vec::from_slice(&zone.cluster.build_zone_status_change_notification())
                        .unwrap_or_default(),
                    to,
                });
            }
        }
        for o in out {
            self.send(o);
        }
    }

    fn snapshot(&self) -> Seen {
        let enrolled =
            |z: &Option<Slot<Zone>>| z.as_ref().is_some_and(|s| s.c.cluster.is_enrolled());
        Seen {
            cover: self
                .cover
                .as_ref()
                .map_or((0, 0, false), |s| (s.c.lift(), s.c.tilt(), s.c.is_moving())),
            thermostat: self.thermostat.as_ref().map_or((0, 0, 0, 0), |s| {
                let (mode, running, _, heat, cool) = thermostat_state(&s.c.cluster);
                (mode, running, heat, cool)
            }),
            lock: self.lock.as_ref().map_or(0, |s| s.c.lock_state()),
            fan: self.fan.as_ref().map_or(0, |s| s.c.fan_mode()),
            plug: self.plug.as_ref().is_some_and(|s| s.c.p.is_on()),
            enrolled: (enrolled(&self.smoke), enrolled(&self.co)),
        }
    }

    fn log_changes(&mut self) {
        let now = self.snapshot();
        let was = core::mem::replace(&mut self.seen, now);
        if now == was {
            return;
        }
        if now.cover != was.cover && !now.cover.2 {
            log::info!("[zoo] cover at lift {}% tilt {}%", now.cover.0, now.cover.1);
        }
        if now.thermostat != was.thermostat {
            let (mode, running, heat, cool) = now.thermostat;
            log::info!(
                "[zoo] thermostat mode {mode} running {running} heat {heat} cool {cool} (0.01 C)"
            );
        }
        if now.lock != was.lock {
            log::info!("[zoo] lock state {}", now.lock);
        }
        if now.fan != was.fan {
            log::info!("[zoo] fan mode {}", now.fan);
        }
        if now.plug != was.plug {
            log::info!("[zoo] plug {}", if now.plug { "on" } else { "off" });
        }
        if now.enrolled != was.enrolled {
            log::info!(
                "[zoo] IAS zones enrolled: smoke {} co {}",
                now.enrolled.0,
                now.enrolled.1
            );
        }
    }
}

fn thermostat() -> Thermo {
    let mut cluster = ThermostatCluster::new();
    let ambient = 1_900;
    cluster.set_local_temperature(ambient);
    let _ = cluster
        .attributes_mut()
        .set_raw(ATTR_SYSTEM_MODE, ZclValue::Enum8(SYSTEM_MODE_HEAT));
    let _ = cluster
        .attributes_mut()
        .set_raw(ATTR_OCCUPIED_HEATING_SETPOINT, ZclValue::I16(2_000));
    cluster.tick(0x01, 0);
    Thermo { cluster, ambient }
}

fn get_i16(c: &dyn Cluster, a: AttributeId) -> i16 {
    match c.attributes().get(a) {
        Some(ZclValue::I16(v)) => *v,
        _ => 0,
    }
}

fn get_enum8(c: &dyn Cluster, a: AttributeId) -> u8 {
    match c.attributes().get(a) {
        Some(ZclValue::Enum8(v)) => *v,
        _ => 0,
    }
}

/// (system mode, running mode, local, heating and cooling setpoints).
fn thermostat_state(c: &ThermostatCluster) -> (u8, u8, i16, i16, i16) {
    (
        get_enum8(c, ATTR_SYSTEM_MODE),
        get_enum8(c, ATTR_THERMOSTAT_RUNNING_MODE),
        get_i16(c, ATTR_LOCAL_TEMPERATURE),
        get_i16(c, ATTR_OCCUPIED_HEATING_SETPOINT),
        get_i16(c, ATTR_OCCUPIED_COOLING_SETPOINT),
    )
}

/// 10 s of the room: heating or cooling moves it 0.1 °C, otherwise it
/// drifts 0.05 °C back to the ambient temperature.
fn thermostat_step(t: &mut Thermo) {
    t.cluster.tick(0x01, 0);
    let (_, running, local, _, _) = thermostat_state(&t.cluster);
    let next = match running {
        SYSTEM_MODE_HEAT => local.saturating_add(10),
        SYSTEM_MODE_COOL => local.saturating_sub(10),
        _ if local < t.ambient => local.saturating_add(5).min(t.ambient),
        _ => local.saturating_sub(5).max(t.ambient),
    };
    t.cluster.set_local_temperature(next);
    t.cluster.tick(0x01, 0);
}

fn plug() -> Plug {
    let reporting = SmartPlugReporting {
        voltage_min_secs: 10,
        current_min_secs: 10,
        current_change: 50,
        power_min_secs: 5,
        power_change_watts: 10,
        energy_min_secs: 30,
        energy_max_secs: 300,
        ..SmartPlugReporting::default()
    };
    // kWh with divisor 1000: the summation counts Wh.
    let mut p = SmartPlug::new(reporting).with_metering(0, 1, 1_000);
    let _ = p.set_electrical_scaling(AcScaling {
        voltage_multiplier: 1,
        voltage_divisor: 10,
        current_multiplier: 1,
        current_divisor: 1_000,
        power_multiplier: 1,
        power_divisor: 10,
    });
    Plug {
        p,
        load_dw: 1_000,
        pending_dws: 0,
    }
}

/// One second of the plug: 230 V ± 0.3 V; its load ± 1 % when on.
fn plug_second(plug: &mut Plug, t: u64) {
    let voltage_dv = 2_297 + (t % 7) as u32;
    let power_dw = if plug.p.is_on() {
        plug.load_dw * (99 + (t % 3) as u32) / 100
    } else {
        0
    };
    let current_ma = power_dw * 1_000 / voltage_dv;
    plug.p.update_electrical(ElectricalReading {
        rms_voltage: voltage_dv as u16,
        rms_current: current_ma.min(u16::MAX as u32) as u16,
        active_power_watts: power_dw.min(i16::MAX as u32) as i16,
    });
    plug.p
        .set_instantaneous_demand_watts((power_dw / 10) as i32);
    // 1 Wh = 36 000 dW·s.
    plug.pending_dws += power_dw;
    if plug.pending_dws >= 36_000 {
        plug.p
            .add_energy_delivered_wh(u64::from(plug.pending_dws / 36_000));
        plug.pending_dws %= 36_000;
    }
}

fn zone(zone_type: u16) -> Zone {
    Zone {
        cluster: IasZoneCluster::new(zone_type),
        alarm: false,
        notified: None,
        enroll_in_ms: 0,
    }
}

/// The readings at `t` s: a triangle wave of [`AIR_PERIOD_S`] between
/// clean and stuffy air.
fn air_wave(air: &mut Air, t: u64) {
    let p = (t % AIR_PERIOD_S) as f32 / AIR_PERIOD_S as f32;
    let w = 1.0 - (2.0 * p - 1.0).abs();
    let ranges = [
        (Gas::Co2, 450.0, 1_350.0),
        (Gas::Pm25, 4.0, 55.0),
        (Gas::Pm10, 8.0, 80.0),
        (Gas::Tvoc, 50.0, 600.0),
        (Gas::Formaldehyde, 10.0, 70.0),
    ];
    for (g, lo, hi) in ranges {
        air.gases[g as usize].set(g.to_zcl(lo + (hi - lo) * w));
    }
}

fn report(
    attribute_id: AttributeId,
    data_type: ZclDataType,
    min: u16,
    max: u16,
    change: Option<ZclValue>,
) -> ReportingConfig {
    ReportingConfig {
        direction: ReportDirection::Send,
        attribute_id,
        data_type,
        min_interval: min,
        max_interval: max,
        reportable_change: change,
    }
}

/// The reports a kind configures by default: `(cluster, config)`.
fn default_reports(kind: Kind) -> Vec<(ClusterId, ReportingConfig), 8> {
    let mut v = Vec::new();
    let mut add = |c: ClusterId, r: ReportingConfig| {
        let _ = v.push((c, r));
    };
    match kind {
        Kind::Cover => {
            for a in [
                ATTR_CURRENT_POSITION_LIFT_PERCENTAGE,
                ATTR_CURRENT_POSITION_TILT_PERCENTAGE,
            ] {
                add(
                    ClusterId::WINDOW_COVERING,
                    report(a, ZclDataType::U8, 1, 600, Some(ZclValue::U8(1))),
                );
            }
        }
        Kind::Thermostat => {
            add(
                ClusterId::THERMOSTAT,
                report(
                    ATTR_LOCAL_TEMPERATURE,
                    ZclDataType::I16,
                    10,
                    600,
                    Some(ZclValue::I16(10)),
                ),
            );
            for a in [
                ATTR_OCCUPIED_HEATING_SETPOINT,
                ATTR_OCCUPIED_COOLING_SETPOINT,
            ] {
                add(
                    ClusterId::THERMOSTAT,
                    report(a, ZclDataType::I16, 1, 3_600, Some(ZclValue::I16(1))),
                );
            }
            for a in [ATTR_SYSTEM_MODE, ATTR_THERMOSTAT_RUNNING_MODE] {
                add(
                    ClusterId::THERMOSTAT,
                    report(a, ZclDataType::Enum8, 1, 3_600, None),
                );
            }
        }
        Kind::Lock => add(
            ClusterId::DOOR_LOCK,
            report(ATTR_LOCK_STATE, ZclDataType::Enum8, 1, 3_600, None),
        ),
        Kind::Fan => add(
            ClusterId::FAN_CONTROL,
            report(ATTR_FAN_MODE, ZclDataType::Enum8, 1, 3_600, None),
        ),
        Kind::Smoke | Kind::CoAlarm => add(
            ClusterId::IAS_ZONE,
            report(ATTR_ZONE_STATUS, ZclDataType::Bitmap16, 1, 3_600, None),
        ),
        Kind::AirQuality => {
            for (c, g) in Kind::AirQuality.servers().iter().zip(Gas::ALL) {
                let change = g.to_zcl(match g {
                    Gas::Co2 => 25.0,
                    Gas::Pm25 | Gas::Pm10 => 1.0,
                    Gas::Tvoc | Gas::Formaldehyde => 10.0,
                });
                add(
                    *c,
                    report(
                        concentration::ATTR_MEASURED_VALUE,
                        ZclDataType::Float32,
                        10,
                        600,
                        Some(ZclValue::Float32(change)),
                    ),
                );
            }
        }
        // The plug's are SmartPlug's.
        Kind::Plug | Kind::Remote => {}
    }
    v
}

fn push<'a>(
    clusters: &mut ApplicationClusters<'a>,
    endpoint: u8,
    cluster: &'a mut dyn Cluster,
) -> Result<(), ProfileError> {
    clusters
        .push(ClusterRef { endpoint, cluster })
        .map_err(|_| ProfileError::TooManyClusters)
}

impl ApplicationProfile for Zoo {
    fn endpoint(&self) -> u8 {
        self.endpoints[0].0
    }

    fn profile_id(&self) -> u16 {
        PROFILE_HA
    }

    fn device_id(&self) -> DeviceId {
        self.endpoints[0].1.device_id()
    }

    fn configure_endpoint(&self, endpoint: EndpointBuilder) -> EndpointBuilder {
        self.configure(self.endpoint(), endpoint)
    }

    fn collect_clusters<'a>(
        &'a mut self,
        clusters: &mut ApplicationClusters<'a>,
    ) -> Result<(), ProfileError> {
        let Self {
            cover,
            thermostat,
            lock,
            fan,
            plug,
            smoke,
            co,
            air,
            ..
        } = self;
        if let Some(s) = cover {
            push(clusters, s.ep, &mut s.c)?;
        }
        if let Some(s) = thermostat {
            push(clusters, s.ep, &mut s.c.cluster)?;
        }
        if let Some(s) = lock {
            push(clusters, s.ep, &mut s.c)?;
        }
        if let Some(s) = fan {
            push(clusters, s.ep, &mut s.c)?;
        }
        if let Some(s) = plug {
            s.c.p.collect_clusters(s.ep, clusters)?;
        }
        for s in [smoke, co].into_iter().flatten() {
            push(clusters, s.ep, &mut s.c.cluster)?;
        }
        if let Some(s) = air {
            for g in s.c.gases.iter_mut() {
                push(clusters, s.ep, g)?;
            }
        }
        Ok(())
    }

    /// The first endpoint's (the runtime tracks one endpoint's interview).
    fn expected_report_cluster_ids(&self, out: &mut ExpectedReportClusters) {
        let kind = self.endpoints[0].1;
        if let (Kind::Plug, Some(s)) = (kind, &self.plug) {
            s.c.p.expected_report_cluster_ids(out);
            return;
        }
        for (c, _) in default_reports(kind) {
            if !out.contains(&c.0) {
                let _ = out.push(c.0);
            }
        }
    }

    fn configure_default_reporting<M: MacDriver, R: DeviceRole>(
        &self,
        device: &mut ZigbeeDevice<M, R>,
    ) -> Result<(), ProfileError> {
        for &(ep, kind) in &self.endpoints {
            if let (Kind::Plug, Some(s)) = (kind, &self.plug) {
                s.c.p.configure_default_reporting(ep, device)?;
                continue;
            }
            for (c, r) in default_reports(kind) {
                device
                    .reporting_mut()
                    .configure_for_cluster(ep, c.0, r)
                    .map_err(ProfileError::Reporting)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
