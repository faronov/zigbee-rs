use super::*;
use zigbee_mac::mock::MockMac;
use zigbee_zcl::CommandId;
use zigbee_zcl::clusters::ias_zone::{ATTR_IAS_CIE_ADDRESS, CMD_ZONE_ENROLL_RESPONSE};
use zigbee_zcl::clusters::thermostat::{
    ATTR_THERMOSTAT_RUNNING_STATE, RUNNING_STATE_COOL, RUNNING_STATE_HEAT,
};

fn device(zoo: &Zoo) -> ZigbeeDevice<MockMac> {
    let mut b = ZigbeeDevice::builder(MockMac::new([1, 2, 3, 4, 5, 6, 7, 8]));
    for (ep, kind) in zoo.endpoints() {
        b = b.endpoint(ep, PROFILE_HA, kind.device_id(), |e| zoo.configure(ep, e));
    }
    b.build()
}

fn clusters(zoo: &mut Zoo) -> std::vec::Vec<(u8, u16)> {
    let mut c = ApplicationClusters::new();
    zoo.collect_clusters(&mut c).unwrap();
    c.iter()
        .map(|r| (r.endpoint, r.cluster.cluster_id().0))
        .collect()
}

fn run(zoo: &mut Zoo, from_s: u64, to_s: u64) {
    for ms in (from_s * 1_000..=to_s * 1_000).step_by(100) {
        zoo.tick(ms);
    }
}

fn drain(zoo: &mut Zoo) -> std::vec::Vec<Outgoing> {
    core::iter::from_fn(|| zoo.pop_outgoing()).collect()
}

extern crate std;

#[test]
fn each_kind_has_its_endpoint_descriptor_and_clusters() {
    let mut zoo = Zoo::new(&ACTUATORS).unwrap();
    let d = device(&zoo);
    let desc = d.bdb().zdo().find_endpoint(5).unwrap();
    assert_eq!(desc.device_id, 0x0051);
    assert_eq!(
        desc.input_clusters.as_slice(),
        &[0x0000, 0x0003, 0x0006, 0x0B04, 0x0702]
    );
    assert_eq!(
        clusters(&mut zoo),
        [
            (1, 0x0102),
            (2, 0x0201),
            (3, 0x0101),
            (4, 0x0202),
            (5, 0x0006),
            (5, 0x0B04),
            (5, 0x0702)
        ]
    );

    let mut zoo = Zoo::new(&SENSORS).unwrap();
    let d = device(&zoo);
    let remote = d.bdb().zdo().find_endpoint(4).unwrap();
    assert_eq!(remote.input_clusters.as_slice(), &[0x0000, 0x0003]);
    assert_eq!(remote.output_clusters.as_slice(), &[0x0006, 0x0008]);
    assert_eq!(
        clusters(&mut zoo),
        [
            (1, 0x0500),
            (2, 0x0500),
            (3, 0x040D),
            (3, 0x042A),
            (3, 0x042D),
            (3, 0x042E),
            (3, 0x042B)
        ]
    );
    let mut ids = ExpectedReportClusters::new();
    zoo.expected_report_cluster_ids(&mut ids);
    assert_eq!(ids.as_slice(), &[0x0500]);
}

#[test]
fn compositions_beyond_a_routers_capacity_are_refused() {
    assert_eq!(Zoo::new(&Kind::ALL).err(), Some(ZooError::TooManyEndpoints));
    assert_eq!(
        Zoo::new(&[Kind::Lock, Kind::Fan, Kind::Lock]).err(),
        Some(ZooError::Duplicate(Kind::Lock))
    );
    // Every kind but the remote: 8 endpoints, 14 clusters.
    assert!(Zoo::new(&Kind::ALL[..8]).is_ok());
    assert_eq!(Zoo::new(&[]).err(), Some(ZooError::Empty));
}

#[test]
fn default_reporting_is_accepted_for_every_kind() {
    for kinds in [&ACTUATORS[..], &SENSORS[..]] {
        let zoo = Zoo::new(kinds).unwrap();
        let mut d = device(&zoo);
        zoo.configure_default_reporting(&mut d).unwrap();
    }
}

#[test]
fn the_thermostat_heats_to_its_setpoint_then_drifts() {
    let mut zoo = Zoo::new(&[Kind::Thermostat]).unwrap();
    let t = |zoo: &Zoo| thermostat_state(&zoo.thermostat.as_ref().unwrap().c.cluster);
    // ThermostatRunningState: what a coordinator shows as heating/cooling.
    let rs = |zoo: &Zoo| {
        zoo.thermostat
            .as_ref()
            .unwrap()
            .c
            .cluster
            .attributes()
            .get(ATTR_THERMOSTAT_RUNNING_STATE)
            .cloned()
    };
    assert_eq!(
        t(&zoo),
        (SYSTEM_MODE_HEAT, SYSTEM_MODE_HEAT, 1_900, 2_000, 2_600)
    );
    assert_eq!(rs(&zoo), Some(ZclValue::Bitmap16(RUNNING_STATE_HEAT)));
    run(&mut zoo, 0, 100);
    assert_eq!(t(&zoo).2, 2_000);
    assert_eq!(t(&zoo).1, 0, "off at the setpoint");
    assert_eq!(rs(&zoo), Some(ZclValue::Bitmap16(0)));
    assert!(zoo.apply(Command::Mode(0)));
    run(&mut zoo, 100, 120);
    assert_eq!(t(&zoo).2, 1_990, "drifts back to the room's");
    assert!(zoo.apply(Command::Mode(SYSTEM_MODE_COOL)));
    assert!(zoo.apply(Command::Temperature(2_700)));
    assert_eq!(t(&zoo).1, SYSTEM_MODE_COOL);
    assert_eq!(rs(&zoo), Some(ZclValue::Bitmap16(RUNNING_STATE_COOL)));
    run(&mut zoo, 120, 150);
    assert_eq!(t(&zoo).2, 2_670);
}

#[test]
fn the_plug_draws_its_load_and_counts_energy() {
    let mut zoo = Zoo::new(&[Kind::Plug]).unwrap();
    zoo.set_auto(false);
    run(&mut zoo, 0, 2);
    let e = |zoo: &Zoo| {
        let p = &zoo.plug.as_ref().unwrap().c.p;
        let a = |id| p.electrical().attributes().get(AttributeId(id)).cloned();
        (
            a(0x0505),
            a(0x0508),
            a(0x050B),
            p.total_energy_delivered_wh(),
        )
    };
    assert_eq!(e(&zoo).2, Some(ZclValue::I16(0)));
    assert!(zoo.apply(Command::Plug(true)));
    run(&mut zoo, 2, 75);
    let (v, i, p, wh) = e(&zoo);
    let (Some(ZclValue::U16(v)), Some(ZclValue::U16(i)), Some(ZclValue::I16(p))) = (v, i, p) else {
        panic!("readings");
    };
    // 100 W ± 1 % at 230 V: dV, mA and dW (the AC divisors 10, 1000, 10).
    assert!((2_297..=2_303).contains(&v), "{v}");
    assert!((990..=1_010).contains(&p), "{p}");
    assert!((428..=440).contains(&i), "{i}");
    // 73 s at 100 W: 2 Wh.
    assert_eq!(wh, Some(2));
    assert!(zoo.indicators().0);
}

#[test]
fn zones_enrol_with_their_cie_and_notify_alarms() {
    let mut zoo = Zoo::new(&[Kind::Smoke, Kind::CoAlarm]).unwrap();
    zoo.set_auto(false);
    zoo.set_alarm(Kind::Smoke, true);
    run(&mut zoo, 0, 1);
    let out = drain(&mut zoo);
    assert_eq!(
        out.iter()
            .map(|o| (o.command, o.to))
            .collect::<std::vec::Vec<_>>(),
        [(0x00, To::Coordinator), (0x00, To::Coordinator)],
        "before a CIE is known: no enrolment, each zone's status to the coordinator"
    );

    let cie = 0x0011_2233_4455_6677;
    zoo.smoke
        .as_mut()
        .unwrap()
        .c
        .cluster
        .attributes_mut()
        .set(ATTR_IAS_CIE_ADDRESS, ZclValue::IeeeAddr(cie))
        .unwrap();
    run(&mut zoo, 1, 2);
    let out = drain(&mut zoo);
    assert_eq!(out.len(), 2);
    assert_eq!(
        (out[0].endpoint, out[0].cluster, out[0].command),
        (1, 0x0500, 0x01)
    );
    assert!(out[0].server_to_client);
    assert_eq!(out[0].payload.as_slice(), &[0x28, 0x00, 0x00, 0x00]);
    assert_eq!(out[1].command, 0x00);
    assert_eq!(&out[1].payload[..2], &[0x01, 0x00], "alarm 1");
    assert!(
        out.iter().all(|o| o.to
            == To::Cie {
                ieee: cie,
                endpoint: CIE_ENDPOINT
            }),
        "the CIE, told the alarm again, whatever the bindings"
    );

    run(&mut zoo, 2, 13);
    assert_eq!(drain(&mut zoo).len(), 1, "the request again after 10 s");
    zoo.smoke
        .as_mut()
        .unwrap()
        .c
        .cluster
        .handle_command_from(Some(cie), CMD_ZONE_ENROLL_RESPONSE, &[0x00, 0x05])
        .unwrap();
    zoo.set_alarm(Kind::Smoke, false);
    run(&mut zoo, 13, 30);
    let out = drain(&mut zoo);
    assert_eq!(out.len(), 1, "{out:?}");
    assert_eq!(
        out[0].payload.as_slice(),
        &[0x00, 0x00, 0x00, 0x05, 0x00, 0x00]
    );
}

/// An alarm raised before the enrolment reaches the CIE again with the
/// ZoneID the enrolment assigned, at the endpoint the CIE uses.
#[test]
fn an_active_alarm_is_renotified_with_the_assigned_zone_id() {
    let mut zoo = Zoo::new(&[Kind::Smoke]).unwrap();
    zoo.set_auto(false);
    zoo.set_alarm(Kind::Smoke, true);
    let cie = 0x0011_2233_4455_6677;
    {
        let mut zones = zoo.ias_zones_mut();
        let (ep, zone) = &mut zones[0];
        assert_eq!(*ep, 1);
        zone.set_cie_address(cie);
        zone.set_cie_endpoint(3);
    }
    run(&mut zoo, 0, 1);
    let to = To::Cie {
        ieee: cie,
        endpoint: 3,
    };
    let out = drain(&mut zoo);
    assert_eq!(
        out.iter()
            .map(|o| (o.command, o.to, o.payload.get(3).copied()))
            .collect::<std::vec::Vec<_>>(),
        [(0x01, to, Some(0x00)), (0x00, to, Some(0xFF))],
        "enroll request and the alarm, not enrolled yet"
    );
    zoo.ias_zones_mut()[0]
        .1
        .handle_command_from(Some(cie), CMD_ZONE_ENROLL_RESPONSE, &[0x00, 0x09])
        .unwrap();
    run(&mut zoo, 1, 2);
    let out = drain(&mut zoo);
    assert_eq!(out.len(), 1, "{out:?}");
    assert_eq!((out[0].command, out[0].to), (0x00, to));
    assert_eq!(
        out[0].payload.as_slice(),
        &[0x01, 0x00, 0x00, 0x09, 0x00, 0x00],
        "the same alarm, now with ZoneID 9"
    );
    run(&mut zoo, 2, 30);
    assert!(drain(&mut zoo).is_empty(), "enrolled: no more requests");
}

/// After a restart with the enrolment restored from flash the zone sends
/// no Enroll Request: only its current status, to its CIE, with its ZoneID.
#[test]
fn a_restored_enrolment_needs_no_new_enrolment() {
    use zigbee_zcl::clusters::ias_zone::IasZoneEnrollment;

    let cie = 0x0011_2233_4455_6677;
    let mut zoo = Zoo::new(&[Kind::Smoke, Kind::CoAlarm]).unwrap();
    zoo.set_auto(false);
    for (ep, zone) in zoo.ias_zones_mut() {
        zone.restore_enrollment(IasZoneEnrollment {
            cie_address: cie,
            cie_endpoint: Some(1),
            zone_id: Some(ep + 20),
        });
    }
    run(&mut zoo, 0, 30);
    let out = drain(&mut zoo);
    assert_eq!(
        out.iter()
            .map(|o| (o.endpoint, o.command, o.payload[3]))
            .collect::<std::vec::Vec<_>>(),
        [(1, 0x00, 21), (2, 0x00, 22)]
    );
    assert!(out.iter().all(|o| o.to
        == To::Cie {
            ieee: cie,
            endpoint: 1
        }));
}

#[test]
fn the_demo_presses_the_remote_and_raises_the_alarms() {
    let mut zoo = Zoo::new(&SENSORS).unwrap();
    // As the firmware does: what the zoo sends is taken every few seconds.
    let mut out = std::vec::Vec::new();
    for t in (0..300).step_by(5) {
        run(&mut zoo, t, t + 5);
        out.extend(drain(&mut zoo));
    }
    let presses: std::vec::Vec<_> = out
        .iter()
        .filter(|o| o.endpoint == 4)
        .map(|o| (o.cluster, o.command, o.payload.first().copied()))
        .collect();
    assert_eq!(
        presses,
        [
            (0x0006, 0x02, None),
            (0x0006, 0x01, None),
            (0x0006, 0x00, None),
            (0x0008, 0x06, Some(0x00)),
            (0x0008, 0x06, Some(0x01)),
        ]
    );
    let air = &zoo.air.as_ref().unwrap().c;
    let co2 = Gas::Co2.from_zcl(air.gases[Gas::Co2 as usize].value());
    assert!((450.0..=1_350.0).contains(&co2) && co2 > 600.0, "{co2}");

    zoo.set_auto(false);
    zoo.button(1);
    assert!(zoo.smoke.as_ref().unwrap().c.alarm);
    zoo.button(0);
    assert_eq!(drain(&mut zoo)[0].command, 0x02);
}

#[test]
fn network_commands_move_the_cover_and_the_lock() {
    let mut zoo = Zoo::new(&ACTUATORS).unwrap();
    zoo.cover
        .as_mut()
        .unwrap()
        .c
        .handle_command(CommandId(0x05), &[30])
        .unwrap();
    run(&mut zoo, 0, 4);
    assert_eq!(zoo.cover.as_ref().unwrap().c.lift(), 30);
    zoo.lock
        .as_mut()
        .unwrap()
        .c
        .handle_command(CommandId(0x01), &[])
        .unwrap();
    assert_eq!(
        zoo.lock.as_ref().unwrap().c.lock_state(),
        LOCK_STATE_UNLOCKED
    );
    zoo.button(1);
    assert_eq!(zoo.lock.as_ref().unwrap().c.lock_state(), LOCK_STATE_LOCKED);
    assert!(zoo.apply(Command::Fan(3)));
    assert_eq!(zoo.fan.as_ref().unwrap().c.fan_mode(), 3);
    assert!(!zoo.apply(Command::Smoke(true)), "no smoke alarm here");
}

#[test]
fn console_concentrations_stay_within_the_advertised_range() {
    let mut zoo = Zoo::new(&[Kind::AirQuality]).unwrap();
    zoo.set_auto(false);
    let mut set = |gas: Gas, v: f32| {
        assert!(zoo.apply(Command::Air(gas, v)));
        Gas::from_zcl(gas, zoo.air.as_ref().unwrap().c.gases[gas as usize].value())
    };
    assert!(
        (set(Gas::Co2, 50_000.0) - 10_000.0).abs() < 1.0,
        "CO2 max 10 000 ppm"
    );
    assert_eq!(set(Gas::Pm25, 5_000.0), 1_000.0);
    assert_eq!(set(Gas::Pm10, 100_000.0), 1_000.0);
    assert!(
        (set(Gas::Formaldehyde, 50_000.0) - 10_000.0).abs() < 1.0,
        "HCHO max 10 000 ppb"
    );
    assert!(
        (set(Gas::Co2, 800.0) - 800.0).abs() < 0.1,
        "in range: as given"
    );
}
