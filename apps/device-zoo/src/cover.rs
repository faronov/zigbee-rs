//! A window covering with a simulated motor: Up/Open, Down/Close, Stop and
//! Go To Lift/Tilt Percentage set a target the position then travels to
//! (lift 10 %/s, tilt 20 %/s), so a controller sees it move and stop.

use zigbee_zcl::clusters::window_covering::{
    ATTR_CURRENT_POSITION_LIFT_PERCENTAGE, ATTR_CURRENT_POSITION_TILT_PERCENTAGE, CMD_DOWN_CLOSE,
    CMD_GO_TO_LIFT_PERCENTAGE, CMD_GO_TO_TILT_PERCENTAGE, CMD_STOP, CMD_UP_OPEN,
    COVERING_TILT_BLIND_LIFT_AND_TILT, WindowCoveringCluster,
};
use zigbee_zcl::clusters::{AttributeStoreAccess, AttributeStoreMutAccess, Cluster};
use zigbee_zcl::data_types::ZclValue;
use zigbee_zcl::{ClusterId, CommandId, ZclStatus};

/// Motor step period.
pub const STEP_MS: u32 = 100;

/// Window Covering (lift and tilt blind, 0 % open … 100 % closed).
pub struct MotorCover {
    inner: WindowCoveringCluster,
    lift_target: u8,
    tilt_target: u8,
    elapsed_ms: u32,
}

impl Default for MotorCover {
    fn default() -> Self {
        Self::new()
    }
}

impl MotorCover {
    pub fn new() -> Self {
        Self {
            inner: WindowCoveringCluster::new(COVERING_TILT_BLIND_LIFT_AND_TILT),
            lift_target: 0,
            tilt_target: 0,
            elapsed_ms: 0,
        }
    }

    pub fn lift(&self) -> u8 {
        self.inner.lift_percentage()
    }

    pub fn tilt(&self) -> u8 {
        self.inner.tilt_percentage()
    }

    pub fn targets(&self) -> (u8, u8) {
        (self.lift_target, self.tilt_target)
    }

    pub fn is_moving(&self) -> bool {
        self.lift() != self.lift_target || self.tilt() != self.tilt_target
    }

    /// Local control (a wall switch): go to `lift`/`tilt` percent closed.
    pub fn go_to(&mut self, lift: Option<u8>, tilt: Option<u8>) {
        if let Some(l) = lift {
            self.lift_target = l.min(100);
        }
        if let Some(t) = tilt {
            self.tilt_target = t.min(100);
        }
    }

    pub fn stop(&mut self) {
        self.lift_target = self.lift();
        self.tilt_target = self.tilt();
    }

    /// Advance the motor by `ms`; whether the position changed.
    pub fn advance(&mut self, ms: u32) -> bool {
        self.elapsed_ms += ms;
        let mut moved = false;
        while self.elapsed_ms >= STEP_MS {
            self.elapsed_ms -= STEP_MS;
            let (lift, tilt) = (self.lift(), self.tilt());
            let lift = step(lift, self.lift_target, 1);
            let tilt = step(tilt, self.tilt_target, 2);
            if (lift, tilt) != (self.lift(), self.tilt()) {
                moved = true;
                self.set(lift, tilt);
            }
        }
        if !self.is_moving() {
            self.elapsed_ms = 0;
        }
        moved
    }

    fn set(&mut self, lift: u8, tilt: u8) {
        let store = self.inner.attributes_mut();
        let _ = store.set_raw(ATTR_CURRENT_POSITION_LIFT_PERCENTAGE, ZclValue::U8(lift));
        let _ = store.set_raw(ATTR_CURRENT_POSITION_TILT_PERCENTAGE, ZclValue::U8(tilt));
    }
}

fn step(from: u8, to: u8, by: u8) -> u8 {
    if from < to {
        from.saturating_add(by).min(to)
    } else {
        from.saturating_sub(by).max(to)
    }
}

impl Cluster for MotorCover {
    fn cluster_id(&self) -> ClusterId {
        ClusterId::WINDOW_COVERING
    }

    fn handle_command(
        &mut self,
        cmd_id: CommandId,
        payload: &[u8],
    ) -> Result<heapless::Vec<u8, 64>, ZclStatus> {
        let percent = || match payload.first() {
            None => Err(ZclStatus::MalformedCommand),
            Some(&p) if p > 100 => Err(ZclStatus::InvalidValue),
            Some(&p) => Ok(p),
        };
        match cmd_id {
            CMD_UP_OPEN => self.go_to(Some(0), Some(0)),
            CMD_DOWN_CLOSE => self.go_to(Some(100), Some(100)),
            CMD_STOP => self.stop(),
            CMD_GO_TO_LIFT_PERCENTAGE => self.go_to(Some(percent()?), None),
            CMD_GO_TO_TILT_PERCENTAGE => self.go_to(None, Some(percent()?)),
            _ => return self.inner.handle_command(cmd_id, payload),
        }
        Ok(heapless::Vec::new())
    }

    fn received_commands(&self) -> heapless::Vec<u8, 32> {
        self.inner.received_commands()
    }

    fn attributes(&self) -> &dyn AttributeStoreAccess {
        self.inner.attributes()
    }

    fn attributes_mut(&mut self) -> &mut dyn AttributeStoreMutAccess {
        self.inner.attributes_mut()
    }

    /// The motor stops where the factory default (fully open) puts it.
    fn reset_to_factory_defaults(&mut self) {
        self.inner.reset_to_factory_defaults();
        self.lift_target = 0;
        self.tilt_target = 0;
        self.elapsed_ms = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_travels_to_the_target_and_stops_on_request() {
        let mut c = MotorCover::new();
        c.handle_command(CMD_GO_TO_LIFT_PERCENTAGE, &[50]).unwrap();
        assert_eq!(c.lift(), 0, "a command sets the target only");
        assert!(c.advance(1_000));
        assert_eq!(c.lift(), 10);
        c.advance(4_000);
        assert_eq!((c.lift(), c.is_moving()), (50, false));
        assert!(!c.advance(1_000));

        c.handle_command(CMD_DOWN_CLOSE, &[]).unwrap();
        c.advance(2_000);
        assert_eq!((c.lift(), c.tilt()), (70, 40));
        c.handle_command(CMD_STOP, &[]).unwrap();
        c.advance(2_000);
        assert_eq!((c.lift(), c.tilt(), c.is_moving()), (70, 40, false));

        c.handle_command(CMD_UP_OPEN, &[]).unwrap();
        c.advance(10_000);
        assert_eq!((c.lift(), c.tilt()), (0, 0));
    }

    #[test]
    fn bad_percentages_are_refused() {
        let mut c = MotorCover::new();
        assert_eq!(
            c.handle_command(CMD_GO_TO_TILT_PERCENTAGE, &[101]),
            Err(ZclStatus::InvalidValue)
        );
        assert_eq!(
            c.handle_command(CMD_GO_TO_LIFT_PERCENTAGE, &[]),
            Err(ZclStatus::MalformedCommand)
        );
        assert_eq!(c.targets(), (0, 0));
    }
}
