//! Temporary aircraft changes, independent of controller progress.
use crate::{InitialisationError, configuration::read_native, flight_path::STICK_EVENTS};
use testpilot_core::{AdapterError, Simulator};

/// A32NX startup signal gating flight-control and FADEC updates in aircraft revision
/// ce46d9dbc7a90bd9afddc75d61c64316a6f78d0d (FlyByWireInterface.cpp and ReadySignal.ts).
pub const AIRCRAFT_READY: &str = "L:A32NX_IS_READY";

/// A32NX revision ce46d9dbc7a90bd9afddc75d61c64316a6f78d0d reads this in
/// MsfsHandler.cpp; EngineControlA32NX.cpp skips engine fuel burn when it is 2.
pub const DEVELOPER_STATE: &str = "L:A32NX_DEVELOPER_STATE";

/// Remember each channel before the first potentially partial SDK write.
#[derive(Default, Debug)]
pub struct Overrides {
    /// Aircraft systems must be re-enabled.
    inhibited: bool,
    /// Original fuel-burn setting.
    developer: Option<f64>,
    /// Axes to neutralise after automatic stabilisation.
    sticks: [bool; 2],
}

impl Overrides {
    /// Inhibit system updates while repositioning.
    pub fn inhibit(&mut self, sim: &mut dyn Simulator) -> Result<(), InitialisationError> {
        self.inhibited = true;
        sim.write(AIRCRAFT_READY, 0.0, None)
            .map_err(InitialisationError::Submit)
    }

    /// Observe fuel burn before any write. Own each change only once its write
    /// is about to be attempted, including when the SDK reports partial failure.
    pub fn inhibit_for_loading(
        &mut self,
        sim: &mut dyn Simulator,
    ) -> Result<(), InitialisationError> {
        let previous = read_native(sim, DEVELOPER_STATE)?;
        self.inhibit(sim)?;
        self.developer = Some(previous);
        sim.write(DEVELOPER_STATE, 2.0, None)
            .map_err(InitialisationError::Submit)
    }

    /// Both channels require cleanup even when the first command fails.
    pub fn command_sticks(
        &mut self,
        sim: &mut dyn Simulator,
        axes: [f64; 2],
    ) -> Result<(), InitialisationError> {
        self.sticks = [true; 2];
        for (event, value) in STICK_EVENTS.into_iter().zip(axes) {
            sim.write(event, value, None)
                .map_err(InitialisationError::Submit)?;
        }
        Ok(())
    }

    /// Release inhibition only after a successful write.
    pub fn resume(&mut self, sim: &mut dyn Simulator) -> Result<(), AdapterError> {
        if self.inhibited {
            sim.write(AIRCRAFT_READY, 1.0, None)?;
            self.inhibited = false;
        }
        Ok(())
    }

    /// Attempt all releases. Clear successful work immediately for safe retries.
    pub fn release(&mut self, sim: &mut dyn Simulator) -> Result<(), AdapterError> {
        let mut first = self.resume(sim).err();
        let mut report = |error| {
            if first.is_none() {
                first = Some(error);
            } else {
                println!("TESTPILOT ERROR: {error}");
            }
        };
        if let Some(value) = self.developer {
            match sim.write(DEVELOPER_STATE, value, None) {
                Ok(()) => self.developer = None,
                Err(error) => report(error),
            }
        }
        for (owned, event) in self.sticks.iter_mut().zip(STICK_EVENTS) {
            if *owned {
                match sim.write(event, 0.0, None) {
                    Ok(()) => *owned = false,
                    Err(error) => report(error),
                }
            }
        }
        first.map_or(Ok(()), Err)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{Failure, FakeSimulator, last_write};

    #[test]
    fn release_retries_only_failed_channels_and_stops_when_everything_is_restored() {
        let mut sim = FakeSimulator::new(std::time::Duration::ZERO);
        sim.set_reads(DEVELOPER_STATE, [1.0]);
        let mut controls = Overrides::default();
        controls.inhibit_for_loading(&mut sim).unwrap();
        controls.command_sticks(&mut sim, [150., -300.]).unwrap();
        sim.clear_operations();
        sim.failures.extend(
            [AIRCRAFT_READY, DEVELOPER_STATE, STICK_EVENTS[1]]
                .map(|name| Failure::Write(name.to_owned())),
        );
        assert!(controls.release(&mut sim).is_err());
        assert_eq!(sim.operations.len(), 4);
        assert_eq!(last_write(&sim, AIRCRAFT_READY), 1.0);
        assert_eq!(last_write(&sim, DEVELOPER_STATE), 1.0);
        for event in STICK_EVENTS {
            assert_eq!(last_write(&sim, event), 0.0);
        }

        sim.clear_operations();
        sim.failures.clear();
        controls.release(&mut sim).unwrap();
        assert_eq!(sim.operations.len(), 3);
        assert!(!sim.writes_to(STICK_EVENTS[0]));
        for event in [AIRCRAFT_READY, DEVELOPER_STATE, STICK_EVENTS[1]] {
            assert!(sim.writes_to(event));
        }
        sim.clear_operations();
        controls.release(&mut sim).unwrap();
        assert!(sim.operations.is_empty());
    }
}
