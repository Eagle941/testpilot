use std::path::PathBuf;
use std::time::Duration;

use crate::aircraft::SelectedAircraft;
use crate::arming::Arming;
use crate::run::{Progress, Run};
use testpilot_core::{AdapterError, Simulator};

/// One gauge lifetime. No active run means idle.
pub struct Runtime<S> {
    /// Reloaded on every rising edge.
    config_path: PathBuf,
    /// Defaults to the scenario directory on the host.
    output: Option<PathBuf>,
    /// Simulator I/O and clock.
    simulator: S,
    /// Reads the arming variable only while idle.
    arming: Arming,
    /// An initialising or running scenario.
    run: Option<Run>,
    /// Temporary controls awaiting successful release after a failure.
    pending_release: Option<SelectedAircraft>,
}

impl<S: Simulator> Runtime<S> {
    /// Initialise in calm, disarmed state. Loading the gauge cannot start replay.
    pub fn new(path: impl Into<PathBuf>, mut simulator: S) -> Result<Self, AdapterError> {
        simulator.write_wind([0.0; 3])?;
        let mut arming = Arming::default();
        arming.reset(&mut simulator)?;
        Ok(Self {
            config_path: path.into(),
            output: None,
            simulator,
            arming,
            run: None,
            pending_release: None,
        })
    }

    /// Select the package-specific writable mount.
    pub fn with_output(mut self, path: impl Into<PathBuf>) -> Self {
        self.output = Some(path.into());
        self
    }

    /// Process a callback, cleaning up before reporting any failure to the gauge.
    pub fn pre_update(&mut self) -> anyhow::Result<()> {
        let now = self.simulator.simulation_time();
        // A retry is the only work for this frame. In particular, a failed
        // retry must not trigger a second stop and duplicate the failed writes.
        if self.pending_release.is_some() {
            self.finish_cleanup()?;
            now?;
            return Ok(());
        }
        match now.map_err(Into::into).and_then(|time| self.advance(time)) {
            Ok(Progress::Continue) => Ok(()),
            Ok(Progress::Complete) => self.stop(),
            Err(error) => {
                if let Err(cleanup) = self.stop() {
                    println!("TESTPILOT ERROR: cleanup failed: {cleanup:#}");
                }
                Err(error)
            }
        }
    }

    /// Dispatch exactly the phase active at the start of this frame.
    fn advance(&mut self, now: Duration) -> anyhow::Result<Progress> {
        if let Some(run) = &mut self.run {
            return run.advance(&mut self.simulator, now);
        }
        if self.arming.triggered(&mut self.simulator)? {
            self.run = Some(Run::open(
                &self.config_path,
                self.output.as_deref(),
                &mut self.simulator,
                now,
            )?);
        }
        Ok(Progress::Continue)
    }

    /// Stop all injection and attempt every cleanup operation before returning.
    pub fn stop(&mut self) -> anyhow::Result<()> {
        let wind = self.simulator.write_wind([0.0; 3]);
        let cleanup = self.finish_cleanup();
        let reset = self.arming.reset(&mut self.simulator);
        wind?;
        cleanup?;
        Ok(reset?)
    }

    /// Finish the run once and retain any setup whose release needs retrying.
    pub(super) fn finish_cleanup(&mut self) -> anyhow::Result<()> {
        if let Some(run) = self.run.take() {
            self.pending_release = run.finish()?;
        }
        if let Some(aircraft) = &mut self.pending_release {
            aircraft.release(&mut self.simulator)?;
            self.pending_release = None;
        }
        Ok(())
    }
}
