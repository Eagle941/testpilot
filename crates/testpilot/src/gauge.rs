use std::error::Error;

use crate::Runtime;
use msfs::MSFSEvent;
use testpilot_msfs::{MsfsSimulator, atmosphere_fault};

/// Cleanup failures leave the gauge alive for retries and shutdown.
fn report_cleanup(result: anyhow::Result<()>) {
    if let Err(error) = result {
        println!("TESTPILOT ERROR: cleanup failed: {error}");
    }
}

#[msfs::gauge(name=testpilot)]
/// Drives replay on PreUpdate and awaits event-stream closure on shutdown.
async fn testpilot(mut gauge: msfs::Gauge) -> Result<(), Box<dyn Error>> {
    let mut runtime = match Runtime::new("/work/replayer_config.toml", MsfsSimulator::default()) {
        Ok(runtime) => {
            println!(
                "TESTPILOT: A32NX Replay; calm wind while idle; waiting for L:REPLAYER_ARMED = 1"
            );
            Some(runtime.with_output("/work"))
        }
        Err(error) => {
            println!("TESTPILOT ERROR: runtime setup failed: {error}");
            None
        }
    };
    let mut replay_disabled = false;

    while let Some(event) = gauge.next_event().await {
        let runtime = match (event, &mut runtime) {
            (MSFSEvent::PreUpdate, Some(runtime)) => runtime,
            (MSFSEvent::PreKill, Some(runtime)) => {
                report_cleanup(runtime.stop());
                // Await PostKill without processing further events.
                while gauge.next_event().await.is_some() {}
                break;
            }
            _ => continue,
        };

        // MSFS can call back during simulator I/O. Let that frame finish
        // and handle the latched fault before any work on the next one.
        if replay_disabled {
            report_cleanup(runtime.finish_cleanup());
        } else if let Some(error) = atmosphere_fault() {
            replay_disabled = true;
            println!("TESTPILOT ERROR: {error}. Replay disabled until gauge reload.");
            report_cleanup(runtime.stop());
        } else if let Err(error) = runtime.pre_update() {
            println!("TESTPILOT ERROR: {error:#}");
        }
    }
    // Retry cleanup after stream closure, including failures during PreKill.
    if let Some(runtime) = &mut runtime {
        report_cleanup(runtime.stop());
    }
    // The last frame or shutdown itself may have triggered the callback.
    if !replay_disabled && let Some(error) = atmosphere_fault() {
        println!("TESTPILOT ERROR: {error}");
    }
    Ok(())
}
