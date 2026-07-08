//! A self-contained recording motor driver used when the `pca9685` hardware
//! feature is disabled (development/simulation builds) and in the crate's own
//! tests.
//!
//! The upstream `robot-control` crate ships a `MockMotorDriver`, but it is
//! gated behind `#[cfg(test)]` and therefore not visible to downstream crates.
//! We provide our own equivalent here so that:
//!
//! 1. The crate (and any consuming C++ code) can be built and exercised on a
//!    machine with no I2C hardware.
//! 2. Our TDD tests can inspect the exact motor commands produced by the
//!    background ramping task.

use std::sync::{Arc, Mutex};

use robot_control::{Motor, MotorDriver, MotorError};

/// A motor command recorded by [`SimMotorDriver`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorCommand {
    /// A speed/direction was set on a motor. `speed` is the PWM duty (0..=4095).
    SetSpeed {
        motor: Motor,
        speed: u16,
        forward: bool,
    },
    /// A motor was stopped.
    Stop { motor: Motor },
}

/// Shared, thread-safe log of recorded motor commands.
pub type CommandLog = Arc<Mutex<Vec<MotorCommand>>>;

/// A simulation motor driver that records every command it receives.
///
/// It performs no hardware I/O, so it is safe to use anywhere. Tests construct
/// it with a shared [`CommandLog`] they retain a handle to, allowing them to
/// assert on the commands the [`robot_control::Robot`] produces over time.
pub struct SimMotorDriver {
    log: CommandLog,
}

impl SimMotorDriver {
    /// Create a driver with a fresh, private command log.
    #[must_use]
    pub fn new() -> Self {
        Self::with_log(Arc::new(Mutex::new(Vec::new())))
    }

    /// Create a driver that records into the given shared log.
    #[must_use]
    pub fn with_log(log: CommandLog) -> Self {
        Self { log }
    }
}

impl Default for SimMotorDriver {
    fn default() -> Self {
        Self::new()
    }
}

impl MotorDriver for SimMotorDriver {
    fn set_motor_speed(&self, motor: Motor, speed: u16, forward: bool) -> Result<(), MotorError> {
        if let Ok(mut log) = self.log.lock() {
            log.push(MotorCommand::SetSpeed {
                motor,
                speed,
                forward,
            });
        }
        Ok(())
    }

    fn stop_motor(&self, motor: Motor) -> Result<(), MotorError> {
        if let Ok(mut log) = self.log.lock() {
            log.push(MotorCommand::Stop { motor });
        }
        Ok(())
    }
}
