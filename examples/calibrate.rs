//! Teacher-only calibration tool.
//!
//! Run this once per physical robot to measure its motor quirks and write the
//! calibration file that every student program then reads automatically:
//!
//! ```text
//! sudo cargo run --example calibrate --features pca9685
//! ```
//!
//! It is a thin wrapper: all behaviour lives in
//! `robot_control_ffi::wizard::run_calibration_wizard`. Without the `pca9685`
//! feature there is no hardware to drive, so it just prints how to enable it
//! (this keeps the example compiling everywhere, including in CI).

#[cfg(feature = "pca9685")]
fn main() -> Result<(), Box<dyn std::error::Error>> {
    robot_control_ffi::wizard::run_calibration_wizard()
}

#[cfg(not(feature = "pca9685"))]
fn main() {
    eprintln!(
        "The calibration tool needs real motor hardware.\n\
         Re-run it on the robot with the pca9685 feature enabled:\n\
         \n    sudo cargo run --example calibrate --features pca9685\n"
    );
}
