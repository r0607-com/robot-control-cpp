//! Interactive calibration wizard (teacher-only, requires real hardware).
//!
//! This module is compiled only with the `pca9685` feature because it drives
//! real motors. It is intentionally kept out of the student-facing C/C++ API:
//! students never see or run it. A teacher runs it once per physical robot to
//! generate [`crate::calibration::CALIBRATION_PATH`], after which every
//! student program automatically picks up the correction with no rebuild.
//!
//! All decision logic (parsing, clamping, drift correction) lives in
//! [`crate::calibration`] and is unit-tested there; this module only wires that
//! logic to console I/O and the motor board, which cannot be exercised in a
//! container without hardware.

use std::io::{self, Write};

use robot_control::{Pca9685MotorBoard, Robot, RobotConfig};

use crate::calibration::{correct_drift, Calibration, Drift, CALIBRATION_PATH};

/// Speed (unit range) used for the short calibration test movements.
const TEST_SPEED: f32 = 0.4;

/// Run the interactive calibration wizard against the real motor board and
/// write the result to [`CALIBRATION_PATH`].
///
/// # Errors
///
/// Returns an error if the motor board cannot be opened, the tokio runtime
/// cannot be built, or the calibration file cannot be written.
pub fn run_calibration_wizard() -> Result<(), Box<dyn std::error::Error>> {
    println!("=== robot-control calibration wizard ===");
    println!("This will move the robot. Put it on the floor with room to drive.\n");

    let runtime = tokio::runtime::Runtime::new()?;
    let _guard = runtime.enter();

    let board = Pca9685MotorBoard::new(crate::DEFAULT_I2C_BUS, crate::DEFAULT_I2C_ADDRESS)?;
    let driver = std::sync::Arc::new(tokio::sync::Mutex::new(board));
    // Drive with an uncalibrated robot; the wizard applies candidate scales by
    // hand so it can measure their effect before saving them.
    let robot = Robot::new(driver, RobotConfig::default())?;

    let mut calibration = Calibration {
        left_scale: calibrate_motor_direction(&runtime, &robot, Motor::Left)?,
        right_scale: calibrate_motor_direction(&runtime, &robot, Motor::Right)?,
    };
    calibration = calibrate_straightness(&runtime, &robot, calibration)?;

    runtime.block_on(robot.stop())?;

    println!(
        "\nFinal calibration: left_scale = {:.2}, right_scale = {:.2}",
        calibration.left_scale, calibration.right_scale
    );
    match calibration.save(CALIBRATION_PATH) {
        Ok(()) => println!("Saved to {CALIBRATION_PATH}"),
        Err(e) => {
            eprintln!("Could not write {CALIBRATION_PATH}: {e}");
            eprintln!(
                "Re-run with sufficient permissions (e.g. sudo), or copy this file manually:\n"
            );
            println!("{}", calibration.to_toml());
        }
    }
    Ok(())
}

/// Which motor is being tested.
#[derive(Clone, Copy)]
enum Motor {
    Left,
    Right,
}

impl Motor {
    fn name(self) -> &'static str {
        match self {
            Motor::Left => "left",
            Motor::Right => "right",
        }
    }
}

/// Drive a single track forward and let the teacher confirm the direction,
/// returning `-1.0` if it needs inverting or `1.0` otherwise.
fn calibrate_motor_direction(
    runtime: &tokio::runtime::Runtime,
    robot: &Robot,
    motor: Motor,
) -> Result<f32, Box<dyn std::error::Error>> {
    println!("\n-- Checking the {} motor --", motor.name());
    let (left, right) = match motor {
        Motor::Left => (TEST_SPEED, 0.0),
        Motor::Right => (0.0, TEST_SPEED),
    };
    runtime.block_on(robot.drive(left, right))?;
    let forward = ask_yes_no(&format!(
        "Did the {} track move the robot FORWARD? [y/n] ",
        motor.name()
    ))?;
    runtime.block_on(robot.stop())?;
    Ok(if forward { 1.0 } else { -1.0 })
}

/// Repeatedly drive forward and nudge the faster track down until the teacher
/// reports the robot drives straight.
fn calibrate_straightness(
    runtime: &tokio::runtime::Runtime,
    robot: &Robot,
    mut calibration: Calibration,
) -> Result<Calibration, Box<dyn std::error::Error>> {
    println!("\n-- Checking that it drives straight --");
    loop {
        runtime.block_on(robot.drive(
            TEST_SPEED * calibration.left_scale,
            TEST_SPEED * calibration.right_scale,
        ))?;
        let answer = ask_choice(
            "Which way did it veer? [s]traight / [l]eft / [r]ight: ",
            &['s', 'l', 'r'],
        )?;
        runtime.block_on(robot.stop())?;
        let drift = match answer {
            's' => Drift::Straight,
            'l' => Drift::Left,
            _ => Drift::Right,
        };
        if drift == Drift::Straight {
            return Ok(calibration);
        }
        calibration = correct_drift(calibration, drift);
    }
}

/// Ask a yes/no question, returning `true` for yes.
fn ask_yes_no(prompt: &str) -> io::Result<bool> {
    Ok(ask_choice(prompt, &['y', 'n'])? == 'y')
}

/// Prompt until the teacher types one of `allowed` (case-insensitive),
/// returning the chosen lowercase character.
fn ask_choice(prompt: &str, allowed: &[char]) -> io::Result<char> {
    loop {
        print!("{prompt}");
        io::stdout().flush()?;
        let mut line = String::new();
        if io::stdin().read_line(&mut line)? == 0 {
            // EOF: default to the first (safe) option.
            return Ok(allowed[0]);
        }
        if let Some(c) = line.trim().chars().next().map(|c| c.to_ascii_lowercase()) {
            if allowed.contains(&c) {
                return Ok(c);
            }
        }
    }
}
