//! Pure, hardware-independent movement logic.
//!
//! This module translates the **student-facing integer speeds** (`-100`..=`100`,
//! where `100` is full forward and `-100` is full reverse) into the pair of
//! normalized left/right motor speeds (`-1.0`..=`1.0`) understood by
//! [`robot_control::Robot::drive`].
//!
//! All movement *logic* lives here on purpose:
//!
//! * It is trivially unit-testable — no async runtime, tokio, or hardware
//!   required — so behaviour like clamping and the circle-driving ratio is
//!   verified directly (see the tests at the bottom of this file).
//! * It keeps the C ABI and the C++ wrapper as **pure pass-throughs** with no
//!   arithmetic of their own, so there is only one place where the logic can be
//!   wrong, and that place is covered by tests.
//!
//! A pair `(left, right)` is a left/right motor speed in `[-1.0, 1.0]`.

/// The maximum magnitude of a student speed value.
const MAX_SPEED: i32 = 100;

/// Clamp a student speed to the valid range `[-100, 100]`.
fn clamp_speed(speed: i32) -> i32 {
    speed.clamp(-MAX_SPEED, MAX_SPEED)
}

/// Convert a student speed (`-100`..=`100`) to a normalized unit (`-1.0`..=`1.0`),
/// clamping out-of-range input first.
pub fn to_unit(speed: i32) -> f32 {
    clamp_speed(speed) as f32 / MAX_SPEED as f32
}

/// Drive straight forward (both tracks at `speed`).
pub fn forward(speed: i32) -> (f32, f32) {
    let u = to_unit(speed);
    (u, u)
}

/// Drive straight backward (both tracks reversed at `speed`).
pub fn backward(speed: i32) -> (f32, f32) {
    let u = to_unit(speed);
    (-u, -u)
}

/// Rotate left in place (left track reversed, right track forward).
pub fn turn_left(speed: i32) -> (f32, f32) {
    let u = to_unit(speed);
    (-u, u)
}

/// Rotate right in place (left track forward, right track reversed).
pub fn turn_right(speed: i32) -> (f32, f32) {
    let u = to_unit(speed);
    (u, -u)
}

/// Drive forward in a left-curving circle: the left track runs at half the
/// speed of the right track. (Tracked robot, so this curves rather than spins.)
pub fn drive_left(speed: i32) -> (f32, f32) {
    let u = to_unit(speed);
    (u / 2.0, u)
}

/// Drive forward in a right-curving circle: the right track runs at half the
/// speed of the left track.
pub fn drive_right(speed: i32) -> (f32, f32) {
    let u = to_unit(speed);
    (u, u / 2.0)
}

/// Set each track's speed independently.
pub fn drive(left: i32, right: i32) -> (f32, f32) {
    (to_unit(left), to_unit(right))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Assert two floats are equal within a small tolerance.
    fn approx(a: f32, b: f32) {
        assert!((a - b).abs() < 1e-6, "expected {b}, got {a}");
    }

    /// Assert a `(left, right)` pair matches expectations.
    fn approx_pair((l, r): (f32, f32), el: f32, er: f32) {
        approx(l, el);
        approx(r, er);
    }

    #[test]
    fn to_unit_maps_range() {
        approx(to_unit(0), 0.0);
        approx(to_unit(100), 1.0);
        approx(to_unit(-100), -1.0);
        approx(to_unit(50), 0.5);
        // The exact case the user called out: an odd value like 99 must not be
        // mangled by integer division.
        approx(to_unit(99), 0.99);
        approx(to_unit(-1), -0.01);
    }

    #[test]
    fn to_unit_clamps_out_of_range() {
        approx(to_unit(150), 1.0);
        approx(to_unit(-150), -1.0);
        approx(to_unit(i32::MAX), 1.0);
        approx(to_unit(i32::MIN), -1.0);
    }

    #[test]
    fn straight_line_moves() {
        approx_pair(forward(80), 0.8, 0.8);
        approx_pair(backward(80), -0.8, -0.8);
        approx_pair(forward(99), 0.99, 0.99);
    }

    #[test]
    fn turns_spin_in_place() {
        approx_pair(turn_left(100), -1.0, 1.0);
        approx_pair(turn_right(100), 1.0, -1.0);
        approx_pair(turn_left(60), -0.6, 0.6);
    }

    #[test]
    fn drive_left_runs_left_track_at_half() {
        // Spec example: driveLeft(100) -> right full (100/1.0), left half (50/0.5).
        approx_pair(drive_left(100), 0.5, 1.0);
        // Odd value keeps full float precision (no integer truncation).
        approx_pair(drive_left(99), 0.495, 0.99);
    }

    #[test]
    fn drive_right_runs_right_track_at_half() {
        approx_pair(drive_right(100), 1.0, 0.5);
        approx_pair(drive_right(99), 0.99, 0.495);
    }

    #[test]
    fn drive_left_and_right_clamp() {
        approx_pair(drive_left(150), 0.5, 1.0);
        approx_pair(drive_right(-150), -1.0, -0.5);
    }

    #[test]
    fn independent_drive() {
        approx_pair(drive(50, -30), 0.5, -0.3);
        approx_pair(drive(200, -200), 1.0, -1.0);
    }
}
