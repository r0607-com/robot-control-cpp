//! # robot-control-ffi
//!
//! A flat, **synchronous** C ABI around the asynchronous [`robot_control`]
//! crate, intended to be linked into C/C++ programs (in particular, simple
//! programs written by students learning robotics).
//!
//! ## How it works
//!
//! The underlying [`robot_control::Robot`] API is `async` (tokio-based) and
//! spawns a background task that continuously ramps the real motor PWM output
//! toward a *target speed*. Commands such as [`robot_drive`] and [`robot_stop`]
//! only update that target — a quick mutex write — and return immediately. They
//! never block for the duration of movement. This crate preserves that
//! immediacy: no FFI function sleeps or waits for movement to "finish". Any
//! "drive for N milliseconds" behaviour belongs solely in the C++ convenience
//! layer.
//!
//! Internally the crate owns a single, process-wide multi-threaded tokio
//! runtime. Each `extern "C"` function performs a short `block_on` of the
//! corresponding async call; no async, futures, or tokio types are ever
//! visible across the FFI boundary.
//!
//! ## Safety
//!
//! Handles returned by [`robot_create`] are opaque, heap-allocated pointers.
//! They must be released with exactly one call to [`robot_destroy`]. The API is
//! **not** designed for a handle to be used concurrently from multiple threads;
//! student programs are single-threaded. All exported functions catch panics so
//! that a panic never crosses the FFI boundary (which would be undefined
//! behaviour).

// Unsafe is required at an FFI boundary; deny it everywhere except where we
// explicitly opt in on the raw-pointer functions.
#![deny(unsafe_op_in_unsafe_fn)]

pub mod calibration;
pub mod commands;
pub mod sim;
pub mod status;
#[cfg(feature = "pca9685")]
pub mod wizard;

use std::ffi::{c_char, CStr};
use std::panic::{self, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::{Duration, Instant};

use tokio::runtime::Runtime;
use tokio::sync::Mutex;
use tracing::warn;

use robot_control::{MotorDriver, Robot, RobotConfig};

pub use status::RobotStatus;

/// Default I2C bus used when the caller passes a null bus string.
const DEFAULT_I2C_BUS: &str = "/dev/i2c-1";
/// Default PCA9685 I2C address used when the caller passes `0`.
const DEFAULT_I2C_ADDRESS: u8 = 0x60;
/// Default idle timeout for the safety watchdog: if no new command arrives
/// within this window, the robot is automatically stopped.
const DEFAULT_IDLE_TIMEOUT: Duration = Duration::from_secs(3);
/// How often the watchdog wakes up to check for inactivity.
const WATCHDOG_TICK: Duration = Duration::from_millis(50);

/// The process-wide tokio runtime that drives all robots.
///
/// A multi-threaded runtime is used so the background ramping task spawned by
/// [`Robot::new`] keeps progressing continuously between `block_on` calls.
fn runtime() -> Option<&'static Runtime> {
    static RUNTIME: OnceLock<Option<Runtime>> = OnceLock::new();
    RUNTIME
        .get_or_init(|| match Runtime::new() {
            Ok(rt) => Some(rt),
            Err(e) => {
                warn!("failed to create tokio runtime: {e}");
                None
            }
        })
        .as_ref()
}

/// Internal safety watchdog.
///
/// This is a "dead-man's switch": every command from the caller records the
/// current time. A background task checks periodically whether the robot has
/// gone longer than `timeout_ms` without any new command and, if so, stops it
/// once. This prevents a robot from driving forever if a student's program
/// hangs, crashes, or simply forgets to call `stop()`.
///
/// It is entirely internal — nothing about it is exposed across the FFI/C++
/// boundary. It also never *delays* a command (that would break the library's
/// instant-responsiveness guarantee); it only adds an upper time bound on
/// unattended motion.
pub(crate) struct Watchdog {
    /// Reference instant against which activity timestamps are measured.
    base: Instant,
    /// Idle timeout in milliseconds.
    timeout_ms: u64,
    /// Milliseconds (since `base`) at which the last command was received.
    last_activity_ms: AtomicU64,
    /// Whether the watchdog has already auto-stopped for the current idle
    /// period (so it stops only once until the next command arrives).
    auto_stopped: AtomicBool,
    /// Set to request the watchdog task to exit.
    cancelled: AtomicBool,
}

impl Watchdog {
    fn new(timeout: Duration) -> Self {
        Self {
            base: Instant::now(),
            timeout_ms: u64::try_from(timeout.as_millis()).unwrap_or(u64::MAX),
            last_activity_ms: AtomicU64::new(0),
            auto_stopped: AtomicBool::new(false),
            cancelled: AtomicBool::new(false),
        }
    }

    /// Record that a command was just received, resetting the idle timer.
    pub(crate) fn note_activity(&self) {
        let now = u64::try_from(self.base.elapsed().as_millis()).unwrap_or(u64::MAX);
        self.last_activity_ms.store(now, Ordering::Relaxed);
        self.auto_stopped.store(false, Ordering::Relaxed);
    }

    /// Ask the watchdog task to stop running.
    fn cancel(&self) {
        self.cancelled.store(true, Ordering::Relaxed);
    }
}

/// The background loop that enforces the idle timeout.
async fn run_watchdog(robot: Arc<Robot>, watchdog: Arc<Watchdog>) {
    loop {
        tokio::time::sleep(WATCHDOG_TICK).await;

        if watchdog.cancelled.load(Ordering::Relaxed) {
            break;
        }

        let now = u64::try_from(watchdog.base.elapsed().as_millis()).unwrap_or(u64::MAX);
        let last = watchdog.last_activity_ms.load(Ordering::Relaxed);

        if now.saturating_sub(last) >= watchdog.timeout_ms
            && !watchdog.auto_stopped.swap(true, Ordering::Relaxed)
        {
            // Idle for too long: stop the robot. Ignore errors (the robot may
            // already be shut down).
            if let Err(e) = robot.stop().await {
                warn!("watchdog failed to stop robot: {e}");
            }
        }
    }
}

/// Opaque handle to a running robot. Create with [`robot_create`], release with
/// [`robot_destroy`]. The internal layout is intentionally not part of the C ABI.
pub struct RobotHandle {
    robot: Arc<Robot>,
    watchdog: Arc<Watchdog>,
}

/// Build a [`RobotHandle`] using the default idle-timeout for the watchdog.
///
/// Shared by [`robot_create`] and the crate's tests (which inject a recording
/// simulation driver).
fn create_with_driver(
    driver: Arc<Mutex<dyn MotorDriver>>,
    config: RobotConfig,
) -> *mut RobotHandle {
    create_with_driver_timeout(driver, config, DEFAULT_IDLE_TIMEOUT)
}

/// Build a [`RobotHandle`] with an explicit watchdog idle-timeout.
///
/// Constructing the [`Robot`] and spawning the watchdog must happen inside the
/// tokio runtime context because [`Robot::new`] and [`tokio::spawn`] require it.
fn create_with_driver_timeout(
    driver: Arc<Mutex<dyn MotorDriver>>,
    config: RobotConfig,
    idle_timeout: Duration,
) -> *mut RobotHandle {
    let Some(rt) = runtime() else {
        return std::ptr::null_mut();
    };

    let _guard = rt.enter();
    match Robot::new(driver, config) {
        Ok(robot) => {
            let watchdog = Arc::new(Watchdog::new(idle_timeout));
            tokio::spawn(run_watchdog(Arc::clone(&robot), Arc::clone(&watchdog)));
            Box::into_raw(Box::new(RobotHandle { robot, watchdog }))
        }
        Err(e) => {
            warn!("failed to create robot: {e}");
            std::ptr::null_mut()
        }
    }
}

/// Run `f` with the handle referenced by `handle`, catching panics and mapping
/// the outcome to a [`RobotStatus`]. Returns [`RobotStatus::NullHandle`] if
/// `handle` is null.
///
/// # Safety
///
/// `handle` must be either null or a valid pointer previously returned by
/// [`robot_create`] and not yet destroyed.
unsafe fn with_robot<F>(handle: *mut RobotHandle, f: F) -> RobotStatus
where
    F: FnOnce(&RobotHandle) -> RobotStatus,
{
    if handle.is_null() {
        return RobotStatus::NullHandle;
    }
    // SAFETY: the caller guarantees `handle` is a valid, live handle.
    let handle_ref = unsafe { &*handle };
    match panic::catch_unwind(AssertUnwindSafe(|| f(handle_ref))) {
        Ok(status) => status,
        Err(_) => {
            warn!("panic caught at FFI boundary");
            RobotStatus::Panic
        }
    }
}

/// Create and start a new robot.
///
/// * `i2c_bus` — NUL-terminated path to the I2C device (e.g. `"/dev/i2c-1"`).
///   Pass `NULL` to use the default bus.
/// * `address` — I2C address of the PCA9685 board (e.g. `0x60`). Pass `0` to
///   use the default address.
///
/// Returns an opaque handle, or `NULL` on failure. When the crate is built
/// without the `pca9685` feature, a simulation driver is used and the arguments
/// are ignored.
///
/// # Safety
///
/// `i2c_bus`, if non-null, must point to a valid NUL-terminated C string.
#[no_mangle]
pub unsafe extern "C" fn robot_create(i2c_bus: *const c_char, address: u8) -> *mut RobotHandle {
    let result = panic::catch_unwind(|| {
        let bus = if i2c_bus.is_null() {
            DEFAULT_I2C_BUS.to_string()
        } else {
            // SAFETY: caller guarantees a valid NUL-terminated string.
            match unsafe { CStr::from_ptr(i2c_bus) }.to_str() {
                Ok(s) => s.to_string(),
                Err(_) => {
                    warn!("i2c_bus is not valid UTF-8");
                    return std::ptr::null_mut();
                }
            }
        };
        let address = if address == 0 {
            DEFAULT_I2C_ADDRESS
        } else {
            address
        };

        let driver = match build_driver(&bus, address) {
            Ok(d) => d,
            Err(_) => return std::ptr::null_mut(),
        };
        // Load per-robot motor calibration from disk (falls back to no
        // correction if the file is absent or malformed). This is the only
        // place calibration is applied; test helpers use the default config so
        // they stay independent of any real `/etc` file.
        let config = calibration::Calibration::load().to_robot_config();
        create_with_driver(driver, config)
    });

    result.unwrap_or_else(|_| {
        warn!("panic caught in robot_create");
        std::ptr::null_mut()
    })
}

/// Construct the concrete motor driver for the active build configuration.
#[cfg(feature = "pca9685")]
fn build_driver(bus: &str, address: u8) -> Result<Arc<Mutex<dyn MotorDriver>>, ()> {
    match robot_control::Pca9685MotorBoard::new(bus, address) {
        Ok(board) => Ok(Arc::new(Mutex::new(board))),
        Err(e) => {
            warn!("failed to initialize PCA9685 motor board: {e}");
            Err(())
        }
    }
}

#[cfg(not(feature = "pca9685"))]
fn build_driver(_bus: &str, _address: u8) -> Result<Arc<Mutex<dyn MotorDriver>>, ()> {
    // Simulation build: no hardware is touched. Motor commands are recorded
    // internally but discarded.
    Ok(Arc::new(Mutex::new(sim::SimMotorDriver::new())))
}

/// Apply a pre-computed `(left, right)` normalized speed pair, recording the
/// activity for the watchdog. Shared by every movement function so the
/// watchdog/blocking behaviour lives in exactly one place.
fn apply_drive(h: &RobotHandle, speeds: (f32, f32)) -> RobotStatus {
    h.watchdog.note_activity();
    block_on_result(h.robot.drive(speeds.0, speeds.1))
}

/// Drive straight forward at `speed` (`-100`..=`100`).
///
/// # Safety
///
/// `handle` must be null or a valid handle from [`robot_create`].
#[no_mangle]
pub unsafe extern "C" fn robot_forward(handle: *mut RobotHandle, speed: i32) -> RobotStatus {
    // SAFETY: forwarded contract from this function's own safety docs.
    unsafe { with_robot(handle, |h| apply_drive(h, commands::forward(speed))) }
}

/// Drive straight backward at `speed` (`-100`..=`100`).
///
/// # Safety
///
/// `handle` must be null or a valid handle from [`robot_create`].
#[no_mangle]
pub unsafe extern "C" fn robot_backward(handle: *mut RobotHandle, speed: i32) -> RobotStatus {
    // SAFETY: forwarded contract from this function's own safety docs.
    unsafe { with_robot(handle, |h| apply_drive(h, commands::backward(speed))) }
}

/// Rotate left in place at `speed` (`-100`..=`100`).
///
/// # Safety
///
/// `handle` must be null or a valid handle from [`robot_create`].
#[no_mangle]
pub unsafe extern "C" fn robot_turn_left(handle: *mut RobotHandle, speed: i32) -> RobotStatus {
    // SAFETY: forwarded contract from this function's own safety docs.
    unsafe { with_robot(handle, |h| apply_drive(h, commands::turn_left(speed))) }
}

/// Rotate right in place at `speed` (`-100`..=`100`).
///
/// # Safety
///
/// `handle` must be null or a valid handle from [`robot_create`].
#[no_mangle]
pub unsafe extern "C" fn robot_turn_right(handle: *mut RobotHandle, speed: i32) -> RobotStatus {
    // SAFETY: forwarded contract from this function's own safety docs.
    unsafe { with_robot(handle, |h| apply_drive(h, commands::turn_right(speed))) }
}

/// Drive forward in a left-curving circle at `speed` (`-100`..=`100`): the left
/// track runs at half the speed of the right track.
///
/// # Safety
///
/// `handle` must be null or a valid handle from [`robot_create`].
#[no_mangle]
pub unsafe extern "C" fn robot_drive_left(handle: *mut RobotHandle, speed: i32) -> RobotStatus {
    // SAFETY: forwarded contract from this function's own safety docs.
    unsafe { with_robot(handle, |h| apply_drive(h, commands::drive_left(speed))) }
}

/// Drive forward in a right-curving circle at `speed` (`-100`..=`100`): the
/// right track runs at half the speed of the left track.
///
/// # Safety
///
/// `handle` must be null or a valid handle from [`robot_create`].
#[no_mangle]
pub unsafe extern "C" fn robot_drive_right(handle: *mut RobotHandle, speed: i32) -> RobotStatus {
    // SAFETY: forwarded contract from this function's own safety docs.
    unsafe { with_robot(handle, |h| apply_drive(h, commands::drive_right(speed))) }
}

/// Set the left and right track speeds independently, each `-100`..=`100`.
/// Values outside the range are clamped. Returns immediately after updating the
/// target; the robot ramps toward it in the background.
///
/// # Safety
///
/// `handle` must be null or a valid handle from [`robot_create`].
#[no_mangle]
pub unsafe extern "C" fn robot_drive(
    handle: *mut RobotHandle,
    left: i32,
    right: i32,
) -> RobotStatus {
    // SAFETY: forwarded contract from this function's own safety docs.
    unsafe { with_robot(handle, |h| apply_drive(h, commands::drive(left, right))) }
}

/// Set the target speeds to zero. The robot ramps down to a stop in the
/// background. This takes effect immediately (no queued/delayed behaviour).
///
/// # Safety
///
/// `handle` must be null or a valid handle from [`robot_create`].
#[no_mangle]
pub unsafe extern "C" fn robot_stop(handle: *mut RobotHandle) -> RobotStatus {
    // SAFETY: forwarded contract from this function's own safety docs.
    unsafe {
        with_robot(handle, |h| {
            h.watchdog.note_activity();
            block_on_result(h.robot.stop())
        })
    }
}

/// Stop all motors and cancel the background ramping task.
///
/// After shutdown, [`robot_drive`]/[`robot_stop`] will report an error. The
/// handle must still be released with [`robot_destroy`].
///
/// # Safety
///
/// `handle` must be null or a valid handle from [`robot_create`].
#[no_mangle]
pub unsafe extern "C" fn robot_shutdown(handle: *mut RobotHandle) -> RobotStatus {
    // SAFETY: forwarded contract from this function's own safety docs.
    unsafe {
        with_robot(handle, |h| {
            h.watchdog.cancel();
            if let Some(rt) = runtime() {
                rt.block_on(h.robot.shutdown());
                RobotStatus::Ok
            } else {
                RobotStatus::Error
            }
        })
    }
}

/// Shut down and free a robot handle.
///
/// Cancels the background task (so it stops running and releases its own
/// reference to the robot) and frees the handle. Safe to call with `NULL`.
/// Must be called exactly once per handle.
///
/// # Safety
///
/// `handle` must be null or a valid handle from [`robot_create`] that has not
/// already been destroyed.
#[no_mangle]
pub unsafe extern "C" fn robot_destroy(handle: *mut RobotHandle) -> RobotStatus {
    if handle.is_null() {
        return RobotStatus::NullHandle;
    }
    let result = panic::catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: caller guarantees a valid, not-yet-destroyed handle.
        let boxed = unsafe { Box::from_raw(handle) };
        // Stop the watchdog task so it does not run forever.
        boxed.watchdog.cancel();
        if let Some(rt) = runtime() {
            // Cancel the background ramping task so it does not run forever.
            rt.block_on(boxed.robot.shutdown());
        }
        drop(boxed);
    }));
    match result {
        Ok(()) => RobotStatus::Ok,
        Err(_) => {
            warn!("panic caught in robot_destroy");
            RobotStatus::Panic
        }
    }
}

/// Block on an async robot operation and map the result to a [`RobotStatus`].
fn block_on_result<F>(fut: F) -> RobotStatus
where
    F: std::future::Future<Output = Result<(), robot_control::RobotError>>,
{
    let Some(rt) = runtime() else {
        return RobotStatus::Error;
    };
    match rt.block_on(fut) {
        Ok(()) => RobotStatus::Ok,
        Err(e) => {
            warn!("robot operation failed: {e}");
            RobotStatus::Error
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{CommandLog, MotorCommand, SimMotorDriver};
    use std::sync::Mutex as StdMutex;
    use std::time::{Duration, Instant};

    /// Create a handle backed by a simulation driver whose command log we keep.
    fn create_recording() -> (*mut RobotHandle, CommandLog) {
        let log: CommandLog = Arc::new(StdMutex::new(Vec::new()));
        let driver: Arc<Mutex<dyn MotorDriver>> =
            Arc::new(Mutex::new(SimMotorDriver::with_log(log.clone())));
        let handle = create_with_driver(driver, RobotConfig::default());
        assert!(!handle.is_null(), "handle should be created");
        (handle, log)
    }

    /// Like [`create_recording`], but with a custom watchdog idle-timeout so
    /// tests need not wait the full production 3 seconds.
    fn create_recording_timeout(idle: Duration) -> (*mut RobotHandle, CommandLog) {
        let log: CommandLog = Arc::new(StdMutex::new(Vec::new()));
        let driver: Arc<Mutex<dyn MotorDriver>> =
            Arc::new(Mutex::new(SimMotorDriver::with_log(log.clone())));
        let handle = create_with_driver_timeout(driver, RobotConfig::default(), idle);
        assert!(!handle.is_null(), "handle should be created");
        (handle, log)
    }

    /// Poll the command log until `pred` is satisfied or `timeout` elapses.
    fn wait_for<F>(log: &CommandLog, timeout: Duration, pred: F) -> bool
    where
        F: Fn(&[MotorCommand]) -> bool,
    {
        let start = Instant::now();
        while start.elapsed() < timeout {
            if pred(&log.lock().unwrap()) {
                return true;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        pred(&log.lock().unwrap())
    }

    #[test]
    fn create_and_destroy_is_safe() {
        let (handle, _log) = create_recording();
        // SAFETY: freshly created, valid handle.
        let status = unsafe { robot_destroy(handle) };
        assert_eq!(status, RobotStatus::Ok);
    }

    #[test]
    fn null_handle_is_reported_not_crashing() {
        // SAFETY: passing null is explicitly allowed.
        unsafe {
            assert_eq!(
                robot_drive(std::ptr::null_mut(), 50, 50),
                RobotStatus::NullHandle
            );
            assert_eq!(robot_stop(std::ptr::null_mut()), RobotStatus::NullHandle);
            assert_eq!(
                robot_shutdown(std::ptr::null_mut()),
                RobotStatus::NullHandle
            );
            assert_eq!(robot_destroy(std::ptr::null_mut()), RobotStatus::NullHandle);
        }
    }

    #[test]
    fn drive_forward_produces_forward_commands() {
        let (handle, log) = create_recording();
        // SAFETY: valid handle.
        assert_eq!(unsafe { robot_drive(handle, 50, 50) }, RobotStatus::Ok);

        let saw_forward = wait_for(&log, Duration::from_secs(2), |cmds| {
            cmds.iter().any(
                |c| matches!(c, MotorCommand::SetSpeed { forward: true, speed, .. } if *speed > 0),
            )
        });
        assert!(
            saw_forward,
            "expected forward motor commands from ramp task"
        );

        // SAFETY: valid handle.
        unsafe { robot_destroy(handle) };
    }

    #[test]
    fn drive_backward_produces_reverse_commands() {
        let (handle, log) = create_recording();
        // SAFETY: valid handle.
        assert_eq!(unsafe { robot_drive(handle, -50, -50) }, RobotStatus::Ok);

        let saw_reverse = wait_for(&log, Duration::from_secs(2), |cmds| {
            cmds.iter().any(
                |c| matches!(c, MotorCommand::SetSpeed { forward: false, speed, .. } if *speed > 0),
            )
        });
        assert!(
            saw_reverse,
            "expected reverse motor commands from ramp task"
        );

        // SAFETY: valid handle.
        unsafe { robot_destroy(handle) };
    }

    #[test]
    fn stop_ramps_back_to_zero() {
        let (handle, log) = create_recording();
        // SAFETY: valid handle.
        unsafe {
            assert_eq!(robot_drive(handle, 100, 100), RobotStatus::Ok);
        }
        assert!(wait_for(&log, Duration::from_secs(2), |cmds| {
            cmds.iter()
                .any(|c| matches!(c, MotorCommand::SetSpeed { forward: true, .. }))
        }));

        // SAFETY: valid handle.
        unsafe {
            assert_eq!(robot_stop(handle), RobotStatus::Ok);
        }
        let stopped = wait_for(&log, Duration::from_secs(2), |cmds| {
            matches!(cmds.last(), Some(MotorCommand::Stop { .. }))
        });
        assert!(stopped, "motors should ramp down to a Stop after stop()");

        // SAFETY: valid handle.
        unsafe { robot_destroy(handle) };
    }

    #[test]
    fn shutdown_cancels_background_task() {
        let (handle, log) = create_recording();
        // SAFETY: valid handle.
        unsafe {
            assert_eq!(robot_drive(handle, 50, 50), RobotStatus::Ok);
        }
        assert!(wait_for(&log, Duration::from_secs(2), |cmds| !cmds.is_empty()));

        // SAFETY: valid handle.
        unsafe {
            assert_eq!(robot_shutdown(handle), RobotStatus::Ok);
        }

        // After shutdown, drive must report an error and no new commands appear.
        // SAFETY: valid handle.
        unsafe {
            assert_eq!(robot_drive(handle, 50, 50), RobotStatus::Error);
        }

        std::thread::sleep(Duration::from_millis(100));
        let count_after = log.lock().unwrap().len();
        std::thread::sleep(Duration::from_millis(150));
        let count_later = log.lock().unwrap().len();
        assert_eq!(
            count_after, count_later,
            "background task should stop producing commands after shutdown"
        );

        // SAFETY: valid handle.
        unsafe { robot_destroy(handle) };
    }

    #[test]
    fn drive_clamps_out_of_range_values() {
        let (handle, log) = create_recording();
        // SAFETY: valid handle. 5.0 is out of range and should be clamped to 1.0.
        unsafe {
            assert_eq!(robot_drive(handle, 500, 500), RobotStatus::Ok);
        }
        let ok = wait_for(&log, Duration::from_secs(2), |cmds| {
            cmds.iter()
                .any(|c| matches!(c, MotorCommand::SetSpeed { speed, .. } if *speed == 4095))
        });
        assert!(ok, "clamped full-speed should reach max PWM 4095");

        // SAFETY: valid handle.
        unsafe { robot_destroy(handle) };
    }

    #[test]
    fn drive_left_curves_with_right_track_faster() {
        use robot_control::Motor;
        let (handle, log) = create_recording();

        // driveLeft(100): left track half (0.5 -> PWM ~2048), right track
        // full (1.0 -> PWM 4095), both forward. This exercises the ratio logic
        // end-to-end through the FFI, ramp, and PWM conversion.
        // SAFETY: valid handle.
        unsafe {
            assert_eq!(robot_drive_left(handle, 100), RobotStatus::Ok);
        }

        let right_full = wait_for(&log, Duration::from_secs(2), |cmds| {
            cmds.iter().any(|c| {
                matches!(
                    c,
                    MotorCommand::SetSpeed {
                        motor: Motor::Motor2,
                        speed: 4095,
                        forward: true
                    }
                )
            })
        });
        assert!(right_full, "right track should ramp to full forward speed");

        let left_half = wait_for(&log, Duration::from_secs(2), |cmds| {
            cmds.iter().any(|c| {
                matches!(
                    c,
                    MotorCommand::SetSpeed { motor: Motor::Motor1, speed, forward: true }
                        if (2000..=2100).contains(speed)
                )
            })
        });
        assert!(left_half, "left track should settle at roughly half speed");

        // SAFETY: valid handle.
        unsafe { robot_destroy(handle) };
    }

    #[test]
    fn watchdog_stops_robot_when_idle() {
        // Short idle timeout so the test is fast.
        let (handle, log) = create_recording_timeout(Duration::from_millis(200));

        // SAFETY: valid handle.
        unsafe {
            assert_eq!(robot_drive(handle, 100, 100), RobotStatus::Ok);
        }
        // Confirm it actually starts driving forward.
        assert!(wait_for(&log, Duration::from_secs(2), |cmds| {
            cmds.iter()
                .any(|c| matches!(c, MotorCommand::SetSpeed { forward: true, .. }))
        }));

        // Now stop issuing commands. The watchdog must ramp the robot to a full
        // stop on its own, without any further calls from us.
        let stopped = wait_for(&log, Duration::from_secs(3), |cmds| {
            matches!(cmds.last(), Some(MotorCommand::Stop { .. }))
        });
        assert!(
            stopped,
            "watchdog should auto-stop the robot after the idle timeout"
        );

        // SAFETY: valid handle.
        unsafe { robot_destroy(handle) };
    }

    #[test]
    fn watchdog_does_not_stop_while_commands_keep_coming() {
        let (handle, _log) = create_recording_timeout(Duration::from_millis(300));
        // SAFETY: valid handle for the duration of this test.
        let watchdog = unsafe { &(*handle).watchdog };

        // Send commands more frequently than the idle timeout for ~1 second.
        for _ in 0..10 {
            // SAFETY: valid handle.
            unsafe {
                assert_eq!(robot_drive(handle, 80, 80), RobotStatus::Ok);
            }
            std::thread::sleep(Duration::from_millis(100));
            assert!(
                !watchdog.auto_stopped.load(Ordering::Relaxed),
                "watchdog must not fire while commands keep arriving"
            );
        }

        // SAFETY: valid handle.
        unsafe { robot_destroy(handle) };
    }

    #[test]
    fn watchdog_rearms_after_new_command() {
        let (handle, log) = create_recording_timeout(Duration::from_millis(200));
        let watchdog = unsafe { &(*handle).watchdog };

        // Drive, then go idle and let the watchdog fire once.
        unsafe {
            assert_eq!(robot_drive(handle, 100, 100), RobotStatus::Ok);
        }
        assert!(wait_for(&log, Duration::from_secs(2), |cmds| {
            matches!(cmds.last(), Some(MotorCommand::Stop { .. }))
        }));
        assert!(watchdog.auto_stopped.load(Ordering::Relaxed));

        // A new command must re-arm the watchdog (clear the auto-stopped flag)
        // and get the robot moving again.
        unsafe {
            assert_eq!(robot_drive(handle, 100, 100), RobotStatus::Ok);
        }
        assert!(!watchdog.auto_stopped.load(Ordering::Relaxed));
        assert!(wait_for(&log, Duration::from_secs(2), |cmds| {
            matches!(
                cmds.last(),
                Some(MotorCommand::SetSpeed { forward: true, .. })
            )
        }));

        // SAFETY: valid handle.
        unsafe { robot_destroy(handle) };
    }
}
