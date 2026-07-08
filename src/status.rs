//! Status codes returned across the C ABI.
//!
//! Every fallible FFI operation returns one of these values so that C/C++
//! callers retain visibility into failures (the async Rust API returns
//! `Result`, but a `Result` cannot cross the FFI boundary). The header-only
//! C++ wrapper deliberately ignores most of these for a beginner-friendly API,
//! but they remain available for debugging and for advanced consumers.

/// Result of an FFI operation.
#[repr(i32)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RobotStatus {
    /// The operation completed successfully.
    Ok = 0,
    /// A null handle was passed to a function that requires a valid robot.
    NullHandle = -1,
    /// The underlying robot operation failed (e.g. hardware error, or the
    /// robot was already shut down).
    Error = -2,
    /// A panic was caught at the FFI boundary. This indicates a bug; the
    /// operation had no observable effect.
    Panic = -3,
}
