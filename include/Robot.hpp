// Robot.hpp — header-only, student-friendly C++ wrapper around robot-control-ffi.
//
// This header is what students #include. It hides all of the Rust/FFI details
// behind a small RAII class with simple, readable methods.
//
// Two kinds of methods live in this class, and it matters which is which:
//
//   * FFI-backed methods (forward, backward, turnLeft, turnRight, stop) call
//     into the precompiled Rust library. They only *set a target* and return
//     immediately — they never block while the robot is moving. This keeps the
//     robot instantly responsive (e.g. a stop() takes effect right away).
//
//   * Pure C++ convenience methods (wait) do NOT call the Rust library at all.
//     wait() is just an ordinary sleep so students can write natural
//     "drive, wait, stop" code without learning about <thread>/<chrono>/usleep.
//
// Future contributors: when adding a method, keep this distinction clear and
// note which category it falls into. Never add a sleep/delay to an FFI-backed
// method — timing belongs only in the pure-C++ convenience layer.

#ifndef ROBOT_HPP
#define ROBOT_HPP

#include "robot_control.h"

#include <unistd.h> // usleep — POSIX/Linux only, fine since the target is always a Linux SBC.

class Robot {
public:
    // Create and start the robot using the default I2C bus and address.
    // (FFI-backed: spawns the background motor-control task in the Rust library.)
    Robot() : handle_(robot_create(nullptr, 0)) {}

    // Advanced: create the robot on a specific I2C bus/address.
    // (FFI-backed.)
    Robot(const char* i2cBus, unsigned char address)
        : handle_(robot_create(i2cBus, address)) {}

    // Stop the background task and free all resources. (FFI-backed.)
    ~Robot() {
        if (handle_ != nullptr) {
            robot_destroy(handle_);
            handle_ = nullptr;
        }
    }

    // The robot owns a single hardware handle, so it must not be copied
    // (copying would risk freeing the same handle twice).
    Robot(const Robot&) = delete;
    Robot& operator=(const Robot&) = delete;

    // --- FFI-backed motion commands ---------------------------------------
    // Speeds are plain integers from -100 (full reverse) to 100 (full forward).
    //
    // These methods are deliberately *pure pass-throughs*: they contain no
    // arithmetic or decision-making of their own. All movement logic (range
    // clamping, the int -> -1.0..1.0 conversion, and the circle-driving ratios)
    // lives in the Rust library, where it is unit-tested. Keeping this layer
    // logic-free means there is only one place a movement can be computed wrong.
    // When adding a method here, add its logic to the Rust `commands` module and
    // a matching `robot_*` FFI function — never compute speeds in this header.

    // Drive straight forward at the given speed (0..100).
    void forward(int speed) {
        if (handle_ != nullptr) {
            robot_forward(handle_, speed);
        }
    }

    // Drive straight backward at the given speed (0..100).
    void backward(int speed) {
        if (handle_ != nullptr) {
            robot_backward(handle_, speed);
        }
    }

    // Rotate left in place at the given speed (0..100):
    // left track goes backward, right track goes forward.
    void turnLeft(int speed) {
        if (handle_ != nullptr) {
            robot_turn_left(handle_, speed);
        }
    }

    // Rotate right in place at the given speed (0..100):
    // left track goes forward, right track goes backward.
    void turnRight(int speed) {
        if (handle_ != nullptr) {
            robot_turn_right(handle_, speed);
        }
    }

    // Drive forward in a leftward circle at the given speed (-100..100).
    // The robot keeps moving forward but curves to the left: the left track
    // runs at half the speed of the right track. (A gentle curve, unlike
    // turnLeft() which spins in place.)
    void driveLeft(int speed) {
        if (handle_ != nullptr) {
            robot_drive_left(handle_, speed);
        }
    }

    // Drive forward in a rightward circle at the given speed (-100..100).
    // The right track runs at half the speed of the left track.
    void driveRight(int speed) {
        if (handle_ != nullptr) {
            robot_drive_right(handle_, speed);
        }
    }

    // Directly set the left and right track speeds (each -100..100). Useful for
    // gentle turns where the two tracks move at different speeds.
    void drive(int left, int right) {
        if (handle_ != nullptr) {
            robot_drive(handle_, left, right);
        }
    }

    // Stop the motors. Takes effect immediately — there is no queued or
    // delayed behaviour.
    void stop() {
        if (handle_ != nullptr) {
            robot_stop(handle_);
        }
    }

    // --- Pure C++ convenience (NOT an FFI call) ---------------------------

    // Pause the program for the given number of milliseconds. This is just an
    // ordinary sleep — it does not talk to the robot at all. It lets students
    // write "drive, wait, stop" without knowing about usleep/<thread>/<chrono>.
    void wait(int milliseconds) {
        if (milliseconds > 0) {
            usleep(static_cast<useconds_t>(milliseconds) * 1000);
        }
    }

private:
    RobotHandle* handle_;
};

#endif // ROBOT_HPP
