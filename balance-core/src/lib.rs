//! Hardware-independent parts of the balancing robot, testable on the host.
//!
//! Conventions: tilt angles are in degrees and positive when leaning forward
//! (sensor +X). Motor commands are in -1..=1 and positive drives forward.

pub mod balance;
pub mod drive;
pub mod encoder;
pub mod motor;
pub mod odometry;
pub mod outbox;
pub mod ramp;
pub mod remote;
pub mod tilt;
