#![no_std]
// Lints that fire only in test code; production code is still checked for them.
#![cfg_attr(test, allow(clippy::items_after_statements))]

pub mod commands;
pub mod compare_arm;
pub mod endstop;
/// Reversible mapping from logical planner steps to exact TMC4671 pulse grids.
pub mod pulse_mapper;
pub mod scheduler;
pub mod shutdown;
pub mod state;
pub mod step_queue;
pub mod stepper;
pub mod trigger;
