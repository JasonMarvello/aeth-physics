//! Core soft-body physics for Aeth Physics.
//!
//! This crate is deliberately headless: it performs no window creation, no
//! rendering and no file or network I/O, so the simulation can be stepped and
//! tested without a graphics context. Rendering and input live in the
//! `aeth_game` crate.
//!
//! Everything here is written in safe Rust; the crate forbids `unsafe`.
//!
//! Task 0 only establishes the workspace, so no simulation types exist yet.
//! They will be added in later tasks.
#![forbid(unsafe_code)]
