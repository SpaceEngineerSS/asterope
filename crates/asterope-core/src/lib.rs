#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![deny(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::unreachable,
    clippy::todo,
    clippy::unimplemented,
    clippy::indexing_slicing
)]
// `!(a > b)` is used on purpose: it is also true when either side is NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

#[cfg(feature = "alloc")]
extern crate alloc;

pub mod attitude;
mod bytes;
#[cfg(feature = "alloc")]
pub mod calib;
#[cfg(feature = "alloc")]
pub mod calibrate;
pub mod camera;
pub mod catalog;
#[cfg(feature = "alloc")]
pub mod design;
pub mod detect;
pub mod ephem;
pub mod error;
pub mod filter;
pub mod filterx;
pub mod flight;
pub mod index;
pub mod lis;
pub mod math;
pub mod multihead;
pub mod orbit;
pub mod parity;
pub mod pipeline;
pub mod preprocess;
#[cfg(feature = "alloc")]
pub mod rng;
#[cfg(feature = "ssa")]
pub mod rso;
pub mod scratch;
pub mod sgp4;
#[cfg(feature = "sim")]
pub mod sim;
pub mod solar;
#[cfg(feature = "alloc")]
pub mod stack;
pub mod streak;
pub mod tle;
pub mod track;
#[cfg(feature = "validation")]
pub mod validation;

pub use error::AsteropeError;
