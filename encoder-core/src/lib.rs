//! # encoder-core
//!
//! Platform-agnostic quadrature encoder decoder.
//!
//! This crate provides the core algorithm for decoding A/B quadrature
//! signals from rotary encoders. It has no HAL dependencies and works
//! on any `no_std` target.
//!
//! # Usage
//!
//! ```rust
//! use encoder_core::{QuadratureDecoder, EncoderConfig, EncoderEvent};
//!
//! let mut decoder = QuadratureDecoder::new(EncoderConfig::default());
//!
//! // Feed A/B samples from your platform's signal acquisition
//! if let Some(event) = decoder.update(true, false) {
//!     match event {
//!         EncoderEvent::RotateRight => { /* brightness up */ }
//!         EncoderEvent::RotateLeft  => { /* brightness down */ }
//!     }
//! }
//! ```
//!
//! # Platform implementations
//!
//! - [`encoder-rp`] — RP2350 implementation using PIO
//!
//! # Features
//!
//! - `defmt` — enables [`defmt::Format`] on [`EncoderEvent`]
//! - `switch` — enables [`EncoderEvent::SwitchPress`] variant

#![no_std]

/// Number of quadrature transitions required to fire one event.
/// Higher = less sensitive. Default: 128 (tuned for 128 PPR encoders).
const DEFAULT_STEPS_PER_EVENT: i32 = 128;

const INVALID: i8 = -4;

/// Quadrature decoder truth table.
///
/// Index = `(prev << 2) | current`, where `prev` and `current` are
/// 2-bit A/B Gray code states read from the encoder.
///
/// # State Encoding
///
/// ```text
///  A | B | Value
/// ---|---|------
///  0 | 0 |  0
///  0 | 1 |  1
///  1 | 0 |  2
///  1 | 1 |  3
/// ```
///
/// # Truth Table
///
/// ```text
///  idx | prev | curr | meaning      | delta
/// -----|------|------|--------------|-------
///    0 | 0 0  | 0 0  | no movement  |  0
///    1 | 0 0  | 0 1  | CCW          | -1
///    2 | 0 0  | 1 0  | CW           | +1
///    3 | 0 0  | 1 1  | invalid      | -4
///    4 | 0 1  | 0 0  | CW           | +1
///    5 | 0 1  | 0 1  | no movement  |  0
///    6 | 0 1  | 1 0  | invalid      | -4
///    7 | 0 1  | 1 1  | CCW          | -1
///    8 | 1 0  | 0 0  | CCW          | -1
///    9 | 1 0  | 0 1  | invalid      | -4
///   10 | 1 0  | 1 0  | no movement  |  0
///   11 | 1 0  | 1 1  | CW           | +1
///   12 | 1 1  | 0 0  | invalid      | -4
///   13 | 1 1  | 0 1  | CW           | +1
///   14 | 1 1  | 1 0  | CCW          | -1
///   15 | 1 1  | 1 1  | no movement  |  0
/// ```
///
/// Invalid entries (-4) represent transitions where both bits changed
/// simultaneously, which is physically impossible in a healthy quadrature
/// signal and indicates noise or signal integrity issues.
#[rustfmt::skip]
const DIRECTION_TABLE: [i8; 16] = [
     0, -1,  1, INVALID,
     1,  0, INVALID, -1,
    -1, INVALID,  0,  1,
    INVALID,  1, -1,  0,
];

/// Events produced by the encoder.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum EncoderEvent {
    RotateLeft,
    RotateRight,
    #[cfg(feature = "switch")]
    SwitchPress,
}

/// Configuration for the quadrature decoder.
#[derive(Debug, Clone, Copy)]
pub struct EncoderConfig {
    /// Number of quadrature transitions required to fire one event.
    /// Higher = less sensitive. Default: 128.
    pub steps_per_event: i32,
}

impl Default for EncoderConfig {
    fn default() -> Self {
        Self {
            steps_per_event: DEFAULT_STEPS_PER_EVENT,
        }
    }
}

/// Platform-agnostic quadrature decoder.
///
/// Feed A/B state updates via [`Self::update`] and it returns
/// an [`EncoderEvent`] when the sensitivity threshold is crossed.
///
/// Compatible with any standard A/B quadrature encoder.
/// Tested with Cooka CS19D128B (128 PPR, detentless, magnetic).
///
/// # Example
/// ```
/// let mut decoder = QuadratureDecoder::new(EncoderConfig::default());
/// if let Some(event) = decoder.update(true, false) {
///     // handle event
/// }
/// ```
pub struct QuadratureDecoder {
    config: EncoderConfig,
    prev: u8,
    position: i32,
}

impl QuadratureDecoder {
    pub fn new(config: EncoderConfig) -> Self {
        Self {
            config,
            prev: 0,
            position: 0,
        }
    }

    /// Feed a new A/B sample.
    ///
    /// Returns `Some(event)` when the transition threshold is crossed,
    /// `None` otherwise. Invalid transitions (both bits changing
    /// simultaneously) are silently ignored.
    pub fn update(&mut self, a: bool, b: bool) -> Option<EncoderEvent> {
        let current = ((a as u8) << 1) | (b as u8);
        let idx = ((self.prev << 2) | current) as usize;
        let delta = DIRECTION_TABLE[idx];

        self.prev = current;

        if delta == INVALID {
            return None;
        }

        self.position += delta as i32;

        if self.position >= self.config.steps_per_event {
            self.position = 0;
            Some(EncoderEvent::RotateRight)
        } else if self.position <= -self.config.steps_per_event {
            self.position = 0;
            Some(EncoderEvent::RotateLeft)
        } else {
            None
        }
    }
}
