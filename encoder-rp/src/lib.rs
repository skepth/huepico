//! # encoder-rp
//!
//! RP2350 PIO implementation of the quadrature encoder driver.
//!
//! This crate provides the RP2350-specific implementation of the
//! quadrature encoder driver using the PIO state machine for
//! hardware-accelerated signal acquisition.
//!
//! # Usage
//!
//! ```rust
//! let rx = Encoder::new()
//!     .with_sensitivity(128)
//!     .start(&spawner, p.PIO0, p.PIN_19, p.PIN_20);
//!
//! // In your task
//! match rx.receive().await {
//!     EncoderEvent::RotateRight => { /* brightness up */ }
//!     EncoderEvent::RotateLeft  => { /* brightness down */ }
//! }
//! ```
//!
//! # Features
//!
//! - `defmt` — enables defmt logging and [`defmt::Format`] on [`EncoderEvent`]
//! - `switch` — enables switch/button support via [`EncoderEvent::SwitchPress`]

#![no_std]

use embassy_executor::Spawner;
use embassy_rp::{
    bind_interrupts,
    gpio::{Input, Pull},
    peripherals::{PIN_16, PIN_19, PIN_20, PIO0},
    pio::{Config, InterruptHandler, Pio},
    Peri,
};
use embassy_sync::{
    blocking_mutex::raw::ThreadModeRawMutex,
    channel::{Channel, Receiver},
};
use embassy_time::{Duration, Timer};
use encoder_core::{EncoderConfig, EncoderEvent, QuadratureDecoder};
use fixed::types::U24F8;
use pio::pio_asm;

static CHANNEL: Channel<ThreadModeRawMutex, EncoderEvent, 10> = Channel::new();

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => InterruptHandler<PIO0>;
});

/// RP2350 quadrature encoder driver.
///
/// Uses the PIO state machine for hardware-accelerated signal acquisition.
/// Construct with [`Encoder::new`], configure with builder methods,
/// then call [`Encoder::start`] to spawn the driver task and get a receiver.
pub struct Encoder {
    config: EncoderConfig,
}

impl Encoder {
    /// Create a new encoder with default configuration.
    pub fn new() -> Self {
        Self {
            config: EncoderConfig::default(),
        }
    }

    /// Set the number of quadrature transitions required to fire one event.
    /// Higher = less sensitive. Default: 128 (tuned for 128 PPR encoders).
    pub fn with_sensitivity(mut self, steps_per_event: i32) -> Self {
        self.config.steps_per_event = steps_per_event;
        self
    }

    /// Start the encoder driver and return a receiver for events.
    ///
    /// Spawns the internal PIO driver task. The returned [`Receiver`] can
    /// be passed to any task that needs to consume encoder events.
    pub fn start(
        self,
        spawner: &Spawner,
        pio: Peri<'static, PIO0>,
        pin_a: Peri<'static, PIN_19>,
        pin_b: Peri<'static, PIN_20>,
    ) -> Receiver<'static, ThreadModeRawMutex, EncoderEvent, 10> {
        spawner
            .spawn(encoder_task(pio, pin_a, pin_b, self.config))
            .unwrap();
        CHANNEL.receiver()
    }

    /// Start the encoder driver with switch support and return a receiver for events.
    ///
    /// Spawns both the PIO driver task and the switch debounce task.
    #[cfg(feature = "switch")]
    pub fn start_with_switch(
        self,
        spawner: &Spawner,
        pio: Peri<'static, PIO0>,
        pin_a: Peri<'static, PIN_19>,
        pin_b: Peri<'static, PIN_20>,
        switch: Peri<'static, PIN_16>,
    ) -> Receiver<'static, ThreadModeRawMutex, EncoderEvent, 10> {
        let switch = Input::new(switch, Pull::Up);
        spawner
            .spawn(encoder_task(pio, pin_a, pin_b, self.config))
            .unwrap();
        spawner.spawn(switch_task(switch)).unwrap();
        CHANNEL.receiver()
    }
}

impl Default for Encoder {
    fn default() -> Self {
        Self::new()
    }
}

fn quadrature_program() -> pio::Program<32> {
    pio_asm!(
        "
        in pins, 2
        mov y, isr
        wrap_top:
        .wrap_target
            in pins, 2
            mov x, isr
            jmp x!=y, changed
            jmp wrap_top
        changed:
            push noblock
            mov y, x
        .wrap
        "
    )
    .program
}

#[embassy_executor::task]
async fn encoder_task(
    pio: Peri<'static, PIO0>,
    pin_a: Peri<'static, PIN_19>,
    pin_b: Peri<'static, PIN_20>,
    config: EncoderConfig,
) {
    let program = quadrature_program();

    let Pio {
        mut common,
        mut sm0,
        ..
    } = Pio::new(pio, Irqs);

    let mut cfg = Config::default();

    let pin_a = common.make_pio_pin(pin_a);
    let pin_b = common.make_pio_pin(pin_b);

    cfg.set_in_pins(&[&pin_a, &pin_b]);
    cfg.use_program(&common.load_program(&program), &[]);
    cfg.clock_divider = U24F8::from_num(1250u32); // ~100kHz

    sm0.set_config(&cfg);
    sm0.set_enable(true);

    let mut decoder = QuadratureDecoder::new(config);

    loop {
        let raw = sm0.rx().wait_pull().await;
        let raw_bits = ((raw >> 30) & 0b11) as u8;

        // Swap bits to correct for physical wiring order
        let a = (raw_bits & 0b01) != 0;
        let b = (raw_bits & 0b10) != 0;

        if let Some(event) = decoder.update(a, b) {
            CHANNEL.send(event).await;
        }

        #[cfg(feature = "defmt")]
        defmt::debug!("raw: {:032b}, a: {}, b: {}", raw, a, b);
    }
}

#[cfg(feature = "switch")]
#[embassy_executor::task]
async fn switch_task(mut switch: Input<'static>) {
    loop {
        switch.wait_for_falling_edge().await;
        Timer::after(Duration::from_millis(50)).await;

        if switch.is_low() {
            switch.wait_for_high().await;
            Timer::after(Duration::from_millis(50)).await;

            if switch.is_high() {
                CHANNEL.send(EncoderEvent::SwitchPress).await;
            }
        }
    }
}
