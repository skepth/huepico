// Cooka CS19D128B - Magnetic Rotary Encoder, 128 P/R (Quadrature) w/ Switch.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_rp::{
    Peri, bind_interrupts,
    gpio::{Input, Pull},
    peripherals::{PIN_19, PIN_20, PIO0},
    pio::{Config, InterruptHandler, Pio},
};
use embassy_sync::{blocking_mutex::raw::ThreadModeRawMutex, channel::Channel};
use embassy_time::{Duration, Timer};
use fixed::types::U24F8;
use pio::pio_asm;
use {defmt_rtt as _, panic_probe as _};

/// 128 PPR encoder, 4 transitions per cycle = 512 transitions/rev.
/// 128 steps = ~4 events per revolution, tunable for feel.
const STEPS_PER_EVENT: i32 = 128;

// States for A & B.
//  A | B
// ---|---
//  0 | 0
//  0 | 1
//  1 | 1
//  1 | 0
//
// States for Previous And Current A & B.
//    0: 0000 -> 0  -  No Rotation =  0,
//    1: 0001 -> 1  -  CCW         = -1,
//    2: 0010 -> 2  -  CW          =  1,
//    3: 0011 -> 3  -  INVALID     = -4,
//
//    4: 0100 -> 4  -  CW          =  1,
//    5: 0101 -> 5  -  No Rotation =  0,
//    6: 0110 -> 6  -  INVALID     = -4,
//    7: 0111 -> 7  -  CCW         = -1,
//
//    8: 1000 -> 8  -  CCW         = -1,
//    9: 1001 -> 9  -  INVALID     = -4,
//   10: 1010 -> 10 - No Rotation  =  0,
//   11: 1011 -> 11 - CW           =  1,
//
//   12: 1100 -> 12 - INVALID      = -4,
//   13: 1101 -> 13 - CW           =  1,
//   14: 1110 -> 14 - CCW          = -1,
//   15: 1111 -> 15 - No Rotation  =  0,
//

/// Quadrature decoder truth table.
/// Index = (prev << 2) | current, where prev/current are 2-bit A/B Gray code states.
/// Values: 1 = CW, -1 = CCW, 0 = no movement, INVALID_READING = impossible transition.
const INVALID_READING: i8 = -4;

#[rustfmt::skip]
const DIRECTION_TABLE: [i8; 16] = [
    0, -1, 1, INVALID_READING,
    1, 0, INVALID_READING, -1,
    -1, INVALID_READING, 0, 1,
    INVALID_READING, 1, -1, 0,
];

enum Event {
    SwitchPress,
    RotateLeft,
    RotateRight,
}

static ENCODER_STATE: Channel<ThreadModeRawMutex, Event, 10> = Channel::new();

bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => InterruptHandler<PIO0>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // ENCODER PUSH BUTTON
    let switch = Input::new(p.PIN_16, Pull::Up);

    _spawner
        .spawn(quadrature_task(p.PIO0, p.PIN_19, p.PIN_20))
        .unwrap();
    _spawner.spawn(switch_press(switch)).unwrap();
    _spawner.spawn(read_events()).unwrap();

    #[cfg(debug_assertions)]
    _spawner.spawn(print_events_queue()).unwrap();
}

#[embassy_executor::task]
async fn quadrature_task(
    pio: Peri<'static, PIO0>,
    pin_a: Peri<'static, PIN_19>,
    pin_b: Peri<'static, PIN_20>,
) {
    let program = quadrature_program();

    let Pio {
        mut common,
        mut sm0,
        ..
    } = Pio::new(pio, Irqs);
    let mut cfg = Config::default();

    // Map A and B to consecutive PIO pins
    let pin_a = common.make_pio_pin(pin_a);
    let pin_b = common.make_pio_pin(pin_b);

    cfg.set_in_pins(&[&pin_a, &pin_b]);
    cfg.use_program(&common.load_program(&program), &[]);

    // Run fast - PIO clock speed at ~100kHz.
    cfg.clock_divider = U24F8::from_num(1250u32);

    sm0.set_config(&cfg);
    sm0.set_enable(true);

    let mut prev: u8 = 0;
    let mut position: i32 = 0;

    loop {
        let raw = sm0.rx().wait_pull().await;
        let raw_bits = ((raw >> 30) & 0b11) as u8;
        let current = ((raw_bits & 0b01) << 1) | ((raw_bits & 0b10) >> 1);

        let idx = ((prev << 2) | current) as usize;
        let delta = DIRECTION_TABLE[idx];

        prev = current;

        if delta == INVALID_READING {
            continue;
        }

        position += delta as i32;

        #[cfg(debug_assertions)]
        defmt::info!(
            "raw: {:032b}, current: {}, delta: {}, position: {}",
            raw,
            current,
            delta,
            position
        );

        if position >= STEPS_PER_EVENT {
            position = 0;
            ENCODER_STATE.send(Event::RotateRight).await;
        } else if position <= -STEPS_PER_EVENT {
            position = 0;
            ENCODER_STATE.send(Event::RotateLeft).await;
        }
    }
}

#[embassy_executor::task]
async fn switch_press(mut switch: Input<'static>) {
    loop {
        switch.wait_for_falling_edge().await;
        debounce_wait(50).await;

        if switch.is_low() {
            switch.wait_for_high().await;
            debounce_wait(50).await;

            if switch.is_high() {
                ENCODER_STATE.send(Event::SwitchPress).await;
            }
        }
    }
}

#[embassy_executor::task]
async fn read_events() {
    loop {
        let event = ENCODER_STATE.receive().await;

        match event {
            Event::SwitchPress => {
                defmt::info!("SWITCH PRESSED!");
            }
            Event::RotateLeft => {
                defmt::info!("ROTATE LEFT!");
            }
            Event::RotateRight => {
                defmt::info!("ROTATE RIGHT!");
            }
        }
    }
}

#[cfg(debug_assertions)]
#[embassy_executor::task]
async fn print_events_queue() {
    loop {
        let len = ENCODER_STATE.len();
        defmt::info!("Event Queue Size: {}", len);
        debounce_wait(1000).await;
    }
}

// Helpers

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

async fn debounce_wait(millis: u64) {
    Timer::after(Duration::from_millis(millis)).await;
}
