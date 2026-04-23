#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_sync::{blocking_mutex::raw::ThreadModeRawMutex, channel::Receiver};
use encoder_core::EncoderEvent;
use encoder_rp::Encoder;
use {defmt_rtt as _, panic_probe as _};

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    let rx = Encoder::new()
        .with_sensitivity(128)
        // .start(&spawner, p.PIO0, p.PIN_19, p.PIN_20);
        .start_with_switch(&spawner, p.PIO0, p.PIN_19, p.PIN_20, p.PIN_16);

    spawner.spawn(hue_task(rx)).unwrap();
}

#[embassy_executor::task]
async fn hue_task(rx: Receiver<'static, ThreadModeRawMutex, EncoderEvent, 10>) {
    loop {
        match rx.receive().await {
            EncoderEvent::RotateRight => {
                defmt::info!("Brightness up");
                // TODO: send bri_inc to Hue via ESP32-C3
            }
            EncoderEvent::RotateLeft => {
                defmt::info!("Brightness down");
                // TODO: send bri_dec to Hue via ESP32-C3
            }
            #[cfg(feature = "switch")]
            EncoderEvent::SwitchPress => {
                defmt::info!("Toggle light");
                // TODO: send on/off toggle to Hue via ESP32-C3
            }
        }
    }
}
