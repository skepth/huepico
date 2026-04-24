#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_rp::{
    bind_interrupts,
    peripherals::UART1,
    uart::{BufferedInterruptHandler, BufferedUart, Config},
};
use embassy_time::{Duration, Timer};
use embedded_io_async::{Read, Write};
use static_cell::StaticCell;
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    UART1_IRQ => BufferedInterruptHandler<UART1>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // UART BUFFERS
    static TX_BUF: StaticCell<[u8; 1024]> = StaticCell::new();
    static RX_BUF: StaticCell<[u8; 2048]> = StaticCell::new();

    let mut config = Config::default();
    config.baudrate = 115200;

    let uart = BufferedUart::new(
        p.UART1,
        p.PIN_4, // Pico TX -> ESP32 RX (GPIO6)
        p.PIN_5, // Pico RX -> ESP32 TX (GPIO7)
        Irqs,
        TX_BUF.init([0; 1024]),
        RX_BUF.init([0; 2048]),
        config,
    );

    let (mut tx, mut rx) = uart.split();

    loop {
        // 1. Basic Sanity Check
        defmt::info!("--- Sending AT ---");
        tx.write_all(b"AT\r\n").await.unwrap();
        read_until_done(&mut rx).await;

        // 2. Get Version Information
        defmt::info!("--- Checking Version (AT+GMR) ---");
        tx.write_all(b"AT+GMR\r\n").await.unwrap();
        read_until_done(&mut rx).await;

        // 3. Set Station Mode
        defmt::info!("--- Setting Wi-Fi Mode: Station (AT+CWMODE=1) ---");
        tx.write_all(b"AT+CWMODE=1\r\n").await.unwrap();
        read_until_done(&mut rx).await;

        // 4. Scan for Access Points
        defmt::info!("--- Scanning for Wi-Fi Networks (AT+CWLAP) ---");
        tx.write_all(b"AT+CWLAP\r\n").await.unwrap();
        read_until_done(&mut rx).await;

        defmt::info!("Scan complete. Waiting 10 seconds...");
        Timer::after(Duration::from_secs(10)).await;
    }
}

/// Robust helper: Works with any type that implements the async Read trait.
/// This avoids the "lifetime argument" error entirely.
async fn read_until_done(rx: &mut impl Read) {
    let mut response_buffer = [0u8; 4096]; // Buffer for the full result
    let mut pos = 0;

    loop {
        match rx.read(&mut response_buffer[pos..]).await {
            Ok(0) => break,
            Ok(n) => {
                pos += n;
                let total_received = &response_buffer[..pos];

                // Only log when we find the end, or every 512 bytes
                // to avoid slowing down the UART driver
                if contains(total_received, b"OK\r\n") || contains(total_received, b"ERROR\r\n") {
                    // Print the whole thing at once at the end
                    defmt::info!("Full Response: {:a}", total_received);
                    break;
                }
            }
            Err(_e) => {
                // If an overrun happens, we should try to clear the error and continue
                // but for now, we'll log it.
                defmt::error!("UART Error (Likely Overrun). Try increasing RX_BUF.");
                break;
            }
        }

        if pos >= response_buffer.len() - 1 {
            defmt::warn!("Response buffer full! Truncating...");
            break;
        }
    }
}

fn contains(haystack: &[u8], needle: &[u8]) -> bool {
    haystack
        .windows(needle.len())
        .any(|window| window == needle)
}
