#![no_std]
#![no_main]

use atat::{
    AtatCmd, AtatIngress, AtatResp, DefaultDigester, Error, Ingress, InternalError, ResponseSlot,
    UrcChannel,
    asynch::{AtatClient, Client},
    atat_derive::{AtatCmd, AtatEnum, AtatResp, AtatUrc},
};
use embassy_executor::Spawner;
use embassy_futures::join::join3;
use embassy_rp::{
    bind_interrupts,
    peripherals::UART1,
    uart::{BufferedInterruptHandler, BufferedUart, Config as UartConfig},
};
use embassy_time::{Duration, Timer};
use heapless::String;
use static_cell::StaticCell;
use {defmt_rtt as _, panic_probe as _};

// --- commands & responses ------------------------------------------------

// Manual impl (not derived) so we control the exact bytes on the wire.
// atat's derive emits only `\r` as terminator; ESP-AT requires `\r\n`.

#[derive(Clone, AtatResp)]
pub struct NoResponse;

#[derive(Clone, AtatCmd)]
#[at_cmd("", NoResponse)]
pub struct At;

#[derive(Clone, Copy, Debug, PartialEq, AtatEnum, defmt::Format)]
#[at_enum(u8)]
pub enum CwMode {
    Null = 0,
    Station = 1,
    SoftAP = 2,
    SoftAPandStation = 3,
}

#[derive(Clone, Copy, Debug, PartialEq, AtatEnum, defmt::Format)]
#[at_enum(u8)]
pub enum WifiState {
    NotStartedConnection = 0,
    ConnectedButNoIPv4 = 1,
    ConnectedAndGotIPv4 = 2,
    ConnectingOrReconnecting = 3,
    Disconnected = 4,
}

#[derive(Clone, AtatCmd)]
#[at_cmd("+CWMODE?", GetCwModeResponse)]
pub struct GetCwMode;

#[derive(Clone, AtatResp)]
pub struct GetCwModeResponse {
    #[at_arg(position = 0)]
    pub mode: CwMode,
}

#[derive(Clone, AtatCmd)]
#[at_cmd("+CWMODE", NoResponse, timeout_ms = 5000)]
pub struct SetCwMode {
    #[at_arg(position = 0)]
    pub mode: CwMode,

    #[at_arg(position = 1)]
    pub auto_connect: Option<bool>,
}

//  AT+CWSTATE: Query the Wi-Fi state and Wi-Fi information
#[derive(Clone, AtatCmd)]
#[at_cmd("+CWSTATE?", GetCwStateResponse)]
pub struct GetCwState;

#[derive(Clone, AtatResp)]
pub struct GetCwStateResponse {
    #[at_arg(position = 0)]
    pub state: WifiState,

    #[at_arg(position = 1)]
    pub ssid: String<64>,
}

#[derive(Clone, AtatCmd)]
#[at_cmd("+CWJAP", NoResponse, timeout_ms = 20_000)]
pub struct JoinAp {
    #[at_arg(position = 0)]
    pub ssid: String<32>,

    #[at_arg(position = 1)]
    pub password: String<32>,
}

#[derive(Clone, AtatCmd)]
#[at_cmd("+CWQAP", NoResponse, MAX_TIMEOUT_MS = 20_000)]
pub struct DisconnectAp;

#[derive(Clone, AtatCmd)]
#[at_cmd("+RESTORE", NoResponse, MAX_TIMEOUT_MS = 20_000)]
pub struct FactoryReset;

// =========================================================================
// Custom Derive Commands
// =========================================================================
#[derive(Clone, Debug)]
pub struct HttpcGet<'a> {
    pub url: &'a str,
}

#[derive(Clone)]
pub struct HttpcGetResponse {
    pub size: u16,
    pub data: heapless::Vec<u8, 1024>,
}
impl AtatResp for HttpcGetResponse {}

impl<'a> AtatCmd for HttpcGet<'a> {
    type Response = HttpcGetResponse;
    const MAX_LEN: usize = 256;
    const MAX_TIMEOUT_MS: u32 = 30_000;

    fn write(&self, buf: &mut [u8]) -> usize {
        let prefix = b"AT+HTTPCGET=\"";
        let suffix = b"\"\r\n";
        let url = self.url.as_bytes();

        let mut n = 0;
        buf[n..n + prefix.len()].copy_from_slice(prefix);
        n += prefix.len();
        buf[n..n + url.len()].copy_from_slice(url);
        n += url.len();
        buf[n..n + suffix.len()].copy_from_slice(suffix);
        n += suffix.len();
        n
    }
    fn parse(&self, resp: Result<&[u8], InternalError>) -> Result<Self::Response, Error> {
        let body = resp.map_err(Error::from)?;

        // atat sometimes strips trailing CRLF from the response body, so
        // `size` may exceed the actual remaining bytes by 1-2. Clamp instead
        // of erroring.

        let prefix = b"+HTTPCGET:";
        let start = body
            .windows(prefix.len())
            .position(|w| w == prefix)
            .ok_or(Error::Parse)?
            + prefix.len();

        let rest = &body[start..];
        let comma = rest.iter().position(|&b| b == b',').ok_or(Error::Parse)?;

        let size_str = core::str::from_utf8(&rest[..comma]).map_err(|_| Error::Parse)?;
        let size: u16 = size_str.parse().map_err(|_| Error::Parse)?;

        let data_start = comma + 1;
        let data_end = (data_start + size as usize).min(rest.len()); // <-- clamp

        let mut data = heapless::Vec::new();
        data.extend_from_slice(&rest[data_start..data_end])
            .map_err(|_| Error::Parse)?;

        Ok(HttpcGetResponse { size, data })
    }
}

// =========================================================================
// URCs
// =========================================================================
//
// These prefixes are routed to the URC channel instead of the command
// response body. Without them, ESP-AT's `WIFI CONNECTED` / `WIFI GOT IP`
// info lines land inside CWJAP's response and break NoResponse parsing.

// #[derive(Clone, AtatResp)]
// pub struct Ready;

// #[derive(Clone, AtatResp)]
// pub struct WifiConnected;

// #[derive(Clone, AtatResp)]
// pub struct WifiGotIp;

// #[derive(Clone, AtatResp)]
// pub struct WifiDisconnect;

#[derive(Clone, AtatUrc)]
pub enum Urc {
    #[at_urc("ready")]
    Ready,
    #[at_urc("WIFI CONNECTED")]
    WifiConnected,
    #[at_urc("WIFI GOT IP")]
    WifiGotIp,
    #[at_urc("WIFI DISCONNECT")]
    WifiDisconnect,
}

// --- constants -----------------------------------------------------------

const INGRESS_BUF_SIZE: usize = 2048;
const URC_CAPACITY: usize = 8;
const URC_SUBSCRIBERS: usize = 1;

bind_interrupts!(struct Irqs {
    UART1_IRQ => BufferedInterruptHandler<UART1>;
});

// --- main ----------------------------------------------------------------

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let ssid: String<32> = String::try_from("xxxxx").unwrap();
    let password: String<32> = String::try_from("xxxxxx").unwrap();

    let p = embassy_rp::init(Default::default());

    let mut uart_config = UartConfig::default();
    uart_config.baudrate = 115200;

    static TX_BUF: StaticCell<[u8; 1024]> = StaticCell::new();
    static RX_BUF: StaticCell<[u8; 2048]> = StaticCell::new();

    let uart = BufferedUart::new(
        p.UART1,
        p.PIN_4, // RP2350 TX -> ESP32-C3 RX (GPIO6)
        p.PIN_5, // RP2350 RX <- ESP32-C3 TX (GPIO7)
        Irqs,
        TX_BUF.init([0; 1024]),
        RX_BUF.init([0; 2048]),
        uart_config,
    );
    let (writer, mut reader) = uart.split();

    static RES_SLOT: ResponseSlot<INGRESS_BUF_SIZE> = ResponseSlot::new();
    static URC_CHANNEL: UrcChannel<Urc, URC_CAPACITY, URC_SUBSCRIBERS> = UrcChannel::new();
    static INGRESS_BUF: StaticCell<[u8; INGRESS_BUF_SIZE]> = StaticCell::new();

    let mut ingress = Ingress::new(
        DefaultDigester::<Urc>::default(),
        INGRESS_BUF.init([0; INGRESS_BUF_SIZE]),
        &RES_SLOT,
        &URC_CHANNEL,
    );

    static CLIENT_BUF: StaticCell<[u8; 1024]> = StaticCell::new();
    let mut client = Client::new(
        writer,
        &RES_SLOT,
        CLIENT_BUF.init([0; 1024]),
        atat::Config::default(),
    );

    let ingress_fut = async {
        ingress.read_from(&mut reader).await;
    };

    let client_fut = async {
        // ESP-AT needs ~1.5-2s after boot before it answers.
        Timer::after(Duration::from_secs(2)).await;

        defmt::info!("Sending AT...");
        match client.send(&EspAt(At)).await {
            Ok(_) => defmt::info!("AT -> OK"),
            Err(e) => defmt::warn!("AT failed: {:?}", defmt::Debug2Format(&e)),
        }
        Timer::after(Duration::from_secs(1)).await;

        defmt::info!("Sending AT+CWMODE?");
        match client.send(&EspAt(GetCwMode)).await {
            Ok(r) => {
                defmt::info!("RX CWMODE: {}", r.mode);

                if r.mode != CwMode::Station {
                    {
                        match client
                            .send(&EspAt(SetCwMode {
                                mode: CwMode::Station,
                                auto_connect: Some(true),
                            }))
                            .await
                        {
                            Ok(_) => defmt::info!("Set to Station Mode"),
                            Err(e) => defmt::warn!("AT failed: {:?}", defmt::Debug2Format(&e)),
                        }
                    }
                }
            }
            Err(e) => defmt::warn!("AT failed: {:?}", defmt::Debug2Format(&e)),
        }
        Timer::after(Duration::from_secs(1)).await;

        match client.send(&EspAt(GetCwState)).await {
            Ok(r) => defmt::info!("RX WiFi State: {}; SSID: {}", r.state, r.ssid.as_str()),
            Err(e) => defmt::warn!("CWSTATE: {:?}", defmt::Debug2Format(&e)),
        }
        Timer::after(Duration::from_secs(1)).await;

        match client
            .send(&EspAt(JoinAp {
                ssid: ssid,
                password: password,
            }))
            .await
        {
            Ok(_) => {
                defmt::info!("Joined AP!");
            }
            Err(atat::Error::Timeout) => defmt::warn!("CWJAP: modem silent (link/power issue)"),
            Err(atat::Error::Error) => {
                defmt::warn!("CWJAP: ERROR (wrong password, bad SSID, etc.)")
            }
            Err(atat::Error::Parse) => defmt::warn!("CWJAP: response didn't parse"),
            Err(atat::Error::InvalidResponse) => defmt::warn!("CWJAP: unexpected response shape"),
            Err(e) => defmt::warn!("CWJAP: other: {:?}", defmt::Debug2Format(&e)),
        }
        Timer::after(Duration::from_secs(5)).await;

        // match client.send(&EspAt(DisconnectAp)).await {
        //     Ok(_) => defmt::info!("Disconnected from AP!"),
        //     Err(e) => defmt::warn!("RESTORE: {:?}", defmt::Debug2Format(&e)),
        // }

        match client
            .send(&HttpcGet {
                url: "http://httpbin.org/ip",
            })
            .await
        {
            Ok(r) => defmt::info!("HTTP {}B: {:a}", r.size, r.data.as_slice()),
            Err(e) => defmt::warn!("HTTPCGET: {:?}", defmt::Debug2Format(&e)),
        }

        loop {}
    };

    // Inside main, after `client_fut` is defined, add:
    let urc_fut = async {
        let mut sub = URC_CHANNEL.subscribe().unwrap();
        loop {
            let urc = sub.next_message_pure().await;
            match urc {
                Urc::Ready => defmt::info!("URC: ready"),
                Urc::WifiConnected => defmt::info!("URC: WIFI CONNECTED"),
                Urc::WifiGotIp => defmt::info!("URC: WIFI GOT IP"),
                Urc::WifiDisconnect => defmt::info!("URC: WIFI DISCONNECT"),
            }
        }
    };

    join3(ingress_fut, client_fut, urc_fut).await;
}

/// Wraps any derived AtatCmd and appends `\n` so the command line ends
/// in `\r\n` (ESP-AT requirement). atat's derive emits only `\r`.
#[derive(Clone, Debug)]
pub struct EspAt<C>(pub C);

impl<C: AtatCmd> AtatCmd for EspAt<C> {
    type Response = C::Response;

    const MAX_LEN: usize = C::MAX_LEN + 1;
    const MAX_TIMEOUT_MS: u32 = C::MAX_TIMEOUT_MS;
    const CAN_ABORT: bool = C::CAN_ABORT;
    const ATTEMPTS: u8 = C::ATTEMPTS;
    const REATTEMPT_ON_PARSE_ERR: bool = C::REATTEMPT_ON_PARSE_ERR;
    const EXPECTS_RESPONSE_CODE: bool = C::EXPECTS_RESPONSE_CODE;

    fn write(&self, buf: &mut [u8]) -> usize {
        let n = self.0.write(buf);
        buf[n] = b'\n';
        n + 1
    }

    fn parse(&self, resp: Result<&[u8], InternalError>) -> Result<Self::Response, Error> {
        self.0.parse(resp)
    }
}
