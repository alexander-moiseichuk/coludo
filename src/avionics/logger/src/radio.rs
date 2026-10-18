//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The beacon after the flight (doc/specs/logger.md "The beacon and its page"): an open access point
//! **`glider_logger`** on **channel 9** at the highest TX power (crates/beacon `esp` clamps 21 dBm to the C6's
//! ceiling). It comes up at the first stillness after a launch (main.rs), stays on the air its first 5 minutes, then
//! 60 s on, 60 s silent, and is kept on while a phone is joined: the operator's bench test (2026-10-18) took minutes
//! to find it when it waited for the flight's complete minute and then ran 60/60 at once. It is the glider's captive portal:
//! 192.168.4.1, every DNS name answered with it, every path redirected to the page (crates/logger `page`).
//!
//! The Wi-Fi driver is made the first time the beacon goes on: a logger that never flew never starts its radio.

use std::sync::{Arc, Mutex, PoisonError};
use std::time::Instant;

use beacon::Radio;
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::modem::Modem;
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_svc::http::server::{Configuration as HttpConfiguration, EspHttpServer};
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::wifi::{BlockingWifi, EspWifi};
use logger::position::Summary;

/// The access point's name.
pub const SSID: &str = "glider_logger";

/// Its channel.
const CHANNEL: u8 = 9;

/// Its TX cap, dBm: the most the driver takes; IDF holds the C6 at its own ceiling.
const POWER_DBM: u8 = 21;

/// Seconds on the air, then silent.
const ON_S: u32 = 60;
const OFF_S: u32 = 60;

/// The first stretch on the air, seconds: the searcher's best chance, before the cycle saves the battery.
const FIRST_ON_S: u32 = 300;

/// The DNS responder's priority: below the sampling loop.
const DNS_PRIORITY: u8 = 2;

/// What the page shows: the boot, the flight's summary, and a note (a summary read back after a reset).
pub type Shown = Arc<Mutex<(u32, Summary, Option<String>)>>;

/// The beacon.
pub struct Beacon {
    /// What the Wi-Fi driver is made from, the first time the beacon goes on.
    parts: Option<(Modem<'static>, EspSystemEventLoop, Option<EspDefaultNvsPartition>)>,
    /// The Wi-Fi driver, once made.
    wifi: Option<BlockingWifi<EspWifi<'static>>>,
    /// The page server, once started.
    server: Option<EspHttpServer<'static>>,
    /// The page's figures.
    shown: Shown,
    /// Wanted on (its cycle runs).
    wanted: bool,
    /// In its first stretch on the air ([`FIRST_ON_S`]).
    first: bool,
    /// On the air now.
    on: bool,
    /// When it last went on the air, or silent.
    since: Instant,
}

impl Beacon {
    /// Off; the Wi-Fi driver is made from `modem`, `event_loop` and `nvs` when it first goes on. The page reads
    /// `shown`.
    pub fn new(
        modem: Modem<'static>,
        event_loop: EspSystemEventLoop,
        nvs: Option<EspDefaultNvsPartition>,
        shown: Shown,
    ) -> Beacon {
        Beacon {
            parts: Some((modem, event_loop, nvs)),
            wifi: None,
            server: None,
            shown,
            wanted: false,
            first: false,
            on: false,
            since: Instant::now(),
        }
    }

    /// The radio this beacon runs.
    fn radio() -> Radio {
        Radio {
            ssid: SSID.to_string(),
            password: String::new(),
            channel: CHANNEL,
            power_dbm: POWER_DBM,
            on_s: ON_S,
            off_s: OFF_S,
        }
    }

    /// The beacon wanted on (its cycle starts with the air) or off.
    pub fn want(&mut self, on: bool) {
        if on && !self.wanted {
            self.wanted = true;
            self.first = true;
            self.start();
        } else if !on && self.wanted {
            self.wanted = false;
            if self.on {
                self.stop("turned off");
            }
        }
    }

    /// Whether it is wanted on (its cycle runs).
    pub fn wanted(&self) -> bool {
        self.wanted
    }

    /// Whether it is on the air now.
    pub fn on_air(&self) -> bool {
        self.on
    }

    /// The cycle, called from the sampling loop: silent after [`ON_S`] ([`FIRST_ON_S`] the first time) unless a
    /// phone is joined, on again after [`OFF_S`].
    pub fn step(&mut self) {
        if !self.wanted {
            return;
        }
        let elapsed = self.since.elapsed().as_secs();
        let on_for = if self.first { FIRST_ON_S } else { ON_S };
        if self.on && elapsed >= u64::from(on_for) && !self.phone_joined() {
            self.first = false;
            self.stop("silent for its cycle");
        } else if !self.on && elapsed >= u64::from(OFF_S) {
            self.start();
        }
    }

    /// Whether a phone is joined now.
    fn phone_joined(&self) -> bool {
        let mut stations = esp_idf_svc::sys::wifi_sta_list_t::default();
        // SAFETY: a plain driver query on the started access point, into a list it fills.
        let listed = unsafe { esp_idf_svc::sys::esp_wifi_ap_get_sta_list(&mut stations) };
        listed == esp_idf_svc::sys::ESP_OK && stations.num > 0
    }

    /// On the air, the page served (the server and the DNS responder start once).
    fn start(&mut self) {
        self.since = Instant::now();
        match self.bring_up() {
            Ok(()) => {
                self.on = true;
                log::info!(
                    "beacon :: {SSID} on channel {CHANNEL}, on {} s, then {ON_S} s on / {OFF_S} s silent",
                    if self.first { FIRST_ON_S } else { ON_S }
                );
            }
            // tried again after the silence, as if it had run: one that never starts must not spin
            Err(error) => log::warn!("beacon :: {SSID} did not start: {error}"),
        }
    }

    /// [`Beacon::start`]'s driver work.
    fn bring_up(&mut self) -> anyhow::Result<()> {
        if self.wifi.is_none() {
            let (modem, event_loop, nvs) = self
                .parts
                .take()
                .ok_or_else(|| anyhow::anyhow!("the Wi-Fi driver failed before"))?;
            let driver = EspWifi::new(modem, event_loop.clone(), nvs)?;
            self.wifi = Some(BlockingWifi::wrap(driver, event_loop)?);
        }
        let wifi = self.wifi.as_mut().expect("made above");
        beacon::esp::start(wifi, &Beacon::radio())?;
        if self.server.is_none() {
            beacon::esp::spawn_dns(ThreadSpawnConfiguration {
                priority: DNS_PRIORITY,
                ..Default::default()
            })?;
            let shown = self.shown.clone();
            self.server = Some(beacon::esp::serve(HttpConfiguration::default(), move || {
                let shown = shown.lock().unwrap_or_else(PoisonError::into_inner);
                let (boot, summary, note) = &*shown;
                logger::page::page(SSID, *boot, summary, note.as_deref())
            })?);
        }
        Ok(())
    }

    /// Off the air, for `why`.
    fn stop(&mut self, why: &str) {
        self.on = false;
        self.since = Instant::now();
        if let Some(wifi) = self.wifi.as_mut()
            && let Err(error) = wifi.stop()
        {
            log::warn!("beacon :: did not stop: {error}");
        }
        log::info!("beacon :: off the air: {why}");
    }
}
