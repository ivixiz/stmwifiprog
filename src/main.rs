#![no_std]
#![no_main]

use core::{
    cell::RefCell,
    fmt::Write,
    sync::atomic::{AtomicU32, Ordering},
};
use cortex_m::{
    asm,
    interrupt::{free, Mutex},
    peripheral::{syst::SystClkSource, NVIC, SCB, SYST},
};
use cortex_m_rt::entry;
use embedded_hal_bus::spi::ExclusiveDevice;
use panic_halt as _;
use stm32g474::libbecn::{Action, ButtonLevel, EncButton, EncoderType, EngValue};
use stm32g474::gc9d01::{DisplayType, Fill, Gc9d01, Rgb, SpiInterface, TftInterface, WriteMode};
use stm32g4xx_hal::{
    gpio::{self, ExtiPin, Input, PinState, SignalEdge},
    prelude::*,
    pwr::{PwrExt, VoltageScale},
    rcc::{Config, PllConfig, PllMDiv, PllNMul, PllPDiv, PllQDiv, PllRDiv, PllSrc},
    serial::FullConfig,
    spi::{NoMiso, SpiExt, MODE_0},
    stm32::{self, interrupt, Interrupt},
    time::RateExtU32,
};

#[allow(dead_code)]
mod ssd1306;

// A 160x40 RGB565 framebuffer is 12.8 KiB and avoids single-pixel artifacts.
type Tft<IF> = Gc9d01<IF, { 160 * 40 }>;

struct DisplayDelay;

impl embedded_hal::delay::DelayNs for DisplayDelay {
    fn delay_ns(&mut self, ns: u32) {
        asm::delay((ns / 6).max(1));
    }
}

struct Display<IF: TftInterface> {
    tft: Tft<IF>,
    text_color: Rgb,
}

impl<IF: TftInterface> Display<IF> {
    fn new(interface: IF) -> Self {
        Self {
            tft: Gc9d01::new(interface, DisplayType::GC9D01_160x40),
            text_color: Rgb::WHITE,
        }
    }

    fn set_text_color(&mut self, color: Rgb) {
        self.text_color = color;
    }
    fn clear(&mut self) -> Result<(), IF::Error> { self.tft.clear(Rgb::BLACK) }
    fn home(&mut self) -> Result<(), IF::Error> { self.tft.home() }
    fn set_cursor(&mut self, x: i16, y: i16) -> Result<(), IF::Error> { self.tft.set_cursor(x, y) }
    fn set_scale(&mut self, scale: u8) -> Result<(), IF::Error> { self.tft.set_scale(scale) }
    fn invert_text(&mut self, on: bool) { self.tft.invert_text(on); }
    fn auto_println(&mut self, on: bool) { self.tft.auto_println(on); }
    fn set_text_mode(&mut self, mode: WriteMode) { self.tft.set_text_mode(mode); }
    fn print_char(&mut self, byte: u8) -> Result<(), IF::Error> { self.tft.print_char(byte, Rgb::WHITE) }
    fn print_str(&mut self, text: &str) -> Result<(), IF::Error> { self.tft.print_str(text, Rgb::WHITE) }
    fn update(&mut self) -> Result<(), IF::Error> { self.tft.update() }
    fn update_region(&mut self, x0: u8, y0: u8, x1: u8, y1: u8) -> Result<(), IF::Error> { self.tft.update_region(x0, y0, x1, y1) }
    fn set_contrast(&mut self, _contrast: u8) -> Result<(), IF::Error> { Ok(()) }
    fn invert_display(&mut self, on: bool) -> Result<(), IF::Error> { self.tft.invert_display(on) }
    fn flip_h(&mut self, on: bool) -> Result<(), IF::Error> { self.tft.flip_h(on) }
    fn flip_v(&mut self, on: bool) -> Result<(), IF::Error> { self.tft.flip_v(on) }
    fn set_power(&mut self, on: bool) -> Result<(), IF::Error> { self.tft.set_power(on) }
    fn dot(&mut self, x: i16, y: i16, fill: bool) -> Result<(), IF::Error> { self.tft.dot(x, y, fill, Rgb::WHITE) }
    fn line_h(&mut self, y: i16, x0: i16, x1: i16, fill: bool) -> Result<(), IF::Error> { self.tft.line_h(y, x0, x1, fill, Rgb::WHITE) }
    fn line_v(&mut self, x: i16, y0: i16, y1: i16, fill: bool) -> Result<(), IF::Error> { self.tft.line_v(x, y0, y1, fill, Rgb::WHITE) }
    fn line(&mut self, x0: i16, y0: i16, x1: i16, y1: i16, fill: bool) -> Result<(), IF::Error> { self.tft.line(x0, y0, x1, y1, fill, Rgb::WHITE) }
    fn rect(&mut self, x0: i16, y0: i16, x1: i16, y1: i16, fill: Fill) -> Result<(), IF::Error> { self.tft.rect(x0, y0, x1, y1, fill, Rgb::WHITE) }
    fn circle(&mut self, x: i16, y: i16, radius: i16, fill: Fill) -> Result<(), IF::Error> { self.tft.circle(x, y, radius, fill, Rgb::WHITE) }
    fn round_rect(&mut self, x0: i16, y0: i16, x1: i16, y1: i16, fill: Fill) -> Result<(), IF::Error> { self.tft.round_rect(x0, y0, x1, y1, fill, Rgb::WHITE) }
    fn draw_bitmap(&mut self, x: i16, y: i16, frame: &[u8], width: i16, height: i16, invert: bool) -> Result<(), IF::Error> { self.tft.draw_bitmap(x, y, frame, width, height, invert, Rgb::WHITE) }
    fn draw_bitmap_mode(&mut self, x: i16, y: i16, frame: &[u8], width: i16, height: i16, invert: bool, mode: WriteMode) -> Result<(), IF::Error> { self.tft.draw_bitmap_mode(x, y, frame, width, height, invert, mode, Rgb::WHITE) }
}

impl<IF: TftInterface> Write for Display<IF> {
    fn write_str(&mut self, text: &str) -> core::fmt::Result {
        self.tft
            .print_str(text, self.text_color)
            .map_err(|_| core::fmt::Error)
    }
}
static MILLIS: AtomicU32 = AtomicU32::new(0);
static CALLBACKS: AtomicU32 = AtomicU32::new(0);
static BOOTLOADER_MAGIC_MATCHED: AtomicU32 = AtomicU32::new(0);

type EncoderDevice = EncButton<gpio::PB12<Input>, gpio::PB10<Input>, gpio::PB11<Input>>;

static ENCODER: Mutex<RefCell<Option<EncoderDevice>>> = Mutex::new(RefCell::new(None));
static WIFI_LINK: Mutex<RefCell<WifiLinkState>> = Mutex::new(RefCell::new(WifiLinkState::new()));

const PAGE_COUNT: u8 = 8;
const OLED_TEXT_COLS: usize = 21;
const TEST_BITMAP: [u8; 8] = [0x3C, 0x42, 0xA5, 0x81, 0xA5, 0x99, 0x42, 0x3C];
const ESP_BOOTLOADER_MAGIC: &[u8] = b"ESPBOOT!";
const ESP_BOOTLOADER_ACK: u8 = 0xA5;
const ESP_WIFI_SETUP_PREFIX: &[u8] = b"WIFISET:";
const ESP_WIFI_CLEAR: &[u8] = b"WIFICLEAR\n";
const ESP_WIFI_STATUS_REQUEST: &[u8] = b"WIFISTATUS?\n";
const ESP_WIFI_STATUS_PREFIX: &[u8] = b"WIFISTATUS:CONNECTED:";
const ESP_WIFI_SETUP_STATUS_PREFIX: &[u8] = b"WIFISETUP:";
const SETUP_AP_SSID: &str = "ESP32C6-STM-SETUP";
const SETUP_AP_PASSWORD: &str = "12345678";
const SETUP_AP_PAGE: &str = "192.168.4.1";
const STATION_PAGE: &str = "192.168.0.68";
const WIFI_CHARSET: &[u8] =
    b" ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789_-./@#$%&*+=!?()[]{}:;,'\"";
const BOOT_REQUEST_MAGIC: u32 = 0xB007_10AD;
const STM_SYSTEM_MEMORY: u32 = 0x1FFF_0000;

#[derive(Clone, Copy)]
struct InputSnapshot {
    action: Action,
    turn: bool,
    dir: i8,
    turn_held: bool,
    fast: bool,
    fast_raw: u8,
    fast_step: u32,
    adaptive_step: u32,
    counter: i32,
    press: bool,
    click: bool,
    hold: bool,
    step: bool,
    release: bool,
    release_hold: bool,
    release_step: bool,
    has_clicks: bool,
    clicks: u8,
    pressing: bool,
    holding: bool,
    waiting: bool,
    busy: bool,
    press_ms: u32,
    hold_ms: u32,
    step_ms: u32,
    repeat_steps: u32,
    pressed_1s: bool,
    held_500ms: bool,
    stepped_500ms: bool,
    callbacks: u32,
}

struct AppState {
    page: u8,
    last_action: Action,
    last_action_at: u32,
    finalized_clicks: u8,
    number: EngValue,
    text_scale: u8,
    text_inverse: bool,
    text_auto_newline: bool,
    graphic_fill: Fill,
    graphic_phase: i16,
    bitmap_mode: WriteMode,
    contrast: u8,
    display_inverted: bool,
    flip_h: bool,
    flip_v: bool,
    power_on: bool,
    encoder_reverse: bool,
    encoder_type: EncoderType,
    wifi_ssid: TextField<32>,
    wifi_password: TextField<64>,
    wifi_setup_cursor: WifiSetupRow,
    wifi_setup_editing: bool,
    wifi_setup_char_selected: bool,
    wifi_credentials_dirty: bool,
    wifi_show_password: bool,
    wifi_status: WifiStatus,
    wifi_link_mode: WifiLinkMode,
    wifi_link_ssid: [u8; 32],
    wifi_link_ssid_len: usize,
    wifi_link_password: [u8; 64],
    wifi_link_password_len: usize,
    wifi_link_page: [u8; 24],
    wifi_link_page_len: usize,
    wifi_link_updated_at: u32,
    last_wifi_status_request: u32,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum WifiSetupRow {
    Status,
    Ssid,
    Password,
    Connect,
    ClearCredentials,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum WifiStatus {
    Idle,
    Editing,
    Connecting,
    Ok,
    Bad,
    ClearSent,
    EmptySsid,
}

struct TextField<const N: usize> {
    buffer: [u8; N],
    len: usize,
    cursor: usize,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum WifiLinkMode {
    Unknown,
    Connected,
    Setup,
}

#[derive(Clone, Copy)]
struct WifiLinkState {
    mode: WifiLinkMode,
    ssid: [u8; 32],
    ssid_len: usize,
    password: [u8; 64],
    password_len: usize,
    page: [u8; 24],
    page_len: usize,
    rx: [u8; 160],
    rx_len: usize,
    updated_at: u32,
}

impl AppState {
    fn new() -> Self {
        let mut number = EngValue::default();
        number.constrain(500.0, -500.0, -3);
        number.set(250.0);
        Self {
            page: 0,
            last_action: Action::None,
            last_action_at: 0,
            finalized_clicks: 0,
            number,
            text_scale: 1,
            text_inverse: false,
            text_auto_newline: true,
            graphic_fill: Fill::Stroke,
            graphic_phase: 0,
            bitmap_mode: WriteMode::Add,
            contrast: 0x7F,
            display_inverted: false,
            flip_h: false,
            flip_v: false,
            power_on: true,
            encoder_reverse: false,
            encoder_type: EncoderType::Step4Low,
            wifi_ssid: TextField::from_str(SETUP_AP_SSID),
            wifi_password: TextField::from_str(SETUP_AP_PASSWORD),
            wifi_setup_cursor: WifiSetupRow::Status,
            wifi_setup_editing: false,
            wifi_setup_char_selected: false,
            wifi_credentials_dirty: false,
            wifi_show_password: true,
            wifi_status: WifiStatus::Idle,
            wifi_link_mode: WifiLinkMode::Unknown,
            wifi_link_ssid: [0; 32],
            wifi_link_ssid_len: 0,
            wifi_link_password: [0; 64],
            wifi_link_password_len: 0,
            wifi_link_page: [0; 24],
            wifi_link_page_len: 0,
            wifi_link_updated_at: 0,
            last_wifi_status_request: 0,
        }
    }

    fn active_wifi_field_mut(&mut self) -> Option<&mut dyn TextEdit> {
        match self.wifi_setup_cursor {
            WifiSetupRow::Ssid => Some(&mut self.wifi_ssid),
            WifiSetupRow::Password => Some(&mut self.wifi_password),
            WifiSetupRow::Status | WifiSetupRow::Connect | WifiSetupRow::ClearCredentials => None,
        }
    }

    fn refresh_wifi_link(&mut self, link: WifiLinkState) -> bool {
        let changed =
            link.updated_at != self.wifi_link_updated_at || link.mode != self.wifi_link_mode;
        self.wifi_link_mode = link.mode;
        self.wifi_link_ssid_len = link.ssid_len.min(self.wifi_link_ssid.len());
        self.wifi_link_ssid[..self.wifi_link_ssid_len]
            .copy_from_slice(&link.ssid[..self.wifi_link_ssid_len]);

        self.wifi_link_password_len = link.password_len.min(self.wifi_link_password.len());
        self.wifi_link_password[..self.wifi_link_password_len]
            .copy_from_slice(&link.password[..self.wifi_link_password_len]);

        self.wifi_link_page_len = link.page_len.min(self.wifi_link_page.len());
        self.wifi_link_page[..self.wifi_link_page_len]
            .copy_from_slice(&link.page[..self.wifi_link_page_len]);

        if link.updated_at != self.wifi_link_updated_at {
            self.wifi_link_updated_at = link.updated_at;

            if link.mode == WifiLinkMode::Connected && self.fields_match_link(&link) {
                self.wifi_credentials_dirty = false;
                self.wifi_status = WifiStatus::Ok;
            } else if self.wifi_status == WifiStatus::Connecting {
                self.wifi_status = match link.mode {
                    WifiLinkMode::Connected => WifiStatus::Connecting,
                    WifiLinkMode::Setup => WifiStatus::Bad,
                    WifiLinkMode::Unknown => WifiStatus::Connecting,
                };
            }

            if !self.wifi_setup_editing && !self.wifi_credentials_dirty {
                self.sync_wifi_fields_from_link();
            }
        }

        changed
    }

    fn fields_match_link(&self, link: &WifiLinkState) -> bool {
        self.wifi_ssid.as_bytes() == &link.ssid[..link.ssid_len]
            && self.wifi_password.as_bytes() == &link.password[..link.password_len]
    }

    fn sync_wifi_fields_from_link(&mut self) {
        match self.wifi_link_mode {
            WifiLinkMode::Connected => {
                self.wifi_ssid
                    .set_from_bytes(&self.wifi_link_ssid[..self.wifi_link_ssid_len]);
                self.wifi_password
                    .set_from_bytes(&self.wifi_link_password[..self.wifi_link_password_len]);
            }
            WifiLinkMode::Setup => {
                self.wifi_ssid
                    .set_from_bytes(&self.wifi_link_ssid[..self.wifi_link_ssid_len]);
                self.wifi_password
                    .set_from_bytes(&self.wifi_link_password[..self.wifi_link_password_len]);
            }
            WifiLinkMode::Unknown => {
                self.wifi_ssid.set_from_bytes(SETUP_AP_SSID.as_bytes());
                self.wifi_password
                    .set_from_bytes(SETUP_AP_PASSWORD.as_bytes());
            }
        }
    }
}

trait TextEdit {
    fn rotate_char(&mut self, direction: i8);
    fn move_cursor(&mut self, direction: i8);
    fn next_cursor(&mut self);
    fn clear(&mut self);
}

impl<const N: usize> TextField<N> {
    fn from_str(text: &str) -> Self {
        let mut field = Self {
            buffer: [0; N],
            len: 0,
            cursor: 0,
        };
        let bytes = text.as_bytes();
        let len = bytes.len().min(N);
        field.buffer[..len].copy_from_slice(&bytes[..len]);
        field.len = len;
        field
    }

    fn as_bytes(&self) -> &[u8] {
        &self.buffer[..self.len]
    }

    fn cursor(&self) -> usize {
        self.cursor
    }

    fn capacity(&self) -> usize {
        N
    }

    fn current_char(&self) -> u8 {
        if self.cursor < self.len {
            self.buffer[self.cursor]
        } else {
            b' '
        }
    }

    fn set_current_char(&mut self, byte: u8) {
        if self.cursor >= N {
            return;
        }

        if self.cursor >= self.len {
            for index in self.len..=self.cursor {
                self.buffer[index] = b' ';
            }
            self.len = self.cursor + 1;
        }

        self.buffer[self.cursor] = byte;
        self.trim_trailing_spaces();
    }

    fn set_from_bytes(&mut self, bytes: &[u8]) {
        let len = bytes.len().min(N);
        self.buffer.fill(0);
        self.buffer[..len].copy_from_slice(&bytes[..len]);
        self.len = len;
        self.cursor = self.cursor.min(self.len.min(N.saturating_sub(1)));
    }

    fn trim_trailing_spaces(&mut self) {
        while self.len > 0 && self.buffer[self.len - 1] == b' ' {
            self.len -= 1;
        }

        if self.cursor > self.len {
            self.cursor = self.len.min(N.saturating_sub(1));
        }
    }
}

impl WifiLinkState {
    const fn new() -> Self {
        Self {
            mode: WifiLinkMode::Unknown,
            ssid: [0; 32],
            ssid_len: 0,
            password: [0; 64],
            password_len: 0,
            page: [0; 24],
            page_len: 0,
            rx: [0; 160],
            rx_len: 0,
            updated_at: 0,
        }
    }

    fn push_byte(&mut self, byte: u8, now: u32) {
        match byte {
            b'\r' => {}
            b'\n' => {
                self.parse_line(now);
                self.rx_len = 0;
            }
            byte => {
                if self.rx_len < self.rx.len() {
                    self.rx[self.rx_len] = byte;
                    self.rx_len += 1;
                } else {
                    self.rx_len = 0;
                }
            }
        }
    }

    fn parse_line(&mut self, now: u32) {
        let line = &self.rx[..self.rx_len];
        let (mode, name_start) = if line.starts_with(ESP_WIFI_STATUS_PREFIX) {
            (WifiLinkMode::Connected, ESP_WIFI_STATUS_PREFIX.len())
        } else if line.starts_with(ESP_WIFI_SETUP_STATUS_PREFIX) {
            (WifiLinkMode::Setup, ESP_WIFI_SETUP_STATUS_PREFIX.len())
        } else {
            return;
        };

        self.mode = mode;
        let payload = &self.rx[name_start..self.rx_len];
        let (ssid, rest) = split_once(payload, b'\t');
        let (password, page) = split_once(rest.unwrap_or(&[]), b'\t');
        let page = page.unwrap_or(&[]);

        let default_password = match mode {
            WifiLinkMode::Setup => SETUP_AP_PASSWORD.as_bytes(),
            WifiLinkMode::Connected | WifiLinkMode::Unknown => b"",
        };
        let default_page = match mode {
            WifiLinkMode::Connected => STATION_PAGE.as_bytes(),
            WifiLinkMode::Setup => SETUP_AP_PAGE.as_bytes(),
            WifiLinkMode::Unknown => b"-",
        };

        self.ssid_len = copy_field(ssid, &mut self.ssid);
        self.password_len = copy_field(
            if password.is_empty() {
                default_password
            } else {
                password
            },
            &mut self.password,
        );
        self.page_len = copy_field(
            if page.is_empty() { default_page } else { page },
            &mut self.page,
        );

        self.updated_at = now;
    }
}

fn split_once(bytes: &[u8], separator: u8) -> (&[u8], Option<&[u8]>) {
    match bytes.iter().position(|byte| *byte == separator) {
        Some(index) => (&bytes[..index], Some(&bytes[index + 1..])),
        None => (bytes, None),
    }
}

fn copy_field<const N: usize>(source: &[u8], destination: &mut [u8; N]) -> usize {
    destination.fill(0);
    let len = source.len().min(N);
    destination[..len].copy_from_slice(&source[..len]);
    len
}

impl<const N: usize> TextEdit for TextField<N> {
    fn rotate_char(&mut self, direction: i8) {
        let current = self.current_char();
        let mut index = charset_index(current);
        if direction > 0 {
            index = (index + 1) % WIFI_CHARSET.len();
        } else if index == 0 {
            index = WIFI_CHARSET.len() - 1;
        } else {
            index -= 1;
        }
        self.set_current_char(WIFI_CHARSET[index]);
    }

    fn move_cursor(&mut self, direction: i8) {
        let max_cursor = (self.len + 1).min(N.saturating_sub(1));
        if direction > 0 {
            self.cursor = if self.cursor >= max_cursor {
                0
            } else {
                self.cursor + 1
            };
        } else if self.cursor == 0 {
            self.cursor = max_cursor;
        } else {
            self.cursor -= 1;
        }
    }

    fn next_cursor(&mut self) {
        let max_cursor = (self.len + 1).min(N.saturating_sub(1));
        self.cursor = if self.cursor >= max_cursor {
            0
        } else {
            self.cursor + 1
        };
    }

    fn clear(&mut self) {
        self.buffer.fill(0);
        self.len = 0;
        self.cursor = 0;
    }
}
fn charset_index(byte: u8) -> usize {
    WIFI_CHARSET
        .iter()
        .position(|candidate| *candidate == byte)
        .unwrap_or(0)
}
#[cortex_m_rt::exception]
fn SysTick() {
    MILLIS.fetch_add(1, Ordering::Relaxed);
}

fn button_callback() {
    CALLBACKS.fetch_add(1, Ordering::Relaxed);
}

fn encoder_exti(mask: u32) {
    // Clear first so an edge arriving while this handler runs remains pending.
    unsafe {
        (*stm32::EXTI::ptr()).pr1().write(|w| w.bits(mask));
    }
    let now = MILLIS.load(Ordering::Relaxed);
    free(|cs| {
        if let Some(enc) = ENCODER.borrow(cs).borrow_mut().as_mut() {
            let _ = enc.tick_isr(now);
        }
    });
}

#[interrupt]
fn USART1() {
    let mut matched = BOOTLOADER_MAGIC_MATCHED.load(Ordering::Relaxed) as usize;
    poll_esp_bootloader_request(&mut matched);
    BOOTLOADER_MAGIC_MATCHED.store(matched as u32, Ordering::Relaxed);
}

// #[interrupt]
// fn EXTI3() {
//     encoder_exti(1 << 3); // PB3
// }

// #[interrupt]
// fn EXTI9_5() {
//     encoder_exti(1 << 7); // PC7
// }

#[interrupt]
fn EXTI15_10() {
    let exti = unsafe { &*stm32::EXTI::ptr() };
    let pending = exti.pr1().read().bits();

    let mask = pending & ((1 << 10) | (1 << 12));

    if mask != 0 {
        encoder_exti(mask);
    }
}
//BOOTLOADER #########################################
fn boot_request(value: Option<u32>) -> u32 {
    unsafe {
        let rcc = &*stm32::RCC::ptr();
        rcc.apb1enr1()
            .modify(|_, w| w.rtcapben().enabled().pwren().enabled());
        asm::dsb();

        let pwr = &*stm32::PWR::ptr();
        pwr.cr1().modify(|_, w| w.dbp().set_bit());
        while pwr.cr1().read().dbp().bit_is_clear() {}
        asm::dsb();

        let tamp = &*stm32::TAMP::ptr();
        if let Some(value) = value {
            tamp.bkp0r().write(|w| w.bkp().bits(value));
            let _ = tamp.bkp0r().read().bkp().bits();
            asm::dsb();
        }
        tamp.bkp0r().read().bkp().bits()
    }
}
fn bootloader_request() -> bool {
    let requested = boot_request(None) == BOOT_REQUEST_MAGIC;
    if requested {
        boot_request(Some(0));
    }
    requested
}
fn poll_esp_bootloader_request(matched: &mut usize) {
    let usart = unsafe { &*stm32::USART1::ptr() };
    loop {
        let isr = usart.isr().read();

        if isr.pe().bit_is_set()
            || isr.fe().bit_is_set()
            || isr.nf().bit_is_set()
            || isr.ore().bit_is_set()
        {
            usart.icr().write(|w| {
                w.pecf()
                    .clear()
                    .fecf()
                    .clear()
                    .ncf()
                    .clear()
                    .orecf()
                    .clear()
            });
            *matched = 0;
        }

        if !isr.rxne().bit_is_set() {
            return;
        }

        let byte = usart.rdr().read().bits() as u8;
        let now = MILLIS.load(Ordering::Relaxed);
        free(|cs| {
            WIFI_LINK.borrow(cs).borrow_mut().push_byte(byte, now);
        });

        if byte == ESP_BOOTLOADER_MAGIC[*matched] {
            *matched += 1;
            if *matched == ESP_BOOTLOADER_MAGIC.len() {
                while !usart.isr().read().txe().bit_is_set() {}
                usart
                    .tdr()
                    .write(|w| unsafe { w.tdr().bits(u16::from(ESP_BOOTLOADER_ACK)) });
                while !usart.isr().read().tc().bit_is_set() {}

                for _ in 0..20_000 {
                    asm::nop();
                }
                boot_request(Some(BOOT_REQUEST_MAGIC));
                asm::dsb();
                asm::isb();
                SCB::sys_reset();
            }
        } else {
            *matched = if byte == ESP_BOOTLOADER_MAGIC[0] {
                1
            } else {
                0
            };
        }
    }
}
fn bootloader() -> ! {
    cortex_m::interrupt::disable();
    for interrupt in [Interrupt::EXTI9_5, Interrupt::EXTI3, Interrupt::USART1] {
        NVIC::mask(interrupt);
        NVIC::unpend(interrupt);
    }

    unsafe {
        let syst = &*SYST::PTR;
        syst.csr.write(0);
        syst.rvr.write(0);
        syst.cvr.write(0);
        (*stm32::RCC::ptr())
            .apb2enr()
            .modify(|_, w| w.syscfgen().enabled().usart1en().enabled());
        asm::dsb();
        (*stm32::USART1::ptr())
            .cr1()
            .modify(|_, w| w.ue().clear_bit());
        (*stm32::SYSCFG::ptr())
            .memrmp()
            .modify(|_, w| w.mem_mode().bits(0b001));

        (*SCB::PTR).vtor.write(STM_SYSTEM_MEMORY);
        asm::dsb();
        asm::isb();
        asm::bootload(STM_SYSTEM_MEMORY as *const u32);
    }
}
//BOOTLOADER END #####################################

fn action_name(action: Action) -> &'static str {
    match action {
        Action::None => "-",
        Action::Press => "PRESS",
        Action::Hold => "HOLD",
        Action::Step => "STEP",
        Action::Release => "RELEASE",
        Action::Click => "CLICK",
        Action::Clicks => "CLICKS",
        Action::Turn => "TURN",
        Action::ReleaseHold => "REL-H",
        Action::ReleaseHoldClicks => "REL-HC",
        Action::ReleaseStep => "REL-S",
        Action::ReleaseStepClicks => "REL-SC",
        Action::Timeout => "TIMEOUT",
    }
}
fn encoder_type_name(encoder_type: EncoderType) -> &'static str {
    match encoder_type {
        EncoderType::Step4Low => "4L",
        EncoderType::Step4High => "4H",
        EncoderType::Step2 => "2",
        EncoderType::Step1 => "1",
    }
}
fn next_encoder_type(encoder_type: EncoderType) -> EncoderType {
    match encoder_type {
        EncoderType::Step4Low => EncoderType::Step4High,
        EncoderType::Step4High => EncoderType::Step2,
        EncoderType::Step2 => EncoderType::Step1,
        EncoderType::Step1 => EncoderType::Step4Low,
    }
}
fn fill_name(fill: Fill) -> &'static str {
    match fill {
        Fill::Clear => "CLR",
        Fill::Filled => "FILL",
        Fill::Stroke => "LINE",
    }
}
fn next_fill(fill: Fill) -> Fill {
    match fill {
        Fill::Stroke => Fill::Filled,
        Fill::Filled => Fill::Clear,
        Fill::Clear => Fill::Stroke,
    }
}
fn mode_name(mode: WriteMode) -> &'static str {
    match mode {
        WriteMode::Add => "ADD",
        WriteMode::Subtract => "SUB",
        WriteMode::Replace => "REPL",
    }
}
fn next_mode(mode: WriteMode, direction: i8) -> WriteMode {
    match (mode, direction > 0) {
        (WriteMode::Add, true) | (WriteMode::Replace, false) => WriteMode::Subtract,
        (WriteMode::Subtract, true) | (WriteMode::Add, false) => WriteMode::Replace,
        (WriteMode::Replace, true) | (WriteMode::Subtract, false) => WriteMode::Add,
    }
}
fn change_page(page: u8, direction: i8) -> u8 {
    (i16::from(page) + i16::from(direction)).rem_euclid(i16::from(PAGE_COUNT)) as u8
}
fn print_text_field<IF: TftInterface, const N: usize>(
    oled: &mut Display<IF>,
    field: &TextField<N>,
    origin_x: i16,
    origin_y: i16,
    width: usize,
    hidden: bool,
    show_cursor_box: bool,
) -> Result<(), IF::Error> {
    let bytes = field.as_bytes();
    let cursor = field.cursor().min(field.capacity().saturating_sub(1));
    let end = bytes.len().max(cursor + 1).min(field.capacity());
    let start = if cursor >= width {
        cursor + 1 - width
    } else {
        0
    };
    let visible = end.saturating_sub(start).min(width);

    for index in start..start + visible {
        let source = if index < bytes.len() {
            bytes[index]
        } else {
            b' '
        };
        let byte = if hidden { b'*' } else { source };
        oled.print_char(byte)?;
    }

    if start + visible < bytes.len() {
        oled.print_char(b'>')?;
    }

    if start > 0 {
        oled.print_char(b'<')?;
    }

    if bytes.is_empty() && !show_cursor_box {
        oled.print_char(b'-')?;
    }

    if show_cursor_box && cursor >= start && cursor < start + visible {
        let visible_cursor = (cursor - start) as i16;
        let char_x = origin_x + visible_cursor * 6;
        oled.rect(
            char_x - 2,
            origin_y - 2,
            char_x + 7,
            origin_y + 9,
            Fill::Stroke,
        )?;
    }

    Ok(())
}
fn print_window<IF: TftInterface>(
    oled: &mut Display<IF>,
    bytes: &[u8],
    width: usize,
    offset: usize,
    hidden: bool,
) -> Result<(), IF::Error> {
    if bytes.is_empty() {
        oled.print_char(b'-')?;
        return Ok(());
    }

    let offset = offset.min(bytes.len().saturating_sub(1));
    let visible = bytes.len().saturating_sub(offset).min(width);
    for byte in bytes.iter().skip(offset).take(visible) {
        oled.print_char(if hidden { b'*' } else { *byte })?;
    }

    Ok(())
}
fn move_wifi_setup_row(row: WifiSetupRow, direction: i8) -> WifiSetupRow {
    let index = match row {
        WifiSetupRow::Status => 0,
        WifiSetupRow::Ssid => 1,
        WifiSetupRow::Password => 2,
        WifiSetupRow::Connect => 3,
        WifiSetupRow::ClearCredentials => 4,
    };

    match (index as i16 + i16::from(direction)).rem_euclid(5) as u8 {
        0 => WifiSetupRow::Status,
        1 => WifiSetupRow::Ssid,
        2 => WifiSetupRow::Password,
        3 => WifiSetupRow::Connect,
        _ => WifiSetupRow::ClearCredentials,
    }
}
fn wifi_row_index(row: WifiSetupRow) -> u8 {
    match row {
        WifiSetupRow::Status => 0,
        WifiSetupRow::Ssid => 1,
        WifiSetupRow::Password => 2,
        WifiSetupRow::Connect => 3,
        WifiSetupRow::ClearCredentials => 4,
    }
}
fn wifi_row_from_index(index: u8) -> WifiSetupRow {
    match index {
        0 => WifiSetupRow::Status,
        1 => WifiSetupRow::Ssid,
        2 => WifiSetupRow::Password,
        3 => WifiSetupRow::Connect,
        _ => WifiSetupRow::ClearCredentials,
    }
}
fn wifi_status_text(app: &AppState) -> &'static str {
    if app.wifi_status == WifiStatus::Connecting {
        "Connecting..."
    } else if app.wifi_status == WifiStatus::Bad && app.wifi_credentials_dirty {
        "Try again:"
    } else if app.wifi_link_mode == WifiLinkMode::Connected {
        "Connected to:"
    } else {
        "Connect to:"
    }
}
fn render_wifi_menu<IF: TftInterface>(
    oled: &mut Display<IF>,
    app: &AppState,
) -> Result<(), IF::Error> {
    let cursor_index = wifi_row_index(app.wifi_setup_cursor);
    let top = if cursor_index >= 4 { 1 } else { 0 };

    for row in 0u8..4 {
        oled.set_cursor(0, i16::from(row) * 8)?;
        let row_kind = wifi_row_from_index(top + row);
        let selected = row_kind == app.wifi_setup_cursor;
        let marker = if selected && app.wifi_setup_editing {
            b'*'
        } else if selected {
            b'>'
        } else {
            b' '
        };
        oled.print_char(marker)?;
        oled.print_char(b' ')?;

        match row_kind {
            WifiSetupRow::Status => {
                oled.print_str("STAT: ")?;
                oled.print_str(wifi_status_text(app))?;
            }
            WifiSetupRow::Ssid => {
                oled.print_str("SSID: ")?;
                if selected && app.wifi_setup_editing {
                    print_text_field(
                        oled,
                        &app.wifi_ssid,
                        48,
                        i16::from(row) * 8,
                        OLED_TEXT_COLS - 8,
                        false,
                        true,
                    )?;
                } else {
                    print_window(oled, app.wifi_ssid.as_bytes(), OLED_TEXT_COLS - 8, 0, false)?;
                }
            }
            WifiSetupRow::Password => {
                oled.print_str("PASS: ")?;
                if selected && app.wifi_setup_editing {
                    print_text_field(
                        oled,
                        &app.wifi_password,
                        48,
                        i16::from(row) * 8,
                        OLED_TEXT_COLS - 8,
                        !app.wifi_show_password,
                        true,
                    )?;
                } else {
                    print_window(
                        oled,
                        app.wifi_password.as_bytes(),
                        OLED_TEXT_COLS - 8,
                        0,
                        !app.wifi_show_password,
                    )?;
                }
            }
            WifiSetupRow::Connect => {
                oled.print_str("Connect")?;
            }
            WifiSetupRow::ClearCredentials => oled.print_str("Clear credentials")?,
        }
    }

    Ok(())
}
fn send_wifi_setup(ssid: &TextField<32>, password: &TextField<64>) -> bool {
    if ssid.as_bytes().is_empty() {
        return false;
    }

    esp_uart_write_bytes(ESP_WIFI_SETUP_PREFIX);
    esp_uart_write_bytes(ssid.as_bytes());
    esp_uart_write_bytes(b"\t");
    esp_uart_write_bytes(password.as_bytes());
    esp_uart_write_bytes(b"\n");
    true
}
fn send_wifi_clear() {
    esp_uart_write_bytes(ESP_WIFI_CLEAR);
}
fn request_wifi_status() {
    esp_uart_write_bytes(ESP_WIFI_STATUS_REQUEST);
}
fn reset_encoder_button_sequence() {
    free(|cs| {
        if let Some(enc) = ENCODER.borrow(cs).borrow_mut().as_mut() {
            enc.button_mut().reset();
        }
    });
}
fn esp_uart_write_bytes(bytes: &[u8]) {
    let usart = unsafe { &*stm32::USART1::ptr() };
    for byte in bytes {
        while usart.isr().read().txe().bit_is_clear() {}
        usart
            .tdr()
            .write(|w| unsafe { w.tdr().bits(u16::from(*byte)) });
    }
    while usart.isr().read().tc().bit_is_clear() {}
}
fn rainbow_color(now_ms: u32) -> Rgb {
    // Полный проход по радуге за 6 секунд
    const PERIOD_MS: u32 = 2_000;

    // 6 цветовых участков по 256 уровней
    let phase = (now_ms % PERIOD_MS) * 1536 / PERIOD_MS;
    let sector = phase / 256;
    let x = (phase % 256) as u8;

    match sector {
        0 => Rgb::new(255, x, 0),         // red -> yellow
        1 => Rgb::new(255 - x, 255, 0),   // yellow -> green
        2 => Rgb::new(0, 255, x),         // green -> cyan
        3 => Rgb::new(0, 255 - x, 255),   // cyan -> blue
        4 => Rgb::new(x, 0, 255),         // blue -> magenta
        _ => Rgb::new(255, 0, 255 - x),   // magenta -> red
    }
}
fn render<IF: TftInterface>(
    oled: &mut Display<IF>,
    app: &AppState,
    input: InputSnapshot,
    now: u32,
) -> Result<(), IF::Error> {
    oled.invert_text(false);
    oled.auto_println(false);
    oled.set_text_mode(WriteMode::Replace);
    oled.set_scale(1)?;
    oled.clear()?;
    oled.home()?;

    match app.page {
        0 => {
            let _ = write!(oled, "1/8 ENCODER H+TURN");
            oled.set_cursor(0, 8)?;
            let _ = write!(oled, "cnt={} dir={:+}", input.counter, input.dir);
            oled.set_cursor(0, 16)?;
            let _ = write!(oled, "fast={} raw={}", input.fast as u8, input.fast_raw);
            oled.set_cursor(0, 24)?;
            let _ = write!(
                oled,
                "{} R{} S{} A{}",
                encoder_type_name(app.encoder_type),
                app.encoder_reverse as u8,
                input.fast_step,
                input.adaptive_step
            );
        }
        1 => {
            let action = if now.wrapping_sub(app.last_action_at) < 1_500 {
                action_name(app.last_action)
            } else {
                "-"
            };
            let _ = write!(oled, "2/8 BUTTON EVENTS");
            oled.set_cursor(0, 8)?;
            let _ = write!(
                oled,
                "{} c{} cb{}",
                action, app.finalized_clicks, input.callbacks
            );
            let event_bits = (input.press as u8)
                | ((input.click as u8) << 1)
                | ((input.hold as u8) << 2)
                | ((input.step as u8) << 3)
                | ((input.release as u8) << 4)
                | ((input.release_hold as u8) << 5)
                | ((input.release_step as u8) << 6);
            let state_bits = (input.pressing as u8)
                | ((input.holding as u8) << 1)
                | ((input.waiting as u8) << 2)
                | ((input.busy as u8) << 3);
            let duration_bits = (input.pressed_1s as u8)
                | ((input.held_500ms as u8) << 1)
                | ((input.stepped_500ms as u8) << 2);
            oled.set_cursor(0, 16)?;
            let _ = write!(
                oled,
                "E{:02X} S{:X} D{:X}",
                event_bits, state_bits, duration_bits
            );
            oled.set_cursor(0, 24)?;
            let _ = write!(
                oled,
                "{}ms h{} s{} n{}",
                input.press_ms, input.hold_ms, input.step_ms, input.repeat_steps
            );
        }
        2 => {
            let _ = write!(oled, "3/8 ENG VALUE");

            oled.set_cursor(0, 8)?;
            oled.set_scale(2)?;

            // Плавно меняющийся радужный цвет
            oled.set_text_color(rainbow_color(now));

            let _ = write!(
                oled,
                "{:.2}{}",
                app.number.mant(),
                app.number.prefix()
            );

            // Остальной интерфейс снова белый
            oled.set_text_color(Rgb::WHITE);

            oled.set_scale(1)?;
            oled.set_cursor(0, 24)?;

            let _ = write!(
                oled,
                "step={} e{} s{}",
                input.adaptive_step,
                app.number.v.exp3,
                app.number.v.sign
            );
        }
        3 => {
            if app.text_scale < 4 {
                let _ = write!(
                    oled,
                    "4/8 TEXT x{} I{} A{}",
                    app.text_scale, app.text_inverse as u8, app.text_auto_newline as u8
                );
                oled.set_cursor(0, 8)?;
            } else {
                oled.home()?;
            }
            oled.set_scale(app.text_scale)?;
            oled.invert_text(app.text_inverse);
            oled.auto_println(app.text_auto_newline);
            if app.text_scale == 4 {
                oled.print_str("Aя")?;
            } else {
                oled.print_str("Rust Ёж: Привет UTF-8 wrap")?;
            }
            oled.invert_text(false);
            oled.auto_println(false);
        }
        4 => {
            let _ = write!(
                oled,
                "5/8 GRAPH {} p{}",
                fill_name(app.graphic_fill),
                app.graphic_phase
            );
            let phase = app.graphic_phase;
            oled.dot(2, 10, true)?;
            oled.line_h(31, 0, 127, true)?;
            oled.line_v(0, 8, 31, true)?;
            oled.line(4, 30, 32 + phase, 9, true)?;
            oled.rect(36, 9, 62, 29, Fill::Stroke)?;
            oled.circle(76, 19, 10, app.graphic_fill)?;
            oled.round_rect(90, 9, 126, 30, app.graphic_fill)?;
        }
        5 => {
            let _ = write!(oled, "6/8 BITMAP {}", mode_name(app.bitmap_mode));
            oled.draw_bitmap_mode(2, 10, &TEST_BITMAP, 8, 8, false, app.bitmap_mode)?;
            oled.draw_bitmap(16, 12, &TEST_BITMAP, 8, 8, true)?;
            oled.rect(30, 9, 47, 26, Fill::Filled)?;
            oled.draw_bitmap_mode(35, 14, &TEST_BITMAP, 8, 8, false, WriteMode::Subtract)?;
            oled.draw_bitmap_mode(55, 11, &TEST_BITMAP, 8, 8, false, WriteMode::Replace)?;
            oled.set_text_mode(WriteMode::Add);
            oled.set_cursor(70, 9)?;
            oled.print_str("ADD")?;
            oled.set_text_mode(WriteMode::Replace);
            oled.set_cursor(70, 20)?;
            oled.print_str("REPL")?;

            for x in 123..128 {
                for y in 0..32 {
                    oled.dot(x, y, (x + y) & 1 == 0)?;
                }
            }
            let nonzero = 80;
            oled.set_cursor(96, 0)?;
            let _ = write!(oled, "N{}", nonzero);
        }
        6 => {
            let _ = write!(oled, "7/8 OLED HARDWARE");
            oled.set_cursor(0, 8)?;
            let _ = write!(
                oled,
                "C{} I{} H{} V{}",
                app.contrast, app.display_inverted as u8, app.flip_h as u8, app.flip_v as u8
            );
            oled.set_cursor(0, 16)?;
            let _ = write!(oled, "clicks: I/H/V");
            oled.set_cursor(0, 24)?;
            let _ = write!(oled, "hold power={} ", app.power_on as u8);
        }
        _ => render_wifi_menu(oled, app)?,
    }

    if app.page == 6 {
        oled.update_region(0, 0, 127, 31)
    } else {
        oled.update()
    }
}

#[entry]
fn main() -> ! {
    if bootloader_request() {
        bootloader();
    }
    let cp = cortex_m::Peripherals::take().unwrap();
    let dp = stm32::Peripherals::take().unwrap();
    let rcc = dp.RCC.constrain();
    let pwr_cfg = dp
        .PWR
        .constrain()
        .vos(VoltageScale::Range1 { enable_boost: true })
        .freeze();
    // let pll_cfg = PllConfig {
    //     mux: PllSrc::HSI,
    //     m: PllMDiv::DIV_4,
    //     n: PllNMul::MUL_85,
    //     p: Some(PllPDiv::DIV_2),
    //     q: Some(PllQDiv::DIV_2),
    //     r: Some(PllRDiv::DIV_2),
    // };//170MHz
    let pll_cfg = PllConfig {
        mux: PllSrc::HSE(20.MHz()),
        m: PllMDiv::DIV_4,
        n: PllNMul::MUL_64,
        p: Some(PllPDiv::DIV_2),
        q: Some(PllQDiv::DIV_2),
        r: Some(PllRDiv::DIV_2),
    };//160MHz
    let mut rcc = rcc.freeze(Config::pll().pll_cfg(pll_cfg).boost(true), pwr_cfg);
    let syscfg = dp.SYSCFG;
    let mut exti = dp.EXTI;
    let mut systick = cp.SYST;
    systick.set_clock_source(SystClkSource::Core);
    systick.set_reload(rcc.clocks.core_clk.raw() / 1_000 - 1);
    systick.clear_current();
    systick.enable_interrupt();
    systick.enable_counter();
    let gpioa = dp.GPIOA.split(&mut rcc); //splits GPIOA object -> gpioa.pa0 + gpioa.pa1 + ... gpioa.pa15
    let gpiob = dp.GPIOB.split(&mut rcc);
    let gpioc = dp.GPIOC.split(&mut rcc);

    let _esp_serial = dp
        .USART1
        .usart(
            gpioa.pa9.into_alternate::<7>(),
            gpioa.pa10.into_alternate::<7>(),
            FullConfig::default().wordlength_9().parity_even(),
            &mut rcc,
        )
        .unwrap();
    unsafe {
        (*stm32::USART1::ptr())
            .cr1()
            .modify(|_, w| w.rxneie().set_bit());
    }

    let mut enc_a = gpiob.pb12.into_pull_up_input();
    let mut enc_b = gpiob.pb10.into_pull_up_input();
    let enc_button = gpiob.pb11.into_pull_up_input();
    // let mut enc_a = gpiob.pb12.into_floating_input();
    // let mut enc_b = gpiob.pb10.into_floating_input();
    // let enc_button = gpiob.pb11.into_floating_input();
    // HAL 0.1.0 SysCfgExt::constrain() passes a stack address to its
    // bit-band helper, so enable SYSCFG and route PB3/PC7 through PAC.
    unsafe {
        (*stm32::RCC::ptr())
            .apb2enr()
            .modify(|_, w| w.syscfgen().enabled());
    }
    cortex_m::asm::dsb();
    syscfg.exticr3().modify(|_, w| unsafe { w.exti10().bits(1) });

    syscfg.exticr4().modify(|_, w| unsafe { w.exti12().bits(1) });

    enc_a.trigger_on_edge(&mut exti, SignalEdge::RisingFalling);
    enc_b.trigger_on_edge(&mut exti, SignalEdge::RisingFalling);
    enc_a.enable_interrupt(&mut exti);
    enc_b.enable_interrupt(&mut exti);
    enc_a.clear_interrupt_pending_bit();
    enc_b.clear_interrupt_pending_bit();

    let mut enc = EncButton::new(enc_a, enc_b, enc_button, ButtonLevel::ActiveLow);
    enc.init().unwrap();
    enc.set_fast_timeout(120);
    enc.set_fast_step_timeout(40);
    enc.set_enc_isr(true);
    enc.button_mut().set_button_level(ButtonLevel::ActiveLow);
    enc.button_mut().set_debounce_timeout(50);
    enc.button_mut().set_click_timeout(300);
    enc.button_mut().set_hold_timeout(600);
    enc.button_mut().set_step_timeout(200);
    enc.button_mut().set_timeout(1_000);
    enc.button_mut().attach(button_callback);
    free(|cs| ENCODER.borrow(cs).replace(Some(enc)));

    NVIC::unpend(Interrupt::EXTI15_10);
    //NVIC::unpend(Interrupt::EXTI9_5);
    //NVIC::unpend(Interrupt::EXTI3);
    NVIC::unpend(Interrupt::USART1);
    unsafe {
        NVIC::unmask(Interrupt::EXTI15_10);
        //NVIC::unmask(Interrupt::EXTI9_5);
        //NVIC::unmask(Interrupt::EXTI3);
        NVIC::unmask(Interrupt::USART1);
    }

    let mut backlight = gpiob.pb6.into_push_pull_output();
    backlight.set_high();

    let dc = gpiob.pb7.into_push_pull_output_in_state(PinState::Low);
    let cs = gpioa.pa4.into_push_pull_output_in_state(PinState::High);
    let sck = gpioa.pa5.into_alternate::<5>();
    let mosi = gpioa.pa7.into_alternate::<5>();
    let spi = dp
        .SPI1
        .spi((sck, NoMiso, mosi), MODE_0, 8.MHz(), &mut rcc);
    let spi = ExclusiveDevice::new_no_delay(spi, cs).unwrap();
    let interface = SpiInterface::new(spi, dc);
    let mut oled = Display::new(interface);
    let mut display_delay = DisplayDelay;
    oled.tft.init(&mut display_delay).unwrap();

    let mut app = AppState::new();
    let mut last_draw = 0;
    let mut dirty = true;
    loop {
        let now = MILLIS.load(Ordering::Relaxed);
        let input = free(|cs| {
            let mut encoder = ENCODER.borrow(cs).borrow_mut();
            let enc = encoder.as_mut().unwrap();
            enc.tick(now).unwrap();
            let button = enc.button();
            InputSnapshot {
                action: enc.get_action(now),
                turn: enc.turn(),
                dir: enc.dir(),
                turn_held: enc.turn_held(),
                fast: enc.fast(),
                fast_raw: enc.fstep_raw(),
                fast_step: enc.fstep(),
                adaptive_step: enc.fstep_for(app.number.v.mant.unsigned_abs(), 3),
                counter: enc.encoder().counter,
                press: button.press(),
                click: button.click(),
                hold: button.hold(),
                step: button.step(),
                release: button.release(),
                release_hold: button.release_hold(),
                release_step: button.release_step(),
                has_clicks: button.has_clicks(),
                clicks: button.get_clicks(),
                pressing: button.pressing(),
                holding: button.holding(),
                waiting: button.waiting(),
                busy: button.busy(),
                press_ms: button.press_for(now).unwrap_or(0),
                hold_ms: button.hold_for(now).unwrap_or(0),
                step_ms: button.step_for(now).unwrap_or(0),
                repeat_steps: button.get_steps(now),
                pressed_1s: button.pressed_for(now, 1_000),
                held_500ms: button.held_for(now, 500),
                stepped_500ms: button.stepped_for(now, 500),
                callbacks: CALLBACKS.load(Ordering::Relaxed),
            }
        });
        let wifi_link = free(|cs| *WIFI_LINK.borrow(cs).borrow());
        if app.refresh_wifi_link(wifi_link) {
            dirty = true;
        }

        if app.page == 7 && now.wrapping_sub(app.last_wifi_status_request) > 2_000 {
            request_wifi_status();
            app.last_wifi_status_request = now;
            dirty = true;
        }

        if input.action != Action::None {
            app.last_action = input.action;
            app.last_action_at = now;
            dirty = true;
        }

        if input.turn {
            dirty = true;
            if input.turn_held {
                let old_page = app.page;
                app.page = change_page(app.page, input.dir);
                if old_page == 7 && app.page != 7 {
                    app.wifi_setup_editing = false;
                    app.wifi_setup_char_selected = false;
                    app.wifi_credentials_dirty = false;
                    if app.wifi_link_mode == WifiLinkMode::Setup {
                        app.wifi_status = WifiStatus::Idle;
                    }
                    app.sync_wifi_fields_from_link();
                }
            } else {
                match app.page {
                    2 => {
                        let delta = if input.dir > 0 {
                            input.adaptive_step as i32
                        } else {
                            -(input.adaptive_step as i32)
                        };
                        free(|cs| {
                            let encoder = ENCODER.borrow(cs).borrow();
                            encoder.as_ref().unwrap().kstep(&mut app.number, delta);
                        });
                    }
                    3 => {
                        app.text_scale =
                            (i16::from(app.text_scale) + i16::from(input.dir)).clamp(1, 4) as u8;
                    }
                    4 => {
                        app.graphic_phase =
                            (app.graphic_phase + i16::from(input.dir)).rem_euclid(25);
                    }
                    5 => {
                        app.bitmap_mode = next_mode(app.bitmap_mode, input.dir);
                    }
                    6 => {
                        app.contrast = if input.dir > 0 {
                            app.contrast.saturating_add(8)
                        } else {
                            app.contrast.saturating_sub(8)
                        };
                        oled.set_contrast(app.contrast).unwrap();
                    }
                    7 => {
                        if app.wifi_setup_editing {
                            let char_selected = app.wifi_setup_char_selected;
                            if let Some(field) = app.active_wifi_field_mut() {
                                if char_selected {
                                    field.rotate_char(input.dir);
                                    app.wifi_credentials_dirty = true;
                                } else {
                                    field.move_cursor(input.dir);
                                }
                                app.wifi_status = WifiStatus::Editing;
                            }
                        } else {
                            app.wifi_setup_cursor =
                                move_wifi_setup_row(app.wifi_setup_cursor, input.dir);
                        }
                        reset_encoder_button_sequence();
                    }
                    _ => {}
                }
            }
        }

        if input.click && app.page == 7 {
            app.finalized_clicks = input.clicks;
            dirty = true;
            if app.wifi_setup_editing {
                match input.clicks {
                    1 => {
                        if app.wifi_setup_char_selected {
                            if let Some(field) = app.active_wifi_field_mut() {
                                field.next_cursor();
                            }
                            app.wifi_setup_char_selected = true;
                        } else {
                            app.wifi_setup_char_selected = true;
                        }
                        app.wifi_status = WifiStatus::Editing;
                    }
                    2 => {
                        app.wifi_setup_editing = false;
                        app.wifi_setup_char_selected = false;
                        reset_encoder_button_sequence();
                    }
                    _ => {
                        if let Some(field) = app.active_wifi_field_mut() {
                            field.clear();
                        }
                        app.wifi_status = WifiStatus::Editing;
                        app.wifi_credentials_dirty = true;
                        reset_encoder_button_sequence();
                    }
                }
            } else if input.clicks == 2 {
                match app.wifi_setup_cursor {
                    WifiSetupRow::Status => {}
                    WifiSetupRow::ClearCredentials => {
                        send_wifi_clear();
                        app.wifi_status = WifiStatus::ClearSent;
                        app.wifi_credentials_dirty = false;
                        app.wifi_link_mode = WifiLinkMode::Setup;
                        app.wifi_link_ssid_len = SETUP_AP_SSID.len().min(app.wifi_link_ssid.len());
                        app.wifi_link_ssid[..app.wifi_link_ssid_len]
                            .copy_from_slice(&SETUP_AP_SSID.as_bytes()[..app.wifi_link_ssid_len]);
                        app.wifi_link_password_len =
                            SETUP_AP_PASSWORD.len().min(app.wifi_link_password.len());
                        app.wifi_link_password[..app.wifi_link_password_len].copy_from_slice(
                            &SETUP_AP_PASSWORD.as_bytes()[..app.wifi_link_password_len],
                        );
                        app.wifi_link_page_len = SETUP_AP_PAGE.len().min(app.wifi_link_page.len());
                        app.wifi_link_page[..app.wifi_link_page_len]
                            .copy_from_slice(&SETUP_AP_PAGE.as_bytes()[..app.wifi_link_page_len]);
                        app.sync_wifi_fields_from_link();
                    }
                    WifiSetupRow::Ssid | WifiSetupRow::Password => {
                        app.wifi_setup_editing = true;
                        app.wifi_setup_char_selected = false;
                        app.wifi_status = WifiStatus::Editing;
                    }
                    WifiSetupRow::Connect => {
                        app.wifi_status = if send_wifi_setup(&app.wifi_ssid, &app.wifi_password) {
                            app.wifi_credentials_dirty = true;
                            app.wifi_link_mode = WifiLinkMode::Unknown;
                            WifiStatus::Connecting
                        } else {
                            WifiStatus::EmptySsid
                        };
                    }
                }
                reset_encoder_button_sequence();
            }
        }

        if input.has_clicks && app.page < 7 {
            app.finalized_clicks = input.clicks;
            dirty = true;
            match app.page {
                0 => match input.clicks {
                    1 => {
                        app.encoder_reverse = !app.encoder_reverse;
                        free(|cs| {
                            ENCODER
                                .borrow(cs)
                                .borrow_mut()
                                .as_mut()
                                .unwrap()
                                .set_enc_reverse(app.encoder_reverse);
                        });
                    }
                    2 => {
                        app.encoder_type = next_encoder_type(app.encoder_type);
                        free(|cs| {
                            ENCODER
                                .borrow(cs)
                                .borrow_mut()
                                .as_mut()
                                .unwrap()
                                .set_enc_type(app.encoder_type);
                        });
                    }
                    3 => {
                        free(|cs| {
                            ENCODER
                                .borrow(cs)
                                .borrow_mut()
                                .as_mut()
                                .unwrap()
                                .encoder_mut()
                                .counter = 0;
                        });
                    }
                    _ => {
                        app.encoder_reverse = false;
                        app.encoder_type = EncoderType::Step4Low;
                        free(|cs| {
                            let mut encoder = ENCODER.borrow(cs).borrow_mut();
                            let enc = encoder.as_mut().unwrap();
                            enc.set_enc_reverse(false);
                            enc.set_enc_type(EncoderType::Step4Low);
                        });
                    }
                },
                2 => match input.clicks {
                    1 => app.number.set(0.0),
                    2 => app.number.set(250.0),
                    _ => app.number.set(-250.0),
                },
                3 => match input.clicks {
                    1 => app.text_inverse = !app.text_inverse,
                    2 => app.text_auto_newline = !app.text_auto_newline,
                    _ => {
                        app.text_inverse = false;
                        app.text_auto_newline = true;
                    }
                },
                4 => {
                    for _ in 0..input.clicks {
                        app.graphic_fill = next_fill(app.graphic_fill);
                    }
                }
                5 => {
                    for _ in 0..input.clicks {
                        app.bitmap_mode = next_mode(app.bitmap_mode, 1);
                    }
                }
                6 => match input.clicks {
                    1 => {
                        app.display_inverted = !app.display_inverted;
                        oled.invert_display(app.display_inverted).unwrap();
                    }
                    2 => {
                        app.flip_h = !app.flip_h;
                        oled.flip_h(app.flip_h).unwrap();
                    }
                    3 => {
                        app.flip_v = !app.flip_v;
                        oled.flip_v(app.flip_v).unwrap();
                    }
                    _ => {
                        app.display_inverted = false;
                        app.flip_h = false;
                        app.flip_v = false;
                        oled.invert_display(false).unwrap();
                        oled.flip_h(false).unwrap();
                        oled.flip_v(false).unwrap();
                    }
                },
                _ => {}
            }
        }

        if app.page == 6 && input.hold {
            app.power_on = !app.power_on;
            oled.set_power(app.power_on).unwrap();
            dirty = true;
        }

        if app.page == 7 && input.hold {
            app.wifi_show_password = !app.wifi_show_password;
            dirty = true;
        }

        if !dirty && now.wrapping_sub(last_draw) < 40 {
            continue;
        }
        last_draw = now;
        dirty = false;
        render(&mut oled, &app, input, now).unwrap();
    }
}
