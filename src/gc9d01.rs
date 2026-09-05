//! GC9D01 TFT driver for `embedded-hal` 1.x.
//!
//! The display uses RGB565 over a 4-wire SPI interface. A buffered display
//! stores one `u16` per pixel in row-major order. `BUFSIZE = 0` selects direct,
//! unbuffered drawing.
//!
//! # Quick start (SPI, 160x160, buffered)
//! ```ignore
//! let interface = SpiInterface::new(spi_device, dc);
//! let mut tft = Gc9d01::<_, { 160 * 160 }>::new(
//!     interface,
//!     DisplayType::GC9D01_160x160,
//! );
//! tft.hardware_reset(&mut reset, &mut delay)?;
//! tft.init(&mut delay)?;
//! tft.set_cursor(0, 0)?;
//! tft.print_str("Hello!", Rgb::WHITE)?;
//! tft.update()?;
//! ```

use core::fmt::Write;

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::OutputPin;
use embedded_hal::spi::SpiDevice;

use crate::ssd1306::CHAR_MAP;

const SWRESET: u8 = 0x01;
const SLPOUT: u8 = 0x11;
const SLPIN: u8 = 0x10;
const INVOFF: u8 = 0x20;
const INVON: u8 = 0x21;
const DISPOFF: u8 = 0x28;
const DISPON: u8 = 0x29;
const CASET: u8 = 0x2A;
const RASET: u8 = 0x2B;
const RAMWR: u8 = 0x2C;
const CONTINUE: u8 = 0x3C;
const MADCTL: u8 = 0x36;
const COLMOD: u8 = 0x3A;

const MADCTL_MY: u8 = 0x80;
const MADCTL_MX: u8 = 0x40;
const MADCTL_MV: u8 = 0x20;
const MADCTL_ML: u8 = 0x10;

const RGB565_CHUNK_PIXELS: usize = 128;

// Default vendor sequence used by Espressif's GC9D01 component.
const INIT_COMMANDS: &[(u8, &[u8], u16)] = &[
    (0xFE, &[], 0),
    (0xEF, &[], 0),
    (0x80, &[0xFF], 0),
    (0x81, &[0xFF], 0),
    (0x82, &[0xFF], 0),
    (0x83, &[0xFF], 0),
    (0x84, &[0xFF], 0),
    (0x85, &[0xFF], 0),
    (0x86, &[0xFF], 0),
    (0x87, &[0xFF], 0),
    (0x88, &[0xFF], 0),
    (0x89, &[0xFF], 0),
    (0x8A, &[0xFF], 0),
    (0x8B, &[0xFF], 0),
    (0x8C, &[0xFF], 0),
    (0x8D, &[0xFF], 0),
    (0x8E, &[0xFF], 0),
    (0x8F, &[0xFF], 0),
    (0xEC, &[0x01], 0),
    (0x74, &[0x02, 0x0E, 0x00, 0x00, 0x00, 0x00, 0x00], 0),
    (0x98, &[0x3E], 0),
    (0x99, &[0x3E], 0),
    (0xB5, &[0x0D, 0x0D], 0),
    (0x60, &[0x38, 0x0F, 0x79, 0x67], 0),
    (0x61, &[0x38, 0x11, 0x79, 0x67], 0),
    (0x64, &[0x38, 0x17, 0x71, 0x5F, 0x79, 0x67], 0),
    (0x65, &[0x38, 0x13, 0x71, 0x5B, 0x79, 0x67], 0),
    (0x6A, &[0x00, 0x00], 0),
    (0x6C, &[0x22, 0x02, 0x22, 0x02, 0x22, 0x22, 0x50], 0),
    (
        0x6E,
        &[
            0x03, 0x03, 0x01, 0x01, 0x00, 0x00, 0x0F, 0x0F, 0x0D, 0x0D, 0x0B, 0x0B, 0x09, 0x09,
            0x00, 0x00, 0x00, 0x00, 0x0A, 0x0A, 0x0C, 0x0C, 0x0E, 0x0E, 0x10, 0x10, 0x00, 0x00,
            0x02, 0x02, 0x04, 0x04,
        ],
        0,
    ),
    (0xBF, &[0x01], 0),
    (0xF9, &[0x40], 0),
    (0x9B, &[0x3B], 0),
    (0x93, &[0x33, 0x7F, 0x00], 0),
    (0x7E, &[0x30], 0),
    (0x70, &[0x0D, 0x02, 0x08, 0x0D, 0x02, 0x08], 0),
    (0x71, &[0x0D, 0x02, 0x08], 0),
    (0x91, &[0x0E, 0x09], 0),
    (0xC3, &[0x19], 0),
    (0xC4, &[0x19], 0),
    (0xC9, &[0x3C], 0),
    (0xF0, &[0x53, 0x15, 0x0A, 0x04, 0x00, 0x3E], 0),
    (0xF2, &[0x53, 0x15, 0x0A, 0x04, 0x00, 0x3A], 0),
    (0xF1, &[0x56, 0xA8, 0x7F, 0x33, 0x34, 0x5F], 0),
    (0xF3, &[0x52, 0xA4, 0x7F, 0x33, 0x34, 0xDF], 0),
    (SLPOUT, &[], 200),
    (DISPON, &[], 0),
];

// GC9D01N 40x160 single-gate panels need a different power/GIP setup than
// the round 160x160 dual-gate panel. This is the essential sequence used by
// GC9D01_LTSM's SINGLE_INIT_40x160 profile.
const SINGLE_GATE_40X160_COMMANDS: &[(u8, &[u8], u16)] = &[
    (0xFE, &[], 0),
    (0xEF, &[], 0),
    (0x80, &[0xFF], 0),
    (0x81, &[0xFF], 0),
    (0x82, &[0xFF], 0),
    (0x83, &[0xFF], 0),
    (0x84, &[0xFF], 0),
    (0x85, &[0xFF], 0),
    (0x86, &[0xFF], 0),
    (0x87, &[0xFF], 0),
    (0x88, &[0xFF], 0),
    (0x89, &[0xFF], 0),
    (0x8A, &[0xFF], 0),
    (0x8B, &[0xFF], 0),
    (0x8C, &[0xFF], 0),
    (0x8D, &[0xFF], 0),
    (0x8E, &[0xFF], 0),
    (0x8F, &[0xFF], 0),
    (COLMOD, &[0x05], 0),
    (0xEC, &[0x11], 0),
    (0x7E, &[0x7A], 0),
    (0x74, &[0x02, 0x0E, 0x00, 0x00, 0x28, 0x00, 0x00], 0),
    (0x98, &[0x3E], 0),
    (0x99, &[0x3E], 0),
    (0xB5, &[0x0E, 0x0E], 0),
    (0x60, &[0x38, 0x09, 0x6D, 0x67], 0),
    (0x63, &[0x38, 0xAD, 0x6D, 0x67, 0x05], 0),
    (0x64, &[0x38, 0x0B, 0x70, 0xAB, 0x6D, 0x67], 0),
    (0x66, &[0x38, 0x0F, 0x70, 0xAF, 0x6D, 0x67], 0),
    (0x6A, &[0x00, 0x00], 0),
    (0x68, &[0x3B, 0x08, 0x04, 0x00, 0x04, 0x64, 0x67], 0),
    (0x6C, &[0x22, 0x02, 0x22, 0x02, 0x22, 0x22, 0x50], 0),
    (
        0x6E,
        &[
            0x00, 0x00, 0x00, 0x00, 0x07, 0x01, 0x13, 0x11, 0x0B, 0x09, 0x16, 0x15, 0x1D, 0x1E,
            0x00, 0x00, 0x00, 0x00, 0x1E, 0x1D, 0x15, 0x16, 0x0A, 0x0C, 0x12, 0x14, 0x02, 0x08,
            0x00, 0x00, 0x00, 0x00,
        ],
        0,
    ),
    (0xA9, &[0x1B], 0),
    (0xA8, &[0x6B], 0),
    (0xA8, &[0x6D], 0),
    (0xA7, &[0x40], 0),
    (0xAD, &[0x47], 0),
    (0xAF, &[0x73], 0),
    (0xAF, &[0x73], 0),
    (0xAC, &[0x44], 0),
    (0xA3, &[0x6C], 0),
    (0xCB, &[0x00], 0),
    (0xCD, &[0x22], 0),
    (0xC2, &[0x10], 0),
    (0xC5, &[0x00], 0),
    (0xC6, &[0x0E], 0),
    (0xC7, &[0x1F], 0),
    (0xC8, &[0x0E], 0),
    (0xBF, &[0x00], 0),
    (0xF9, &[0x20], 0),
    (0x9B, &[0x3B], 0),
    (0x93, &[0x33, 0x7F, 0x00], 0),
    (0x70, &[0x0E, 0x0F, 0x03, 0x0E, 0x0F, 0x03], 0),
    (0x71, &[0x0E, 0x16, 0x03], 0),
    (0x91, &[0x0E, 0x09], 0),
    (0xC3, &[0x2C], 0),
    (0xC4, &[0x1A], 0),
    (0xF0, &[0x51, 0x13, 0x0C, 0x06, 0x00, 0x2F], 0),
    (0xF2, &[0x51, 0x13, 0x0C, 0x06, 0x00, 0x33], 0),
    (0xF1, &[0x3C, 0x94, 0x4F, 0x33, 0x34, 0xCF], 0),
    (0xF3, &[0x4D, 0x94, 0x4F, 0x33, 0x34, 0xCF], 0),
    // The module is physically 40x160; expose it as 160x40 in landscape.
    (MADCTL, &[MADCTL_MV | MADCTL_ML], 0),
    (SLPOUT, &[], 200),
    (DISPON, &[], 50),
    (CONTINUE, &[], 0),
];

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Rgb {
    pub r: u8,
    pub g: u8,
    pub b: u8,
}

impl Rgb {
    pub const BLACK: Self = Self::new(0, 0, 0);
    pub const WHITE: Self = Self::new(255, 255, 255);
    pub const RED: Self = Self::new(255, 0, 0);
    pub const GREEN: Self = Self::new(0, 255, 0);
    pub const BLUE: Self = Self::new(0, 0, 255);
    pub const CYAN: Self = Self::new(0, 255, 255);
    pub const MAGENTA: Self = Self::new(255, 0, 255);
    pub const YELLOW: Self = Self::new(255, 255, 0);

    pub const fn new(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b }
    }

    pub const fn to_rgb565(self) -> u16 {
        ((self.r as u16 & 0xF8) << 8) | ((self.g as u16 & 0xFC) << 3) | (self.b as u16 >> 3)
    }

    pub const fn from_rgb565(value: u16) -> Self {
        let r5 = ((value >> 11) & 0x1F) as u8;
        let g6 = ((value >> 5) & 0x3F) as u8;
        let b5 = (value & 0x1F) as u8;
        Self {
            r: (r5 << 3) | (r5 >> 2),
            g: (g6 << 2) | (g6 >> 4),
            b: (b5 << 3) | (b5 >> 2),
        }
    }
}

impl From<(u8, u8, u8)> for Rgb {
    fn from((r, g, b): (u8, u8, u8)) -> Self {
        Self::new(r, g, b)
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[allow(non_camel_case_types)]
pub enum DisplayType {
    GC9D01_50x160,
    GC9D01_160x160,
    GC9D01_160x40,
    GC9D01_120x240,
}

impl DisplayType {
    pub const fn width(self) -> u16 {
        match self {
            Self::GC9D01_50x160 => 50,
            Self::GC9D01_160x160 => 160,
            Self::GC9D01_160x40 => 40,
            Self::GC9D01_120x240 => 120,
        }
    }

    pub const fn height(self) -> u16 {
        match self {
            Self::GC9D01_50x160 | Self::GC9D01_160x160 | Self::GC9D01_160x40 => 160,
            Self::GC9D01_120x240 => 240,
        }
    }

    pub const fn buffer_size(self) -> usize {
        self.width() as usize * self.height() as usize
    }

    const fn default_offset(self) -> (u16, u16) {
        match self {
            // The 50-pixel panel is centered in the controller's 160 columns.
            Self::GC9D01_50x160 => (55, 0),
            Self::GC9D01_160x160 | Self::GC9D01_160x40 | Self::GC9D01_120x240 => (0, 0),
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Fill {
    Clear,
    Filled,
    Stroke,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum WriteMode {
    Add,
    Subtract,
    Replace,
}

pub trait TftInterface {
    type Error;

    fn send_command(&mut self, command: u8, data: &[u8]) -> Result<(), Self::Error>;
    fn send_data(&mut self, data: &[u8]) -> Result<(), Self::Error>;
}

pub struct SpiInterface<S, DC> {
    spi: S,
    dc: DC,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SpiInterfaceError<SE, DE> {
    Spi(SE),
    DataCommand(DE),
}

impl<S: SpiDevice, DC: OutputPin> SpiInterface<S, DC> {
    pub fn new(spi: S, dc: DC) -> Self {
        Self { spi, dc }
    }

    pub fn release(self) -> (S, DC) {
        (self.spi, self.dc)
    }
}

impl<S: SpiDevice, DC: OutputPin> TftInterface for SpiInterface<S, DC> {
    type Error = SpiInterfaceError<S::Error, DC::Error>;

    fn send_command(&mut self, command: u8, data: &[u8]) -> Result<(), Self::Error> {
        self.dc.set_low().map_err(SpiInterfaceError::DataCommand)?;
        self.spi.write(&[command]).map_err(SpiInterfaceError::Spi)?;
        if !data.is_empty() {
            self.dc.set_high().map_err(SpiInterfaceError::DataCommand)?;
            self.spi.write(data).map_err(SpiInterfaceError::Spi)?;
        }
        Ok(())
    }

    fn send_data(&mut self, data: &[u8]) -> Result<(), Self::Error> {
        self.dc.set_high().map_err(SpiInterfaceError::DataCommand)?;
        self.spi.write(data).map_err(SpiInterfaceError::Spi)
    }
}

pub struct Gc9d01<IF, const BUFSIZE: usize> {
    iface: IF,
    dtype: DisplayType,
    buf: [u16; BUFSIZE],
    x_offset: u16,
    y_offset: u16,
    x: i16,
    y: i16,
    scale: u8,
    inv_text: bool,
    auto_nl: bool,
    mode: WriteMode,
    getn: bool,
    background: Rgb,
    text_color: Rgb,
    madctl: u8,
}

impl<IF: TftInterface, const BUFSIZE: usize> Gc9d01<IF, BUFSIZE> {
    pub fn new(iface: IF, dtype: DisplayType) -> Self {
        assert!(
            BUFSIZE == 0 || BUFSIZE >= dtype.buffer_size(),
            "framebuffer is smaller than the selected display"
        );
        let (x_offset, y_offset) = dtype.default_offset();
        let madctl = if dtype == DisplayType::GC9D01_160x40 {
            MADCTL_MV | MADCTL_ML
        } else {
            0
        };
        Self {
            iface,
            dtype,
            buf: [0; BUFSIZE],
            x_offset,
            y_offset,
            x: 0,
            y: 0,
            scale: 1,
            inv_text: false,
            auto_nl: false,
            mode: WriteMode::Replace,
            getn: false,
            background: Rgb::BLACK,
            text_color: Rgb::WHITE,
            madctl,
        }
    }

    pub fn hardware_reset<RST: OutputPin, D: DelayNs>(
        &mut self,
        reset: &mut RST,
        delay: &mut D,
    ) -> Result<(), RST::Error> {
        reset.set_high()?;
        delay.delay_ms(50);
        reset.set_low()?;
        delay.delay_ms(50);
        reset.set_high()?;
        delay.delay_ms(120);
        Ok(())
    }

    pub fn init<D: DelayNs>(&mut self, delay: &mut D) -> Result<(), IF::Error> {
        self.iface.send_command(SWRESET, &[])?;
        delay.delay_ms(20);
        let commands = if self.dtype == DisplayType::GC9D01_160x40 {
            SINGLE_GATE_40X160_COMMANDS
        } else {
            self.iface.send_command(SLPOUT, &[])?;
            delay.delay_ms(120);
            self.iface.send_command(MADCTL, &[self.madctl])?;
            self.iface.send_command(COLMOD, &[0x55])?;
            INIT_COMMANDS
        };

        for &(command, data, delay_ms) in commands {
            self.iface.send_command(command, data)?;
            if delay_ms != 0 {
                delay.delay_ms(u32::from(delay_ms));
            }
        }

        self.clear(Rgb::BLACK)?;
        if BUFSIZE > 0 {
            self.update()?;
        }
        Ok(())
    }

    pub fn interface(&self) -> &IF {
        &self.iface
    }

    pub fn interface_mut(&mut self) -> &mut IF {
        &mut self.iface
    }

    pub fn release(self) -> IF {
        self.iface
    }

    pub fn display_type(&self) -> DisplayType {
        self.dtype
    }

    pub fn width(&self) -> u16 {
        if self.madctl & MADCTL_MV == 0 {
            self.dtype.width()
        } else {
            self.dtype.height()
        }
    }

    pub fn height(&self) -> u16 {
        if self.madctl & MADCTL_MV == 0 {
            self.dtype.height()
        } else {
            self.dtype.width()
        }
    }

    pub fn set_offset(&mut self, x: u16, y: u16) {
        self.x_offset = x;
        self.y_offset = y;
    }

    pub fn buffer(&self) -> &[u16] {
        &self.buf[..self.dtype.buffer_size().min(BUFSIZE)]
    }

    pub fn buffer_mut(&mut self) -> &mut [u16] {
        let size = self.dtype.buffer_size().min(BUFSIZE);
        &mut self.buf[..size]
    }

    pub fn set_cursor(&mut self, x: i16, y: i16) -> Result<(), IF::Error> {
        self.x = x;
        self.y = y;
        Ok(())
    }

    pub fn set_scale(&mut self, scale: u8) -> Result<(), IF::Error> {
        self.scale = scale.clamp(1, 4);
        Ok(())
    }

    pub fn home(&mut self) -> Result<(), IF::Error> {
        self.set_cursor(0, 0)
    }

    pub fn clear(&mut self, rgb: Rgb) -> Result<(), IF::Error> {
        self.background = rgb;
        self.fill(rgb)
    }

    pub fn fill(&mut self, rgb: Rgb) -> Result<(), IF::Error> {
        if BUFSIZE > 0 {
            self.buffer_mut().fill(rgb.to_rgb565());
            return Ok(());
        }
        self.write_solid_rect(0, 0, self.width() as i16 - 1, self.height() as i16 - 1, rgb)
    }

    pub fn update(&mut self) -> Result<(), IF::Error> {
        if BUFSIZE == 0 {
            return Ok(());
        }
        let width = self.width();
        let height = self.height();
        self.set_window(0, 0, width as i16 - 1, height as i16 - 1)?;
        let size = usize::from(width) * usize::from(height);
        send_rgb565(&mut self.iface, &self.buf[..size.min(BUFSIZE)])
    }

    pub fn update_region(&mut self, x0: u8, y0: u8, x1: u8, y1: u8) -> Result<(), IF::Error> {
        if BUFSIZE == 0 {
            return Ok(());
        }
        let Some((x0, y0, x1, y1)) =
            self.clipped_rect(i16::from(x0), i16::from(y0), i16::from(x1), i16::from(y1))
        else {
            return Ok(());
        };
        self.set_window(x0, y0, x1, y1)?;

        let stride = usize::from(self.width());
        let row_len = (x1 - x0 + 1) as usize;
        for y in y0..=y1 {
            let start = y as usize * stride + x0 as usize;
            send_rgb565(&mut self.iface, &self.buf[start..start + row_len])?;
        }
        Ok(())
    }

    pub fn set_power(&mut self, on: bool) -> Result<(), IF::Error> {
        self.iface
            .send_command(if on { DISPON } else { DISPOFF }, &[])
    }

    pub fn set_sleep<D: DelayNs>(&mut self, sleep: bool, delay: &mut D) -> Result<(), IF::Error> {
        self.iface
            .send_command(if sleep { SLPIN } else { SLPOUT }, &[])?;
        delay.delay_ms(120);
        Ok(())
    }

    pub fn flip_h(&mut self, flip: bool) -> Result<(), IF::Error> {
        set_flag(&mut self.madctl, MADCTL_MX, flip);
        self.iface.send_command(MADCTL, &[self.madctl])
    }

    pub fn flip_v(&mut self, flip: bool) -> Result<(), IF::Error> {
        set_flag(&mut self.madctl, MADCTL_MY, flip);
        self.iface.send_command(MADCTL, &[self.madctl])
    }

    pub fn swap_xy(&mut self, swap: bool) -> Result<(), IF::Error> {
        set_flag(&mut self.madctl, MADCTL_MV, swap);
        self.iface.send_command(MADCTL, &[self.madctl])
    }

    pub fn invert_display(&mut self, on: bool) -> Result<(), IF::Error> {
        self.iface
            .send_command(if on { INVON } else { INVOFF }, &[])
    }

    pub fn invert_text(&mut self, on: bool) {
        self.inv_text = on;
    }

    pub fn auto_println(&mut self, on: bool) {
        self.auto_nl = on;
    }

    pub fn set_text_mode(&mut self, mode: WriteMode) {
        self.mode = mode;
    }

    pub fn set_text_color(&mut self, rgb: Rgb) {
        self.text_color = rgb;
    }

    pub fn set_background_color(&mut self, rgb: Rgb) {
        self.background = rgb;
    }

    pub fn dot(&mut self, x: i16, y: i16, fill: bool, rgb: Rgb) -> Result<(), IF::Error> {
        let color = if fill { rgb } else { self.background };
        self.write_pixel(x, y, color)
    }

    pub fn line_v(
        &mut self,
        x: i16,
        y0: i16,
        y1: i16,
        fill: bool,
        rgb: Rgb,
    ) -> Result<(), IF::Error> {
        let color = if fill { rgb } else { self.background };
        self.write_solid_rect(x, y0, x, y1, color)
    }

    pub fn line_h(
        &mut self,
        y: i16,
        x0: i16,
        x1: i16,
        fill: bool,
        rgb: Rgb,
    ) -> Result<(), IF::Error> {
        let color = if fill { rgb } else { self.background };
        self.write_solid_rect(x0, y, x1, y, color)
    }

    pub fn line(
        &mut self,
        mut x0: i16,
        mut y0: i16,
        x1: i16,
        y1: i16,
        fill: bool,
        rgb: Rgb,
    ) -> Result<(), IF::Error> {
        if x0 == x1 {
            return self.line_v(x0, y0, y1, fill, rgb);
        }
        if y0 == y1 {
            return self.line_h(y0, x0, x1, fill, rgb);
        }

        let dx = (x1 - x0).abs();
        let dy = (y1 - y0).abs();
        let sx = if x0 < x1 { 1 } else { -1 };
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut error = dx - dy;
        loop {
            self.dot(x0, y0, fill, rgb)?;
            if x0 == x1 && y0 == y1 {
                break;
            }
            let error2 = error << 1;
            if error2 > -dy {
                error -= dy;
                x0 += sx;
            }
            if error2 < dx {
                error += dx;
                y0 += sy;
            }
        }
        Ok(())
    }

    pub fn rect(
        &mut self,
        x0: i16,
        y0: i16,
        x1: i16,
        y1: i16,
        fill: Fill,
        rgb: Rgb,
    ) -> Result<(), IF::Error> {
        let (x0, x1) = ordered(x0, x1);
        let (y0, y1) = ordered(y0, y1);
        if x0 == x1 && y0 == y1 {
            return self.dot(x0, y0, fill != Fill::Clear, rgb);
        }
        if x0 == x1 {
            return self.line_v(x0, y0, y1, fill != Fill::Clear, rgb);
        }
        if y0 == y1 {
            return self.line_h(y0, x0, x1, fill != Fill::Clear, rgb);
        }
        match fill {
            Fill::Clear => self.write_solid_rect(x0, y0, x1, y1, self.background),
            Fill::Filled => self.write_solid_rect(x0, y0, x1, y1, rgb),
            Fill::Stroke => {
                self.line_h(y0, x0, x1, true, rgb)?;
                self.line_h(y1, x0, x1, true, rgb)?;
                self.line_v(x0, y0 + 1, y1 - 1, true, rgb)?;
                self.line_v(x1, y0 + 1, y1 - 1, true, rgb)
            }
        }
    }

    pub fn circle(
        &mut self,
        cx: i16,
        cy: i16,
        radius: i16,
        fill: Fill,
        rgb: Rgb,
    ) -> Result<(), IF::Error> {
        if radius < 0 {
            return Ok(());
        }
        if radius == 0 {
            return self.dot(cx, cy, fill != Fill::Clear, rgb);
        }
        let color = if fill == Fill::Clear {
            self.background
        } else {
            rgb
        };

        let mut x = radius;
        let mut y = 0i16;
        let mut error = 1 - radius;
        while x >= y {
            if fill == Fill::Stroke {
                self.write_pixel(cx + x, cy + y, color)?;
                self.write_pixel(cx + y, cy + x, color)?;
                self.write_pixel(cx - y, cy + x, color)?;
                self.write_pixel(cx - x, cy + y, color)?;
                self.write_pixel(cx - x, cy - y, color)?;
                self.write_pixel(cx - y, cy - x, color)?;
                self.write_pixel(cx + y, cy - x, color)?;
                self.write_pixel(cx + x, cy - y, color)?;
            } else {
                self.write_solid_rect(cx - x, cy + y, cx + x, cy + y, color)?;
                self.write_solid_rect(cx - x, cy - y, cx + x, cy - y, color)?;
                self.write_solid_rect(cx - y, cy + x, cx + y, cy + x, color)?;
                self.write_solid_rect(cx - y, cy - x, cx + y, cy - x, color)?;
            }
            y += 1;
            if error < 0 {
                error += 2 * y + 1;
            } else {
                x -= 1;
                error += 2 * (y - x) + 1;
            }
        }
        Ok(())
    }

    pub fn round_rect(
        &mut self,
        x0: i16,
        y0: i16,
        x1: i16,
        y1: i16,
        fill: Fill,
        rgb: Rgb,
    ) -> Result<(), IF::Error> {
        let (x0, x1) = ordered(x0, x1);
        let (y0, y1) = ordered(y0, y1);
        if x1 - x0 < 4 || y1 - y0 < 4 {
            return self.rect(x0, y0, x1, y1, fill, rgb);
        }

        match fill {
            Fill::Stroke => {
                self.line_v(x0, y0 + 2, y1 - 2, true, rgb)?;
                self.line_v(x1, y0 + 2, y1 - 2, true, rgb)?;
                self.line_h(y0, x0 + 2, x1 - 2, true, rgb)?;
                self.line_h(y1, x0 + 2, x1 - 2, true, rgb)?;
                self.dot(x0 + 1, y0 + 1, true, rgb)?;
                self.dot(x1 - 1, y0 + 1, true, rgb)?;
                self.dot(x1 - 1, y1 - 1, true, rgb)?;
                self.dot(x0 + 1, y1 - 1, true, rgb)
            }
            Fill::Filled | Fill::Clear => {
                let color = if fill == Fill::Filled {
                    rgb
                } else {
                    self.background
                };
                self.write_solid_rect(x0 + 2, y0, x1 - 2, y1, color)?;
                self.write_solid_rect(x0 + 1, y0 + 1, x0 + 1, y1 - 1, color)?;
                self.write_solid_rect(x1 - 1, y0 + 1, x1 - 1, y1 - 1, color)?;
                self.write_solid_rect(x0, y0 + 2, x0, y1 - 2, color)?;
                self.write_solid_rect(x1, y0 + 2, x1, y1 - 2, color)
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn draw_bitmap(
        &mut self,
        x: i16,
        y: i16,
        frame: &[u8],
        width: i16,
        height: i16,
        invert: bool,
        rgb: Rgb,
    ) -> Result<(), IF::Error> {
        self.draw_bitmap_mode(x, y, frame, width, height, invert, WriteMode::Add, rgb)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn draw_bitmap_mode(
        &mut self,
        x: i16,
        y: i16,
        frame: &[u8],
        width: i16,
        height: i16,
        invert: bool,
        mode: WriteMode,
        rgb: Rgb,
    ) -> Result<(), IF::Error> {
        if width <= 0 || height <= 0 {
            return Ok(());
        }
        let source_pages = (height as usize).div_ceil(8);
        let Some(required) = source_pages.checked_mul(width as usize) else {
            return Ok(());
        };
        if frame.len() < required {
            return Ok(());
        }

        for source_y in 0..height {
            let page = source_y as usize / 8;
            let bit = source_y as usize % 8;
            for source_x in 0..width {
                let index = page * width as usize + source_x as usize;
                let mut on = frame[index] & (1 << bit) != 0;
                if invert {
                    on = !on;
                }
                self.write_mode_pixel(x + source_x, y + source_y, on, mode, rgb)?;
            }
        }
        Ok(())
    }

    pub fn draw_rgb565(
        &mut self,
        x: i16,
        y: i16,
        pixels: &[u16],
        width: i16,
        height: i16,
    ) -> Result<(), IF::Error> {
        if width <= 0 || height <= 0 {
            return Ok(());
        }
        let Some(required) = (width as usize).checked_mul(height as usize) else {
            return Ok(());
        };
        if pixels.len() < required {
            return Ok(());
        }

        if BUFSIZE == 0
            && x >= 0
            && y >= 0
            && x + width <= self.width() as i16
            && y + height <= self.height() as i16
        {
            self.set_window(x, y, x + width - 1, y + height - 1)?;
            return send_rgb565(&mut self.iface, &pixels[..required]);
        }

        for source_y in 0..height {
            for source_x in 0..width {
                let index = source_y as usize * width as usize + source_x as usize;
                self.write_pixel_rgb565(x + source_x, y + source_y, pixels[index])?;
            }
        }
        Ok(())
    }

    pub fn print_char(&mut self, byte: u8, rgb: Rgb) -> Result<(), IF::Error> {
        self.print_glyph(Self::glyph_from_byte(byte), rgb)
    }

    pub fn print_str(&mut self, text: &str, rgb: Rgb) -> Result<(), IF::Error> {
        for character in text.chars() {
            if character == '\n' {
                self.y = self.y.saturating_add(i16::from(self.scale) * 8);
                self.getn = true;
                continue;
            }
            if character == '\r' {
                self.x = 0;
                continue;
            }
            if self.getn && self.auto_nl && character == ' ' && self.x == 0 {
                self.getn = false;
                continue;
            }
            self.getn = false;
            self.print_glyph(Self::glyph_from_char(character), rgb)?;
        }
        Ok(())
    }

    pub fn is_end(&self) -> bool {
        self.y >= self.height() as i16
    }

    fn max_x(&self) -> i16 {
        self.width() as i16 - 1
    }

    fn max_y(&self) -> i16 {
        self.height() as i16 - 1
    }

    fn clipped_rect(&self, x0: i16, y0: i16, x1: i16, y1: i16) -> Option<(i16, i16, i16, i16)> {
        let (x0, x1) = ordered(x0, x1);
        let (y0, y1) = ordered(y0, y1);
        if x1 < 0 || y1 < 0 || x0 > self.max_x() || y0 > self.max_y() {
            return None;
        }
        Some((
            x0.max(0),
            y0.max(0),
            x1.min(self.max_x()),
            y1.min(self.max_y()),
        ))
    }

    fn set_window(
        &mut self,
        x0: i16,
        y0: i16,
        x1: i16,
        y1: i16,
    ) -> Result<(), IF::Error> {
        let (x_offset, y_offset) =
            if self.dtype == DisplayType::GC9D01_160x40
                && self.madctl & MADCTL_MV != 0
            {
                (-60i16, 60i16)
            } else {
                (self.x_offset as i16, self.y_offset as i16)
            };

        let x0 = (x0 + x_offset) as u16;
        let x1 = (x1 + x_offset) as u16;
        let y0 = (y0 + y_offset) as u16;
        let y1 = (y1 + y_offset) as u16;

        self.iface.send_command(
            CASET,
            &[
                (x0 >> 8) as u8,
                x0 as u8,
                (x1 >> 8) as u8,
                x1 as u8,
            ],
        )?;

        self.iface.send_command(
            RASET,
            &[
                (y0 >> 8) as u8,
                y0 as u8,
                (y1 >> 8) as u8,
                y1 as u8,
            ],
        )?;

        self.iface.send_command(RAMWR, &[])
    }

    fn buffer_index(&self, x: i16, y: i16) -> Option<usize> {
        if x < 0 || y < 0 || x > self.max_x() || y > self.max_y() {
            return None;
        }
        let index = y as usize * usize::from(self.width()) + x as usize;
        (index < self.dtype.buffer_size() && index < BUFSIZE).then_some(index)
    }

    fn write_pixel(&mut self, x: i16, y: i16, rgb: Rgb) -> Result<(), IF::Error> {
        self.write_pixel_rgb565(x, y, rgb.to_rgb565())
    }

    fn write_pixel_rgb565(&mut self, x: i16, y: i16, color: u16) -> Result<(), IF::Error> {
        if let Some(index) = self.buffer_index(x, y) {
            self.buf[index] = color;
        } else if BUFSIZE == 0 && x >= 0 && y >= 0 && x <= self.max_x() && y <= self.max_y() {
            self.set_window(x, y, x, y)?;
            // Some GC9D01 single-gate panels lose pixels on 1x1 writes.
            // Match GC9D01_LTSM's DoublePixel workaround.
            send_rgb565(&mut self.iface, &[color, color])?;
        }
        Ok(())
    }

    fn write_solid_rect(
        &mut self,
        x0: i16,
        y0: i16,
        x1: i16,
        y1: i16,
        rgb: Rgb,
    ) -> Result<(), IF::Error> {
        let Some((x0, y0, x1, y1)) = self.clipped_rect(x0, y0, x1, y1) else {
            return Ok(());
        };
        let color = rgb.to_rgb565();
        if BUFSIZE > 0 {
            let stride = usize::from(self.width());
            for y in y0..=y1 {
                let start = y as usize * stride + x0 as usize;
                let end = start + (x1 - x0 + 1) as usize;
                self.buf[start..end].fill(color);
            }
            return Ok(());
        }

        self.set_window(x0, y0, x1, y1)?;
        let count = (x1 - x0 + 1) as usize * (y1 - y0 + 1) as usize;
        send_solid_rgb565(&mut self.iface, color, count)
    }

    fn write_mode_pixel(
        &mut self,
        x: i16,
        y: i16,
        on: bool,
        mode: WriteMode,
        rgb: Rgb,
    ) -> Result<(), IF::Error> {
        match mode {
            WriteMode::Add if on => self.write_pixel(x, y, rgb),
            WriteMode::Subtract if on => self.write_pixel(x, y, self.background),
            WriteMode::Replace => self.write_pixel(x, y, if on { rgb } else { self.background }),
            WriteMode::Add | WriteMode::Subtract => Ok(()),
        }
    }

    fn font_column(glyph: usize, column: usize) -> u8 {
        if column < 5 {
            CHAR_MAP.get(glyph).map_or(0, |columns| columns[column])
        } else {
            0
        }
    }

    fn glyph_from_byte(byte: u8) -> usize {
        match byte {
            b' '..=b'~' => usize::from(byte - b' '),
            0xC0..=0xFF => 96 + usize::from(byte - 0xC0),
            0xA8 => 101,
            0xB8 => 160,
            _ => 0,
        }
    }

    fn glyph_from_char(character: char) -> usize {
        match character {
            ' '..='~' => character as usize - ' ' as usize,
            'А'..='я' => 96 + character as usize - 'А' as usize,
            'Ё' => 101,
            'ё' => 160,
            '–' | '—' => usize::from(b'-' - b' '),
            _ => usize::from(b'?' - b' '),
        }
    }

    fn print_glyph(&mut self, glyph: usize, rgb: Rgb) -> Result<(), IF::Error> {
        let scale = i16::from(self.scale);
        let glyph_width = 6 * scale;
        let glyph_height = 8 * scale;
        if self.auto_nl && self.x.saturating_add(glyph_width) > self.max_x() + 1 {
            self.x = 0;
            self.y = self.y.saturating_add(glyph_height);
        }
        if self.y.saturating_add(glyph_height) > self.max_y() + 1 {
            return Ok(());
        }

        let mode = self.mode;
        for column in 0..6 {
            let raw = Self::font_column(glyph, column);
            let bits = if self.inv_text { !raw } else { raw };
            for source_y in 0..8 {
                let on = bits & (1 << source_y) != 0;
                for scale_y in 0..scale {
                    for scale_x in 0..scale {
                        self.write_mode_pixel(
                            self.x + column as i16 * scale + scale_x,
                            self.y + source_y as i16 * scale + scale_y,
                            on,
                            mode,
                            rgb,
                        )?;
                    }
                }
            }
        }
        self.x = self.x.saturating_add(glyph_width);
        Ok(())
    }
}

impl<IF: TftInterface, const BUFSIZE: usize> Write for Gc9d01<IF, BUFSIZE> {
    fn write_str(&mut self, text: &str) -> core::fmt::Result {
        Gc9d01::print_str(self, text, self.text_color).map_err(|_| core::fmt::Error)
    }
}

fn send_rgb565<IF: TftInterface>(iface: &mut IF, pixels: &[u16]) -> Result<(), IF::Error> {
    let mut bytes = [0u8; RGB565_CHUNK_PIXELS * 2];
    for chunk in pixels.chunks(RGB565_CHUNK_PIXELS) {
        for (index, pixel) in chunk.iter().copied().enumerate() {
            let [high, low] = pixel.to_be_bytes();
            bytes[index * 2] = high;
            bytes[index * 2 + 1] = low;
        }
        iface.send_data(&bytes[..chunk.len() * 2])?;
    }
    Ok(())
}

fn send_solid_rgb565<IF: TftInterface>(
    iface: &mut IF,
    color: u16,
    mut count: usize,
) -> Result<(), IF::Error> {
    let [high, low] = color.to_be_bytes();
    let mut bytes = [0u8; RGB565_CHUNK_PIXELS * 2];
    for pair in bytes.chunks_exact_mut(2) {
        pair[0] = high;
        pair[1] = low;
    }
    while count != 0 {
        let pixels = count.min(RGB565_CHUNK_PIXELS);
        iface.send_data(&bytes[..pixels * 2])?;
        count -= pixels;
    }
    Ok(())
}

fn set_flag(value: &mut u8, flag: u8, enabled: bool) {
    if enabled {
        *value |= flag;
    } else {
        *value &= !flag;
    }
}

fn ordered<T: Ord>(first: T, second: T) -> (T, T) {
    if first <= second {
        (first, second)
    } else {
        (second, first)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use core::convert::Infallible;
    use std::{cell::RefCell, rc::Rc, vec::Vec};

    #[derive(Default)]
    struct Log {
        commands: Vec<(u8, Vec<u8>)>,
        data: Vec<Vec<u8>>,
    }

    struct MockInterface {
        log: Rc<RefCell<Log>>,
    }

    impl MockInterface {
        fn new() -> (Self, Rc<RefCell<Log>>) {
            let log = Rc::new(RefCell::new(Log::default()));
            (
                Self {
                    log: Rc::clone(&log),
                },
                log,
            )
        }
    }

    impl TftInterface for MockInterface {
        type Error = Infallible;

        fn send_command(&mut self, command: u8, data: &[u8]) -> Result<(), Self::Error> {
            self.log
                .borrow_mut()
                .commands
                .push((command, data.to_vec()));
            Ok(())
        }

        fn send_data(&mut self, data: &[u8]) -> Result<(), Self::Error> {
            self.log.borrow_mut().data.push(data.to_vec());
            Ok(())
        }
    }

    #[test]
    fn rgb_channels_are_packed_as_rgb565() {
        assert_eq!(Rgb::RED.to_rgb565(), 0xF800);
        assert_eq!(Rgb::GREEN.to_rgb565(), 0x07E0);
        assert_eq!(Rgb::BLUE.to_rgb565(), 0x001F);
        assert_eq!(Rgb::WHITE.to_rgb565(), 0xFFFF);
        assert_eq!(Rgb::from_rgb565(0xF800), Rgb::RED);
    }

    #[test]
    #[should_panic(expected = "framebuffer is smaller")]
    fn rejects_too_small_framebuffer() {
        let (interface, _) = MockInterface::new();
        let _ = Gc9d01::<_, 7999>::new(interface, DisplayType::GC9D01_50x160);
    }

    #[test]
    fn buffered_primitives_are_clipped_and_row_major() {
        let (interface, _) = MockInterface::new();
        let mut display = Gc9d01::<_, 8000>::new(interface, DisplayType::GC9D01_50x160);

        display.dot(1, 2, true, Rgb::RED).unwrap();
        display.line_h(0, -3, 2, true, Rgb::GREEN).unwrap();
        display.dot(50, 0, true, Rgb::BLUE).unwrap();

        assert_eq!(display.buffer()[2 * 50 + 1], 0xF800);
        assert_eq!(&display.buffer()[..3], &[0x07E0; 3]);
        assert_eq!(
            display.buffer().iter().filter(|&&pixel| pixel != 0).count(),
            4
        );
    }

    #[test]
    fn unbuffered_pixel_uses_panel_offset_and_big_endian_color() {
        let (interface, log) = MockInterface::new();
        let mut display = Gc9d01::<_, 0>::new(interface, DisplayType::GC9D01_50x160);

        display.dot(1, 2, true, Rgb::RED).unwrap();

        let log = log.borrow();
        assert_eq!(log.commands[0], (CASET, std::vec![0, 56, 0, 56]));
        assert_eq!(log.commands[1], (RASET, std::vec![0, 2, 0, 2]));
        assert_eq!(log.commands[2], (RAMWR, std::vec![]));
        assert_eq!(log.data[0], [0xF8, 0x00]);
    }

    #[test]
    fn one_bit_bitmap_uses_requested_rgb_color() {
        let (interface, _) = MockInterface::new();
        let mut display = Gc9d01::<_, 8000>::new(interface, DisplayType::GC9D01_50x160);

        display
            .draw_bitmap(2, 4, &[0b1000_0001], 1, 8, false, Rgb::BLUE)
            .unwrap();

        assert_eq!(display.buffer()[4 * 50 + 2], 0x001F);
        assert_eq!(display.buffer()[11 * 50 + 2], 0x001F);
        assert_eq!(display.buffer()[5 * 50 + 2], 0);
    }
}
