//! SSD1306 / SH1106 OLED driver for `embedded-hal` 1.x.
//!
//! The framebuffer is column-major to match SSD1306 vertical addressing:
//! `buffer[page + x * page_count]`.
//! Pixel-level clearing requires a framebuffer. In unbuffered mode the
//! controller cannot read-modify-write its RAM, so pixel operations replace
//! complete destination bytes.
//!
//! # Quick start (I2C, 128x64, buffered)
//! ```ignore
//! let mut oled = SsdOled::<_, 1024>::new(
//!     I2cInterface::new(i2c, 0x3C),
//!     DisplayType::SSD1306_128x64,
//! );
//! oled.init()?;
//! oled.set_cursor(0, 0)?;
//! oled.print_str("Hello!")?;
//! oled.update()?;
//! ```

use core::fmt::Write;
use embedded_hal::digital::OutputPin;
use embedded_hal::i2c::I2c;
use embedded_hal::spi::SpiDevice;

const OLED_DISPLAY_OFF: u8 = 0xAE;
const OLED_DISPLAY_ON: u8 = 0xAF;
const OLED_COMMAND_MODE: u8 = 0x00;
const OLED_DATA_MODE: u8 = 0x40;
const OLED_ADDRESSING_MODE: u8 = 0x20;
const OLED_VERTICAL: u8 = 0x01;
const OLED_NORMAL_V: u8 = 0xC8;
const OLED_NORMAL_H: u8 = 0xA1;
const OLED_CONTRAST: u8 = 0x81;
const OLED_SETCOMPINS: u8 = 0xDA;
const OLED_SETVCOMDETECT: u8 = 0xDB;
const OLED_CLOCKDIV: u8 = 0xD5;
const OLED_DISPLAY_OFFSET: u8 = 0xD3;
const OLED_PRECHARGE: u8 = 0xD9;
const OLED_SETMULTIPLEX: u8 = 0xA8;
const OLED_COLUMNADDR: u8 = 0x21;
const OLED_PAGEADDR: u8 = 0x22;
const OLED_CHARGEPUMP: u8 = 0x8D;
const SH1106_CHARGEPUMP: u8 = 0xAD;
const SH1106_CHARGEPUMP_ON: u8 = 0x8B;
const OLED_START_LINE: u8 = 0x40;
const OLED_RESUME_RAM_DISPLAY: u8 = 0xA4;
const OLED_NORMALDISPLAY: u8 = 0xA6;
const OLED_INVERTDISPLAY: u8 = 0xA7;
const OLED_FLIP_H: u8 = 0xA0;
const OLED_FLIP_V: u8 = 0xC0;

const OLED_HEIGHT_32: u8 = 0x02;
const OLED_HEIGHT_64: u8 = 0x12;
const OLED_MUX_64: u8 = 0x3F;
const OLED_MUX_32: u8 = 0x1F;

const DISPLAY_WIDTH: usize = 128;
const MAX_X: i16 = 127;
const SH1106_COLUMN_OFFSET: i16 = 2;

static OLED_INIT: [u8; 15] = [
    OLED_DISPLAY_OFF,
    OLED_CLOCKDIV,
    0x80,
    OLED_CHARGEPUMP,
    0x14,
    OLED_ADDRESSING_MODE,
    OLED_VERTICAL,
    OLED_NORMAL_H,
    OLED_NORMAL_V,
    OLED_CONTRAST,
    0x7F,
    OLED_SETVCOMDETECT,
    0x40,
    OLED_NORMALDISPLAY,
    OLED_DISPLAY_ON,
];

static SH1106_INIT: [u8; 23] = [
    OLED_DISPLAY_OFF,
    OLED_CLOCKDIV,
    0x80,
    OLED_SETMULTIPLEX,
    OLED_MUX_64,
    OLED_DISPLAY_OFFSET,
    0x00,
    OLED_START_LINE,
    SH1106_CHARGEPUMP,
    SH1106_CHARGEPUMP_ON,
    OLED_NORMAL_H,
    OLED_NORMAL_V,
    OLED_SETCOMPINS,
    OLED_HEIGHT_64,
    OLED_CONTRAST,
    0x7F,
    OLED_PRECHARGE,
    0x22,
    OLED_SETVCOMDETECT,
    0x40,
    OLED_RESUME_RAM_DISPLAY,
    OLED_NORMALDISPLAY,
    OLED_DISPLAY_ON,
];

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[allow(non_camel_case_types)]
pub enum DisplayType {
    SSD1306_128x32,
    SSD1306_128x64,
    SSH1106_128x64,
}

impl DisplayType {
    const fn is_64(self) -> bool {
        !matches!(self, Self::SSD1306_128x32)
    }
    const fn is_sh1106(self) -> bool {
        matches!(self, Self::SSH1106_128x64)
    }
    const fn page_count(self) -> usize {
        if self.is_64() {
            8
        } else {
            4
        }
    }
    const fn max_row(self) -> u8 {
        self.page_count() as u8 - 1
    }
    const fn max_y(self) -> i16 {
        self.page_count() as i16 * 8 - 1
    }
    const fn compins(self) -> u8 {
        if self.is_64() {
            OLED_HEIGHT_64
        } else {
            OLED_HEIGHT_32
        }
    }
    const fn mux(self) -> u8 {
        if self.is_64() {
            OLED_MUX_64
        } else {
            OLED_MUX_32
        }
    }
    const fn pages_shift(self) -> u8 {
        if self.is_64() {
            3
        } else {
            2
        }
    }
    pub const fn buffer_size(self) -> usize {
        DISPLAY_WIDTH * self.page_count()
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

// ─── Interface trait ───────────────────────────────────────────────────────
pub trait OledInterface {
    type Error;
    fn send_commands(&mut self, data: &[u8]) -> Result<(), Self::Error>;
    fn send_data(&mut self, data: &[u8]) -> Result<(), Self::Error>;
}

// ─── I2C ────────────────────────────────────────────────────────────────────
pub struct I2cInterface<I> {
    i2c: I,
    addr: u8,
}

impl<I: I2c> I2cInterface<I> {
    pub fn new(i2c: I, addr: u8) -> Self {
        Self { i2c, addr }
    }

    pub fn release(self) -> I {
        self.i2c
    }
}

impl<I: I2c> OledInterface for I2cInterface<I> {
    type Error = I::Error;

    fn send_commands(&mut self, data: &[u8]) -> Result<(), Self::Error> {
        const CHUNK: usize = 127;
        let mut packet = [0u8; CHUNK + 1];
        packet[0] = OLED_COMMAND_MODE;
        for chunk in data.chunks(CHUNK) {
            packet[1..=chunk.len()].copy_from_slice(chunk);
            self.i2c.write(self.addr, &packet[..=chunk.len()])?;
        }
        Ok(())
    }

    fn send_data(&mut self, data: &[u8]) -> Result<(), Self::Error> {
        const CHUNK: usize = 127;
        let mut packet = [0u8; CHUNK + 1];
        packet[0] = OLED_DATA_MODE;
        for chunk in data.chunks(CHUNK) {
            packet[1..=chunk.len()].copy_from_slice(chunk);
            self.i2c.write(self.addr, &packet[..=chunk.len()])?;
        }
        Ok(())
    }
}

// ─── SPI ──────────────────────────────────────────────────────────────────────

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

impl<S: SpiDevice, DC: OutputPin> OledInterface for SpiInterface<S, DC> {
    type Error = SpiInterfaceError<S::Error, DC::Error>;

    fn send_commands(&mut self, data: &[u8]) -> Result<(), Self::Error> {
        self.dc.set_low().map_err(SpiInterfaceError::DataCommand)?;
        self.spi.write(data).map_err(SpiInterfaceError::Spi)
    }

    fn send_data(&mut self, data: &[u8]) -> Result<(), Self::Error> {
        self.dc.set_high().map_err(SpiInterfaceError::DataCommand)?;
        self.spi.write(data).map_err(SpiInterfaceError::Spi)
    }
}

pub struct SsdOled<IF, const BUFSIZE: usize> {
    iface: IF,
    dtype: DisplayType,
    buf: [u8; BUFSIZE],
    // cursor / state
    x: i16,
    y: i16,
    shift: u8, // битовый сдвиг по Y внутри страницы
    scale_x: u8,
    scale_y: u8, // = scale_x * 8
    inv_text: bool,
    auto_nl: bool,
    mode: WriteMode,
    getn: bool,
}

impl<IF: OledInterface, const BUFSIZE: usize> SsdOled<IF, BUFSIZE> {
    pub fn new(iface: IF, dtype: DisplayType) -> Self {
        assert!(
            BUFSIZE == 0 || BUFSIZE >= dtype.buffer_size(),
            "framebuffer is smaller than the selected display"
        );
        Self {
            iface,
            dtype,
            buf: [0u8; BUFSIZE],
            x: 0,
            y: 0,
            shift: 0,
            scale_x: 1,
            scale_y: 8,
            inv_text: false,
            auto_nl: false,
            mode: WriteMode::Replace,
            getn: false,
        }
    }
    pub fn init(&mut self) -> Result<(), IF::Error> {
        if self.dtype.is_sh1106() {
            self.iface.send_commands(&SH1106_INIT)?;
        } else {
            self.iface.send_commands(&OLED_INIT)?;
            self.iface.send_commands(&[
                OLED_SETCOMPINS,
                self.dtype.compins(),
                OLED_SETMULTIPLEX,
                self.dtype.mux(),
            ])?;
        }
        self.set_cursor(0, 0)?;
        if BUFSIZE > 0 {
            self.set_window(0, 0, MAX_X, i16::from(self.dtype.max_row()))?;
        }
        self.clear()
    }

    fn set_window(&mut self, x0: i16, p0: i16, x1: i16, p1: i16) -> Result<(), IF::Error> {
        let (x0, x1) = ordered(x0, x1);
        let (p0, p1) = ordered(p0, p1);
        let x0 = x0.clamp(0, MAX_X) as u8;
        let x1 = x1.clamp(0, MAX_X) as u8;
        let max_page = i16::from(self.dtype.max_row());
        let p0 = p0.clamp(0, max_page) as u8;
        let p1 = p1.clamp(0, max_page) as u8;

        if self.dtype.is_sh1106() {
            self.set_sh1106_position(i16::from(x0), i16::from(p0))
        } else {
            self.iface
                .send_commands(&[OLED_COLUMNADDR, x0, x1, OLED_PAGEADDR, p0, p1])
        }
    }

    fn set_sh1106_position(&mut self, x: i16, page: i16) -> Result<(), IF::Error> {
        let column = (x.clamp(0, MAX_X) + SH1106_COLUMN_OFFSET) as u8;
        let page = page.clamp(0, i16::from(self.dtype.max_row())) as u8;
        self.iface
            .send_commands(&[0xB0 | page, column & 0x0F, 0x10 | (column >> 4)])
    }

    fn set_window_shift(
        &mut self,
        x0: i16,
        y0: i16,
        size_x: i16,
        size_y: i16,
    ) -> Result<(), IF::Error> {
        self.shift = y0.rem_euclid(8) as u8;
        if BUFSIZE == 0 && size_x > 0 && size_y > 0 {
            self.set_window(
                x0,
                y0.div_euclid(8),
                x0.saturating_add(size_x - 1),
                y0.saturating_add(size_y - 1).div_euclid(8),
            )?;
        }
        Ok(())
    }

    // ── buffer ────────────────────────────────────────────────────────────────
    #[inline]
    fn buffer_index_page(&self, x: i16, page: i16) -> Option<usize> {
        if !(0..=MAX_X).contains(&x) || !(0..=i16::from(self.dtype.max_row())).contains(&page) {
            return None;
        }
        let index = page as usize + ((x as usize) << usize::from(self.dtype.pages_shift()));
        (index < self.dtype.buffer_size() && index < BUFSIZE).then_some(index)
    }

    #[inline]
    fn buffer_index(&self, x: i16, y: i16) -> Option<usize> {
        self.buffer_index_page(x, y.div_euclid(8))
    }

    fn write_data_buf(&mut self, data: u8, off_y: i16, off_x: i16, mode: WriteMode) {
        let x = self.x.saturating_add(off_x);
        let page = self.y.div_euclid(8).saturating_add(off_y);
        let Some(index) = self.buffer_index_page(x, page) else {
            return;
        };
        match mode {
            WriteMode::Add => self.buf[index] |= data,
            WriteMode::Subtract => self.buf[index] &= !data,
            WriteMode::Replace => self.buf[index] = data,
        }
    }

    fn write_page_byte(
        &mut self,
        x: i16,
        page: i16,
        data: u8,
        mode: WriteMode,
    ) -> Result<(), IF::Error> {
        if let Some(index) = self.buffer_index_page(x, page) {
            match mode {
                WriteMode::Add => self.buf[index] |= data,
                WriteMode::Subtract => self.buf[index] &= !data,
                WriteMode::Replace => self.buf[index] = data,
            }
        } else if BUFSIZE == 0
            && (0..=MAX_X).contains(&x)
            && (0..=i16::from(self.dtype.max_row())).contains(&page)
        {
            self.set_window(x, page, x, page)?;
            self.iface.send_data(&[data])?;
        }
        Ok(())
    }

    fn write_col(
        &mut self,
        data: u8,
        off_y: i16,
        off_x: i16,
        mode: WriteMode,
    ) -> Result<(), IF::Error> {
        if BUFSIZE > 0 {
            self.write_data_buf(data, off_y, off_x, mode);
            Ok(())
        } else {
            self.write_page_byte(
                self.x.saturating_add(off_x),
                self.y.div_euclid(8).saturating_add(off_y),
                data,
                mode,
            )
        }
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

    pub fn buffer(&self) -> &[u8] {
        &self.buf[..self.dtype.buffer_size().min(BUFSIZE)]
    }

    pub fn buffer_mut(&mut self) -> &mut [u8] {
        let size = self.dtype.buffer_size().min(BUFSIZE);
        &mut self.buf[..size]
    }

    pub fn set_cursor(&mut self, x: i16, y: i16) -> Result<(), IF::Error> {
        self.x = x;
        self.y = y;
        self.set_window_shift(x, y, DISPLAY_WIDTH as i16, i16::from(self.scale_y))
    }

    pub fn set_scale(&mut self, scale: u8) -> Result<(), IF::Error> {
        let s = scale.clamp(1, 4);
        self.scale_x = s;
        self.scale_y = s * 8;
        let (x, y) = (self.x, self.y);
        self.set_cursor(x, y)
    }

    pub fn home(&mut self) -> Result<(), IF::Error> {
        self.set_cursor(0, 0)
    }
    pub fn clear(&mut self) -> Result<(), IF::Error> {
        self.fill(0)
    }
    pub fn fill(&mut self, val: u8) -> Result<(), IF::Error> {
        if BUFSIZE > 0 {
            self.buffer_mut().fill(val);
            let (x, y) = (self.x, self.y);
            self.set_cursor(x, y)
        } else {
            let row = [val; DISPLAY_WIDTH];
            if self.dtype.is_sh1106() {
                for page in 0..self.dtype.page_count() {
                    self.set_sh1106_position(0, page as i16)?;
                    self.iface.send_data(&row)?;
                }
            } else {
                self.set_window(0, 0, MAX_X, i16::from(self.dtype.max_row()))?;
                for _ in 0..self.dtype.page_count() {
                    self.iface.send_data(&row)?;
                }
            }
            let (x, y) = (self.x, self.y);
            self.set_cursor(x, y)
        }
    }

    pub fn update(&mut self) -> Result<(), IF::Error> {
        //update all if BUFSIZE > 0
        if BUFSIZE == 0 {
            return Ok(());
        }
        if self.dtype.is_sh1106() {
            let mut row = [0u8; DISPLAY_WIDTH];
            for page in 0..self.dtype.page_count() {
                for (x, byte) in row.iter_mut().enumerate() {
                    *byte = self.buf[page + x * self.dtype.page_count()];
                }
                self.set_sh1106_position(0, page as i16)?;
                self.iface.send_data(&row)?;
            }
            Ok(())
        } else {
            self.set_window(0, 0, MAX_X, i16::from(self.dtype.max_row()))?;
            self.iface.send_data(&self.buf[..self.dtype.buffer_size()])
        }
    }

    pub fn update_region(&mut self, x0: u8, y0: u8, x1: u8, y1: u8) -> Result<(), IF::Error> {
        if BUFSIZE == 0 {
            return Ok(());
        }
        let (x0, x1) = ordered(i16::from(x0), i16::from(x1));
        let (y0, y1) = ordered(i16::from(y0), i16::from(y1));
        let x0 = x0.clamp(0, MAX_X);
        let x1 = x1.clamp(0, MAX_X);
        let p0 = y0.div_euclid(8).clamp(0, i16::from(self.dtype.max_row()));
        let p1 = y1.div_euclid(8).clamp(0, i16::from(self.dtype.max_row()));

        if self.dtype.is_sh1106() {
            let mut row = [0u8; DISPLAY_WIDTH];
            let length = (x1 - x0 + 1) as usize;
            for page in p0..=p1 {
                for (offset, x) in (x0..=x1).enumerate() {
                    row[offset] = self.buf[page as usize + x as usize * self.dtype.page_count()];
                }
                self.set_sh1106_position(x0, page)?;
                self.iface.send_data(&row[..length])?;
            }
            return Ok(());
        }

        self.set_window(x0, p0, x1, p1)?;
        let pages_per_column = self.dtype.page_count();
        let mut col_buf = [0u8; 8];
        for x in x0..=x1 {
            let len = (p1 - p0 + 1) as usize;
            for (i, byte) in col_buf.iter_mut().enumerate().take(len) {
                let index = p0 as usize + i + x as usize * pages_per_column;
                *byte = self.buf[index];
            }
            self.iface.send_data(&col_buf[..len])?;
        }
        Ok(())
    }

    pub fn set_power(&mut self, on: bool) -> Result<(), IF::Error> {
        let cmd = if on {
            OLED_DISPLAY_ON
        } else {
            OLED_DISPLAY_OFF
        };
        self.iface.send_commands(&[cmd])
    }

    pub fn set_contrast(&mut self, val: u8) -> Result<(), IF::Error> {
        self.iface.send_commands(&[OLED_CONTRAST, val])
    }

    pub fn flip_h(&mut self, flip: bool) -> Result<(), IF::Error> {
        let cmd = if flip { OLED_FLIP_H } else { OLED_NORMAL_H };
        self.iface.send_commands(&[cmd])
    }

    pub fn flip_v(&mut self, flip: bool) -> Result<(), IF::Error> {
        let cmd = if flip { OLED_FLIP_V } else { OLED_NORMAL_V };
        self.iface.send_commands(&[cmd])
    }

    pub fn invert_display(&mut self, on: bool) -> Result<(), IF::Error> {
        let cmd = if on {
            OLED_INVERTDISPLAY
        } else {
            OLED_NORMALDISPLAY
        };
        self.iface.send_commands(&[cmd])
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

    // ── graphics ──────────────────────────────────────────────────────────────
    pub fn dot(&mut self, x: i16, y: i16, fill: bool) -> Result<(), IF::Error> {
        if !(0..=MAX_X).contains(&x) || !(0..=self.dtype.max_y()).contains(&y) {
            return Ok(());
        }
        if BUFSIZE > 0 {
            if let Some(index) = self.buffer_index(x, y) {
                let bit = y.rem_euclid(8) as u8;
                if fill {
                    self.buf[index] |= 1 << bit;
                } else {
                    self.buf[index] &= !(1 << bit);
                }
            }
            return Ok(());
        }

        // An unbuffered controller cannot read-modify-write display RAM.
        // Therefore this replaces the complete destination byte.
        let data = u8::from(fill) << y.rem_euclid(8);
        self.write_page_byte(x, y.div_euclid(8), data, WriteMode::Replace)
    }

    pub fn line_v(&mut self, x: i16, y0: i16, y1: i16, fill: bool) -> Result<(), IF::Error> {
        if !(0..=MAX_X).contains(&x) {
            return Ok(());
        }
        let (y0, y1) = ordered(y0, y1);
        if y1 < 0 || y0 > self.dtype.max_y() {
            return Ok(());
        }
        let y0 = y0.max(0);
        let y1 = y1.min(self.dtype.max_y());

        if BUFSIZE > 0 {
            for y in y0..=y1 {
                self.dot(x, y, fill)?;
            }
            return Ok(());
        }

        let end = y1 + 1;
        let byte_fill: u8 = if fill { 0xFF } else { 0x00 };
        let shift = y0.rem_euclid(8) as u8;
        let shift2 = (8 - end.rem_euclid(8)) as u8 & 7;
        let height = (end - y0) as u8;
        let page0 = y0.div_euclid(8);
        let page1 = (end - 1).div_euclid(8);
        let pages = page1 - page0;

        let mut col = [0u8; 9];
        let len = if pages == 0 {
            col[0] = (byte_fill >> (8 - height)) << shift;
            1
        } else {
            col[0] = byte_fill << shift;
            for i in 1..pages {
                col[i as usize] = byte_fill;
            }
            col[pages as usize] = byte_fill >> shift2;
            (pages + 1) as usize
        };

        if self.dtype.is_sh1106() {
            for (offset, data) in col[..len].iter().copied().enumerate() {
                self.write_page_byte(x, page0 + offset as i16, data, WriteMode::Replace)?;
            }
            Ok(())
        } else {
            self.set_window(x, page0, x, page1)?;
            self.iface.send_data(&col[..len])
        }
    }

    pub fn line_h(&mut self, y: i16, x0: i16, x1: i16, fill: bool) -> Result<(), IF::Error> {
        if !(0..=self.dtype.max_y()).contains(&y) {
            return Ok(());
        }
        let (x0, x1) = ordered(x0, x1);
        if x1 < 0 || x0 > MAX_X {
            return Ok(());
        }
        let x0 = x0.max(0);
        let x1 = x1.min(MAX_X);

        if BUFSIZE > 0 {
            for x in x0..=x1 {
                self.dot(x, y, fill)?;
            }
            return Ok(());
        }

        let mask = u8::from(fill) << y.rem_euclid(8);
        let page = y.div_euclid(8);
        self.set_window(x0, page, x1, page)?;
        let count = (x1 - x0 + 1) as usize;
        let data = [mask; DISPLAY_WIDTH];
        self.iface.send_data(&data[..count])
    }

    pub fn line(
        &mut self,
        mut x0: i16,
        mut y0: i16,
        x1: i16,
        y1: i16,
        fill: bool,
    ) -> Result<(), IF::Error> {
        if x0 == x1 {
            return self.line_v(x0, y0, y1, fill);
        }
        if y0 == y1 {
            return self.line_h(y0, x0, x1, fill);
        }

        let dx = (x1 - x0).abs();
        let dy = (y1 - y0).abs();
        let sx = if x0 < x1 { 1i16 } else { -1 };
        let sy = if y0 < y1 { 1i16 } else { -1 };
        let mut err = dx - dy;
        loop {
            self.dot(x0, y0, fill)?;
            if x0 == x1 && y0 == y1 {
                break;
            }
            let e2 = err << 1;
            if e2 > -dy {
                err -= dy;
                x0 += sx;
            }
            if e2 < dx {
                err += dx;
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
    ) -> Result<(), IF::Error> {
        let (x0, x1) = if x0 > x1 { (x1, x0) } else { (x0, x1) };
        let (y0, y1) = if y0 > y1 { (y1, y0) } else { (y0, y1) };

        let on = fill != Fill::Clear;
        if x0 == x1 && y0 == y1 {
            return self.dot(x0, y0, on);
        }
        if x0 == x1 {
            return self.line_v(x0, y0, y1, on);
        }
        if y0 == y1 {
            return self.line_h(y0, x0, x1, on);
        }

        match fill {
            Fill::Stroke => {
                self.line_h(y0, x0 + 1, x1 - 1, true)?;
                self.line_h(y1, x0 + 1, x1 - 1, true)?;
                self.line_v(x0, y0, y1, true)?;
                self.line_v(x1, y0, y1, true)?;
            }
            Fill::Filled | Fill::Clear => {
                let on = fill == Fill::Filled;
                for x in x0..=x1 {
                    self.line_v(x, y0, y1, on)?;
                }
            }
        }
        Ok(())
    }

    pub fn circle(&mut self, cx: i16, cy: i16, r: i16, fill: Fill) -> Result<(), IF::Error> {
        if r < 0 {
            return Ok(());
        }
        if r == 0 {
            return self.dot(cx, cy, fill != Fill::Clear);
        }
        let on = fill != Fill::Clear;
        self.dot(cx, cy + r, on)?;
        self.dot(cx, cy - r, on)?;
        self.dot(cx + r, cy, on)?;
        self.dot(cx - r, cy, on)?;
        if fill != Fill::Stroke {
            self.line_v(cx, cy - r, cy + r - 1, on)?;
        }

        let mut f = 1 - r;
        let mut df_x = 1i16;
        let mut df_y = -2 * r;
        let mut xx = 0i16;
        let mut yy = r;

        while xx < yy {
            if f >= 0 {
                yy -= 1;
                df_y += 2;
                f += df_y;
            }
            xx += 1;
            df_x += 2;
            f += df_x;
            if fill == Fill::Stroke {
                self.dot(cx + xx, cy + yy, true)?;
                self.dot(cx - xx, cy + yy, true)?;
                self.dot(cx + xx, cy - yy, true)?;
                self.dot(cx - xx, cy - yy, true)?;
                self.dot(cx + yy, cy + xx, true)?;
                self.dot(cx - yy, cy + xx, true)?;
                self.dot(cx + yy, cy - xx, true)?;
                self.dot(cx - yy, cy - xx, true)?;
            } else {
                self.line_v(cx + xx, cy - yy, cy + yy, on)?;
                self.line_v(cx - xx, cy - yy, cy + yy, on)?;
                self.line_v(cx + yy, cy - xx, cy + xx, on)?;
                self.line_v(cx - yy, cy - xx, cy + xx, on)?;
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
    ) -> Result<(), IF::Error> {
        let (x0, x1) = ordered(x0, x1);
        let (y0, y1) = ordered(y0, y1);
        if x1 - x0 < 4 || y1 - y0 < 4 {
            return self.rect(x0, y0, x1, y1, fill);
        }
        match fill {
            Fill::Stroke => {
                self.line_v(x0, y0 + 2, y1 - 2, true)?;
                self.line_v(x1, y0 + 2, y1 - 2, true)?;
                self.line_h(y0, x0 + 2, x1 - 2, true)?;
                self.line_h(y1, x0 + 2, x1 - 2, true)?;
                self.dot(x0 + 1, y0 + 1, true)?;
                self.dot(x1 - 1, y0 + 1, true)?;
                self.dot(x1 - 1, y1 - 1, true)?;
                self.dot(x0 + 1, y1 - 1, true)?;
            }
            Fill::Filled | Fill::Clear => {
                let on = fill == Fill::Filled;
                self.line_v(x0, y0 + 2, y1 - 2, on)?;
                self.line_v(x0 + 1, y0 + 1, y1 - 1, on)?;
                self.line_v(x1 - 1, y0 + 1, y1 - 1, on)?;
                self.line_v(x1, y0 + 2, y1 - 2, on)?;
                self.rect(x0 + 2, y0, x1 - 2, y1, fill)?;
            }
        }
        Ok(())
    }

    pub fn draw_bitmap(
        &mut self,
        x: i16,
        y: i16,
        frame: &[u8],
        width: i16,
        height: i16,
        invert: bool,
    ) -> Result<(), IF::Error> {
        self.draw_bitmap_mode(x, y, frame, width, height, invert, WriteMode::Add)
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
    ) -> Result<(), IF::Error> {
        if width <= 0 || height <= 0 {
            return Ok(());
        }

        let width_usize = width as usize;
        let source_pages = (height as usize).div_ceil(8);
        let Some(required) = source_pages.checked_mul(width_usize) else {
            return Ok(());
        };
        if frame.len() < required {
            return Ok(());
        }

        let shift = y.rem_euclid(8) as u8;
        let first_page = y.div_euclid(8);
        let inverse = if invert { 0xFF } else { 0x00 };
        let tail_bits = height.rem_euclid(8) as u8;

        for column in 0..width {
            let display_x = x.saturating_add(column);
            let mut previous = 0u8;
            for source_page in 0..source_pages {
                let index = source_page * width_usize + column as usize;
                let mut data = frame[index] ^ inverse;
                if source_page + 1 == source_pages && tail_bits != 0 {
                    data &= (1u8 << tail_bits) - 1;
                }

                let output = if shift == 0 {
                    data
                } else {
                    (previous >> (8 - shift)) | (data << shift)
                };
                self.write_page_byte(display_x, first_page + source_page as i16, output, mode)?;
                previous = data;
            }

            if shift != 0 {
                self.write_page_byte(
                    display_x,
                    first_page + source_pages as i16,
                    previous >> (8 - shift),
                    mode,
                )?;
            }
        }
        Ok(())
    }

    // ── text ────────────────────────────────────────────────────────────────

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
            0xA8 => 101, // Ё is rendered as Е, matching the C++ implementation.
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

    fn print_glyph(&mut self, glyph: usize) -> Result<(), IF::Error> {
        let scale = i16::from(self.scale_x);
        let height = i16::from(self.scale_y);

        if self.auto_nl && self.x.saturating_add(6 * scale) > MAX_X {
            self.x = 0;
            self.y = self.y.saturating_add(height);
            let (x, y) = (self.x, self.y);
            self.set_cursor(x, y)?;
        }
        if self.y.saturating_add(height) > self.dtype.max_y() + 1 {
            return Ok(());
        }

        let mode = self.mode;

        for column in 0..6 {
            let raw = Self::font_column(glyph, column);
            let bits = if self.inv_text { !raw } else { raw };

            if self.scale_x == 1 {
                if (0..=MAX_X).contains(&self.x) {
                    if self.shift == 0 {
                        self.write_col(bits, 0, 0, mode)?;
                    } else {
                        let sh = self.shift;
                        self.write_col(bits << sh, 0, 0, mode)?;
                        self.write_col(bits >> (8 - sh), 1, 0, mode)?;
                    }
                }
            } else {
                let s = self.scale_x as usize;
                let mut expanded = 0u32;
                for bit in 0u8..8 {
                    let v = (bits >> bit) & 1;
                    for j in 0..s {
                        if v == 1 {
                            expanded |= 1 << (usize::from(bit) * s + j);
                        }
                    }
                }
                for xi in 0..scale {
                    let mut prev: u8 = 0;
                    if !(0..=MAX_X).contains(&self.x.saturating_add(xi)) {
                        continue;
                    }
                    for yi in 0..scale {
                        let byte = (expanded >> (yi as u32 * 8)) as u8;
                        let sh = self.shift;
                        if sh == 0 {
                            self.write_col(byte, yi, xi, mode)?;
                        } else {
                            let m = (prev >> (8 - sh)) | (byte << sh);
                            self.write_col(m, yi, xi, mode)?;
                            prev = byte;
                        }
                    }
                    if self.shift != 0 {
                        let sh = self.shift;
                        self.write_col(prev >> (8 - sh), scale, xi, mode)?;
                    }
                }
            }
            self.x = self.x.saturating_add(scale);
        }
        Ok(())
    }

    /// Prints an ASCII or CP1251 byte.
    pub fn print_char(&mut self, byte: u8) -> Result<(), IF::Error> {
        self.print_glyph(Self::glyph_from_byte(byte))
    }

    /// Prints UTF-8 text, including Russian Cyrillic and `ё`.
    pub fn print_str(&mut self, s: &str) -> Result<(), IF::Error> {
        for character in s.chars() {
            if character == '\n' {
                self.y = self.y.saturating_add(i16::from(self.scale_y));
                let (x, y) = (self.x, self.y);
                self.set_cursor(x, y)?;
                self.getn = true;
                continue;
            }
            if character == '\r' {
                self.x = 0;
                let (x, y) = (self.x, self.y);
                self.set_cursor(x, y)?;
                continue;
            }
            if self.getn && self.auto_nl && character == ' ' && self.x == 0 {
                self.getn = false;
                continue;
            }
            self.getn = false;
            self.print_glyph(Self::glyph_from_char(character))?;
        }
        Ok(())
    }

    pub fn is_end(&self) -> bool {
        self.y > self.dtype.max_y()
    }
}

// ─── impl core::fmt::Write → можно использовать write!(oled, ...) ────────────
impl<IF: OledInterface, const BUFSIZE: usize> Write for SsdOled<IF, BUFSIZE> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.print_str(s).map_err(|_| core::fmt::Error)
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
#[allow(clippy::items_after_test_module)]
mod tests {
    extern crate std;

    use super::*;
    use core::convert::Infallible;
    use embedded_hal::i2c::{ErrorType as I2cErrorType, I2c, Operation};
    use std::{cell::RefCell, rc::Rc, vec::Vec};

    #[derive(Default)]
    struct Log {
        commands: Vec<Vec<u8>>,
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

    impl OledInterface for MockInterface {
        type Error = Infallible;

        fn send_commands(&mut self, data: &[u8]) -> Result<(), Self::Error> {
            self.log.borrow_mut().commands.push(data.to_vec());
            Ok(())
        }

        fn send_data(&mut self, data: &[u8]) -> Result<(), Self::Error> {
            self.log.borrow_mut().data.push(data.to_vec());
            Ok(())
        }
    }

    struct MockI2c {
        writes: Rc<RefCell<Vec<Vec<u8>>>>,
    }

    impl I2cErrorType for MockI2c {
        type Error = Infallible;
    }

    impl I2c for MockI2c {
        fn transaction(
            &mut self,
            _address: u8,
            operations: &mut [Operation<'_>],
        ) -> Result<(), Self::Error> {
            for operation in operations {
                match operation {
                    Operation::Read(bytes) => bytes.fill(0),
                    Operation::Write(bytes) => self.writes.borrow_mut().push(bytes.to_vec()),
                }
            }
            Ok(())
        }
    }

    #[test]
    fn i2c_commands_are_chunked_without_truncation() {
        let writes = Rc::new(RefCell::new(Vec::new()));
        let i2c = MockI2c {
            writes: Rc::clone(&writes),
        };
        let mut interface = I2cInterface::new(i2c, 0x3C);

        interface.send_commands(&[0x55; 200]).unwrap();

        let writes = writes.borrow();
        assert_eq!(writes.len(), 2);
        assert_eq!(writes[0].len(), 128);
        assert_eq!(writes[1].len(), 74);
        assert_eq!(writes[0][0], OLED_COMMAND_MODE);
        assert_eq!(writes[1][0], OLED_COMMAND_MODE);
        assert_eq!(writes.iter().map(Vec::len).sum::<usize>() - 2, 200);
    }

    #[test]
    #[should_panic(expected = "framebuffer is smaller")]
    fn rejects_too_small_framebuffer() {
        let (interface, _) = MockInterface::new();
        let _ = SsdOled::<_, 511>::new(interface, DisplayType::SSD1306_128x32);
    }

    #[test]
    fn pixel_and_lines_are_clipped_and_use_column_major_layout() {
        let (interface, _) = MockInterface::new();
        let mut display = SsdOled::<_, 512>::new(interface, DisplayType::SSD1306_128x32);

        display.dot(1, 9, true).unwrap();
        display.line_h(0, -10, 2, true).unwrap();
        display.dot(128, 0, true).unwrap();

        assert_eq!(display.buffer()[5], 0b0000_0010);
        assert_eq!(display.buffer()[0], 1);
        assert_eq!(display.buffer()[4], 1);
        assert_eq!(display.buffer()[8], 1);
        assert_eq!(
            display.buffer().iter().filter(|&&byte| byte != 0).count(),
            4
        );
    }

    #[test]
    fn shifted_bitmap_uses_requested_coordinates() {
        let (interface, _) = MockInterface::new();
        let mut display = SsdOled::<_, 512>::new(interface, DisplayType::SSD1306_128x32);
        display.set_cursor(80, 24).unwrap();

        display
            .draw_bitmap(2, 4, &[0b1000_0001], 1, 8, false)
            .unwrap();

        assert_eq!(display.buffer()[8], 0b0001_0000);
        assert_eq!(display.buffer()[9], 0b0000_1000);
        assert_eq!(display.buffer()[80 * 4 + 3], 0);
    }

    #[test]
    fn short_bitmap_input_is_ignored_instead_of_panicking() {
        let (interface, _) = MockInterface::new();
        let mut display = SsdOled::<_, 512>::new(interface, DisplayType::SSD1306_128x32);

        display.draw_bitmap(0, 0, &[0xFF], 2, 8, false).unwrap();

        assert!(display.buffer().iter().all(|&byte| byte == 0));
    }

    #[test]
    fn unbuffered_text_clips_negative_pages() {
        let (interface, log) = MockInterface::new();
        let mut display = SsdOled::<_, 0>::new(interface, DisplayType::SSD1306_128x32);
        display.set_cursor(0, -4).unwrap();

        display.print_char(b'A').unwrap();

        let log = log.borrow();
        assert_eq!(log.data.len(), 6);
        assert_eq!(log.data[0], [CHAR_MAP[33][0] >> 4]);
        assert!(log.commands.iter().all(|command| command[5] == 0));
    }

    #[test]
    fn utf8_cyrillic_and_yo_use_correct_glyphs() {
        let (interface, _) = MockInterface::new();
        let mut display = SsdOled::<_, 512>::new(interface, DisplayType::SSD1306_128x32);

        display.print_str("Аё").unwrap();

        for (x, expected) in CHAR_MAP[96].iter().copied().enumerate() {
            assert_eq!(display.buffer()[x * 4], expected);
        }
        for (offset, expected) in CHAR_MAP[160].iter().copied().enumerate() {
            assert_eq!(display.buffer()[(6 + offset) * 4], expected);
        }
    }

    #[test]
    fn sh1106_update_transposes_buffer_and_applies_column_offset() {
        let (interface, log) = MockInterface::new();
        let mut display = SsdOled::<_, 1024>::new(interface, DisplayType::SSH1106_128x64);
        for x in 0..DISPLAY_WIDTH {
            for page in 0..8 {
                display.buffer_mut()[page + x * 8] = (x as u8) ^ (page as u8);
            }
        }

        display.update().unwrap();

        let log = log.borrow();
        assert_eq!(log.data.len(), 8);
        assert_eq!(log.data[3][17], 17 ^ 3);
        assert_eq!(log.commands[0], [0xB0, 0x02, 0x10]);
        assert_eq!(log.commands[7], [0xB7, 0x02, 0x10]);
    }
}

// ─── Таблица символов (ASCII 0x20..0x7E + кириллица Win1251 0xC0..0xFF) ──────

#[rustfmt::skip]
pub(crate) static CHAR_MAP: [[u8; 5]; 161] = [
    // ASCII 0x20–0x7E (95 символов)
    [0x00,0x00,0x00,0x00,0x00], //   32
    [0x00,0x00,0x6F,0x00,0x00], // ! 33
    [0x00,0x07,0x00,0x07,0x00], // " 34
    [0x14,0x7F,0x14,0x7F,0x14], // # 35
    [0x8C,0x92,0xFF,0x92,0x62], // $ 36
    [0x23,0x13,0x08,0x64,0x62], // % 37
    [0x36,0x49,0x56,0x20,0x50], // & 38
    [0x00,0x00,0x07,0x00,0x00], // ' 39
    [0x00,0x1C,0x22,0x41,0x00], // ( 40
    [0x00,0x41,0x22,0x1C,0x00], // ) 41
    [0x14,0x08,0x3E,0x08,0x14], // * 42
    [0x08,0x08,0x3E,0x08,0x08], // + 43
    [0x00,0x50,0x30,0x00,0x00], // , 44
    [0x08,0x08,0x08,0x08,0x08], // - 45
    [0x00,0x60,0x60,0x00,0x00], // . 46
    [0x20,0x10,0x08,0x04,0x02], // / 47
    [0x3E,0x51,0x49,0x45,0x3E], // 0 48
    [0x00,0x42,0x7F,0x40,0x00], // 1 49
    [0x42,0x61,0x51,0x49,0x46], // 2 50
    [0x21,0x41,0x45,0x4B,0x31], // 3 51
    [0x18,0x14,0x12,0x7F,0x10], // 4 52
    [0x27,0x45,0x45,0x45,0x39], // 5 53
    [0x3C,0x4A,0x49,0x49,0x30], // 6 54
    [0x01,0x71,0x09,0x05,0x03], // 7 55
    [0x36,0x49,0x49,0x49,0x36], // 8 56
    [0x06,0x49,0x49,0x29,0x1E], // 9 57
    [0x00,0x36,0x36,0x00,0x00], // : 58
    [0x00,0x56,0x36,0x00,0x00], // ; 59
    [0x08,0x14,0x22,0x41,0x00], // < 60
    [0x14,0x14,0x14,0x14,0x14], // = 61
    [0x00,0x41,0x22,0x14,0x08], // > 62
    [0x02,0x01,0x51,0x09,0x06], // ? 63
    [0x3E,0x41,0x5D,0x49,0x4E], // @ 64
    [0x7E,0x09,0x09,0x09,0x7E], // A 65
    [0x7F,0x49,0x49,0x49,0x36], // B 66
    [0x3E,0x41,0x41,0x41,0x22], // C 67
    [0x7F,0x41,0x41,0x41,0x3E], // D 68
    [0x7F,0x49,0x49,0x49,0x41], // E 69
    [0x7F,0x09,0x09,0x09,0x01], // F 70
    [0x3E,0x41,0x49,0x49,0x7A], // G 71
    [0x7F,0x08,0x08,0x08,0x7F], // H 72
    [0x00,0x41,0x7F,0x41,0x00], // I 73
    [0x20,0x40,0x41,0x3F,0x01], // J 74
    [0x7F,0x08,0x14,0x22,0x41], // K 75
    [0x7F,0x40,0x40,0x40,0x40], // L 76
    [0x7F,0x02,0x0C,0x02,0x7F], // M 77
    [0x7F,0x04,0x08,0x10,0x7F], // N 78
    [0x3E,0x41,0x41,0x41,0x3E], // O 79
    [0x7F,0x09,0x09,0x09,0x06], // P 80
    [0x3E,0x41,0x51,0x21,0x5E], // Q 81
    [0x7F,0x09,0x19,0x29,0x46], // R 82
    [0x46,0x49,0x49,0x49,0x31], // S 83
    [0x01,0x01,0x7F,0x01,0x01], // T 84
    [0x3F,0x40,0x40,0x40,0x3F], // U 85
    [0x0F,0x30,0x40,0x30,0x0F], // V 86
    [0x3F,0x40,0x30,0x40,0x3F], // W 87
    [0x63,0x14,0x08,0x14,0x63], // X 88
    [0x07,0x08,0x70,0x08,0x07], // Y 89
    [0x61,0x51,0x49,0x45,0x43], // Z 90
    [0x00,0x00,0x7F,0x41,0x00], // [ 91
    [0x02,0x04,0x08,0x10,0x20], // \ 92
    [0x00,0x41,0x7F,0x00,0x00], // ] 93
    [0x04,0x02,0x01,0x02,0x04], // ^ 94
    [0x40,0x40,0x40,0x40,0x40], // _ 95
    [0x00,0x00,0x03,0x04,0x00], // ` 96
    [0x20,0x54,0x54,0x54,0x78], // a 97
    [0x7F,0x48,0x44,0x44,0x38], // b 98
    [0x38,0x44,0x44,0x44,0x20], // c 99
    [0x38,0x44,0x44,0x48,0x7F], // d 100
    [0x38,0x54,0x54,0x54,0x18], // e 101
    [0x08,0x7E,0x09,0x01,0x02], // f 102
    [0x0C,0x52,0x52,0x52,0x3E], // g 103
    [0x7F,0x08,0x04,0x04,0x78], // h 104
    [0x00,0x44,0x7D,0x40,0x00], // i 105
    [0x20,0x40,0x44,0x3D,0x00], // j 106
    [0x00,0x7F,0x10,0x28,0x44], // k 107
    [0x00,0x41,0x7F,0x40,0x00], // l 108
    [0x7C,0x04,0x18,0x04,0x78], // m 109
    [0x7C,0x08,0x04,0x04,0x78], // n 110
    [0x38,0x44,0x44,0x44,0x38], // o 111
    [0x7C,0x14,0x14,0x14,0x08], // p 112
    [0x08,0x14,0x14,0x18,0x7C], // q 113
    [0x7C,0x08,0x04,0x04,0x08], // r 114
    [0x48,0x54,0x54,0x54,0x20], // s 115
    [0x04,0x3F,0x44,0x40,0x20], // t 116
    [0x3C,0x40,0x40,0x20,0x7C], // u 117
    [0x1C,0x20,0x40,0x20,0x1C], // v 118
    [0x3C,0x40,0x30,0x40,0x3C], // w 119
    [0x44,0x28,0x10,0x28,0x44], // x 120
    [0x0C,0x50,0x50,0x50,0x3C], // y 121
    [0x44,0x64,0x54,0x4C,0x44], // z 122
    [0x00,0x08,0x36,0x41,0x41], //{ 123
    [0x00,0x00,0x7F,0x00,0x00], // | 124
    [0x41,0x41,0x36,0x08,0x00], // } 125
    [0x04,0x02,0x04,0x08,0x04], // ~ 126
    // — заглушка (0x7F / DEL не печатается)
    [0x00,0x00,0x00,0x00,0x00], // DEL/pad 127 → index 95 (unused)
    // Кириллица Win1251 0xC0–0xFF (64 символа, индексы 96–159)
    [0x7E,0x11,0x11,0x11,0x7E], // А 0xC0
    [0x7F,0x49,0x49,0x49,0x33], // Б 0xC1
    [0x7F,0x49,0x49,0x49,0x36], // В 0xC2
    [0x7F,0x01,0x01,0x01,0x03], // Г 0xC3
    [0xE0,0x51,0x4F,0x41,0xFF], // Д 0xC4
    [0x7F,0x49,0x49,0x49,0x41], // Е 0xC5
    [0x77,0x08,0x7F,0x08,0x77], // Ж 0xC6
    [0x41,0x49,0x49,0x49,0x36], // З 0xC7
    [0x7F,0x10,0x08,0x04,0x7F], // И 0xC8
    [0x7C,0x21,0x12,0x09,0x7C], // Й 0xC9
    [0x7F,0x08,0x14,0x22,0x41], // К 0xCA
    [0x20,0x41,0x3F,0x01,0x7F], // Л 0xCB
    [0x7F,0x02,0x0C,0x02,0x7F], // М 0xCC
    [0x7F,0x08,0x08,0x08,0x7F], // Н 0xCD
    [0x3E,0x41,0x41,0x41,0x3E], // О 0xCE
    [0x7F,0x01,0x01,0x01,0x7F], // П 0xCF
    [0x7F,0x09,0x09,0x09,0x06], // Р 0xD0
    [0x3E,0x41,0x41,0x41,0x22], // С 0xD1
    [0x01,0x01,0x7F,0x01,0x01], // Т 0xD2
    [0x47,0x28,0x10,0x08,0x07], // У 0xD3
    [0x1C,0x22,0x7F,0x22,0x1C], // Ф 0xD4
    [0x63,0x14,0x08,0x14,0x63], // Х 0xD5
    [0x7F,0x40,0x40,0x40,0xFF], // Ц 0xD6
    [0x07,0x08,0x08,0x08,0x7F], // Ч 0xD7
    [0x7F,0x40,0x7F,0x40,0x7F], // Ш 0xD8
    [0x7F,0x40,0x7F,0x40,0xFF], // Щ 0xD9
    [0x01,0x7F,0x48,0x48,0x30], // Ъ 0xDA
    [0x7F,0x48,0x30,0x00,0x7F], // Ы 0xDB
    [0x00,0x7F,0x48,0x48,0x30], // Ь 0xDC
    [0x22,0x41,0x49,0x49,0x3E], // Э 0xDD
    [0x7F,0x08,0x3E,0x41,0x3E], // Ю 0xDE
    [0x46,0x29,0x19,0x09,0x7F], // Я 0xDF
    [0x20,0x54,0x54,0x54,0x78], // а 0xE0
    [0x3C,0x4A,0x4A,0x49,0x31], // б 0xE1
    [0x7C,0x54,0x54,0x28,0x00], // в 0xE2
    [0x7C,0x04,0x04,0x0C,0x00], // г 0xE3
    [0xE0,0x54,0x4C,0x44,0xFC], // д 0xE4
    [0x38,0x54,0x54,0x54,0x18], // е 0xE5
    [0x6C,0x10,0x7C,0x10,0x6C], // ж 0xE6
    [0x44,0x54,0x54,0x28,0x00], // з 0xE7
    [0x7C,0x20,0x10,0x08,0x7C], // и 0xE8
    [0x78,0x42,0x24,0x12,0x78], // й 0xE9
    [0x7C,0x10,0x28,0x44,0x00], // к 0xEA
    [0x20,0x44,0x3C,0x04,0x7C], // л 0xEB
    [0x7C,0x08,0x10,0x08,0x7C], // м 0xEC
    [0x7C,0x10,0x10,0x10,0x7C], // н 0xED
    [0x38,0x44,0x44,0x44,0x38], // о 0xEE
    [0x7C,0x04,0x04,0x04,0x7C], // п 0xEF
    [0x7C,0x14,0x14,0x14,0x08], // р 0xF0
    [0x38,0x44,0x44,0x44,0x00], // с 0xF1
    [0x04,0x04,0x7C,0x04,0x04], // т 0xF2
    [0x0C,0x50,0x50,0x50,0x3C], // у 0xF3
    [0x30,0x48,0xFE,0x48,0x30], // ф 0xF4
    [0x44,0x28,0x10,0x28,0x44], // х 0xF5
    [0x7C,0x40,0x40,0x7C,0xC0], // ц 0xF6
    [0x0C,0x10,0x10,0x10,0x7C], // ч 0xF7
    [0x7C,0x40,0x7C,0x40,0x7C], // ш 0xF8
    [0x7C,0x40,0x7C,0x40,0xFC], // щ 0xF9
    [0x04,0x7C,0x50,0x50,0x20], // ъ 0xFA
    [0x7C,0x50,0x50,0x20,0x7C], // ы 0xFB
    [0x7C,0x50,0x50,0x20,0x00], // ь 0xFC
    [0x28,0x44,0x54,0x54,0x38], // э 0xFD
    [0x7C,0x10,0x38,0x44,0x38], // ю 0xFE
    [0x08,0x54,0x34,0x14,0x7C], // я 0xFF
    [0x38,0x55,0x54,0x55,0x18], // ё (доп.)
];
