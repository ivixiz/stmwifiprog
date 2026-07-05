#![allow(dead_code)]

use embedded_hal::i2c::I2c;

pub const DEFAULT_ADDR: u8 = 0x50;

#[repr(u8)]
#[derive(Clone, Copy)]
pub enum Reg {
    ChipRevId = 0x01,
    Crc       = 0x03,

    Vref      = 0x13,
    Iref      = 0x14,
    SwFrqCon1 = 0x15,
    SwFrqCon2 = 0x16,
    CompMode  = 0x22,
    ModeCon   = 0x24, // проверь по datasheet при тонкой настройке

    Gpra      = 0x28,
    Gprb      = 0x29,
    Gprc      = 0x2A,
    Gprd      = 0x2B,

    StaSys    = 0x58,
    StaBb     = 0x59,
    NvmStat   = 0x5A,
    RFlag     = 0x5B,

    IvmCorRes = 0x64,
    OvmCorRes = 0x65,
    OcrCorRes = 0x67,

    NvmCtrl   = 0x70,
    AdcGo     = 0x71,
}

#[derive(Debug)]
pub enum Error<E> {
    I2c(E),
    Pec,
    BadVoltage,
    BadCurrent,
}

pub struct Mcp19061<I2C> {
    i2c: I2C,
    addr: u8,
    pec_enabled: bool,
}

impl<I2C, E> Mcp19061<I2C>
where
    I2C: I2c<Error = E>,
{
    pub fn new(i2c: I2C, addr: u8) -> Self {
        Self {
            i2c,
            addr,
            pec_enabled: true,
        }
    }

    pub fn without_pec(mut self) -> Self {
        self.pec_enabled = false;
        self
    }

    pub fn release(self) -> I2C {
        self.i2c
    }

    pub fn read_word(&mut self, reg: Reg) -> Result<u16, Error<E>> {
        if self.pec_enabled {
            let mut buf = [0u8; 3];
            self.i2c
                .write_read(self.addr, &[reg as u8], &mut buf)
                .map_err(Error::I2c)?;

            let pec_data = [
                self.addr << 1,
                reg as u8,
                (self.addr << 1) | 1,
                buf[0],
                buf[1],
            ];

            if crc8_smbus(&pec_data) != buf[2] {
                return Err(Error::Pec);
            }

            Ok(u16::from_le_bytes([buf[0], buf[1]]))
        } else {
            let mut buf = [0u8; 2];
            self.i2c
                .write_read(self.addr, &[reg as u8], &mut buf)
                .map_err(Error::I2c)?;

            Ok(u16::from_le_bytes(buf))
        }
    }

    pub fn write_word(&mut self, reg: Reg, value: u16) -> Result<(), Error<E>> {
        let [lo, hi] = value.to_le_bytes();

        if self.pec_enabled {
            let pec = crc8_smbus(&[self.addr << 1, reg as u8, lo, hi]);
            self.i2c
                .write(self.addr, &[reg as u8, lo, hi, pec])
                .map_err(Error::I2c)
        } else {
            self.i2c
                .write(self.addr, &[reg as u8, lo, hi])
                .map_err(Error::I2c)
        }
    }

    pub fn chip_id(&mut self) -> Result<u16, Error<E>> {
        self.read_word(Reg::ChipRevId)
    }

    pub fn status_system(&mut self) -> Result<u16, Error<E>> {
        self.read_word(Reg::StaSys)
    }

    pub fn status_buck_boost(&mut self) -> Result<u16, Error<E>> {
        self.read_word(Reg::StaBb)
    }

    pub fn clear_status(&mut self) -> Result<(), Error<E>> {
        self.write_word(Reg::StaSys, 0xFFFF)?;
        self.write_word(Reg::StaBb, 0xFFFF)?;
        Ok(())
    }

    pub fn set_vout_mv(&mut self, mv: u16, ramp: u8) -> Result<(), Error<E>> {
        if !(3000..=36000).contains(&mv) {
            return Err(Error::BadVoltage);
        }

        let vref_10mv = mv / 10;
        let word = ((vref_10mv & 0x0FFF) << 4) | ((ramp as u16) & 0x0F);
        self.write_word(Reg::Vref, word)
    }

    pub fn read_vout_mv(&mut self) -> Result<u16, Error<E>> {
        let raw = self.read_word(Reg::OvmCorRes)?;
        let code = raw >> 4;
        Ok(code * 10)
    }

    pub fn set_iout_raw_12bit(&mut self, code: u16) -> Result<(), Error<E>> {
        if code > 0x0FFF {
            return Err(Error::BadCurrent);
        }

        self.write_word(Reg::Iref, code << 4)
    }

    pub fn read_iout_raw_12bit(&mut self) -> Result<u16, Error<E>> {
        Ok(self.read_word(Reg::OcrCorRes)? >> 4)
    }

    pub fn save_config_to_nvm(&mut self) -> Result<(), Error<E>> {
        self.write_word(Reg::NvmCtrl, 0x0001)
    }

    pub fn restore_config_from_nvm(&mut self) -> Result<(), Error<E>> {
        self.write_word(Reg::NvmCtrl, 0x0002)
    }
}

fn crc8_smbus(data: &[u8]) -> u8 {
    let mut crc = 0u8;

    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            crc = if (crc & 0x80) != 0 {
                (crc << 1) ^ 0x07
            } else {
                crc << 1
            };
        }
    }

    crc
}