//! Rotary encoder and button handling for `no_std` applications.
//!
//! This is a Rust port of `libbenc.hpp`. Hardware wrappers use
//! [`embedded_hal::digital::InputPin`], while all timing is supplied explicitly
//! as milliseconds. Passing time in makes the library independent of a
//! particular MCU timer and keeps wrap-around handling deterministic.

use core::ops::{Deref, DerefMut};
use embedded_hal::digital::{ErrorType, InputPin};

pub const EB_PRESS: u16 = 1 << 0;
pub const EB_HOLD: u16 = 1 << 1;
pub const EB_STEP: u16 = 1 << 2;
pub const EB_RELEASE: u16 = 1 << 3;
pub const EB_CLICK: u16 = 1 << 4;
pub const EB_CLICKS: u16 = 1 << 5;
pub const EB_TURN: u16 = 1 << 6;
pub const EB_REL_HOLD: u16 = 1 << 7;
pub const EB_REL_HOLD_C: u16 = 1 << 8;
pub const EB_REL_STEP: u16 = 1 << 9;
pub const EB_REL_STEP_C: u16 = 1 << 10;
pub const EB_TIMEOUT: u16 = 1 << 11;

const CLKS_R: u16 = 1 << 0;
const PRS_R: u16 = 1 << 1;
const HLD_R: u16 = 1 << 2;
const STP_R: u16 = 1 << 3;
const REL_R: u16 = 1 << 4;
const PRS: u16 = 1 << 5;
const HLD: u16 = 1 << 6;
const STP: u16 = 1 << 7;
const REL: u16 = 1 << 8;
const BUSY: u16 = 1 << 9;
const DEB: u16 = 1 << 10;
const TOUT: u16 = 1 << 11;
const INV: u16 = 1 << 12;
const BOTH: u16 = 1 << 13;
const BISR: u16 = 1 << 14;
const EHLD: u16 = 1 << 15;

const BUTTON_EVENT_FLAGS: u16 = CLKS_R | PRS_R | HLD_R | STP_R | REL_R;
const STATE_PRESS: u16 = PRS | PRS_R;
const STATE_HOLD: u16 = PRS | HLD | HLD_R;
const STATE_STEP: u16 = PRS | HLD | STP | STP_R;
const STATE_RELEASE: u16 = REL | REL_R;
const STATE_RELEASE_HOLD: u16 = REL | REL_R | HLD;
const STATE_RELEASE_STEP: u16 = REL | REL_R | HLD | STP;
const STATE_CLICK: u16 = REL_R;
const STATE_CLICKS: u16 = CLKS_R;
const STATE_REL_HOLD: u16 = REL_R | HLD;
const STATE_REL_HOLD_C: u16 = CLKS_R | HLD;
const STATE_REL_STEP: u16 = REL_R | HLD | STP;
const STATE_REL_STEP_C: u16 = CLKS_R | HLD | STP;
const FAST_STEPS: [u32; 6] = [1, 10, 100, 1_000, 10_000, 50_000];
const ENG_PREFIXES: [char; 9] = ['p', 'n', 'u', 'm', ' ', 'k', 'M', 'G', 'T'];
const POW10_3: [f32; 9] = [1e-12, 1e-9, 1e-6, 1e-3, 1.0, 1e3, 1e6, 1e9, 1e12];
const ENG_CARRY_TOP: i32 = 100_000;
const ENG_KBASE: i32 = 100;
const ENG_CARRY_DOWN: i32 = ENG_CARRY_TOP / ENG_KBASE;
const TURN_QUEUE_LEN: usize = 16;
const TURN_QUEUE_MASK: usize = TURN_QUEUE_LEN - 1;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u16)]
pub enum Action {
    None = 0,
    Press = EB_PRESS,
    Hold = EB_HOLD,
    Step = EB_STEP,
    Release = EB_RELEASE,
    Click = EB_CLICK,
    Clicks = EB_CLICKS,
    Turn = EB_TURN,
    ReleaseHold = EB_REL_HOLD,
    ReleaseHoldClicks = EB_REL_HOLD_C,
    ReleaseStep = EB_REL_STEP,
    ReleaseStepClicks = EB_REL_STEP_C,
    Timeout = EB_TIMEOUT,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ButtonLevel {
    ActiveLow,
    ActiveHigh,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum EncoderType {
    Step4Low = 0,
    Step4High = 1,
    Step2 = 2,
    Step1 = 3,
}

#[derive(Clone, Copy, Debug)]
pub struct ButtonConfig {
    pub debounce_ms: u32,
    pub click_ms: u32,
    pub hold_ms: u32,
    pub step_ms: u32,
    pub timeout_ms: u32,
}

impl Default for ButtonConfig {
    fn default() -> Self {
        Self {
            debounce_ms: 50,
            click_ms: 500,
            hold_ms: 600,
            step_ms: 200,
            timeout_ms: 1_000,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct EncoderConfig {
    pub encoder_type: EncoderType,
    pub reverse: bool,
    pub fast_ms: u32,
    pub fast_step_ms: u32,
}

impl Default for EncoderConfig {
    fn default() -> Self {
        Self {
            encoder_type: EncoderType::Step4Low,
            reverse: false,
            fast_ms: 120,
            fast_step_ms: 40,
        }
    }
}

pub struct VirtButton {
    pub clicks: u8,
    flags: u16,
    timer: u32,
    timeout_timer: u32,
    press_timer: Option<u32>,
    config: ButtonConfig,
    callback: Option<fn()>,
}

impl Default for VirtButton {
    fn default() -> Self {
        Self::new(ButtonLevel::ActiveHigh)
    }
}

impl VirtButton {
    pub const fn new(level: ButtonLevel) -> Self {
        Self {
            clicks: 0,
            flags: match level {
                ButtonLevel::ActiveLow => INV,
                ButtonLevel::ActiveHigh => 0,
            },
            timer: 0,
            timeout_timer: 0,
            press_timer: None,
            config: ButtonConfig {
                debounce_ms: 50,
                click_ms: 500,
                hold_ms: 600,
                step_ms: 200,
                timeout_ms: 1_000,
            },
            callback: None,
        }
    }

    pub const fn with_config(level: ButtonLevel, config: ButtonConfig) -> Self {
        Self {
            clicks: 0,
            flags: match level {
                ButtonLevel::ActiveLow => INV,
                ButtonLevel::ActiveHigh => 0,
            },
            timer: 0,
            timeout_timer: 0,
            press_timer: None,
            config,
            callback: None,
        }
    }

    pub fn set_hold_timeout(&mut self, timeout_ms: u32) {
        self.config.hold_ms = timeout_ms;
    }

    pub fn set_step_timeout(&mut self, timeout_ms: u32) {
        self.config.step_ms = timeout_ms;
    }

    pub fn set_click_timeout(&mut self, timeout_ms: u32) {
        self.config.click_ms = timeout_ms;
    }

    pub fn set_debounce_timeout(&mut self, timeout_ms: u32) {
        self.config.debounce_ms = timeout_ms;
    }

    pub fn set_timeout(&mut self, timeout_ms: u32) {
        self.config.timeout_ms = timeout_ms;
    }

    pub fn set_button_level(&mut self, level: ButtonLevel) {
        self.write_flag(INV, level == ButtonLevel::ActiveLow);
    }

    pub fn press_isr(&mut self, now_ms: u32) {
        if !self.flag(DEB) {
            self.timer = now_ms;
        }
        self.flags |= DEB | BISR;
    }

    pub fn reset(&mut self) {
        self.clicks = 0;
        self.flags &= INV;
        self.press_timer = None;
    }

    pub fn clear(&mut self, reset_timeout: bool) {
        if reset_timeout && self.flag(TOUT) {
            self.flags &= !TOUT;
        }
        if self.flag(CLKS_R) {
            self.clicks = 0;
        }
        self.flags &= !BUTTON_EVENT_FLAGS;
    }

    pub fn skip_events(&mut self) {
        self.flags |= EHLD;
    }

    pub fn attach(&mut self, callback: fn()) {
        self.callback = Some(callback);
    }

    pub fn detach(&mut self) {
        self.callback = None;
    }

    pub fn press(&self) -> bool {
        self.flag(PRS_R)
    }

    pub fn press_n(&self, count: u8) -> bool {
        self.clicks == count && self.press()
    }

    pub fn click(&self) -> bool {
        self.mask_eq(REL_R | REL | HLD, REL_R)
    }

    pub fn click_n(&self, count: u8) -> bool {
        self.clicks == count && self.click()
    }

    pub fn pressing(&self) -> bool {
        self.flag(PRS)
    }

    pub fn pressing_n(&self, count: u8) -> bool {
        self.clicks == count && self.pressing()
    }

    pub fn hold(&self) -> bool {
        self.flag(HLD_R)
    }

    pub fn hold_n(&self, count: u8) -> bool {
        self.clicks == count && self.hold()
    }

    pub fn holding(&self) -> bool {
        self.mask_eq(PRS | HLD, PRS | HLD)
    }

    pub fn holding_n(&self, count: u8) -> bool {
        self.clicks == count && self.holding()
    }

    pub fn release(&self) -> bool {
        self.mask_eq(REL_R | REL, REL_R | REL)
    }

    pub fn release_n(&self, count: u8) -> bool {
        self.clicks == count && self.release()
    }

    pub fn step(&self) -> bool {
        self.flag(STP_R)
    }

    pub fn step_n(&self, count: u8) -> bool {
        self.clicks == count && self.step()
    }

    pub fn has_clicks(&self) -> bool {
        self.mask_eq(CLKS_R | HLD, CLKS_R)
    }

    pub fn has_clicks_n(&self, count: u8) -> bool {
        self.clicks == count && self.has_clicks()
    }

    pub fn release_hold(&self) -> bool {
        self.mask_eq(REL_R | REL | HLD | STP, REL_R | HLD)
    }

    pub fn release_hold_n(&self, count: u8) -> bool {
        self.clicks == count && self.mask_eq(CLKS_R | HLD | STP, CLKS_R | HLD)
    }

    pub fn release_step(&self) -> bool {
        self.mask_eq(REL_R | REL | STP, REL_R | STP)
    }

    pub fn release_step_n(&self, count: u8) -> bool {
        self.clicks == count && self.mask_eq(CLKS_R | STP, CLKS_R | STP)
    }

    pub fn release_hold_step(&self) -> bool {
        self.release_hold() || self.release_step()
    }

    pub fn release_hold_step_n(&self, count: u8) -> bool {
        self.release_hold_n(count) || self.release_step_n(count)
    }

    pub fn waiting(&self) -> bool {
        self.clicks != 0 && self.mask_eq(PRS | REL, 0)
    }

    pub fn busy(&self) -> bool {
        self.flag(BUSY)
    }

    pub fn get_clicks(&self) -> u8 {
        self.clicks
    }

    pub fn get_steps(&self, now_ms: u32) -> u32 {
        self.step_for(now_ms)
            .map(|elapsed| elapsed.div_ceil(self.config.step_ms.max(1)))
            .unwrap_or(0)
    }

    pub fn action(&self, now_ms: u32) -> u16 {
        let action = match self.flags & 0x01ff {
            STATE_PRESS => EB_PRESS,
            STATE_HOLD => EB_HOLD,
            STATE_STEP => EB_STEP,
            STATE_RELEASE | STATE_RELEASE_HOLD | STATE_RELEASE_STEP => EB_RELEASE,
            STATE_CLICK => EB_CLICK,
            STATE_CLICKS => EB_CLICKS,
            STATE_REL_HOLD => EB_REL_HOLD,
            STATE_REL_HOLD_C => EB_REL_HOLD_C,
            STATE_REL_STEP => EB_REL_STEP,
            STATE_REL_STEP_C => EB_REL_STEP_C,
            _ => 0,
        };
        if action != 0 {
            action
        } else if self.timeout_state(now_ms) {
            EB_TIMEOUT
        } else {
            0
        }
    }

    pub fn get_action(&self, now_ms: u32) -> Action {
        match self.action(now_ms) {
            EB_PRESS => Action::Press,
            EB_HOLD => Action::Hold,
            EB_STEP => Action::Step,
            EB_RELEASE => Action::Release,
            EB_CLICK => Action::Click,
            EB_CLICKS => Action::Clicks,
            EB_TURN => Action::Turn,
            EB_REL_HOLD => Action::ReleaseHold,
            EB_REL_HOLD_C => Action::ReleaseHoldClicks,
            EB_REL_STEP => Action::ReleaseStep,
            EB_REL_STEP_C => Action::ReleaseStepClicks,
            EB_TIMEOUT => Action::Timeout,
            _ => Action::None,
        }
    }

    pub fn timeout(&mut self, now_ms: u32) -> bool {
        if self.timeout_state(now_ms) {
            self.flags &= !TOUT;
            true
        } else {
            false
        }
    }

    pub fn timeout_state(&self, now_ms: u32) -> bool {
        self.flag(TOUT) && elapsed(now_ms, self.timeout_timer) >= self.config.timeout_ms
    }

    pub fn press_for(&self, now_ms: u32) -> Option<u32> {
        self.press_timer.map(|started| elapsed(now_ms, started))
    }

    pub fn pressed_for(&self, now_ms: u32, duration_ms: u32) -> bool {
        self.press_for(now_ms)
            .is_some_and(|time| time > duration_ms)
    }

    pub fn hold_for(&self, now_ms: u32) -> Option<u32> {
        if self.flag(HLD) {
            self.press_for(now_ms)
                .map(|time| time.saturating_sub(self.config.hold_ms))
        } else {
            None
        }
    }

    pub fn held_for(&self, now_ms: u32, duration_ms: u32) -> bool {
        self.hold_for(now_ms).is_some_and(|time| time > duration_ms)
    }

    pub fn step_for(&self, now_ms: u32) -> Option<u32> {
        if self.flag(STP) {
            self.press_for(now_ms)
                .map(|time| time.saturating_sub(self.config.hold_ms.saturating_mul(2)))
        } else {
            None
        }
    }

    pub fn stepped_for(&self, now_ms: u32, duration_ms: u32) -> bool {
        self.step_for(now_ms).is_some_and(|time| time > duration_ms)
    }

    pub fn tick(&mut self, raw_state: bool, now_ms: u32) -> bool {
        self.clear(false);
        let event = self.poll_btn(raw_state, now_ms);
        if event || self.timeout_state(now_ms) {
            self.call(false, now_ms);
        }
        event
    }

    pub fn tick_raw(&mut self, raw_state: bool, now_ms: u32) -> bool {
        self.poll_btn(raw_state, now_ms)
    }

    pub fn call(&mut self, force: bool, now_ms: u32) {
        if let Some(callback) = self.callback {
            if force || self.action(now_ms) != 0 {
                callback();
                self.timeout(now_ms);
            }
        }
    }

    fn poll_btn(&mut self, mut state: bool, now_ms: u32) -> bool {
        if self.flag(BISR) {
            self.flags &= !BISR;
            state = true;
        } else {
            state ^= self.flag(INV);
        }

        if !self.flag(BUSY) {
            if state {
                self.flags |= BUSY;
            } else {
                return false;
            }
        }

        let since_timer = elapsed(now_ms, self.timer);
        if state {
            if !self.flag(PRS) {
                if !self.flag(DEB) && self.config.debounce_ms != 0 {
                    self.flags |= DEB;
                    self.timer = now_ms;
                } else if since_timer >= self.config.debounce_ms || self.config.debounce_ms == 0 {
                    self.flags |= PRS | PRS_R;
                    self.press_timer = Some(now_ms);
                    self.timer = now_ms;
                }
            } else if !self.flag(EHLD) {
                if !self.flag(HLD) {
                    if since_timer >= self.config.hold_ms {
                        self.flags |= HLD_R | HLD;
                        self.timer = now_ms;
                    }
                } else {
                    let timeout = if self.flag(STP) {
                        self.config.step_ms
                    } else {
                        self.config.hold_ms
                    };
                    if since_timer >= timeout {
                        self.flags |= STP | STP_R;
                        self.timer = now_ms;
                    }
                }
            }
        } else {
            if self.flag(PRS) {
                if since_timer >= self.config.debounce_ms {
                    if !self.flag(HLD) {
                        self.clicks = self.clicks.saturating_add(1);
                    }
                    if self.flag(EHLD) {
                        self.clicks = 0;
                    }
                    self.flags |= REL | REL_R;
                    self.flags &= !PRS;
                }
            } else if self.flag(REL) {
                if !self.flag(EHLD) {
                    self.flags |= REL_R;
                }
                self.flags &= !(REL | EHLD);
                self.timer = now_ms;
            } else if self.clicks != 0 {
                if self.flags & (HLD | STP) != 0 || since_timer >= self.config.click_ms {
                    self.flags |= CLKS_R;
                } else {
                    self.press_timer = None;
                }
            } else if self.flag(BUSY) {
                self.flags &= !(HLD | STP | BUSY);
                self.flags |= TOUT;
                self.press_timer = None;
                self.timer = now_ms;
                self.timeout_timer = now_ms;
            }
            self.flags &= !DEB;
        }

        self.flags & BUTTON_EVENT_FLAGS != 0
    }

    #[inline]
    fn flag(&self, flag: u16) -> bool {
        self.flags & flag != 0
    }

    #[inline]
    fn mask_eq(&self, mask: u16, value: u16) -> bool {
        self.flags & mask == value
    }

    #[inline]
    fn write_flag(&mut self, flag: u16, value: bool) {
        if value {
            self.flags |= flag;
        } else {
            self.flags &= !flag;
        }
    }
}

pub struct VirtEncoder {
    previous_a: bool,
    previous_b: bool,
    position: i8,
    direction: i8,
    turn_event: bool,
    isr_event: i8,
    use_isr: bool,
    fast: bool,
    fast_step: u8,
    last_turn_ms: u32,
    config: EncoderConfig,
    pub counter: i32,
}

impl Default for VirtEncoder {
    fn default() -> Self {
        Self::new()
    }
}

impl VirtEncoder {
    pub const fn new() -> Self {
        Self {
            previous_a: false,
            previous_b: false,
            position: 0,
            direction: -1,
            turn_event: false,
            isr_event: 0,
            use_isr: false,
            fast: false,
            fast_step: 0,
            last_turn_ms: 0,
            config: EncoderConfig {
                encoder_type: EncoderType::Step4Low,
                reverse: false,
                fast_ms: 120,
                fast_step_ms: 40,
            },
            counter: 0,
        }
    }

    pub const fn with_config(config: EncoderConfig) -> Self {
        Self {
            previous_a: false,
            previous_b: false,
            position: 0,
            direction: -1,
            turn_event: false,
            isr_event: 0,
            use_isr: false,
            fast: false,
            fast_step: 0,
            last_turn_ms: 0,
            config,
            counter: 0,
        }
    }

    pub fn set_enc_reverse(&mut self, reverse: bool) {
        self.config.reverse = reverse;
    }

    pub fn set_enc_type(&mut self, encoder_type: EncoderType) {
        self.config.encoder_type = encoder_type;
    }

    pub fn set_enc_isr(&mut self, use_isr: bool) {
        self.use_isr = use_isr;
    }

    pub fn uses_isr(&self) -> bool {
        self.use_isr
    }

    pub fn init_enc(&mut self, a: bool, b: bool) {
        self.previous_a = a;
        self.previous_b = b;
        self.position = 0;
    }

    pub fn clear(&mut self) {
        self.turn_event = false;
    }

    pub fn turn(&self) -> bool {
        self.turn_event
    }

    pub fn dir(&self) -> i8 {
        self.direction
    }

    pub fn fast(&self) -> bool {
        self.fast
    }

    pub fn fstep_raw(&self) -> u8 {
        self.fast_step
    }

    pub fn fstep(&self) -> u32 {
        FAST_STEPS[usize::from(self.fast_step).min(FAST_STEPS.len() - 1)]
    }

    pub fn fstep_for(&self, value: u32, trigger: u8) -> u32 {
        if trigger == 0 || self.fast_step <= trigger {
            return self.fstep();
        }
        let shift = u32::from(trigger) + (FAST_STEPS.len() as u32 - 1) - u32::from(self.fast_step);
        value >> shift
    }

    pub fn tick_isr(&mut self, a: bool, b: bool) -> i8 {
        let direction = self.poll_enc(a, b);
        if direction != 0 {
            self.isr_event = direction;
            self.direction = direction;
        }
        direction
    }

    pub fn tick(&mut self, a: bool, b: bool) -> i8 {
        let direction = self.tick_raw(a, b);
        if direction == 0 {
            self.clear();
        }
        direction
    }

    pub fn tick_from_isr(&mut self) -> i8 {
        let direction = self.tick_raw_from_isr();
        if direction == 0 {
            self.clear();
        }
        direction
    }

    pub fn tick_raw(&mut self, a: bool, b: bool) -> i8 {
        let queued = self.tick_raw_from_isr();
        if queued != 0 {
            return queued;
        }
        let direction = self.poll_enc(a, b);
        if direction != 0 {
            self.direction = direction;
            self.turn_event = true;
            self.fast_step = 0;
        }
        direction
    }

    pub fn tick_raw_from_isr(&mut self) -> i8 {
        let direction = self.isr_event;
        if direction == 0 {
            return 0;
        }
        self.isr_event = 0;
        self.direction = direction;
        self.turn_event = true;
        direction
    }

    #[inline]
    pub fn poll_enc(&mut self, a: bool, b: bool) -> i8 {
        let index = ((self.previous_a as u32) << 3)
            | ((self.previous_b as u32) << 2)
            | ((a as u32) << 1)
            | b as u32;
        let value = (0x2442_8118_u32 >> (index << 1)) & 0b11;
        let delta = i8::from(value == 1) - i8::from(value == 2);

        self.previous_a = a;
        self.previous_b = b;
        if delta == 0 {
            return 0;
        }

        self.position = self.position.saturating_add(delta);
        match self.config.encoder_type {
            EncoderType::Step4Low if !(a && b) => return 0,
            EncoderType::Step4High if a || b => return 0,
            EncoderType::Step2 if a ^ b => return 0,
            EncoderType::Step1
            | EncoderType::Step2
            | EncoderType::Step4Low
            | EncoderType::Step4High => {}
        }

        let direction = if (self.position > 0) ^ self.config.reverse {
            -1
        } else {
            1
        };
        self.position = 0;
        self.counter = self.counter.wrapping_add(i32::from(direction));
        direction
    }
}

pub struct VirtEncButton {
    button: VirtButton,
    encoder: VirtEncoder,
    queue: [i8; TURN_QUEUE_LEN],
    queue_head: usize,
    queue_tail: usize,
}

impl Default for VirtEncButton {
    fn default() -> Self {
        Self::new(ButtonLevel::ActiveHigh)
    }
}

impl VirtEncButton {
    pub const fn new(level: ButtonLevel) -> Self {
        Self {
            button: VirtButton::new(level),
            encoder: VirtEncoder::new(),
            queue: [0; TURN_QUEUE_LEN],
            queue_head: 0,
            queue_tail: 0,
        }
    }

    pub fn button(&self) -> &VirtButton {
        &self.button
    }

    pub fn button_mut(&mut self) -> &mut VirtButton {
        &mut self.button
    }

    pub fn encoder(&self) -> &VirtEncoder {
        &self.encoder
    }

    pub fn encoder_mut(&mut self) -> &mut VirtEncoder {
        &mut self.encoder
    }

    pub fn set_fast_timeout(&mut self, timeout_ms: u32) {
        self.encoder.config.fast_ms = timeout_ms;
    }

    pub fn set_fast_step_timeout(&mut self, timeout_ms: u32) {
        self.encoder.config.fast_step_ms = timeout_ms;
    }

    pub fn set_enc_reverse(&mut self, reverse: bool) {
        self.encoder.set_enc_reverse(reverse);
    }

    pub fn set_enc_type(&mut self, encoder_type: EncoderType) {
        self.encoder.set_enc_type(encoder_type);
    }

    pub fn set_enc_isr(&mut self, use_isr: bool) {
        self.encoder.set_enc_isr(use_isr);
    }

    pub fn init_enc(&mut self, a: bool, b: bool) {
        self.encoder.init_enc(a, b);
    }

    pub fn timeout_enc(&self, now_ms: u32) -> bool {
        elapsed(now_ms, self.encoder.last_turn_ms) >= self.encoder.config.fast_step_ms
    }

    pub fn clear(&mut self, reset_timeout: bool, now_ms: u32) {
        self.button.clear(reset_timeout);
        self.encoder.clear();
        if self.timeout_enc(now_ms) {
            self.encoder.fast_step = 0;
        }
    }

    pub fn turn(&self) -> bool {
        self.encoder.turn()
    }

    pub fn dir(&self) -> i8 {
        self.encoder.dir()
    }

    pub fn turn_held(&self) -> bool {
        self.turn() && self.button.flag(EHLD)
    }

    pub fn fast(&self) -> bool {
        self.encoder.fast()
    }

    pub fn right(&self) -> bool {
        self.dir() > 0 && self.turn() && !self.button.flag(EHLD)
    }

    pub fn left(&self) -> bool {
        self.dir() < 0 && self.turn() && !self.button.flag(EHLD)
    }

    pub fn right_held(&self) -> bool {
        self.dir() > 0 && self.turn_held()
    }

    pub fn left_held(&self) -> bool {
        self.dir() < 0 && self.turn_held()
    }

    pub fn encoder_held(&self) -> bool {
        self.button.flag(EHLD)
    }

    pub fn action(&self, now_ms: u32) -> u16 {
        if self.turn() {
            EB_TURN
        } else {
            self.button.action(now_ms)
        }
    }

    pub fn get_action(&self, now_ms: u32) -> Action {
        if self.turn() {
            Action::Turn
        } else {
            self.button.get_action(now_ms)
        }
    }

    pub fn fstep_raw(&self) -> u8 {
        self.encoder.fstep_raw()
    }

    pub fn fstep(&self) -> u32 {
        self.encoder.fstep()
    }

    pub fn fstep_for(&self, value: u32, trigger: u8) -> u32 {
        self.encoder.fstep_for(value, trigger)
    }

    pub fn kstep(&self, number: &mut EngValue, delta: i32) {
        number.step(delta);
    }

    pub fn tick_isr(&mut self, a: bool, b: bool, now_ms: u32) -> i8 {
        let direction = self.encoder.poll_enc(a, b);
        if direction != 0 {
            let fast = self.check_fast(now_ms);
            let next = (self.queue_tail + 1) & TURN_QUEUE_MASK;
            if next != self.queue_head {
                self.queue[self.queue_tail] = encode_turn(direction, fast);
                self.queue_tail = next;
            }
        }
        direction
    }

    pub fn tick(&mut self, a: bool, b: bool, button: bool, now_ms: u32) -> bool {
        self.clear(false, now_ms);
        let direction = if self.encoder.uses_isr() {
            0
        } else {
            self.encoder.poll_enc(a, b)
        };
        let event = self.tick_raw_inner(button, direction, now_ms);
        if event || self.button.timeout_state(now_ms) {
            self.button.call(true, now_ms);
        }
        event
    }

    pub fn tick_button(&mut self, button: bool, now_ms: u32) -> bool {
        self.clear(false, now_ms);
        let event = self.tick_raw_inner(button, 0, now_ms);
        if event || self.button.timeout_state(now_ms) {
            self.button.call(true, now_ms);
        }
        event
    }

    pub fn tick_raw(&mut self, a: bool, b: bool, button: bool, now_ms: u32) -> bool {
        let direction = if self.encoder.uses_isr() {
            0
        } else {
            self.encoder.poll_enc(a, b)
        };
        self.tick_raw_inner(button, direction, now_ms)
    }

    pub fn tick_raw_button(&mut self, button: bool, now_ms: u32) -> bool {
        self.tick_raw_inner(button, 0, now_ms)
    }

    fn tick_raw_inner(&mut self, button: bool, direction: i8, now_ms: u32) -> bool {
        let mut encoder_event = false;
        if let Some((sample_direction, sample_fast)) = self.pop_turn() {
            self.encoder.direction = sample_direction;
            self.encoder.fast = sample_fast;
            encoder_event = true;
        } else if direction != 0 {
            self.encoder.direction = direction;
            self.encoder.fast = self.check_fast(now_ms);
            encoder_event = true;
        }

        if encoder_event {
            if self.button.flag(PRS) {
                self.button.flags |= EHLD;
            } else {
                self.button.clicks = 0;
            }
            self.button.flags |= TOUT;
            self.button.timeout_timer = now_ms;
            self.encoder.turn_event = true;
        }

        self.button.tick_raw(button, now_ms) | encoder_event
    }

    #[inline]
    fn check_fast(&mut self, now_ms: u32) -> bool {
        let delta = elapsed(now_ms, self.encoder.last_turn_ms);
        let threshold = self.encoder.config.fast_ms >> u32::from(self.encoder.fast_step);
        let fast = delta < threshold;
        if fast && usize::from(self.encoder.fast_step) + 1 < FAST_STEPS.len() {
            self.encoder.fast_step += 1;
        }
        self.encoder.last_turn_ms = now_ms;
        fast
    }

    #[inline]
    fn pop_turn(&mut self) -> Option<(i8, bool)> {
        if self.queue_head == self.queue_tail {
            return None;
        }
        let sample = self.queue[self.queue_head];
        self.queue_head = (self.queue_head + 1) & TURN_QUEUE_MASK;
        Some(decode_turn(sample))
    }
}

impl Deref for VirtEncButton {
    type Target = VirtButton;

    fn deref(&self) -> &Self::Target {
        &self.button
    }
}

impl DerefMut for VirtEncButton {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.button
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct EngVal {
    pub mant: i32,
    pub exp3: i8,
    pub sign: i8,
}

impl EngVal {
    pub const ZERO: Self = Self {
        mant: 0,
        exp3: 0,
        sign: 0,
    };
}

#[derive(Clone, Copy, Debug)]
pub struct EngValue {
    pub minv: EngVal,
    pub v: EngVal,
    pub maxv: EngVal,
    pub expz: i8,
}

impl Default for EngValue {
    fn default() -> Self {
        Self {
            minv: EngVal {
                mant: 1_000,
                exp3: -3,
                sign: -1,
            },
            v: EngVal::ZERO,
            maxv: EngVal {
                mant: 1_000,
                exp3: 3,
                sign: 1,
            },
            expz: -12,
        }
    }
}

impl EngValue {
    pub fn constrain(&mut self, max: f32, min: f32, zero_exp: i8) {
        self.minv = Self::make(min);
        self.maxv = Self::make(max);
        self.expz = zero_exp.min(self.minv.exp3);
    }

    pub fn set(&mut self, value: f32) {
        self.v = Self::make(value);
    }

    pub fn make(mut value: f32) -> EngVal {
        if value == 0.0 {
            return EngVal::ZERO;
        }

        let sign = if value < 0.0 {
            value = -value;
            -1
        } else {
            1
        };
        let exp3 = if value >= 1.0 {
            if value >= 1e12 {
                12
            } else if value >= 1e9 {
                9
            } else if value >= 1e6 {
                6
            } else if value >= 1e3 {
                3
            } else {
                0
            }
        } else if value >= 1e-3 {
            -3
        } else if value >= 1e-6 {
            -6
        } else if value >= 1e-9 {
            -9
        } else {
            -12
        };
        let scale_index = ((12 - exp3) / 3) as usize;
        EngVal {
            mant: (value * POW10_3[scale_index] * ENG_KBASE as f32) as i32,
            exp3,
            sign,
        }
    }

    fn scaled_value(value: EngVal) -> f32 {
        if value.sign == 0 {
            return 0.0;
        }
        let index = ((value.exp3.clamp(-12, 12) + 12) / 3) as usize;
        value.sign as f32 * value.mant as f32 * POW10_3[index]
    }

    pub fn prefix(&self) -> char {
        let index = ((self.v.exp3.clamp(-12, 12) + 12) / 3) as usize;
        ENG_PREFIXES[index]
    }

    pub fn mant(&self) -> f32 {
        self.v.mant as f32 / ENG_KBASE as f32 * self.v.sign as f32
    }

    pub fn mantissa(&self) -> f32 {
        self.mant()
    }

    pub fn value(&self) -> f32 {
        if self.v.sign == 0 {
            0.0
        } else {
            self.mant() * POW10_3[((self.v.exp3 + 12) / 3) as usize]
        }
    }

    pub fn as_f32(&self) -> f32 {
        self.value()
    }

    pub fn step(&mut self, delta: i32) {
        if delta == 0 {
            return;
        }

        let delta_sign = delta.signum() as i8;
        let step = delta.unsigned_abs();
        let value = &mut self.v;

        if value.sign == 0 {
            value.sign = delta_sign;
            value.exp3 = self.expz;
        }

        if value.sign != delta_sign {
            if value.mant <= ENG_CARRY_DOWN + 1 && value.exp3 > self.expz {
                value.exp3 -= 3;
                value.mant = value.mant / ENG_KBASE + ENG_CARRY_TOP;
            }
            if value.sign == self.minv.sign
                && value.exp3 <= self.minv.exp3
                && value.sign > 0
                && value.mant <= self.minv.mant
            {
                value.mant = self.minv.mant;
                return;
            }
            if step >= value.mant as u32 {
                value.mant = 0;
                value.sign = 0;
            } else {
                value.mant -= step as i32;
            }
            return;
        }

        while value.mant >= ENG_CARRY_TOP - 1 {
            if value.exp3 >= self.maxv.exp3 {
                *value = self.maxv;
                return;
            }
            value.exp3 += 3;
            value.mant /= ENG_CARRY_DOWN;
        }

        if value.sign > 0 {
            if Self::scaled_value(*value) >= Self::scaled_value(self.maxv) {
                *value = self.maxv;
                return;
            }
        } else if Self::scaled_value(*value) <= Self::scaled_value(self.minv) {
            *value = self.minv;
            return;
        }

        value.mant += step as i32;
    }
}

pub type EngV = EngValue;

#[derive(Debug)]
pub enum EncoderError<EA, EB> {
    A(EA),
    B(EB),
}

#[derive(Debug)]
pub enum EncButtonError<EA, EB, ES> {
    A(EA),
    B(EB),
    Button(ES),
}

pub type EncButtonResult<A, B, S, T = bool> = Result<
    T,
    EncButtonError<<A as ErrorType>::Error, <B as ErrorType>::Error, <S as ErrorType>::Error>,
>;

pub struct Button<P> {
    pin: P,
    core: VirtButton,
}

impl<P> Button<P>
where
    P: InputPin,
{
    pub const fn new(pin: P, level: ButtonLevel) -> Self {
        Self {
            pin,
            core: VirtButton::new(level),
        }
    }

    pub fn read(&mut self) -> Result<bool, P::Error> {
        let raw = self.pin.is_high()?;
        Ok(raw ^ self.core.flag(INV))
    }

    pub fn tick(&mut self, now_ms: u32) -> Result<bool, P::Error> {
        let raw = self.pin.is_high()?;
        Ok(self.core.tick(raw, now_ms))
    }

    pub fn tick_raw(&mut self, now_ms: u32) -> Result<bool, P::Error> {
        let raw = self.pin.is_high()?;
        Ok(self.core.tick_raw(raw, now_ms))
    }

    pub fn release_pin(self) -> P {
        self.pin
    }
}

impl<P> Deref for Button<P> {
    type Target = VirtButton;

    fn deref(&self) -> &Self::Target {
        &self.core
    }
}

impl<P> DerefMut for Button<P> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.core
    }
}

pub struct Encoder<A, B> {
    a: A,
    b: B,
    core: VirtEncoder,
}

impl<A, B> Encoder<A, B>
where
    A: InputPin,
    B: InputPin,
{
    pub const fn new(a: A, b: B) -> Self {
        Self {
            a,
            b,
            core: VirtEncoder::new(),
        }
    }

    pub fn init(&mut self) -> Result<(), EncoderError<A::Error, B::Error>> {
        let a = self.a.is_high().map_err(EncoderError::A)?;
        let b = self.b.is_high().map_err(EncoderError::B)?;
        self.core.init_enc(a, b);
        Ok(())
    }

    pub fn tick_isr(&mut self) -> Result<i8, EncoderError<A::Error, B::Error>> {
        let a = self.a.is_high().map_err(EncoderError::A)?;
        let b = self.b.is_high().map_err(EncoderError::B)?;
        Ok(self.core.tick_isr(a, b))
    }

    pub fn tick(&mut self) -> Result<i8, EncoderError<A::Error, B::Error>> {
        if self.core.uses_isr() {
            Ok(self.core.tick_from_isr())
        } else {
            let a = self.a.is_high().map_err(EncoderError::A)?;
            let b = self.b.is_high().map_err(EncoderError::B)?;
            Ok(self.core.tick(a, b))
        }
    }

    pub fn tick_raw(&mut self) -> Result<i8, EncoderError<A::Error, B::Error>> {
        if self.core.uses_isr() {
            Ok(self.core.tick_raw_from_isr())
        } else {
            let a = self.a.is_high().map_err(EncoderError::A)?;
            let b = self.b.is_high().map_err(EncoderError::B)?;
            Ok(self.core.tick_raw(a, b))
        }
    }

    pub fn release_pins(self) -> (A, B) {
        (self.a, self.b)
    }
}

impl<A, B> Deref for Encoder<A, B> {
    type Target = VirtEncoder;

    fn deref(&self) -> &Self::Target {
        &self.core
    }
}

impl<A, B> DerefMut for Encoder<A, B> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.core
    }
}

pub struct EncButton<A, B, S> {
    a: A,
    b: B,
    button: S,
    core: VirtEncButton,
}

impl<A, B, S> EncButton<A, B, S>
where
    A: InputPin,
    B: InputPin,
    S: InputPin,
{
    pub const fn new(a: A, b: B, button: S, level: ButtonLevel) -> Self {
        Self {
            a,
            b,
            button,
            core: VirtEncButton::new(level),
        }
    }

    pub fn init(&mut self) -> Result<(), EncoderError<A::Error, B::Error>> {
        let a = self.a.is_high().map_err(EncoderError::A)?;
        let b = self.b.is_high().map_err(EncoderError::B)?;
        self.core.init_enc(a, b);
        Ok(())
    }

    pub fn tick_isr(&mut self, now_ms: u32) -> Result<i8, EncoderError<A::Error, B::Error>> {
        let a = self.a.is_high().map_err(EncoderError::A)?;
        let b = self.b.is_high().map_err(EncoderError::B)?;
        Ok(self.core.tick_isr(a, b, now_ms))
    }

    pub fn tick(&mut self, now_ms: u32) -> EncButtonResult<A, B, S> {
        let button = self.button.is_high().map_err(EncButtonError::Button)?;
        if self.core.encoder.uses_isr() {
            Ok(self.core.tick_button(button, now_ms))
        } else {
            let a = self.a.is_high().map_err(EncButtonError::A)?;
            let b = self.b.is_high().map_err(EncButtonError::B)?;
            Ok(self.core.tick(a, b, button, now_ms))
        }
    }

    pub fn tick_raw(&mut self, now_ms: u32) -> EncButtonResult<A, B, S> {
        let button = self.button.is_high().map_err(EncButtonError::Button)?;
        if self.core.encoder.uses_isr() {
            Ok(self.core.tick_raw_button(button, now_ms))
        } else {
            let a = self.a.is_high().map_err(EncButtonError::A)?;
            let b = self.b.is_high().map_err(EncButtonError::B)?;
            Ok(self.core.tick_raw(a, b, button, now_ms))
        }
    }

    pub fn read_button(&mut self) -> Result<bool, S::Error> {
        let raw = self.button.is_high()?;
        Ok(raw ^ self.core.button.flag(INV))
    }

    pub fn release_pins(self) -> (A, B, S) {
        (self.a, self.b, self.button)
    }
}

impl<A, B, S> Deref for EncButton<A, B, S> {
    type Target = VirtEncButton;

    fn deref(&self) -> &Self::Target {
        &self.core
    }
}

impl<A, B, S> DerefMut for EncButton<A, B, S> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.core
    }
}

pub struct MultiButton {
    core: VirtButton,
}

impl MultiButton {
    pub const fn new() -> Self {
        Self {
            core: VirtButton::new(ButtonLevel::ActiveHigh),
        }
    }

    pub fn tick_states(
        &mut self,
        first: &mut VirtButton,
        first_raw: bool,
        second: &mut VirtButton,
        second_raw: bool,
        now_ms: u32,
    ) -> bool {
        first.clear(false);
        second.clear(false);
        first.tick_raw(first_raw, now_ms);
        second.tick_raw(second_raw, now_ms);

        if self.core.flag(BOTH) {
            if !first.pressing() && !second.pressing() {
                self.core.flags &= !BOTH;
            }
            if !first.pressing() {
                first.reset();
            }
            if !second.pressing() {
                second.reset();
            }
            first.clear(false);
            second.clear(false);
            self.core.tick(true, now_ms)
        } else {
            if first.pressing() && second.pressing() {
                self.core.flags |= BOTH;
            }
            first.call(false, now_ms);
            second.call(false, now_ms);
            self.core.tick(false, now_ms)
        }
    }
}

impl Default for MultiButton {
    fn default() -> Self {
        Self::new()
    }
}

impl Deref for MultiButton {
    type Target = VirtButton;

    fn deref(&self) -> &Self::Target {
        &self.core
    }
}

impl DerefMut for MultiButton {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.core
    }
}

#[inline]
fn encode_turn(direction: i8, fast: bool) -> i8 {
    direction * if fast { 2 } else { 1 }
}

#[inline]
fn decode_turn(sample: i8) -> (i8, bool) {
    let direction = if sample < 0 { -1 } else { 1 };
    (direction, sample.unsigned_abs() > 1)
}

#[inline]
fn elapsed(now_ms: u32, started_ms: u32) -> u32 {
    now_ms.wrapping_sub(started_ms)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encoder_decodes_a_full_quadrature_step() {
        let mut encoder = VirtEncoder::new();
        encoder.init_enc(false, false);
        let sequence = [(false, true), (true, true), (true, false), (false, false)];
        let mut events = [0; 4];
        for (index, (a, b)) in sequence.into_iter().enumerate() {
            events[index] = encoder.poll_enc(a, b);
        }
        assert_eq!(events.iter().filter(|&&event| event != 0).count(), 1);
        assert_eq!(encoder.counter.abs(), 1);
    }

    #[test]
    fn button_reports_press_click_and_click_count() {
        let mut button = VirtButton::new(ButtonLevel::ActiveHigh);
        button.set_debounce_timeout(10);
        assert!(!button.tick(true, 0));
        assert!(button.tick(true, 10));
        assert!(button.press());
        assert!(button.tick(false, 20));
        assert!(button.release());
        assert!(button.tick(false, 21));
        assert!(button.click());
        assert!(button.tick(false, 521));
        assert!(button.has_clicks());
        assert_eq!(button.get_clicks(), 1);
    }

    #[test]
    fn engineering_value_matches_cpp_example() {
        let mut number = EngValue::default();
        number.constrain(500.0, 0.0, 0);
        number.set(250.0);
        assert_eq!(number.v.mant, 25_000);
        assert_eq!(number.prefix(), ' ');
        assert_eq!(number.mant(), 250.0);
        number.step(100);
        assert_eq!(number.mant(), 251.0);
    }

    #[test]
    fn engineering_value_crosses_zero() {
        let mut number = EngValue::default();
        number.constrain(1.0, -1.0, -3);
        number.set(0.0);
        number.step(-1);
        assert!(number.as_f32() < 0.0);
        number.step(1);
        assert_eq!(number.as_f32(), 0.0);
    }

    #[test]
    fn engineering_value_negative_milli_does_not_jump_to_minimum() {
        let mut number = EngValue::default();
        number.constrain(500.0, -500.0, -3);
        number.v = EngVal {
            mant: 99_900,
            exp3: -3,
            sign: -1,
        };

        number.step(-1);

        assert_eq!(
            number.v,
            EngVal {
                mant: 99_901,
                exp3: -3,
                sign: -1,
            }
        );
        assert!(number.as_f32() > -2.0);

        number.v = EngVal {
            mant: 99_999,
            exp3: -3,
            sign: -1,
        };
        number.step(-1);
        assert_eq!(
            number.v,
            EngVal {
                mant: 100,
                exp3: 0,
                sign: -1,
            }
        );
        number.step(-1);
        assert_eq!(
            number.v,
            EngVal {
                mant: 101,
                exp3: 0,
                sign: -1,
            }
        );
        assert!(number.as_f32() > -2.0);
    }

    #[test]
    fn button_reports_hold_and_repeating_steps() {
        let mut button = VirtButton::new(ButtonLevel::ActiveHigh);
        button.set_debounce_timeout(0);
        assert!(button.tick(true, 0));
        assert_eq!(button.get_action(0), Action::Press);
        assert!(button.tick(true, 600));
        assert!(button.hold());
        assert_eq!(button.get_action(600), Action::Hold);
        assert!(button.tick(true, 1_200));
        assert!(button.step());
        assert!(button.tick(true, 1_400));
        assert!(button.step());
        assert_eq!(button.get_steps(1_400), 1);
    }

    #[test]
    fn enc_button_buffers_isr_turns_and_fast_state() {
        let mut encoder = VirtEncButton::new(ButtonLevel::ActiveHigh);
        encoder.init_enc(false, false);
        encoder.set_enc_isr(true);

        for (a, b, now) in [
            (false, true, 200),
            (true, true, 201),
            (true, false, 202),
            (false, false, 203),
            (false, true, 209),
            (true, true, 210),
        ] {
            encoder.tick_isr(a, b, now);
        }

        assert!(encoder.tick_button(false, 211));
        let first_direction = encoder.dir();
        assert!(!encoder.fast());
        assert!(encoder.tick_button(false, 212));
        assert_eq!(encoder.dir(), first_direction);
        assert!(encoder.fast());
    }

    #[test]
    fn encoder_queue_keeps_a_fast_burst() {
        let mut encoder = VirtEncButton::new(ButtonLevel::ActiveHigh);
        encoder.init_enc(false, false);
        encoder.set_enc_isr(true);

        let mut now = 200;
        for _ in 0..10 {
            for (a, b) in [(false, true), (true, true), (true, false), (false, false)] {
                encoder.tick_isr(a, b, now);
                now += 1;
            }
        }

        let mut turns = 0;
        while encoder.tick_button(false, now) {
            if encoder.turn() {
                turns += 1;
            }
            now += 1;
        }
        assert_eq!(turns, 10);
    }

    #[test]
    fn encoder_timing_does_not_change_button_hold_timing() {
        let mut encoder = VirtEncButton::new(ButtonLevel::ActiveHigh);
        encoder.button_mut().set_debounce_timeout(0);
        encoder.button_mut().set_hold_timeout(100);
        encoder.init_enc(false, false);

        assert!(encoder.tick(false, false, true, 0));
        assert!(encoder.check_fast(20));
        assert!(encoder.check_fast(30));
        assert!(encoder.tick(false, false, true, 100));
        assert!(encoder.hold());
    }

    #[test]
    fn elapsed_handles_millisecond_counter_wrap() {
        assert_eq!(elapsed(5, u32::MAX - 4), 10);
    }
}
