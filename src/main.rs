#![no_std]
#![no_main]

use core::{
    cell::RefCell,
    fmt::Write,
    sync::atomic::{AtomicU32, Ordering},
};
use cortex_m::{
    interrupt::{free, Mutex},
    peripheral::{syst::SystClkSource, NVIC},
};
use cortex_m_rt::entry;
use panic_halt as _;
use stm32g4_blink::libbecn::{ButtonLevel, EncButton, EngValue};
use stm32g4_blink::ssd1306::{DisplayType, I2cInterface, SsdOled};
use stm32g4xx_hal::{
    gpio::{self, ExtiPin, Input, SignalEdge},
    i2c::I2cExt,
    prelude::*,
    pwr::{PwrExt, VoltageScale},
    rcc::{Config, PllConfig, PllMDiv, PllNMul, PllPDiv, PllQDiv, PllRDiv, PllSrc},
    stm32::{self, interrupt, Interrupt},
    time::RateExtU32,
};

static MILLIS: AtomicU32 = AtomicU32::new(0);

type EncoderDevice = EncButton<gpio::PB4<Input>, gpio::PB5<Input>, gpio::PB10<Input>>;

static ENCODER: Mutex<RefCell<Option<EncoderDevice>>> = Mutex::new(RefCell::new(None));

#[cortex_m_rt::exception]
fn SysTick() {
    MILLIS.fetch_add(1, Ordering::Relaxed);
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
fn EXTI4() {
    encoder_exti(1 << 4);
}

#[interrupt]
fn EXTI9_5() {
    encoder_exti(1 << 5);
}

#[entry]
fn main() -> ! {
    let cp = cortex_m::Peripherals::take().unwrap();
    let dp = stm32::Peripherals::take().unwrap();
    let rcc = dp.RCC.constrain();
    let pwr_cfg = dp
        .PWR
        .constrain()
        .vos(VoltageScale::Range1 { enable_boost: true })
        .freeze();
    let pll_cfg = PllConfig {
        mux: PllSrc::HSI,
        m: PllMDiv::DIV_4,
        n: PllNMul::MUL_85,
        p: Some(PllPDiv::DIV_2),
        q: Some(PllQDiv::DIV_2),
        r: Some(PllRDiv::DIV_2),
    };
    let mut rcc = rcc.freeze(Config::pll().pll_cfg(pll_cfg).boost(true), pwr_cfg);
    let syscfg = dp.SYSCFG;
    let mut exti = dp.EXTI;

    let mut systick = cp.SYST;
    systick.set_clock_source(SystClkSource::Core);
    systick.set_reload(rcc.clocks.core_clk.raw() / 1_000 - 1);
    systick.clear_current();
    systick.enable_interrupt();
    systick.enable_counter();

    let gpioa = dp.GPIOA.split(&mut rcc);
    let gpiob = dp.GPIOB.split(&mut rcc);
    let mut led = gpioa.pa5.into_push_pull_output();

    let mut enc_a = gpiob.pb4.into_pull_up_input();
    let mut enc_b = gpiob.pb5.into_pull_up_input();
    let enc_button = gpiob.pb10.into_pull_down_input();

    // HAL 0.1.0 SysCfgExt::constrain() passes a stack address to its
    // bit-band helper, so enable SYSCFG and route PB4/PB5 through PAC.
    unsafe {
        (*stm32::RCC::ptr())
            .apb2enr()
            .modify(|_, w| w.syscfgen().enabled());
    }
    cortex_m::asm::dsb();
    syscfg
        .exticr2()
        .modify(|_, w| unsafe { w.exti4().bits(1).exti5().bits(1) });

    enc_a.trigger_on_edge(&mut exti, SignalEdge::RisingFalling);
    enc_b.trigger_on_edge(&mut exti, SignalEdge::RisingFalling);
    enc_a.enable_interrupt(&mut exti);
    enc_b.enable_interrupt(&mut exti);
    enc_a.clear_interrupt_pending_bit();
    enc_b.clear_interrupt_pending_bit();

    let mut enc = EncButton::new(enc_a, enc_b, enc_button, ButtonLevel::ActiveHigh);
    enc.init().unwrap();
    enc.set_enc_isr(true);
    free(|cs| ENCODER.borrow(cs).replace(Some(enc)));

    NVIC::unpend(Interrupt::EXTI4);
    NVIC::unpend(Interrupt::EXTI9_5);
    unsafe {
        NVIC::unmask(Interrupt::EXTI4);
        NVIC::unmask(Interrupt::EXTI9_5);
    }

    let scl = gpiob
        .pb8
        .into_alternate_open_drain::<4>()
        .internal_pull_up(true);
    let sda = gpiob
        .pb9
        .into_alternate_open_drain::<4>()
        .internal_pull_up(true);
    let i2c = dp.I2C1.i2c((sda, scl), 400_u32.kHz(), &mut rcc);
    let mut oled =
        SsdOled::<_, 512>::new(I2cInterface::new(i2c, 0x3C), DisplayType::SSD1306_128x32);

    oled.init().unwrap();

    let mut number = EngValue::default();
    number.constrain(500.0, 0.0, 0);
    number.set(250.0);

    let mut step = 0;
    let mut last_draw = 0;
    loop {
        let now = MILLIS.load(Ordering::Relaxed);
        let (pressing, direction, clicks, holding) = free(|cs| {
            let mut encoder = ENCODER.borrow(cs).borrow_mut();
            let enc = encoder.as_mut().unwrap();
            enc.tick(now).unwrap();

            if enc.turn() {
                step = enc.fstep_for(number.v.mant.max(0) as u32, 3);
            }
            if enc.right() {
                enc.kstep(&mut number, step as i32);
            } else if enc.left() {
                enc.kstep(&mut number, -(step as i32));
            }

            (enc.pressing(), enc.dir(), enc.get_clicks(), enc.holding())
        });

        if pressing {
            led.set_high();
        } else {
            led.set_low();
        }

        if now.wrapping_sub(last_draw) < 20 {
            continue;
        }
        last_draw = now;

        oled.clear().unwrap();
        oled.set_cursor(0, 0).unwrap();
        write!(oled, "{:.2}{}", number.mant(), number.prefix()).unwrap();
        oled.set_cursor(0, 8).unwrap();
        write!(oled, "dir={:+} step={}", direction, step).unwrap();
        oled.set_cursor(0, 16).unwrap();
        write!(oled, "clicks={} hold={}", clicks, holding as u8).unwrap();
        oled.update().unwrap();
    }
}
