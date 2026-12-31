//! Blink  onboard LED if one is available, or PC13 otherwise.
//! compare  blink3 example and stm32f1xx_hal example blinky.rs.
//! Also see blink_impl.rs  for the same example using implied traits in the setup() argument.
//!
//! stm32f1xx below uses PC13  which is onboard green LED on (many?) bluepill boards.
//! stm32f3xx below uses PE15  which is onboard green LD6 (West) LED on STM32F303 Discovery kit.
//! stm32f4xx below uses PC13  which is onboard blue C13  LED on some STM32F411CEU6 blackpill boards,
//!  another option would be PA5  which is onboard green LD2 LED on STM32F411RET6 Nucleo-64 board.
//! stm32l1xx below uses PB6   On some STM32L1.. Discovery boards there are onboard LD3 and LD4 LEDs on PB7
//!                            and PB6 but mine are defective and so tested with off board LED on PB6.
//!                            Heltec-lora-node151 tested with off board LED on PB6.
//!
//! Note of Interest:  board wiring can have the LED cathode connected to the GPIO pin and anode to Vcc,
//! so pin low is a sink and allows current flow. Alternate wiring has the GPIO pin as source.
//! Thus set_high() for the pin turns the LED off in one case (eg. bluepill and blackpill boards)
//! and on in the other (eg. Discovery & Nucleo-64 boards) with set_low() doing the opposite in each case.
//! To achieve generic code for turning the LED on and off an LED trait is defined, with different boards
//! having different use of set_high() and set_low() in their implemantations of set_on() and set_off().

#![deny(unsafe_code)]
#![no_std]
#![no_main]

#[cfg(debug_assertions)]
use panic_semihosting as _;

#[cfg(not(debug_assertions))]
use panic_halt as _;

// use panic_halt as _;  // put a breakpoint on `rust_begin_unwind` to catch panics
// use panic_abort; // may still require nightly?
// use panic_itm;   // logs messages over ITM; requires ITM support
// use panic_semihosting as _; // logs messages to the host stderr; requires a debugger

use cortex_m_rt::entry;

use embedded_hal::delay::DelayNs;

// setup() does all  hal/MCU specific setup and returns generic hal device for use in main code.
// 1. Get device specific peripherals
// 2. Take ownership of the raw rcc (Reset and Clock Control) device and convert to  HAL structs
// 3. Configure gpio pin as a push-pull output.
// 4. See Note of Interest above.


// see also src/setup/led.rs. The trait is defined here so example is self contained.
use embedded_hal::digital::OutputPin;
use embedded_hal;

pub trait LED: OutputPin { 
    // depending on board wiring, on may be set_high or set_low, with off also reversed
    // A default of set_low() for on is defined here, but implementation should deal with a difference
    fn on(&mut self) -> () {
        self.set_low().unwrap()
    }
    fn off(&mut self) -> () {
        self.set_high().unwrap()
    }
}

#[cfg(feature = "stm32f0xx")] 
use stm32f0xx_hal::{
    delay::Delay,
    gpio::{gpioc::PC13, Output, PushPull},
    pac::{CorePeripherals, Peripherals},
    prelude::*,
};

#[cfg(feature = "stm32f0xx")]
impl LED for PC13<Output<PushPull>> {}

#[cfg(feature = "stm32f0xx")]
fn setup() -> (PC13<Output<PushPull>>, Delay) {
    let cp = CorePeripherals::take().unwrap();
    let mut p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.configure().sysclk(8.mhz()).freeze(&mut p.FLASH);

    let gpioc = p.GPIOC.split(&mut rcc);

    // led on pc13 with on/off
    let led = cortex_m::interrupt::free(move |cs| gpioc.pc13.into_push_pull_output(cs));

    // return tuple  (led, delay)
    (led, Delay::new(cp.SYST, &rcc))
}

#[cfg(feature = "stm32f1xx")] //  eg blue pill stm32f103
use stm32f1xx_hal::{
    gpio::{gpioc::PC13, Output, PushPull},
    pac::{CorePeripherals, Peripherals},
    rcc::Config,
    prelude::*,
};

#[cfg(feature = "stm32f1xx")]
impl LED for PC13<Output<PushPull>> {}

#[cfg(feature = "stm32f1xx")]
fn setup() -> (PC13<Output<PushPull>>, impl DelayNs) {
    let cp = CorePeripherals::take().unwrap();
    let p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.constrain().freeze(Config::hsi(), &mut p.FLASH.constrain().acr);
    //let mut rcc = p.RCC.constrain().freeze(
    //                       Config::hsi() .hclk(48.MHz()) .sysclk(48.MHz()) .pclk1(24.MHz()) .pclk2(24.MHz()),
    //                       &mut p.FLASH.constrain().acr );

    let mut gpioc = p.GPIOC.split(&mut rcc);

    // see examples in https://github.com/stm32-rs/stm32f1xx-hal/examples/
    //  for other (better) ways to do delay

    // return tuple  (led, delay)
    (
        gpioc.pc13.into_push_pull_output(&mut gpioc.crh), // led on pc13 with on/off
        cp.SYST.delay(&rcc.clocks)
    )
}



#[cfg(feature = "stm32f3xx")] //  eg Discovery-stm32f303
use stm32f3xx_hal::{
    delay::Delay,
    gpio::{gpioe::PE15, Output, PushPull},
    pac::{CorePeripherals, Peripherals},
    prelude::*,
};

#[cfg(feature = "stm32f3xx")]
    impl LED for PE15<Output<PushPull>> {
        fn on(&mut self) -> () {
            self.set_high().unwrap()
        }
        fn off(&mut self) -> () {
            self.set_low().unwrap()
        }
    }

#[cfg(feature = "stm32f3xx")]
fn setup() -> (PE15<Output<PushPull>>, Delay) {
    let cp = CorePeripherals::take().unwrap();
    let p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.constrain();
    let clocks = rcc.cfgr.freeze(&mut p.FLASH.constrain().acr);
    let mut gpioe = p.GPIOE.split(&mut rcc.ahb);

    // the hal delay function paniced if the delay time was set at 2098ms or above.
    // see https://github.com/stm32-rs/stm32f3xx-hal/issues/203
    // delay fixed https://github.com/stm32-rs/stm32f3xx-hal/pull/208};

    // return tuple  (led, delay)
    (
        gpioe
            .pe15
            .into_push_pull_output(&mut gpioe.moder, &mut gpioe.otyper), // led on pe15 with on/off
        Delay::new(cp.SYST, clocks),
    )
}



#[cfg(feature = "stm32f4xx")] // eg Nucleo-64  stm32f411
use stm32f4xx_hal::{
    gpio::{gpioc::PC13, Output, PushPull},
    //gpio::{gpioa::PA5, Output, PushPull,},
    pac::{CorePeripherals, Peripherals},
    rcc::Config,
    prelude::*,
};

// Note that blackpill with stm32f411 and nucleo-64 with stm32f411 have onboard led wired
// differently, so this is reversed (in addition to PA5 vs PC13).
#[cfg(feature = "stm32f4xx")]
impl LED for PC13<Output<PushPull>> {}

#[cfg(feature = "stm32f4xx")]
fn setup() -> (PC13<Output<PushPull>>, impl DelayNs) {
    let cp = CorePeripherals::take().unwrap();
    let p = Peripherals::take().unwrap();

    // This syntax is allowed, but constrain() is not needed (and does nothing?)
    //let mut rcc = p.RCC.constrain().freeze(Config::hsi() .hclk(48.MHz()) .sysclk(48.MHz()) .pclk1(24.MHz()) .pclk2(24.MHz()) );

    let mut rcc = p.RCC.freeze(Config::hsi() 
             .hclk(48.MHz()) .sysclk(48.MHz()) .pclk1(24.MHz()) .pclk2(24.MHz()) );

    let gpioc = p.GPIOC.split(&mut rcc);
    let delay = cp.SYST.delay(&mut rcc.clocks);
    //let delay = p.TIM2.delay::<1000000_u32>(&mut rcc);

    // Note that the next compiles but delay gets a clock with default settings,
    //   *not* the settings being specified. 
    //   Default settings may be chip/board specific, and values are not obvious.
    //let mut rcc = p.RCC.constrain();
    //let gpioc = p.GPIOC.split(&mut rcc);
    //let delay = cp.SYST.delay(&mut rcc.clocks);
    //rcc.freeze(Config::hsi() .hclk(48.MHz()) .sysclk(48.MHz()) .pclk1(24.MHz()) .pclk2(24.MHz()) );

    // return tuple  (led, delay)
    (
        gpioc.pc13.into_push_pull_output(), // led on pc13 with on/off
        delay,
    )
}



#[cfg(feature = "stm32f7xx")]
use stm32f7xx_hal::{
    gpio::{gpioc::PC13, Output, PushPull},
    timer::SysDelay,
    pac::{CorePeripherals, Peripherals},
    prelude::*,
};

#[cfg(feature = "stm32f7xx")]
impl LED for PC13<Output<PushPull>> {}

#[cfg(feature = "stm32f7xx")]
fn setup() -> (PC13<Output<PushPull>>, SysDelay) {
    let cp = CorePeripherals::take().unwrap();
    let dp = Peripherals::take().unwrap();
    let clocks = dp.RCC.constrain().cfgr.sysclk(216.MHz()).freeze();

    let gpioc = dp.GPIOC.split();
    // return tuple  (led, delay)
    (
        gpioc.pc13.into_push_pull_output(), // led on pc13 with on/off
        cp.SYST.delay(&clocks),
    )
}


#[cfg(feature = "stm32g0xx")]
use stm32g0xx_hal::{
    gpio::{gpioc::PC13, Output, PushPull},
    prelude::*,
    timer::delay::Delay,
    pac::{TIM2, Peripherals},
};

#[cfg(feature = "stm32g0xx")]
impl LED for PC13<Output<PushPull>> {}  // CHECK HIGH FOR OFF (the default)

#[cfg(feature = "stm32g0xx")]
pub fn setup() -> (PC13<Output<PushPull>>, Delay<TIM2>) {//NOT SURE WHAT PIN THIS SHOULD BE
    let dp = Peripherals::take().unwrap();
    let mut rcc = dp.RCC.constrain();

    let gpioc = dp.GPIOC.split(&mut rcc);
    let led = gpioc.pc13.into_push_pull_output();
    let delay = dp.TIM2.delay(&mut rcc);
    
    (led, delay)
}



#[cfg(feature = "stm32g4xx")]
use stm32g4xx_hal::{
    time::{ExtU32},
    timer::{Timer, CountDownTimer},
    delay::DelayFromCountDownTimer,
    gpio::{gpioc::PC6, Output, PushPull},
    prelude::*,
    pac::{TIM2, Peripherals},
};

#[cfg(feature = "stm32g4xx")]
pub type DelayType = DelayFromCountDownTimer<CountDownTimer<TIM2>>;

// weact-stm32g474CEU6 has onboard led on PC6
#[cfg(feature = "stm32g4xx")]
    impl LED for PC6<Output<PushPull>> {
        fn on(&mut self) -> () {
            self.set_high()
        }
        fn off(&mut self) -> () {
            self.set_low()
        }
    }

#[cfg(feature = "stm32g4xx")]
pub fn setup() -> (PC6<Output<PushPull>>, DelayFromCountDownTimer<CountDownTimer<TIM2>>) {
    let dp = Peripherals::take().unwrap();
    let mut rcc = dp.RCC.constrain();

    let gpioc = dp.GPIOC.split(&mut rcc);

    let led = gpioc.pc6.into_push_pull_output();
    
    let timer2 = Timer::new(dp.TIM2, &rcc.clocks);
    let delay = DelayFromCountDownTimer::new(timer2.start_count_down(100.millis()));

    //let cp = CorePeripherals::take().unwrap();
    //let delay = cp.SYST.delay(&rcc.clocks);

    (led, delay)
}


#[cfg(feature = "stm32h7xx")]
use stm32h7xx_hal::{
    delay::Delay,
    gpio::{gpioc::PC13, Output, PushPull},
    // should be able to use embedded_hal::digital::OutputPin above (for all hals )
    //hal::digital::OutputPin,   
    pac::{CorePeripherals, Peripherals},
    prelude::*,
};

#[cfg(feature = "stm32h7xx")]
impl LED for PC13<Output<PushPull>> {}

#[cfg(feature = "stm32h7xx")]
fn setup() -> (PC13<Output<PushPull>>,  impl DelayNs) {
    // see https://github.com/stm32-rs/stm32h7xx-hal/blob/master/examples/blinky.rs
    let cp = CorePeripherals::take().unwrap();
    let p = Peripherals::take().unwrap();
    let pwr = p.PWR.constrain();
    let vos = pwr.freeze();
    let rcc = p.RCC.constrain();
    let ccdr = rcc.sys_ck(100.MHz()).freeze(vos, &p.SYSCFG); // calibrate for correct blink rate
    let gpioc = p.GPIOC.split(ccdr.peripheral.GPIOC);

    // return tuple  (led, delay)
    (
        gpioc.pc13.into_push_pull_output(), // led on pc13 with on/off
        Delay::new(cp.SYST, ccdr.clocks),   //SysTick: System Timer  delay
    )
}

#[cfg(feature = "stm32l0xx")]
use stm32l0xx_hal::{
    delay::Delay,
    gpio::{gpioc::PC13, Output, PushPull},
    pac::{CorePeripherals, Peripherals},
    prelude::*,
    rcc, // for ::Config but note name conflict with serial
};

#[cfg(feature = "stm32l0xx")]
impl LED for PC13<Output<PushPull>> {}

#[cfg(feature = "stm32l0xx")]
fn setup() -> (PC13<Output<PushPull>>, Delay) {
    let cp = CorePeripherals::take().unwrap();
    let p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.freeze(rcc::Config::hsi16());
    let gpioc = p.GPIOC.split(&mut rcc);

    // return tuple  (led, delay)
    (
        gpioc.pc13.into_push_pull_output(), // led on pc13 with on/off
        Delay::new(cp.SYST, rcc.clocks),
    )
}

#[cfg(feature = "stm32l1xx")] // eg  Discovery STM32L100 and Heltec lora_node STM32L151CCU6
use stm32l1xx_hal::{
    delay::Delay,
    gpio::{gpiob::PB6, Output, PushPull},
    prelude::*,
    rcc, // for ::Config but note name conflict with serial
    stm32::{CorePeripherals, Peripherals},
};

#[cfg(feature = "stm32l1xx")]
    impl LED for PB6<Output<PushPull>> {
        fn on(&mut self) -> () {
            self.set_high().unwrap()
        }
        fn off(&mut self) -> () {
            self.set_low().unwrap()
        }
    }

#[cfg(feature = "stm32l1xx")]
fn setup() -> (PB6<Output<PushPull>>, Delay) {
    let cp = CorePeripherals::take().unwrap();
    let p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.freeze(rcc::Config::hsi());

    let gpiob = p.GPIOB.split(& mut rcc);

    // return tuple  (led, delay)
    (
        gpiob.pb6.into_push_pull_output(), // led on pb6 with on/off
        cp.SYST.delay(rcc.clocks),
    )
}

#[cfg(feature = "stm32l4xx")]
use stm32l4xx_hal::{
    delay::Delay,
    gpio::{gpioc::PC13, Output, PushPull},
    pac::{CorePeripherals, Peripherals},
    prelude::*,
};

#[cfg(feature = "stm32l4xx")]
impl LED for PC13<Output<PushPull>> {}

#[cfg(feature = "stm32l4xx")]
fn setup() -> (PC13<Output<PushPull>>, Delay) {
    let cp = CorePeripherals::take().unwrap();
    let p = Peripherals::take().unwrap();
    let mut flash = p.FLASH.constrain();
    let mut rcc = p.RCC.constrain();
    let mut pwr = p.PWR.constrain(&mut rcc.apb1r1);
    let clocks = rcc
        .cfgr
        .sysclk(80.MHz())
        .pclk1(80.MHz())
        .pclk2(80.MHz())
        .freeze(&mut flash.acr, &mut pwr);

    let mut gpioc = p.GPIOC.split(&mut rcc.ahb2);

    // return tuple  (led, delay)
    (
        gpioc
            .pc13
            .into_push_pull_output(&mut gpioc.moder, &mut gpioc.otyper), // led on pc13 with on/off
        Delay::new(cp.SYST, clocks),
    )
}

// End of hal/MCU specific setup. Following should be generic code.

#[entry]
fn main() -> ! {
    let (mut led, mut delay) = setup();

    // long on/off/on/off  to allow clock speed check
    let _r = led.off();
    delay.delay_ms(10000_u32);  // off for at least 10s before starting
    let _r = led.on();
    delay.delay_ms(10000_u32);  // on for at 10s 
    let _r = led.off();
    delay.delay_ms(10000_u32); // off for at 10s 
    let _r = led.on();
    delay.delay_ms(60000_u32);  // on for at 60s 
    let _r = led.off();
    delay.delay_ms(10000_u32); // off for at least 10s before starting loop 

    let on: u32  = 1000;
    let off: u32 = 3000;

    // Wait for the timer to trigger an update and change the state of the LED
    loop {
        let _r = led.on();
        delay.delay_ms(on);
        let _r = led.off();
        delay.delay_ms(off);
    }
}
