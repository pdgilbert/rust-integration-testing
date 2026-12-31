//! Blink  onboard LED if one is available, or PC13 otherwise.
//! This example is the same as blinky.rs but uses setup() from src/. The purpose is to 
//! provide a simple way to check that setup provides the same timing as in misc/ examples. 
//! (Most examples other than those in misc/ use setup() from src/.)
//! See blinky.rs for more documentation.

#![deny(unsafe_code)]
#![no_std]
#![no_main]

#[cfg(debug_assertions)]
use panic_semihosting as _;

#[cfg(not(debug_assertions))]
use panic_halt as _;

use cortex_m_rt::entry;

use embedded_hal::delay::DelayNs;
// LED is used from setup
//use embedded_hal::digital::OutputPin; this is used in setup
use embedded_hal;

/////////////////////   setup
use rust_integration_testing_of_examples::setup;
use rust_integration_testing_of_examples::setup::{Peripherals, LED};

#[entry]
fn main() -> ! {
    let dp = Peripherals::take().unwrap();
    let (_i2c, mut led, mut delay) = setup::i2c_led_delay_from_dp(dp) ;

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
