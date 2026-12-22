//! As of Dec 2026, trying with eh-1 and embedded-io.
//! Not yet run tested. 

//!  See echo_by_char.rs for comparison of serial examples.

//! Serial interface test writing a [u8] buffer  of bytes between two usarts and
//! echo to a (computer) console connected by usb-ttl dongle on another usart.
//! This example differs from example serial_char in that it attempts to send
//! a whole buffer rather than a single byte.

//! See example serial_char regarding the usart details, pins connections,
//! and echo_string.rs for additional comments.

#![deny(unsafe_code)]
#![no_main]
#![no_std]

#[cfg(debug_assertions)]
use panic_semihosting as _;

#[cfg(not(debug_assertions))]
use panic_halt as _;

//use cortex_m::asm;

use cortex_m_rt::entry;
use cortex_m_semihosting::hprintln;

use embedded_io::{Read, Write};

#[cfg(feature = "stm32f0xx")] //  eg blue pill stm32f103
use stm32f0xx_hal::{
    pac::Peripherals,
    pac::{USART1, USART2, USART3},
    prelude::*,
    serial::{Rx, Serial, StopBits, Tx},
};

#[cfg(feature = "stm32f0xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
    Tx<USART2>,
    Rx<USART2>,
    Tx<USART3>,
    Rx<USART3>,
) {
    let mut p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.configure().sysclk(48.mhz()).freeze(&mut p.FLASH);

    let gpioa = p.GPIOA.split(&mut rcc);
    let gpiob = p.GPIOB.split(&mut rcc);

    let (tx1, rx1, tx2, rx2, tx3, rx3) = cortex_m::interrupt::free(move |cs| {
        (
            gpioa.pa9.into_alternate_af1(cs),  //tx pa9
            gpioa.pa10.into_alternate_af1(cs), //rx pa10
            gpioa.pa2.into_alternate_af1(cs),  //tx pa2
            gpioa.pa3.into_alternate_af1(cs),  //rx pa3
            gpiob.pb10.into_alternate_af4(cs), //tx pb10
            gpiob.pb11.into_alternate_af4(cs), //rx pb11
        )
    });

    let (tx1, rx1) = Serial::new(p.USART1, (tx1, rx1), 9600.bps(), &mut rcc).split();

    let (tx2, rx2) = Serial::new(p.USART2, (tx2, rx2), 9600.bps(), &mut rcc).split();

    let (tx3, rx3) = Serial::new(p.USART3, (tx3, rx3), 9600.bps(), &mut rcc).split();

    (tx1, rx1, tx2, rx2, tx3, rx3)
}

#[cfg(feature = "stm32f1xx")] //  eg blue pill stm32f103
use stm32f1xx_hal::{
    pac::{Peripherals, USART1, USART2, USART3},
    prelude::*,
    serial::{Config, Rx, Serial, StopBits, Tx},
};

#[cfg(feature = "stm32f1xx")]
fn setup() ->  (Tx<USART1>, Rx<USART1>, 
                Tx<USART2>, Rx<USART2>,
                Tx<USART3>, Rx<USART3>,)  {

    let dp = Peripherals::take().unwrap();
    let mut rcc = dp.RCC.constrain();

    let mut gpioa = dp.GPIOA.split(&mut rcc);

    let (tx1, rx1) = Serial::new(
        dp.USART1,
        (
            gpioa.pa9.into_alternate_push_pull(&mut gpioa.crh), //tx pa9
            gpioa.pa10,
        ), //rx pa10
        Config::default().baudrate(9600.bps()), //.stopbits(StopBits::STOP1
        &mut rcc,
    ).split();

    let (tx2, rx2) = Serial::new(
        dp.USART2,
        (
            gpioa.pa2.into_alternate_push_pull(&mut gpioa.crl),
            gpioa.pa3,
        ),
        Config::default()
            .baudrate(9_600.bps())
            .parity_odd()
            .stopbits(StopBits::STOP1),
        &mut rcc,
    ).split();

    let mut gpiob = dp.GPIOB.split(&mut rcc);

    let (tx3, rx3) = Serial::new(
        dp.USART3,
        (
            gpiob.pb10.into_alternate_push_pull(&mut gpiob.crh), //rx pb10
            gpiob.pb11, //tx pb11
        ),
        Config::default()
            .baudrate(9_600.bps())
            .parity_odd()
            .stopbits(StopBits::STOP1),
        &mut rcc,
    ).split();

    (tx1, rx1,   tx2, rx2,   tx3, rx3)
}

#[cfg(feature = "stm32f3xx")] //  eg Discovery-stm32f303
use stm32f3xx_hal::{
    dma::dma1,
    pac::Peripherals,
    pac::{USART1, USART2, USART3},
    prelude::*,
    serial::{Rx, RxPin, Serial, Tx, TxPin},
};

#[cfg(feature = "stm32f3xx")]
fn setup() -> (
    Tx<USART1, impl TxPin<USART1>>,
    Rx<USART1, impl RxPin<USART1>>,
    Tx<USART2, impl TxPin<USART2>>,
    Rx<USART2, impl RxPin<USART2>>,
    Tx<USART3, impl TxPin<USART3>>,
    Rx<USART3, impl RxPin<USART3>>,
) {
    let p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.constrain();
    let clocks = rcc.cfgr.freeze(&mut p.FLASH.constrain().acr);
    //Why does next need arg, there is only one possibility?
    let mut gpioa = p.GPIOA.split(&mut rcc.ahb);
    let (tx1, rx1) = Serial::new(
        p.USART1,
        (
            gpioa
                .pa9
                .into_af_push_pull(&mut gpioa.moder, &mut gpioa.otyper, &mut gpioa.afrh), //tx pa9
            gpioa
                .pa10
                .into_af_push_pull(&mut gpioa.moder, &mut gpioa.otyper, &mut gpioa.afrh), //rx pa10
        ),
        9600.Bd(),
        clocks,
        &mut rcc.apb2,
    )
    .split();

    let (tx2, rx2) = Serial::new(
        p.USART2,
        (
            gpioa
                .pa2
                .into_af_push_pull(&mut gpioa.moder, &mut gpioa.otyper, &mut gpioa.afrl), //tx pa2
            gpioa
                .pa3
                .into_af_push_pull(&mut gpioa.moder, &mut gpioa.otyper, &mut gpioa.afrl), //rx pa3
        ),
        115_200.Bd(), // or 9600.bps(),
        clocks,
        &mut rcc.apb1,
    )
    .split();

    let mut gpiob = p.GPIOB.split(&mut rcc.ahb);

    let (tx3, rx3) = Serial::new(
        p.USART3,
        (
            gpiob
                .pb10
                .into_af_push_pull(&mut gpiob.moder, &mut gpiob.otyper, &mut gpiob.afrh), //tx pb10
            gpiob
                .pb11
                .into_af_push_pull(&mut gpiob.moder, &mut gpiob.otyper, &mut gpiob.afrh), //rx pb11
        ),
        115_200.Bd(), // or 9600.bps(),
        clocks,
        &mut rcc.apb1,
    )
    .split();

    ( tx1, rx1,  tx2, rx2,  tx3, rx3 )
}

#[cfg(feature = "stm32f4xx")] // eg Nucleo-64  stm32f411
use stm32f4xx_hal::{
    pac::{Peripherals, USART1, USART2, USART6},
    prelude::*,
    serial,
    serial::{config::Config, Rx, Serial, Tx},
};

#[cfg(feature = "stm32f4xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
    Tx<USART2>,
    Rx<USART2>,
    Tx<USART6>,
    Rx<USART6>,
) {
    let dp = Peripherals::take().unwrap();
    let mut rcc = dp.RCC.constrain();

    let gpioa = dp.GPIOA.split(&mut rcc);

    //dp.USART1.cr1.modify(|_, w| w.rxneie().set_bit()); //need RX interrupt?
    let (tx1, rx1) = serial::Serial::new(
        dp.USART1,
        (
            gpioa.pa9.into_alternate(), //tx pa9
            gpioa.pa10,  //.into_alternate(),//rx pa10
        ), 
        serial::Config::default()
             .baudrate(9600.bps())
             .dma(serial::config::DmaConfig::Rx),
        &mut rcc,
    ).unwrap().split();

    // Listen UART IDLE event, which will be call USART1 interrupt
 //    rx1.listen_idle();



    //dp.USART2.cr1.modify(|_, w| w.rxneie().set_bit()); //need RX interrupt?
    let (tx2, rx2) = Serial::new(
        dp.USART2,
        (
            gpioa.pa2.into_alternate(), //tx pa2
            gpioa.pa3.into_alternate(), //rx pa3
        ),
        Config::default().baudrate(115_200.bps()), //.parity_odd() .stopbits(StopBits::STOP1)
        &mut rcc,
    ).unwrap().split();

    //dp.USART6.cr1.modify(|_, w| w.rxneie().set_bit()); //need RX interrupt?
    let (tx3, rx3) = Serial::new(
        //  NOTE PINS and USART6 !!!
        dp.USART6,
        (
            gpioa.pa11.into_alternate(), //tx pa11
            gpioa.pa12.into_alternate(), //rx pa12
        ), 
        Config::default().baudrate(115_200.bps()),
        &mut rcc,
    ).unwrap().split();

    ( tx1, rx1,  tx2, rx2,  tx3, rx3 )
}



#[cfg(feature = "stm32f7xx")]
use stm32f7xx_hal::{
    pac::Peripherals,
    pac::{USART1, USART2, USART3},
    prelude::*,
    serial::{Config, Oversampling, Rx, Serial, Tx, DataBits, Parity},
};

#[cfg(feature = "stm32f7xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
    Tx<USART2>,
    Rx<USART2>,
    Tx<USART3>,
    Rx<USART3>,
) {
    let p = Peripherals::take().unwrap();
    let clocks = p.RCC.constrain().cfgr.sysclk(216.MHz()).freeze();

    let gpioa = p.GPIOA.split();

    let (tx1, rx1) = Serial::new(
        p.USART1,
        (
            gpioa.pa9.into_alternate(), //tx pa9
            gpioa.pa10.into_alternate(),
        ), //rx pa10
        &clocks,
        Config {
            baud_rate: 9600.bps(),
            data_bits: DataBits::Bits9,  // 8 bits of data + 1 for even parity  CHECK THIS FOR HARDWARE
            parity: Parity::ParityEven,
            oversampling: Oversampling::By16,
            character_match: None,
            sysclock: false,
        },
    )
    .split();

    let (tx2, rx2) = Serial::new(
        p.USART2,
        (
            gpioa.pa2.into_alternate(), //tx pa2
            gpioa.pa3.into_alternate(),
        ), //rx pa3
        &clocks,
        Config {
            baud_rate: 115_200.bps(),
            data_bits: DataBits::Bits9,  // 8 bits of data + 1 for even parity  CHECK THIS FOR HARDWARE
            parity: Parity::ParityEven,
            oversampling: Oversampling::By16,
            character_match: None,
            sysclock: false,
        },
    )
    .split();

    let gpiob = p.GPIOB.split();

    let (tx3, rx3) = Serial::new(
        p.USART3,
        (
            gpiob.pb10.into_alternate(), //tx pb10
            gpiob.pb11.into_alternate(),
        ), //rx pb11
        &clocks,
        Config {
            baud_rate: 115_200.bps(),
            data_bits: DataBits::Bits9,  // 8 bits of data + 1 for even parity  CHECK THIS FOR HARDWARE
            parity: Parity::ParityEven,
            oversampling: Oversampling::By16,
            character_match: None,
            sysclock: false,
        },
    )
    .split();

    (tx1, rx1, tx2, rx2, tx3, rx3)
}



#[cfg(feature = "stm32g0xx")]
use stm32g0xx_hal::{
    pac::Peripherals,
    pac::{USART1, USART2, USART3},
    prelude::*,
    serial::{FullConfig, Tx, Rx, BasicConfig},
};

#[cfg(feature = "stm32g0xx")]
fn setup() -> (
    Tx<USART1, FullConfig>,
    Rx<USART1, FullConfig>,
    Tx<USART2, FullConfig>,
    Rx<USART2, FullConfig>,
    Tx<USART3, BasicConfig>,
    Rx<USART3, BasicConfig>,
) {
    let dp = Peripherals::take().unwrap();
    let mut rcc = dp.RCC.constrain();

    let gpioa = dp.GPIOA.split(&mut rcc);
    let gpiob = dp.GPIOB.split(&mut rcc);

    let (tx1, rx1) = dp.USART1.usart((gpioa.pa9, gpioa.pa10),
                        FullConfig::default(), &mut rcc).unwrap().split();

    let (tx2, rx2) = dp.USART2.usart((gpioa.pa2, gpioa.pa3),
                        FullConfig::default(), &mut rcc).unwrap().split();

    let (tx3, rx3) = dp.USART3.usart((gpiob.pb8, gpiob.pb9),
                        BasicConfig::default(), &mut rcc).unwrap().split();

    (tx1, rx1, tx2, rx2, tx3, rx3)
}



#[cfg(feature = "stm32g4xx")]
use stm32g4xx_hal::{
    stm32::Peripherals,
    stm32::{USART1, USART2, USART3},
    prelude::*,
    serial::{FullConfig, Rx, Tx, NoDMA},
    gpio::{Alternate,  
          gpioa::{PA2, PA3, PA9, PA10},
          gpiob::{PB10, PB11}},
};

#[cfg(feature = "stm32g4xx")]
fn setup() -> (
    Tx<USART1, PA9<Alternate<7_u8>>, NoDMA>,
    Rx<USART1, PA10<Alternate<7_u8>>, NoDMA>,
    Tx<USART2, PA2<Alternate<7_u8>>, NoDMA>,
    Rx<USART2, PA3<Alternate<7_u8>>, NoDMA>,
    Tx<USART3, PB10<Alternate<7_u8>>, NoDMA>,
    Rx<USART3, PB11<Alternate<7_u8>>, NoDMA>,
) {
    let dp = Peripherals::take().unwrap();
    let mut rcc = dp.RCC.constrain();

    let gpioa = dp.GPIOA.split(&mut rcc);
    let gpiob = dp.GPIOB.split(&mut rcc);

    let (tx1, rx1) = dp.USART1.usart(   
        gpioa.pa9.into_alternate(), 
        gpioa.pa10.into_alternate(),
        FullConfig::default().baudrate(9600.bps()), &mut rcc).unwrap().split();

    let (tx2, rx2) = dp.USART2.usart(  
        gpioa.pa2.into_alternate(), 
        gpioa.pa3.into_alternate(),
        FullConfig::default().baudrate(115_200.bps()), &mut rcc).unwrap().split();

    let (tx3, rx3) = dp.USART3.usart( 
        gpiob.pb10.into_alternate(),
        gpiob.pb11.into_alternate(), 
        FullConfig::default().baudrate(115_200.bps()), &mut rcc).unwrap().split();

    (tx1, rx1, tx2, rx2, tx3, rx3)
}



#[cfg(feature = "stm32h7xx")]
use stm32h7xx_hal::{
    pac::Peripherals,
    pac::{USART1, USART2, USART3},
    prelude::*,
    serial::{Rx, Tx},
};

#[cfg(feature = "stm32h7xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
    Tx<USART2>,
    Rx<USART2>,
    Tx<USART3>,
    Rx<USART3>,
) {
    let p = Peripherals::take().unwrap();
    let pwr = p.PWR.constrain();
    let vos = pwr.freeze();
    let rcc = p.RCC.constrain();
    let ccdr = rcc.sys_ck(160.mhz()).freeze(vos, &p.SYSCFG);
    let clocks = ccdr.clocks;

    let gpioa = p.GPIOA.split(ccdr.peripheral.GPIOA);

    let (tx1, rx1) = p
        .USART1
        .serial(
            (
                gpioa.pa9.into_alternate(), //tx pa9
                gpioa.pa10.into_alternate(),
            ), //rx pa10
            9600.bps(),
            ccdr.peripheral.USART1,
            &clocks,
        )
        .unwrap()
        .split();

    let (tx2, rx2) = p
        .USART2
        .serial(
            (
                gpioa.pa2.into_alternate(), //tx pa2
                gpioa.pa3.into_alternate(),
            ), //rx pa3
            115_200.bps(),
            ccdr.peripheral.USART2,
            &clocks,
        )
        .unwrap()
        .split();

    let gpiob = p.GPIOB.split(ccdr.peripheral.GPIOB);

    let (tx3, rx3) = p
        .USART3
        .serial(
            (
                gpiob.pb10.into_alternate(), //tx pb10
                gpiob.pb11.into_alternate(),
            ), //rx pb11
            115_200.bps(),
            ccdr.peripheral.USART3,
            &clocks,
        )
        .unwrap()
        .split();

    (tx1, rx1, tx2, rx2, tx3, rx3)
}

#[cfg(feature = "stm32l0xx")]
use stm32l0xx_hal::{
    pac::Peripherals,
    pac::{USART1, USART2, USART6},
    prelude::*,
    serial::{config::Config, Rx, Serial, Tx},
};

#[cfg(feature = "stm32l0xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
    Tx<USART2>,
    Rx<USART2>,
    Tx<USART6>,
    Rx<USART6>,
) {
    let p = Peripherals::take().unwrap();
    let rcc = p.RCC.constrain();
    let clocks = rcc.cfgr.freeze();
    let gpioa = p.GPIOA.split();
    p.USART1.cr1.modify(|_, w| w.rxneie().set_bit()); //need RX interrupt?
    let (tx1, rx1) = Serial::new(
        p.USART1,
        (
            gpioa.pa9.into_alternate_af7(), //tx pa9
            gpioa.pa10.into_alternate_af7(),
        ), //rx pa10
        Config::default().baudrate(9600.bps()),
        clocks,
    )
    .unwrap()
    .split();

    p.USART2.cr1.modify(|_, w| w.rxneie().set_bit()); //need RX interrupt?
    let (tx2, rx2) = Serial::new(
        p.USART2,
        (
            gpioa.pa2.into_alternate_af7(), //tx pa2
            gpioa.pa3.into_alternate_af7(),
        ), //rx pa3
        Config::default().baudrate(115_200.bps()), //.parity_odd() .stopbits(StopBits::STOP1)
        clocks,
    )
    .unwrap()
    .split();

    p.USART6.cr1.modify(|_, w| w.rxneie().set_bit()); //need RX interrupt?
    let (tx3, rx3) = Serial::usart6(
        //  NOTE PINS and USART6 !!!
        p.USART6,
        (
            gpioa.pa11.into_alternate_af8(), //tx pa11
            gpioa.pa12.into_alternate_af8(),
        ), //rx pa12
        Config::default().baudrate(115_200.bps()),
        clocks,
    )
    .unwrap()
    .split();

    (tx1, rx1, tx2, rx2, tx3, rx3)
}

#[cfg(feature = "stm32l1xx")] // eg  Discovery kit stm32l100 and Heltec lora_node STM32L151CCU6
use stm32l1xx_hal::{
    prelude::*,
    rcc, // for ::Config but note name conflict with serial
    serial::{Config, Rx, SerialExt, Tx},
    stm32::Peripherals,
    stm32::{USART1, USART2, USART3},
};

#[cfg(feature = "stm32l1xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
    Tx<USART2>,
    Rx<USART2>,
    Tx<USART3>,
    Rx<USART3>,
) {
    let p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.freeze(rcc::Config::hsi());
    //let clocks  = rcc.cfgr.freeze();

    let gpioa = p.GPIOA.split(&mut rcc);

    // Note that setting the alternate function mode and push_pull input/output
    // is not necessary. The hal code knows to do this for a usart.
    let (tx1, rx1) = p
        .USART1
        .usart(
            (
                gpioa.pa9, //tx pa9
                gpioa.pa10,
            ), //rx pa10
            Config::default().baudrate(9600.bps()),
            &mut rcc,
        )
        .unwrap()
        .split();

    let (tx2, rx2) = p
        .USART2
        .usart(
            (
                gpioa.pa2, //tx pa2
                gpioa.pa3,
            ), //rx pa3
            Config::default().baudrate(115_200.bps()),
            &mut rcc,
        )
        .unwrap()
        .split();

    let gpiob = p.GPIOB.split(&mut rcc);

    let (tx3, rx3) = p
        .USART3
        .usart(
            (
                gpiob.pb10, //tx pb10
                gpiob.pb11,
            ), //rx pb11
            Config::default().baudrate(115_200.bps()),
            &mut rcc,
        )
        .unwrap()
        .split();

    (tx1, rx1, tx2, rx2, tx3, rx3)
}

#[cfg(feature = "stm32l4xx")]
use stm32l4xx_hal::{
    pac::Peripherals,
    pac::{USART1, USART2, USART3},
    prelude::*,
    serial::{Config, Rx, Serial, Tx},
};

#[cfg(feature = "stm32l4xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
    Tx<USART2>,
    Rx<USART2>,
    Tx<USART3>,
    Rx<USART3>,
) {
    let p = Peripherals::take().unwrap();
    let mut flash = p.FLASH.constrain();
    let rcc = p.RCC.constrain();
    let mut rcc = p.RCC.constrain();
    let mut pwr = p.PWR.constrain(&mut rcc.apb1r1);
    let clocks = rcc
        .cfgr
        .sysclk(80.MHz())
        .pclk1(80.MHz())
        .pclk2(80.MHz())
        .freeze(&mut flash.acr, &mut pwr);

    let mut gpioa = p.GPIOA.split(&mut rcc.ahb2);

    let (tx1, rx1) = Serial::new(
        p.USART1,
        (
            gpioa
                .pa9
                .into_alternate_push_pull(&mut gpioa.moder, &mut gpioa.otyper, &mut gpioa.afrh), //tx pa9
            gpioa
                .pa10
                .into_alternate_push_pull(&mut gpioa.moder, &mut gpioa.otyper, &mut gpioa.afrh), //rx pa10
        ),
        Config::default().baudrate(9600.bps()),
        clocks,
        &mut rcc.apb2,
    )
    .split();

    let (tx2, rx2) = Serial::new(
        p.USART2,
        (
            gpioa
                .pa2
                .into_alternate_push_pull(&mut gpioa.moder, &mut gpioa.otyper, &mut gpioa.afrl), //tx pa2
            gpioa
                .pa3
                .into_alternate_push_pull(&mut gpioa.moder, &mut gpioa.otyper, &mut gpioa.afrl), //rx pa3
        ),
        Config::default().baudrate(115_200.bps()),
        clocks,
        &mut rcc.apb1r1,
    )
    .split();

    let mut gpiob = p.GPIOB.split(&mut rcc.ahb2);

    let (tx3, rx3) = Serial::new(
        p.USART3,
        (
            gpiob
                .pb10
                .into_alternate_push_pull(&mut gpiob.moder, &mut gpiob.otyper, &mut gpiob.afrh), //tx pb10
            gpiob
                .pb11
                .into_alternate_push_pull(&mut gpiob.moder, &mut gpiob.otyper, &mut gpiob.afrh), //rx pb11
        ),
        Config::default().baudrate(115_200.bps()),
        clocks,
        &mut rcc.apb1r1,
    )
    .split();

    (tx1, rx1, tx2, rx2, tx3, rx3)
}

// End of hal/MCU specific setup. Following should be generic code.

const BUFSIZE: usize = 20;

#[entry]
fn main() -> ! {
    let (mut tx1, _rx1,   mut tx2, _rx2,   _tx3, mut rx3 ) = setup();

    hprintln!("testing write to console");
    // These are not working properly on f4 (branch ioRead). See echo_string for more detail.

    // note that  next should be the same as tx1.write(...) but needs to disambiguated
    //  and also note that write used next only sends the first char of string, write_all is needed.
    let mut _send1 = embedded_io::Write::write(&mut tx1, b".fail to console .\r\n");

    let buf: [u8; BUFSIZE] =  *b"\r\ncheck console...\r\n";
    let _z = Write::write_all(&mut tx1, &buf);

    let _z = Write::write_all(&mut tx1, &[62, 62, 62]);  // gives  >>>   
    let _z = tx1.write_all(&[b'$']); 
    let _z = tx1.write_all(b"...");
    let _z = Write::write_all(&mut tx1, &[b':']);
    let _z = Write::write_all(&mut tx1, b"...");
    let _z = Write::write_all(&mut tx1, b"\r\nNo consol input, but watch below for more output\r\n"); 
    let _ = Write::write(&mut tx1, b"\n");
  //  let _ = Write::flush(&mut tx1); not sure if this does something


    hprintln!("testing  tx2 to rx3");
    let _z = Write::write_all(&mut tx1, b"\r\ntesting  tx2 to rx3\r\n"); 

    // CHECK  rx process should be started before tx, or rx misses the transmition and stalls waiting.

    let _z = Write::write_all(&mut tx2, b"send me from tx2 to rx3\r\n");
    hprintln!("wrote");

    let mut bufr: [u8; BUFSIZE]  = [62; BUFSIZE];  // 42='*'  62='>'
    let z = Write::write_all(&mut tx1, &bufr);
    hprintln!(" z {:?}", z);
    let _z = Read::read_exact(&mut rx3, &mut bufr);
    hprintln!("read");
    let _z = Write::write_all(&mut tx1, b"received on rx3:");
    let _z = Write::write_all(&mut tx1, &bufr);
    let _ = Write::write(&mut tx1, b"\n");

//  //   let buf2 = singleton!(: [u8; BUFSIZE] = [b' '; BUFSIZE]).unwrap();
//  //   let tx = tx2.write(buf2);
//
//    let mut send2 = tx.wait(); //when tx is complete return 2-tuple send structure (buf2, tx2)
//    let mut recv3 = rx.wait(); //when rx is complete return 2-tuple recv structure (buf3, rx3)
//
//    //hprintln!("  check received = sent,  '{}' = '{}' ", from_utf8(recv3.0), from_utf8(send2.0));
//    assert_eq!(recv3.0, send2.0);
//
//    // Now recvX and sendX structures can be modified rather than assigned
//
//    // BUFSIZE characters each
//    let buf4: &[_] = &[
//        *b"in for iter 1     \r\n",
//        *b"in for iter 2     \r\n",
//        *b"in for iter 3     \r\n",
//    ];
//
//    hprintln!(" buf4 {:?}", &buf4);
//
//    for i in buf4.iter() {
//        hprintln!(" i is '{:?}'", i);
//        //hprintln!(" i is '{:?}'", from_utf8(i));
//
//        rx = recv3.1.read(send1.0); // rx ready to receive into send1 buf
//                                    // This requires buf's have the same size
//
//        *send2.0 = *i; // BUFSIZE characters
//        send2 = send2.1.write(send2.0).wait(); // tx and return
//
//        recv3 = rx.wait(); // rx returns
//    hprintln!(" recv3.0 {:?}", recv3.0);
//
//        //assert_eq!(recv3.0, send2.0); // check received  = sent
//        
//        send1 = send1.1.write(recv3.0).wait(); // send received to console
//    }

    hprintln!("entering empty loop. ^C to exit.");
    loop {}
}
