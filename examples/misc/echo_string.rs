//! See example file serial_string.rs for more details. 
//! See echo_by_char.rs for comparison of serial examples.

//! Read 15 chars input from console on USART1, echo back to console,
//!  and output to semihost. Repeat.
//!
//! See examples/serial_char.rs for notes about connecting usart1 to
//!   serial ttl-usb converter on computer for console output.
//! That file also has more notes regarding setup.

// Outside of loop this repeat read buf and echo would work, even multple times:
//   let (buf, rx1_ch, rx1) = rx1.read_exact(buf, rx1_ch).wait();
//   let (buf, tx1_ch, tx1) = tx1.write_all( buf, tx1_ch).wait();
// but  when moved into a loop there are problems with
// value moved in previous iteration of loop.
// That problem is fixed by modifying mut tuple but because of
// "cannot ... destructuring assignments" problem the 3-tuple needs to be kept
// and elements referenced.

#![deny(unsafe_code)]
#![no_main]
#![no_std]

#[cfg(debug_assertions)]
use panic_semihosting as _;

#[cfg(not(debug_assertions))]
use panic_halt as _;

//use cortex_m::singleton;
use cortex_m_rt::entry;
use cortex_m_semihosting::{hprintln, hprint};

const BUFSIZE: usize = 15;

// setup() does all  hal/MCU specific setup and returns generic hal device for use in main code.

#[cfg(feature = "stm32f0xx")] //  eg blue pill stm32f103
use stm32f0xx_hal::{
    pac::Peripherals,
    pac::USART1,
    prelude::*,
    serial::{Rx, Serial, Tx},
};

#[cfg(feature = "stm32f0xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
) {
    //fn setup() ->  (impl WriteDma, impl ReadDma) {

    let mut p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.configure().sysclk(48.mhz()).freeze(&mut p.FLASH);

    let gpioa = p.GPIOA.split(&mut rcc);

    let (tx, rx) = cortex_m::interrupt::free(move |cs| {
        (
            gpioa.pa9.into_alternate_af1(cs),  //tx pa9
            gpioa.pa10.into_alternate_af1(cs), //rx pa10
        )
    });

    let txrx1 = Serial::usart1(p.USART1, (tx, rx), 9600.bps(), &mut rcc);

    let (tx1, rx1) = txrx1.split();
    let channels = p.DMA1.split(&mut rcc.ahb);

    let txbuf = singleton!(: [u8; BUFSIZE] = *b"---- empty ----").unwrap(); //NB. 15 characters
    let rxbuf = singleton!(: [u8; BUFSIZE] = *b"---- empty ----").unwrap(); //NB. 15 characters

    let send = TxDma {
        tup: (txbuf, tx1_ch, tx1),
    };
    let recv = RxDma {
        tup: (rxbuf, rx1_ch, rx1),
    };

    (send, recv)
}

#[cfg(feature = "stm32f1xx")] //  eg blue pill stm32f103
use stm32f1xx_hal::{
    pac::{Peripherals, USART1},
    prelude::*,
    serial::{Config, Rx, Serial, StopBits, Tx},
};

#[cfg(feature = "stm32f1xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
) {

    let p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.constrain();
    let mut gpioa = p.GPIOA.split(&mut rcc);

    let txrx1 = Serial::new(
        p.USART1,
        (
            gpioa.pa9.into_alternate_push_pull(&mut gpioa.crh), //tx pa9,
            gpioa.pa10,
        ), //rx pa10
        Config::default()
            .baudrate(9600.bps())
            .stopbits(StopBits::STOP1),
        &mut rcc,
    ); //.split();

    txrx1.split()
}

#[cfg(feature = "stm32f3xx")] //  eg Discovery-stm32f303
use stm32f3xx_hal::{
    pac::Peripherals,
    pac::USART1,
    prelude::*,
    serial::{Rx, RxPin, Serial, Tx, TxPin},
};

#[cfg(feature = "stm32f3xx")]
fn setup() -> (
    Tx<USART1, impl TxPin<USART1>>,
    Rx<USART1, impl RxPin<USART1>>,
) {
    let p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.constrain();
    let clocks = rcc.cfgr.freeze(&mut p.FLASH.constrain().acr);
    let mut gpioa = p.GPIOA.split(&mut rcc.ahb);

    let txrx1 = Serial::new(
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
    );

    txrx1.split()
}

#[cfg(feature = "stm32f4xx")] // eg Nucleo-64  stm32f411
use stm32f4xx_hal::{
    pac::{Peripherals, dma1, DMA2, USART1, },
    prelude::*,
    serial,
    serial::{config::Config, Tx, Rx, Serial},
};

#[cfg(feature = "stm32f4xx")]
fn setup() -> (
    Tx<USART1>,  
    Rx<USART1>,
) {

    let dp = Peripherals::take().unwrap();
    let mut rcc = dp.RCC.constrain();
    let gpioa = dp.GPIOA.split(&mut rcc);

    Serial::new(
        dp.USART1,
        (gpioa.pa9.into_alternate(), gpioa.pa10.into_alternate()),
        Config::default()
           .baudrate(9600.bps())
           .dma(serial::config::DmaConfig::Rx),
        &mut rcc,
    ).unwrap().split()
}

#[cfg(feature = "stm32f7xx")]
use stm32f7xx_hal::{
    pac::Peripherals,
    pac::USART1,
    prelude::*,
    serial::{Config, Rx, Serial, Tx, DataBits, Parity},
};

#[cfg(feature = "stm32f7xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
) {
    let p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.constrain();
    let clocks = rcc.cfgr.freeze();
    let gpioa = p.GPIOA.split();
    p.USART1.cr1.modify(|_, w| w.rxneie().set_bit()); //need RX interrupt?

    let txrx1 = Serial::new(
        p.USART1,
        (
            gpioa.pa9.into_alternate(),
            gpioa.pa10.into_alternate(),
        ),
        Config::default().baud_rate(9600.bps()),
        clocks,
    );

    txrx1.split()
}

#[cfg(feature = "stm32h7xx")]
use stm32h7xx_hal::{
    pac::Peripherals,
    pac::USART1,
    prelude::*,
    serial::{Rx, Tx},
};

#[cfg(feature = "stm32h7xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
) {
    let p = Peripherals::take().unwrap();
    let pwr = p.PWR.constrain();
    let vos = pwr.freeze();
    let rcc = p.RCC.constrain();
    let ccdr = rcc.sys_ck(160.mhz()).freeze(vos, &p.SYSCFG);
    let clocks = ccdr.clocks;
    let gpioa = p.GPIOA.split(ccdr.peripheral.GPIOA);

    let (mut tx1, mut rx1) = p
        .USART1
        .serial(
            (
                gpioa.pa9.into_alternate(), //tx pa9
                gpioa.pa10.into_alternate(),
            ), //rx pa10
            9600.bps(),
            ccdr.peripheral.USART1,
            &clocks,
        ).unwrap().split();

    (tx1, x1)
}

#[cfg(feature = "stm32l0xx")]
use stm32l0xx_hal::{
    pac::Peripherals,
    pac::USART1,
    prelude::*,
    rcc, // for ::Config but note name conflict with serial
    serial::{Config, Rx, Serial1Ext, Tx},
};

#[cfg(feature = "stm32l0xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
) {
    let p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.freeze(rcc::Config::hsi16());
    let gpioa = p.GPIOA.split(&mut rcc);

    p.USART1
        .usart(
            gpioa.pa9,  //tx pa9
            gpioa.pa10, //rx pa10
            Config::default(),
            &mut rcc,
        ).unwrap().split()
}

#[cfg(feature = "stm32l1xx")] // eg  Discovery kit stm32l100 and Heltec lora_node STM32L151CCU6
use stm32l1xx_hal::{
    prelude::*,
    rcc, // for ::Config but note name conflict with next
    serial::{Config, Rx, SerialExt, Tx},
    stm32::Peripherals,
    stm32::USART1,
};

#[cfg(feature = "stm32l1xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
) {
    let p = Peripherals::take().unwrap();
    let mut rcc = p.RCC.constrain();
    let clocks = rcc.cfgr.freeze();
    let gpioa = p.GPIOA.split(&mut rcc);
    p.USART1.cr1.modify(|_, w| w.rxneie().set_bit()); //need RX interrupt?
    let txrx1 = p.USART1.usart(
        (
            gpioa.pa9, //tx pa9
            gpioa.pa10,
        ), //rx pa10
        Config::default().baudrate(9600.bps()),
        &mut rcc,
    ).unwrap();

    txrx1.split()
}

#[cfg(feature = "stm32l4xx")]
use stm32l4xx_hal::{
    pac::Peripherals,
    pac::USART1,
    prelude::*,
    serial::{Config, Rx, Serial, Tx},
};

#[cfg(feature = "stm32l4xx")]
fn setup() -> (
    Tx<USART1>,
    Rx<USART1>,
) {

    let p = Peripherals::take().unwrap();
    let mut flash = p.FLASH.constrain();
    let mut rcc = p.RCC.constrain();
    let mut pwr = p.PWR.constrain(&mut rcc.apb1r1);
    let clocks = rcc
        .cfgr
        .sysclk(80.mhz())
        .pclk1(80.mhz())
        .pclk2(80.mhz())
        .freeze(&mut flash.acr, &mut pwr);
    let mut gpioa = p.GPIOA.split(&mut rcc.ahb2);

    Serial::usart1(
        p.USART1,
        (
            gpioa
                .pa9
                .into_alternate_push_pull(&mut gpioa.moder, &mut gpioa.otyper, &mut gpioa.afrh), //tx pa9
            gpioa
                .pa10
                .into_alternate_push_pull(&mut gpioa.moder, &mut gpioa.otyper, &mut gpioa.afrh),
        ), //rx pa10
        Config::default().baudrate(9600.bps()),
        clocks,
        &mut rcc.apb2,
    ).split()
}

// End of hal/MCU specific setup. Following should be generic code.
use embedded_io::{Read, Write};

#[entry]
fn main() -> ! {
    let (mut tx, mut rx) = setup();

    hprintln!("test write to console ...");

    // embedded_io::Write::write_all
    //https://docs.rs/embedded-io/latest/embedded_io/trait.Write.html#method.write_all
    //    fn write_all(&mut self, buf: &[u8]) -> Result<(), Self::Error>

    let gt: u8 = 62;
   //                                                      ERRORS ON F4 branch ioRead
     let z = Write::write_all(&mut tx, &[gt, gt, gt]); // stall write() returned Ok(0) 
    hprintln!("test write to console ...1");
    let z = tx.write_all(&[b'$']);               //ok (one char)
    hprintln!("test write to console ...1b");
    let z = tx.write_all(b"...");              // one char then stall
    hprintln!("test write to console ...2");
    let z = Write::write_all(&mut tx, &[b':']);  //ok (one char)
    hprintln!("test write to console ...3");
    let z = Write::write_all(&mut tx, b"...");   // one char then stall
    hprintln!("test write to console ...4");
    let z = Write::write_all(&mut tx, b"\r\nSlowly type below\r\n"); // one char then stall write() returned Ok(0)
    let _ = Write::write(&mut tx, b"\n");
    let mut buf: [u8; BUFSIZE] =  *b"\r\nType slowly\r\n" ; 
    let z = Write::write_all(&mut tx, &buf);           // one char then stall write() returned Ok(0)
    let _ = Write::flush(&mut tx);

    // this works
    //use nb::block;
    //use embedded_io::{Read, Write};
    //for byte in b"\r\nType (slowly) below:\r\n" {
    //    block!(tx.write_u8(*byte)).unwrap();  // works
    //}

        //block!(tx.write(*byte)).unwrap(); disambiguate as// works and partially affects loop read?
        //block!(embedded_io::Write::write(&mut tx, *byte)).unwrap();
        //block!(embedded_io::Write::write(&mut tx, &[*byte]).unwrap());

    // this works
    //use embedded_io::{Read, Write};
    //for byte in b"\r\nType (slowly) below:\r\n" {
    //   embedded_io::Write::write(&mut tx, &[*byte]).unwrap();  // works
    //}
   hprintln!("test write to console ...5");

    let mut buf =  *b"\r\nType (slowly) in the console below:\r\n" ; 
    for byte in buf {
       let _z = embedded_io::Write::write(&mut tx, &[byte]); 
    }
   hprintln!("test write to console ...6");
    let z = Write::write_all(&mut tx, b"\r\nSlowly type below\r\n");
    let _ = Write::flush(&mut tx);

   //hprintln!("len:{:?}  buf:{:?}", len, buf);  / len:Ok(1)  buf:[13, 10, 84, ...


    // Now read from console into  buf and echo back to console

    hprintln!("Enter 15 characters in console. Repeat.");
    let mut buf: [u8; BUFSIZE] =  [b'z'; BUFSIZE]; 

    hprintln!("Use ^C in gdb to exit.");

    //each pass in loop waits for input of BUFSIZE chars typed in console then echos them
    //https://docs.rs/embedded-io/latest/embedded_io/trait.Read.html#method.read_exact
    //fn read_exact( &mut self,  buf: &mut [u8], ) -> Result<(), ReadExactError<Self::Error>>
    //    Read the exact number of bytes required to fill buf.
    loop {

        let z = embedded_io::Read::read_exact(&mut rx, &mut buf);  

        hprintln!(" buf:{:?}", buf);

        match z {
          Ok(()) =>  {//hprintln!("buf {:?}",  &buf);
                     let z = embedded_io::Write::write_all(&mut tx, &buf).ok();
                     let _ = embedded_io::Write::flush(&mut tx);
                    }
          Err(e) => {hprint!("real error {:?}", e); },
          //Err(nb::Error::WouldBlock) => {},  // nothing read, keep polling
          //Err(nb::Error::Other(e))  => {hprintln!("{:?}", e);},  // a real error, keep polling
        }


    }
}
