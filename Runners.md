#  Runner configuration for examples  DRAFT WIP

## To Do (Note to self)
The PR should fix these, but check they run as well as compile.
> echo_by_char  fail
> gps_rw  fail
> serial_char  fail
> oled_gps  fail
> lora_spi_gps  fail

## General
See also src/PinMap.txt 

Most examples use a subset of
 * I2C1 for ssd1306 oled display
 * I2C2 for sensors (eg ccs811).
 * USART1 for serial connection to usb-ttl dongle connected to minicom.
 * USART2 connected to USART3 or  USART6 for serial exchange of data.
 * USART2 or USART3 for serial connection to a GPS module.
 * SPI1 for connection to LoRa module.
Some of these are mutual exclusive.

Beware that projects/temperature-display and projects/temperature-display_4jst may still use
I2C1 for sensors and I2C2 for display.  NEED TO CHANGE THIS


## Explanation of Runner Naming

Runner nicknames are mainly so that I can put simple paper lables on breadboards.

Full runner names are constructed from segments with meanings:
* leds_PB13.PB14.PB15   - leds  on PB13, PB14, and PB15, with resistors to ground.
* ssd.i2c1_PB8.PB9      - ssd oled display on I2C1 with PB8 for SCL, PB9 for SDA
* aht10.i2c2_PB10.PB3   - aht10 sensor on IC2 with PB10 for SCL, PB3 for SDA
* con_usart1_PA9.PA10   - serial console (e.g. minicom)via usb-ttl dongle to USART1 with Tx pin PA9 to doggle Rx and Rx pin PA10 to doggle Tx
* gps_usart2_PA2.PA3    - gps on USART2 with pa2 for MCU Tx to GPS Rx, pa3 for MCU Rx from GPS Tx
* sx127x_spi1_PA5.PA6.PA7 - LoRa sx127x on spi1 with pa5 for sck, pa6 for miso, pa7 for mosi
* spiext_PA11.PB0.PB1.PA1 - SpiExt with cs on pa11, busy on pb0, reaady on pb1, reset on pa1
* usart2_PA2.PA3-X-usart3_PB10.PB11 - cross connect USART2 to USART3: pa2 to pb11 and pa3 to pb10.

### Conflicts
* usart2 on PA2.PA3  for gps vs cross connect, so S2 with S3 and S4 below.


## List of Runners:  Name, Description, Configuration, and Status

Note the status indicated here is not as complete or current as comments in the example code.

(Consider making this a table)

* example     Description
 **   Runner         status           Full       
 **  nickname    compiles  runs   Runner name          

### misc/
* blink.rs 
    ** f1-S0   yes  yes   stm32f1
    ** f4-S0   yes  yes   stm32f4 
* blink_check.rs 
    ** f1-S0   yes  yes   stm32f1
    ** f4-S0   yes  yes   stm32f4 
* blink_impl.rs
    ** f1-S0   yes  yes   stm32f1
    ** f4-S0   yes  yes   stm32f4 
* blink3.rs
    ** f1-S0p  yes  yes   stm32f1-leds_PB13.PB14.PB15
    ** f4-S0p  yes  yes   stm32f4-leds_PB13.PB14.PB15
 
* echo_by_char  serial console (e.g. minicom) via usb-ttl dongle to USART1 with Tx pin PA9 to doggle Rx and Rx pin PA10 to doggle Tx
    ** f1-S1   yes   no   stm32f1-con_usart1_PA9.PA10
    ** f4-S1   yes   no   stm32f4-con_usart1_PA9.PA10
* echo_string 
    ** f1-S1   yes   no   stm32f1-con_usart1_PA9.PA10
    ** f4-S1   yes   no   stm32f4-con_usart1_PA9.PA10
* echo_string_dma  Draft    dma syntax is not yet standardized across HALs
    ** f1-S1    no   no   stm32f1-con_usart1_PA9.PA10
    ** f4-S1    no   no   stm32f4-con_usart1_PA9.PA10    
* serial_char   PROB WITH XYZ 
    ** f1-S2   yes  bugs  stm32f1-con_usart1_PA9.PA10-usart2_PA2.PA3-X-usart3_PB10.PB11
    ** f4-S2   yes  bugs  stm32f4-con_usart1_PA9.PA10-usart2_PA2.PA3-X-usart6_PA11.PA12
* serial_string   Not yet run tested
    ** f1-S2   yes  bugs  stm32f1-con_usart1_PA9.PA10-usart2_PA2.PA3-X-usart3_PB10.PB11
    ** f4-S2   yes  bugs  stm32f4-con_usart1_PA9.PA10-usart2_PA2.PA3-X-usart6_PA11.PA12
* serial_string_dma  Draft
    ** f1-S2     draft    stm32f1-con_usart1_PA9.PA10-usart2_PA2.PA3-X-usart3_PB10.PB11
    ** f4-S2     draft    stm32f4-con_usart1_PA9.PA10-usart2_PA2.PA3-X-usart6_PA11.PA12
* gps_rw 
    ** f1-S3   yes  yes   stm32f1-con_usart1_PA9.PA10-gps_usart2_PA2.PA3
    ** f4-S3   yes  bugs  stm32f4-con_usart1_PA9.PA10-gps_usart2_PA2.PA3
* oled_gps
    ** f1-S4              stm32f1-ssd.i2c2_PB10.PB11-gps_usart2_PA2.PA3 
    ** f4-S4              stm32f4-ssd.i2c2_PB10.PB3-gps_usart2_PA2.PA3

* battery_monitor_ads1015.rs
* dht.rs
* digi_pot.rs
* ds18b20.rs
* oled_dht.rs
* oled_temperature.rs
* one_wire_bus_find_devices.rs
* onewire.rs
* spi.rs
* temperature.rs
* text_i2c.rs
* therm10k_display.rs

#### driver-examples/
* ad9833-midi-player.rs       
* ads1015-adc-display.rs
* at24c256-eeprom.rs
* bmi160-imu-display.rs
* ccs811-gas-voc-aht20-display.rs
* ccs811-gas-voc-display   ssd1306 display on I2C1, ccs811 sensor on I2C2
* ccs811-gas-voc-hdc2080-display.rs
* ds1307-rtc.rs
* hdc2080-temp-humidity-display.rs
* iaq-core-c-gas-voc-display.rs
* iaq-core-c-gas-voc-usart-logger.rs
* isl29125-color-display.rs
* max17043-battery-monitor-display.rs
* max30102-display.rs
* max30102-heart-usart.rs
* mcp7940n-rtc-display.rs
* mlx90614-temperature-display.rs
* mlx90615-temperature-display.rs
* mma8452-accel-display.rs
* opt3001-als-display.rs
* pca9685-pwm-rgb-led-servos.rs
* si4703-fm-radio-display.rs
* si4703-fm-radio.rs
* tcs34725-color-display.rs
* tmp006-ir-temp-display.rs
* tmp102-temp-display.rs
* veml6030-als-display.rs
* veml6070-uv-display.rs
* veml6075-uv-display.rs

##### mco/
* blink_default.rs
* blink_hse.rs
* blink_hsi.rs
* sysclock.rs

#### misc-i2c-driver/
* ads_ina_ssd.rs
* aht10-aht30-semi.rs
* aht10Async-aht30-semi.rs
* aht10-display.rs
* aht20-aht30-semi.rs
* aht20-bl-semi.rs
* aht20-display-nodelay.rs
* aht20-display.rs
* aht20-dr-semi.rs
* aht20-em-display.rs
* aht20-em-semi.rs
* aht25-aht30-semi.rs
* aht30-aht30-semi.rs
* aht40-aht30-semi.rs
* ens160-co2-voc-iaq-display.rs
* hdc1080-display.rs
* htu2xd-display.rs
* ina219-display.rs
* mlx9064x.rs
* sht30-em-semi.rs
* shtc3-semi.rs
* vl53lox-display.rs
* xca9548a-aht20-bl.rs
* xca9548a-aht20-dr.rs
* xca9548a-aht20-em.rs
* xca9548a_hdc2080.rs
* xca9548a-sht30.rs
* xca9548a-shtc3.rs

### radio-sx127x/

* lora_spi_gps (uses setup in src/setup) POSSIBLY CHANGE GPS TO AS ABOVE
    ** f1-S5             stm32f1-gps_usart1_PA9.PA10-sx127x_spi1_PA5.PA6.PA7-spiext_PA11.PB0.PB1.PA1
    ** f4-S5             stm32f4-gps_usart1_PA9.PA10-sx127x_spi1_PA5.PA6.PA7-spiext_PA4.PB4.PB5.PA1
* lora_spi_receive.rs
* lora_spi_send.rs

#### projects/
* iaq_ens160aht21_display.rs
* lora_show_ping.rs
* lora_show_ping_v1.rs
* temperature-display_4jst.rs
* temperature-display_no-rtic.rs

