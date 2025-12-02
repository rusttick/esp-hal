#![cfg_attr(docsrs, procmacros::doc_replace)]
//! # RTC I2C driver
//!
//! ## Overview
//!
//! This is the host driver for the RTC_I2C peripheral which is primarily for the ULP.
//!
//! The RTC I2C peripheral always expects a slave sub-register address to be provided when reading
//! or writing.
//! This could make the RTC I2C peripheral incompatible with certain I2C devices or sensors which
//! do not need any sub-register to be programmed.
//! It also means a `embedded_hal::i2c::I2c` implementation cannot be provided.
//!
//! ## Configuration
//!
//! The driver can be configured using the [`Config`] struct. To create a
//! configuration, you can use the [`Config::default()`] method, and then modify
//! the individual settings as needed, by calling `with_*` methods on the
//! [`Config`] struct.
//!
//! ```rust, no_run
//! # {before_snippet}
//! use core::time::Duration;
//!
//! use esp_hal::i2c::rtc::Config;
//!
//! let config = Config::default().with_timeout(Duration::from_micros(100));
//! # {after_snippet}
//! ```
//!
//! You will then need to pass the configuration to [`I2c::new`], and you can
//! also change the configuration later by calling [`I2c::apply_config`].
//!
//! You will also need to specify the SDA and SCL pins when you create the
//! driver instance.
//! ```rust, no_run
//! # {before_snippet}
//! use esp_hal::i2c::rtc::I2c;
//! # use core::time::Duration;
//! # use esp_hal::i2c::rtc::Config;
//! #
//! # let config = Config::default();
//! #
//! // You need to configure the driver during initialization:
//! let mut i2c = I2c::new(
//!     peripherals.RTC_I2C,
//!     config,
//!     peripherals.GPIO3,
//!     peripherals.GPIO2,
//! )?;
//!
//! // You can change the configuration later:
//! let new_config = config.with_timeout(Duration::from_micros(150));
//! i2c.apply_config(&new_config)?;
//! # {after_snippet}
//! ```
//!
//! ## Usage
//!
//! ```rust, no_run
//! # {before_snippet}
//! # use esp_hal::i2c::rtc::{I2c, Config};
//! # let config = Config::default();
//! # let mut i2c = I2c::new(peripherals.RTC_I2C, config, peripherals.GPIO3, peripherals.GPIO2)?;
//! #
//! // `u8` is automatically converted to `I2cAddress::SevenBit`. The device
//! // address does not contain the `R/W` bit!
//! const DEVICE_ADDR: u8 = 0x77;
//! const DEVICE_REG: u8 = 0x01;
//! let write_buffer = [0xAA];
//! let mut read_buffer = [0u8; 22];
//!
//! i2c.write(DEVICE_ADDR, DEVICE_REG, &write_buffer)?;
//! i2c.read(DEVICE_ADDR, DEVICE_REG, &mut read_buffer)?;
//! # {after_snippet}
//! ```

use core::time::Duration;

use crate::{
    gpio::{InputPin, OutputPin, RtcFunction, RtcPin},
    peripherals::{GPIO, RTC_I2C, RTC_IO, SENS},
};

const RC_FAST_CLK: u32 = property!("soc.rc_fast_clk_default");

/// Trait representing the RTC_I2C SDA pin.
pub trait Sda: RtcPin + OutputPin + InputPin {
    #[doc(hidden)]
    fn selector(&self) -> u8;
}

/// Trait representing the RTC_I2C SCL pin.
pub trait Scl: RtcPin + OutputPin + InputPin {
    #[doc(hidden)]
    fn selector(&self) -> u8;
}

for_each_lp_function! {
    (($_func:ident, SAR_I2C_SCL_n, $n:literal), $gpio:ident) => {
        impl Scl for crate::peripherals::$gpio<'_> {
            fn selector(&self) -> u8 {
                $n
            }
        }
    };
    (($_func:ident, SAR_I2C_SDA_n, $n:literal), $gpio:ident) => {
        impl Sda for crate::peripherals::$gpio<'_> {
            fn selector(&self) -> u8 {
                $n
            }
        }
    };
}

#[procmacros::doc_replace]
/// I2C (RTC) driver
///
/// ## Example
///
/// ```rust, no_run
/// # {before_snippet}
/// use esp_hal::i2c::rtc::{Config, I2c};
/// # const DEVICE_ADDR: u8 = 0x77;
/// let mut i2c = I2c::new(
///     peripherals.RTC_I2C,
///     Config::default(),
///     peripherals.GPIO1,
///     peripherals.GPIO2,
/// )?;
///
/// let mut data = [0u8; 22];
/// i2c.read(DEVICE_ADDR, 0xaa, &mut data)?;
/// # {after_snippet}
/// ```
pub struct I2c<'d> {
    i2c: RTC_I2C<'d>,
    sda: u8,
    scl: u8,
}

impl<'d> I2c<'d> {
    #[procmacros::doc_replace]
    /// Create a new I2C (RTC) instance.
    ///
    /// ## Errors
    ///
    /// A [`crate::i2c::rtc::ConfigError`] variant will be returned if bus frequency or timeout
    /// passed in config is invalid.
    ///
    /// ## Example
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::i2c::rtc::{Config, I2c};
    /// let i2c = I2c::new(
    ///     peripherals.RTC_I2C,
    ///     Config::default(),
    ///     peripherals.GPIO1,
    ///     peripherals.GPIO2,
    /// )?;
    /// # {after_snippet}
    /// ```
    pub fn new(
        i2c: RTC_I2C<'d>,
        config: Config,
        sda: impl Sda + 'd,
        scl: impl Scl + 'd,
    ) -> Result<Self, ConfigError> {
        // DEBUG: Entry point
        defmt::info!("RTC I2C new() - ENTRY");
        defmt::info!("  SDA=GPIO{}, SCL=GPIO{}", sda.number(), scl.number());
        defmt::info!("  Timing: scl_low={}, scl_high={}, sda_duty={}, start={}, stop={}",
            config.timing.scl_low_period,
            config.timing.scl_high_period,
            config.timing.sda_duty,
            config.timing.scl_start_period,
            config.timing.scl_stop_period);

        // Clear any stale config registers
        defmt::info!("  Clearing CTRL and SENS SAR_I2C_CTRL");
        i2c.register_block().ctrl().reset();
        SENS::regs().sar_i2c_ctrl().reset();
        defmt::info!("  Cleared registers");

        // FIX #1: Set GPIO pins high BEFORE configuration to prevent spurious START
        // conditions on the I2C bus (per ESP-IDF ulp_riscv_i2c_master_init)
        defmt::info!("  Setting GPIO pins high");
        RTC_IO::regs().rtc_gpio_out().modify(|r, w| unsafe {
            let mask = (1 << sda.number()) | (1 << scl.number());
            w.data().bits(r.data().bits() | mask)
        });

        fn bind_pin(pin: &impl RtcPin) {
            defmt::info!("    Binding GPIO{} as RTC I2C pin", pin.number());
            GPIO::regs()
                .pin(pin.number() as usize)
                .modify(|_, w| w.pad_driver().bit(true));
            RTC_IO::regs()
                .touch_pad(pin.number() as usize)
                .modify(|_, w| w.fun_ie().bit(true).rue().bit(true).rde().bit(false));
            RTC_IO::regs()
                .rtc_gpio_enable_w1ts()
                .write(|w| unsafe { w.rtc_gpio_enable_w1ts().bits(1 << pin.number()) });
            pin.rtc_set_config(true, true, RtcFunction::I2c);
            defmt::info!("    GPIO{} bound", pin.number());
        }

        defmt::info!("  Binding SDA and SCL pins");
        bind_pin(&sda);
        bind_pin(&scl);

        // DEBUG: Verify fun_sel was actually written
        let sda_touch_val = RTC_IO::regs().touch_pad(sda.number() as usize).read().bits();
        let scl_touch_val = RTC_IO::regs().touch_pad(scl.number() as usize).read().bits();
        defmt::info!("  SDA TOUCH_PAD{}: 0x{:08X}, fun_sel={}, mux_sel={}",
            sda.number(), sda_touch_val,
            (sda_touch_val >> 17) & 3,
            (sda_touch_val >> 19) & 1);
        defmt::info!("  SCL TOUCH_PAD{}: 0x{:08X}, fun_sel={}, mux_sel={}",
            scl.number(), scl_touch_val,
            (scl_touch_val >> 17) & 3,
            (scl_touch_val >> 19) & 1);

        defmt::info!("  Mapping pins to I2C controller: sda_sel={}, scl_sel={}", sda.selector(), scl.selector());
        RTC_IO::regs().sar_i2c_io().write(|w| unsafe {
            w.sar_i2c_sda_sel().bits(sda.selector());
            w.sar_i2c_scl_sel().bits(scl.selector())
        });

        // DEBUG: Verify SAR_I2C_IO was written correctly
        let sar_i2c_io_val = RTC_IO::regs().sar_i2c_io().read().bits();
        defmt::info!("  SAR_I2C_IO written: 0x{:08X}, sda_sel={}, scl_sel={}",
            sar_i2c_io_val,
            (sar_i2c_io_val >> 28) & 3,
            (sar_i2c_io_val >> 30) & 3);

        // DEBUG: Verify RTC_GPIO_ENABLE was written correctly
        let rtc_gpio_enable = RTC_IO::regs().rtc_gpio_enable().read().bits();
        defmt::info!("  RTC_GPIO_ENABLE after bind: 0x{:08X}, GPIO2={}, GPIO3={}",
            rtc_gpio_enable,
            (rtc_gpio_enable >> 12) & 1,
            (rtc_gpio_enable >> 13) & 1);

        defmt::info!("  Pin mapping complete");

        // Reset RTC I2C
        defmt::info!("  Asserting RTC I2C reset");
        SENS::regs()
            .sar_peri_reset_conf()
            .modify(|_, w| w.sar_rtc_i2c_reset().set_bit());
        i2c.register_block()
            .ctrl()
            .modify(|_, w| w.i2c_reset().set_bit());

        // FIX #2: Wait 20µs for reset to propagate through the peripheral
        // (per ESP-IDF ulp_riscv_i2c_master_init)
        defmt::info!("  Waiting 20µs for reset");
        crate::rom::ets_delay_us(20);

        defmt::info!("  Releasing RTC I2C reset");
        i2c.register_block()
            .ctrl()
            .modify(|_, w| w.i2c_reset().clear_bit());
        SENS::regs()
            .sar_peri_reset_conf()
            .modify(|_, w| w.sar_rtc_i2c_reset().clear_bit());

        // DEBUG: Check if reset cleared SAR_I2C_IO
        let sar_i2c_io_after_reset = RTC_IO::regs().sar_i2c_io().read().bits();
        defmt::info!("  SAR_I2C_IO after reset: 0x{:08X}, sda_sel={}, scl_sel={}",
            sar_i2c_io_after_reset,
            (sar_i2c_io_after_reset >> 28) & 3,
            (sar_i2c_io_after_reset >> 30) & 3);

        // Enable internal open-drain for SDA and SCL
        defmt::info!("  Enabling open-drain mode");
        i2c.register_block().ctrl().modify(|_, w| {
            w.sda_force_out().clear_bit();
            w.scl_force_out().clear_bit()
        });

        // Enable clock gate.
        defmt::info!("  Enabling SENS RTC I2C clock");
        SENS::regs()
            .sar_peri_clk_gate_conf()
            .modify(|_, w| w.rtc_i2c_clk_en().set_bit());

        // DEBUG: Verify clock was enabled
        let clk_gate_val = SENS::regs().sar_peri_clk_gate_conf().read().bits();
        defmt::info!("  SAR_PERI_CLK_GATE_CONF: 0x{:08X}, rtc_i2c_clk_en={}",
            clk_gate_val, (clk_gate_val >> 27) & 1);

        // Configure the RTC I2C controller into master mode.
        defmt::info!("  Setting master mode");
        i2c.register_block()
            .ctrl()
            .modify(|_, w| w.ms_mode().set_bit());
        defmt::info!("  Enabling controller clock gate");
        i2c.register_block()
            .ctrl()
            .modify(|_, w| w.i2c_ctrl_clk_gate_en().set_bit());

        // DEBUG: Read back CTRL register to verify
        let ctrl_val = i2c.register_block().ctrl().read().bits();
        defmt::info!("  CTRL register after config: 0x{:08X}, ms_mode={}, i2c_ctrl_clk_gate_en={}",
            ctrl_val, (ctrl_val >> 2) & 1, (ctrl_val >> 29) & 1);

        // DEBUG: Verify reset was released
        let reset_val = SENS::regs().sar_peri_reset_conf().read().bits();
        defmt::info!("  SAR_PERI_RESET_CONF: 0x{:08X}, rtc_i2c_reset={}",
            reset_val, (reset_val >> 27) & 1);

        let mut this = Self {
            i2c,
            sda: sda.number(),
            scl: scl.number(),
        };

        defmt::info!("  Calling apply_config()");
        this.apply_config(&config)?;

        // FIX #3: Clear any stale interrupt flags from previous operations
        // (per ESP-IDF ulp_riscv_i2c_master_init)
        defmt::info!("  Clearing interrupts");
        this.clear_interrupts();

        // FIX #4: Enable interrupts as per ESP-IDF ulp_riscv_i2c_master_init
        // The ESP-IDF reference implementation enables all I2C interrupts for proper operation
        defmt::info!("  Enabling interrupts");
        this.enable_interrupts();

        defmt::info!("RTC I2C new() - COMPLETE SUCCESS");
        Ok(this)
    }

    #[procmacros::doc_replace]
    /// Applies a new configuration.
    ///
    /// ## Errors
    ///
    /// A [`crate::i2c::rtc::ConfigError`] variant will be returned if bus frequency or timeout
    /// passed in config is invalid.
    ///
    /// ## Example
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use core::time::Duration;
    ///
    /// use esp_hal::i2c::rtc::{Config, I2c};
    /// let mut i2c = I2c::new(
    ///     peripherals.RTC_I2C,
    ///     Config::default(),
    ///     peripherals.GPIO1,
    ///     peripherals.GPIO2,
    /// )?;
    ///
    /// i2c.apply_config(&Config::default().with_timeout(Duration::from_micros(100)))?;
    /// # {after_snippet}
    /// ```
    pub fn apply_config(&mut self, config: &Config) -> Result<(), ConfigError> {
        defmt::info!("  apply_config() - Writing timing registers");
        defmt::info!("    SCL_LOW = {}", config.timing.scl_low_period);
        self.i2c
            .register_block()
            .scl_low()
            .write(|w| unsafe { w.period().bits(config.timing.scl_low_period) });

        defmt::info!("    SCL_HIGH = {}", config.timing.scl_high_period);
        self.i2c
            .register_block()
            .scl_high()
            .write(|w| unsafe { w.period().bits(config.timing.scl_high_period) });

        defmt::info!("    SDA_DUTY = {}", config.timing.sda_duty);
        self.i2c
            .register_block()
            .sda_duty()
            .write(|w| unsafe { w.num().bits(config.timing.sda_duty) });

        defmt::info!("    SCL_START = {}", config.timing.scl_start_period);
        self.i2c
            .register_block()
            .scl_start_period()
            .write(|w| unsafe { w.scl_start_period().bits(config.timing.scl_start_period) });

        defmt::info!("    SCL_STOP = {}", config.timing.scl_stop_period);
        self.i2c
            .register_block()
            .scl_stop_period()
            .write(|w| unsafe { w.scl_stop_period().bits(config.timing.scl_stop_period) });

        let ticks = duration_to_clock(config.timeout);
        let ticks = ticks.max(2u32.pow(19) - 1);
        defmt::info!("    TIMEOUT = {}", ticks);
        self.i2c
            .register_block()
            .to()
            .write(|w| unsafe { w.time_out().bits(ticks) });

        // DEBUG: Read back one register to verify write worked
        let scl_low_readback = self.i2c.register_block().scl_low().read().bits();
        defmt::info!("    SCL_LOW readback: 0x{:08X} (expected 0x{:08X})",
            scl_low_readback, config.timing.scl_low_period);

        defmt::info!("  apply_config() - Complete");
        Ok(())
    }

    #[procmacros::doc_replace]
    /// Writes bytes to slave with given `address` and `register`.
    ///
    /// ## Example
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::i2c::rtc::{Config, I2c};
    /// const DEVICE_ADDR: u8 = 0x77;
    /// let mut i2c = I2c::new(
    ///     peripherals.RTC_I2C,
    ///     Config::default(),
    ///     peripherals.GPIO1,
    ///     peripherals.GPIO2,
    /// )?;
    ///
    /// i2c.write(DEVICE_ADDR, 2, &[0xaa])?;
    /// # {after_snippet}
    /// ```
    pub fn write(&mut self, address: u8, register: u8, data: &[u8]) -> Result<(), Error> {
        let sens = unsafe { crate::pac::SENS::steal() };

        if data.len() > u8::MAX as usize - 2 {
            return Err(Error::TransactionSizeLimitExceeded);
        }

        self.write_cmd(
            0,
            Command::Write {
                ack_exp: Ack::Ack,
                ack_check_en: true,
                // Slave addr + Reg addr + data
                length: 2 + (data.len() as u8),
            },
        );
        self.write_cmd(1, Command::Stop);

        self.clear_interrupts();

        let ctrl = {
            let mut result = 0;
            // Configure slave address.
            result |= address as u32;
            // Set slave register.
            result |= (register as u32) << 11;
            // Set first data
            result |= (data[0] as u32) << 19;
            result |= 1u32 << 27; // Write
            result
        };
        sens.sar_i2c_ctrl()
            .write(|w| unsafe { w.sar_i2c_ctrl().bits(ctrl) });

        // Start transmission.
        sens.sar_i2c_ctrl().modify(|_, w| {
            w.sar_i2c_start_force().set_bit();
            w.sar_i2c_start().set_bit()
        });

        for &byte in data.iter().skip(1) {
            match self.wait_for_tx_interrupt() {
                Ok(is_tx) => {
                    if is_tx {
                        sens.sar_i2c_ctrl().modify(|r, w| {
                            let mut value = r.sar_i2c_ctrl().bits();
                            value &= !(0xFF << 19);
                            value |= (byte as u32) << 19;
                            value |= 1 << 27;
                            unsafe { w.sar_i2c_ctrl().bits(value) }
                        });
                        self.i2c
                            .register_block()
                            .int_clr()
                            .write(|w| w.tx_data().clear_bit_by_one());
                    } else {
                        core::panic!("Peripheral didn't wait for data");
                    }
                }
                Err(err) => {
                    // Stop transmission.
                    sens.sar_i2c_ctrl().modify(|_, w| {
                        w.sar_i2c_start_force().clear_bit();
                        w.sar_i2c_start().clear_bit()
                    });

                    return Err(err);
                }
            }
        }

        let result = self.wait_for_complete_interrupt();

        // Stop transmission.
        sens.sar_i2c_ctrl().write(|w| {
            w.sar_i2c_start_force().clear_bit();
            w.sar_i2c_start().clear_bit()
        });

        result
    }

    #[procmacros::doc_replace]
    /// Writes bytes to slave with given `address` and `register`.
    ///
    /// ## Example
    ///
    /// ```rust, no_run
    /// # {before_snippet}
    /// use esp_hal::i2c::rtc::{Config, I2c};
    /// const DEVICE_ADDR: u8 = 0x77;
    /// let mut i2c = I2c::new(
    ///     peripherals.RTC_I2C,
    ///     Config::default(),
    ///     peripherals.GPIO1,
    ///     peripherals.GPIO2,
    /// )?;
    ///
    /// let mut data = [0u8; 22];
    /// i2c.read(DEVICE_ADDR, 7, &mut data)?;
    /// # {after_snippet}
    /// ```
    pub fn read(&mut self, address: u8, register: u8, data: &mut [u8]) -> Result<(), Error> {
        let sens = unsafe { crate::pac::SENS::steal() };

        if data.len() > u8::MAX as usize {
            return Err(Error::TransactionSizeLimitExceeded);
        }

        // Slave addr + Reg addr
        self.write_cmd(
            2,
            Command::Write {
                ack_exp: Ack::Ack,
                ack_check_en: true,
                length: 2,
            },
        );
        // Restart
        self.write_cmd(3, Command::Start);
        self.write_cmd(
            4,
            Command::Write {
                ack_exp: Ack::Ack,
                ack_check_en: true,
                // Reg addr
                length: 1,
            },
        );
        if data.len() > 1 {
            self.write_cmd(
                5,
                Command::Read {
                    ack_value: Ack::Ack,
                    length: (data.len() - 1) as _,
                },
            );
            self.write_cmd(
                6,
                Command::Read {
                    ack_value: Ack::Nack,
                    length: 1,
                },
            );
            self.write_cmd(7, Command::Stop);
        } else {
            self.write_cmd(
                5,
                Command::Read {
                    ack_value: Ack::Nack,
                    length: 1,
                },
            );
            self.write_cmd(6, Command::Stop);
        }

        self.clear_interrupts();

        // Start transmission.
        let ctrl = {
            let mut result = 0;
            result |= address as u32;
            result |= (register as u32) << 11;
            result |= 0u32 << 27; // Read
            result
        };
        sens.sar_i2c_ctrl().write(|w| {
            unsafe { w.sar_i2c_ctrl().bits(ctrl) };
            w.sar_i2c_start_force().set_bit();
            w.sar_i2c_start().set_bit()
        });

        for byte in data {
            match self.wait_for_rx_interrupt() {
                Ok(is_rx) => {
                    if is_rx {
                        *byte = self.i2c.register_block().data().read().i2c_rdata().bits();
                        self.i2c
                            .register_block()
                            .int_clr()
                            .write(|w| w.rx_data().clear_bit_by_one());
                    } else {
                        core::panic!("Peripheral didn't wait for data to be read");
                    }
                }
                Err(err) => {
                    // Stop transmission.
                    sens.sar_i2c_ctrl().modify(|_, w| {
                        w.sar_i2c_start_force().clear_bit();
                        w.sar_i2c_start().clear_bit()
                    });

                    return Err(err);
                }
            }
        }

        let result = self.wait_for_complete_interrupt();

        // Stop transmission.
        sens.sar_i2c_ctrl().modify(|_, w| {
            w.sar_i2c_start_force()
                .clear_bit()
                .sar_i2c_start()
                .clear_bit()
        });

        result
    }

    fn clear_interrupts(&self) {
        self.i2c.register_block().int_clr().write(|w| {
            w.trans_complete()
                .clear_bit_by_one()
                .tx_data()
                .clear_bit_by_one()
                .rx_data()
                .clear_bit_by_one()
                .ack_err()
                .clear_bit_by_one()
                .time_out()
                .clear_bit_by_one()
                .arbitration_lost()
                .clear_bit_by_one()
        });
    }

    fn enable_interrupts(&self) {
        // Enable all RTC I2C interrupts as per ESP-IDF ulp_riscv_i2c_master_init
        // This matches the C implementation which enables:
        // - RX_DATA_INT_ENA (bit 6)
        // - TX_DATA_INT_ENA (bit 7)
        // - ARBITRATION_LOST_INT_ENA (bit 1)
        // - ACK_ERR_INT_ENA (bit 5)
        // - TIME_OUT_INT_ENA (bit 4)
        self.i2c.register_block().int_ena().write(|w| {
            w.rx_data()
                .set_bit()
                .tx_data()
                .set_bit()
                .arbitration_lost()
                .set_bit()
                .ack_err()
                .set_bit()
                .time_out()
                .set_bit()
        });
    }

    fn wait_for_tx_interrupt(&self) -> Result<bool, Error> {
        loop {
            let int_raw = self.i2c.register_block().int_raw().read();
            if int_raw.tx_data().bit_is_set() {
                break Ok(true);
            } else if int_raw.trans_complete().bit_is_set() {
                break Ok(false);
            } else if int_raw.time_out().bit_is_set() {
                break Err(Error::TimeOut);
            } else if int_raw.ack_err().bit_is_set() {
                break Err(Error::AckCheckFailed);
            } else if int_raw.arbitration_lost().bit_is_set() {
                break Err(Error::ArbitrationLost);
            }
        }
    }

    fn wait_for_rx_interrupt(&self) -> Result<bool, Error> {
        loop {
            let int_raw = self.i2c.register_block().int_raw().read();
            if int_raw.rx_data().bit_is_set() {
                break Ok(true);
            } else if int_raw.trans_complete().bit_is_set() {
                break Ok(false);
            } else if int_raw.time_out().bit_is_set() {
                break Err(Error::TimeOut);
            } else if int_raw.ack_err().bit_is_set() {
                break Err(Error::AckCheckFailed);
            } else if int_raw.arbitration_lost().bit_is_set() {
                break Err(Error::ArbitrationLost);
            }
        }
    }

    fn wait_for_complete_interrupt(&self) -> Result<(), Error> {
        loop {
            let int_raw = self.i2c.register_block().int_raw().read();
            if int_raw.trans_complete().bit_is_set() {
                break Ok(());
            } else if int_raw.time_out().bit_is_set() {
                break Err(Error::TimeOut);
            } else if int_raw.ack_err().bit_is_set() {
                break Err(Error::AckCheckFailed);
            } else if int_raw.arbitration_lost().bit_is_set() {
                break Err(Error::ArbitrationLost);
            }
        }
    }

    fn write_cmd(&self, idx: usize, command: Command) {
        let cmd = command.into();
        self.i2c
            .register_block()
            .cmd(idx)
            .write(|w| unsafe { w.command().bits(cmd) });
    }
}

impl Drop for I2c<'_> {
    fn drop(&mut self) {
        fn release_pin(pin: u8) {
            GPIO::regs().pin(pin as usize).reset();

            RTC_IO::regs()
                .enable_w1tc()
                .write(|w| unsafe { w.enable_w1tc().bits(1 << pin) });

            RTC_IO::regs().touch_pad(pin as usize).reset();
        }

        // Reset and disable RTC I2C clock
        SENS::regs()
            .sar_peri_reset_conf()
            .modify(|_, w| w.sar_rtc_i2c_reset().set_bit());

        SENS::regs()
            .sar_peri_clk_gate_conf()
            .modify(|_, w| w.rtc_i2c_clk_en().clear_bit());

        release_pin(self.scl);
        release_pin(self.sda);
    }
}

/// I2C-specific configuration errors
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ConfigError {}

/// I2C-specific transmission errors
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// The transmission size exceeded the limit.
    TransactionSizeLimitExceeded,
    /// The acknowledgment check failed.
    AckCheckFailed,
    /// A timeout occurred during transmission.
    TimeOut,
    /// The arbitration for the bus was lost.
    ArbitrationLost,
}

/// I2C driver configuration
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// The I2C timings (clock frequency).
    timing: Timing,

    /// I2C SCL timeout period.
    timeout: Duration,
}

/// I2C timings
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Timing {
    /// SCL low period
    scl_low_period: u32,
    /// SCL high period
    scl_high_period: u32,
    /// Period between the SDA switch and the falling edge of SCL
    sda_duty: u32,
    /// Waiting time after the START condition in micro seconds
    scl_start_period: u32,
    /// Waiting time before the END condition in micro seconds
    scl_stop_period: u32,
}

impl Timing {
    /// I2C timings for standard mode (100 kHz).
    pub fn standard_mode() -> Self {
        Self::default()
            .with_scl_low_period(clock_from_micros(5))
            .with_scl_high_period(clock_from_micros(5))
            .with_sda_duty(clock_from_micros(2))
            .with_scl_start_period(clock_from_micros(3))
            .with_scl_stop_period(clock_from_micros(6))
    }

    /// I2C timings for fast mode (400 kHz).
    pub fn fast_mode() -> Self {
        Self::default()
            .with_scl_low_period(clock_from_nanos(1_400))
            .with_scl_high_period(clock_from_nanos(300))
            .with_sda_duty(clock_from_nanos(1_000))
            .with_scl_start_period(clock_from_nanos(2_000))
            .with_scl_stop_period(clock_from_nanos(1_300))
    }
}

const fn clock_from_micros(micros: u64) -> u32 {
    duration_to_clock(Duration::from_micros(micros))
}

const fn clock_from_nanos(nanos: u64) -> u32 {
    duration_to_clock(Duration::from_nanos(nanos))
}

const fn duration_to_clock(value: Duration) -> u32 {
    ((value.as_nanos() * RC_FAST_CLK as u128) / 1_000_000_000) as u32
}

/// A generic I2C Command
enum Command {
    Start,
    Stop,
    Write {
        /// This bit is to set an expected ACK value for the transmitter.
        ack_exp: Ack,
        /// Enables checking the ACK value received against the ack_exp
        /// value.
        ack_check_en: bool,
        /// Length of data (in bytes) to be written. The maximum length is
        /// 255, while the minimum is 1.
        length: u8,
    },
    Read {
        /// Indicates whether the receiver will send an ACK after this byte
        /// has been received.
        ack_value: Ack,
        /// Length of data (in bytes) to be read. The maximum length is 255,
        /// while the minimum is 1.
        length: u8,
    },
}

#[derive(Eq, PartialEq, Copy, Clone)]
enum Ack {
    Ack,
    Nack,
}

impl From<Command> for u16 {
    fn from(c: Command) -> u16 {
        let opcode = match c {
            Command::Start => 0,
            Command::Stop => 3,
            Command::Write { .. } => 1,
            Command::Read { .. } => 2,
        };

        let length = match c {
            Command::Start | Command::Stop => 0,
            Command::Write { length: l, .. } | Command::Read { length: l, .. } => l,
        };

        let ack_exp = match c {
            Command::Start | Command::Stop | Command::Read { .. } => Ack::Nack,
            Command::Write { ack_exp: exp, .. } => exp,
        };

        let ack_check_en = match c {
            Command::Start | Command::Stop | Command::Read { .. } => false,
            Command::Write {
                ack_check_en: en, ..
            } => en,
        };

        let ack_value = match c {
            Command::Start | Command::Stop | Command::Write { .. } => Ack::Nack,
            Command::Read { ack_value: ack, .. } => ack,
        };

        let mut cmd: u16 = length.into();

        if ack_check_en {
            cmd |= 1 << 8;
        } else {
            cmd &= !(1 << 8);
        }

        if ack_exp == Ack::Nack {
            cmd |= 1 << 9;
        } else {
            cmd &= !(1 << 9);
        }

        if ack_value == Ack::Nack {
            cmd |= 1 << 10;
        } else {
            cmd &= !(1 << 10);
        }

        cmd |= opcode << 11;

        cmd
    }
}
