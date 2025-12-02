//! # RTC I2C (ESP32-S3 ULP RISC-V Coprocessor)
//!
//! This module provides I2C master functionality for the ESP32-S3 ULP RISC-V
//! coprocessor using the RTC_I2C peripheral.
//!
//! ## Hardware
//!
//! The ESP32-S3 ULP RISC-V coprocessor uses the RTC_I2C peripheral combined
//! with the SENS peripheral for I2C operations. This is fundamentally different
//! from the LP_I2C peripheral used in ESP32-C6.
//!
//! ## Reference
//!
//! Based on ESP-IDF's ulp_riscv_i2c.c implementation.

use crate::pac::{RTC_I2C, SENS};

/// Read/Write timeout (number of iterations)
const RTC_I2C_RW_TIMEOUT: u32 = 500;

// Interrupt bit positions (all registers use the same bit positions)
// Based on ESP32-S3 TRM and ESP-IDF rtc_i2c_reg.h
const RTC_I2C_TX_DATA_INT_ST: u32 = 1 << 7;        // TX interrupt status
const RTC_I2C_RX_DATA_INT_ST: u32 = 1 << 6;        // RX interrupt status
const RTC_I2C_TIME_OUT_INT_ST: u32 = 1 << 4;       // Timeout interrupt status
const RTC_I2C_ACK_ERR_INT_ST: u32 = 1 << 5;        // ACK error interrupt status
const RTC_I2C_ARBITRATION_LOST_INT_ST: u32 = 1 << 1; // Arbitration lost interrupt status

// Interrupt enable bit positions (same as status)
const RTC_I2C_TX_DATA_INT_ENA: u32 = 1 << 7;       // TX interrupt enable
const RTC_I2C_RX_DATA_INT_ENA: u32 = 1 << 6;       // RX interrupt enable

// Interrupt clear bit positions (same as status)
const RTC_I2C_TX_DATA_INT_CLR: u32 = 1 << 7;       // TX interrupt clear
const RTC_I2C_RX_DATA_INT_CLR: u32 = 1 << 6;       // RX interrupt clear

// SENS_SAR_I2C_CTRL_REG bit positions and masks
const SENS_SAR_I2C_CTRL_SLAVE_ADDR_MASK: u32 = 0xFF << 0;
const SENS_SAR_I2C_CTRL_SLAVE_REG_ADDR_SHIFT: u32 = 11;
const SENS_SAR_I2C_CTRL_SLAVE_REG_ADDR_MASK: u32 = 0xFF << SENS_SAR_I2C_CTRL_SLAVE_REG_ADDR_SHIFT;
const SENS_SAR_I2C_CTRL_MASTER_TX_DATA_SHIFT: u32 = 19;
const SENS_SAR_I2C_CTRL_MASTER_TX_DATA_MASK: u32 = 0xFF << SENS_SAR_I2C_CTRL_MASTER_TX_DATA_SHIFT;

/// I2C-specific transmission errors
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// ACK check failed
    AckCheckFailed,
    /// Transaction timeout
    TimeOut,
    /// Arbitration lost
    ArbitrationLost,
    /// Invalid response from device
    InvalidResponse,
}

/// I2C command opcodes for ESP32-S3
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum Opcode {
    Restart = 0,
    Write   = 1,
    Read    = 2,
    Stop    = 3,
}

/// RTC I2C master driver
pub struct RtcI2c {
    rtc_i2c: RTC_I2C,
    sens: SENS,
}

impl RtcI2c {
    /// Sets the slave device address in SENS_SAR_I2C_CTRL_REG
    fn set_slave_addr(&self, addr: u8) {
        unsafe {
            self.sens.sar_i2c_ctrl().modify(|r, w| {
                let val = (r.bits() & !SENS_SAR_I2C_CTRL_SLAVE_ADDR_MASK) | (addr as u32);
                w.bits(val)
            });
        }
    }

    /// Sets the slave register address in SENS_SAR_I2C_CTRL_REG
    fn set_slave_reg_addr(&self, reg_addr: u8) {
        unsafe {
            self.sens.sar_i2c_ctrl().modify(|r, w| {
                let val = (r.bits() & !SENS_SAR_I2C_CTRL_SLAVE_REG_ADDR_MASK)
                    | ((reg_addr as u32) << SENS_SAR_I2C_CTRL_SLAVE_REG_ADDR_SHIFT);
                w.bits(val)
            });
        }
    }

    /// Formats an I2C command into a command register
    ///
    /// Command register format (32 bits):
    /// - Bit 31: CMD_DONE
    /// - Bits 30-14: Reserved
    /// - Bits 13-11: OPCODE
    /// - Bit 10: ACK Value (for READ commands)
    /// - Bit 9: ACK Expected (for WRITE commands)
    /// - Bit 8: ACK Check Enable
    /// - Bits 7-0: Byte Num
    fn format_cmd(
        &self,
        cmd_idx: u8,
        opcode: Opcode,
        ack_val: bool,
        ack_expected: bool,
        ack_check_en: bool,
        byte_num: u8,
    ) {
        let cmd_val: u32 =
            ((opcode as u32) << 11) |
            ((ack_val as u32) << 10) |
            ((ack_expected as u32) << 9) |
            ((ack_check_en as u32) << 8) |
            (byte_num as u32);

        if cmd_idx > 7 {
            panic!("Invalid command index");
        }
        unsafe {
            self.rtc_i2c.cmd(cmd_idx as usize).write(|w| w.bits(cmd_val));
        }
    }

    /// Waits for an I2C interrupt with optional timeout
    ///
    /// Returns Ok(()) if TX or RX interrupt is received
    /// Returns Err if timeout or error interrupt occurs
    fn wait_for_interrupt(&self, cycles_to_wait: i32) -> Result<(), Error> {
        const DEBUG_DATA_ADDR: u32 = 0x5000_0408;  // Counter for debugging
        const DEBUG_INT_STATE_ADDR: u32 = 0x5000_0410; // int_raw snapshot (changed to avoid conflict)
        const DEBUG_ENTRY_MARKER: u32 = 0x5000_0414; // Marker that we entered this function

        // Write entry marker FIRST - 0xDEADBEEF means we entered wait_for_interrupt
        unsafe { (DEBUG_ENTRY_MARKER as *mut u32).write_volatile(0xDEADBEEF); }

        let mut timeout = 0;

        // Debug: Read interrupt registers directly from memory
        // RTC_I2C base for ULP-RISC-V: 0xEC00
        const RTC_I2C_BASE: u32 = 0xEC00;
        // FIXED: Correct register offsets per ESP-IDF and TRM
        const RTC_I2C_INT_RAW_ADDR: u32 = RTC_I2C_BASE + 0x24;  // Was 0x28 (WRONG)
        const RTC_I2C_INT_ENA_ADDR: u32 = RTC_I2C_BASE + 0x2C;  // Was 0x30 (WRONG)
        const RTC_I2C_INT_ST_ADDR: u32 = RTC_I2C_BASE + 0x30;   // Was 0x2C, now correct

        let int_raw_direct = unsafe { (RTC_I2C_INT_RAW_ADDR as *const u32).read_volatile() };
        let int_st_direct = unsafe { (RTC_I2C_INT_ST_ADDR as *const u32).read_volatile() };
        let int_ena_direct = unsafe { (RTC_I2C_INT_ENA_ADDR as *const u32).read_volatile() };

        // Debug: write all three direct reads to memory
        const DEBUG_ALL_REGS: u32 = 0x5000_0420;
        let all_regs_packed = ((int_raw_direct & 0x3FF) << 20)
                            | ((int_st_direct & 0x3FF) << 10)
                            | (int_ena_direct & 0x3FF);
        unsafe { (DEBUG_ALL_REGS as *mut u32).write_volatile(all_regs_packed); }

        // Write initial state immediately - but check if register reads hang
        unsafe { (DEBUG_ENTRY_MARKER as *mut u32).write_volatile(0xDEADBE01); } // Before int_raw read
        let initial_int_raw = self.rtc_i2c.int_raw().read().bits();
        unsafe { (DEBUG_ENTRY_MARKER as *mut u32).write_volatile(0xDEADBE02); } // Before int_ena read
        let initial_int_ena = self.rtc_i2c.int_ena().read().bits();
        unsafe { (DEBUG_ENTRY_MARKER as *mut u32).write_volatile(0xDEADBE03); } // Before int_st read
        let initial_int_st = self.rtc_i2c.int_st().read().bits();
        unsafe { (DEBUG_ENTRY_MARKER as *mut u32).write_volatile(0xDEADBE04); } // After all reads

        // Debug: Compare PAC read vs direct read
        if int_raw_direct != initial_int_raw {
            const DEBUG_COMPARE_ADDR: u32 = 0x5000_0418;
            // Pack: direct_read (16 bits) | pac_read (16 bits)
            let compare_value = ((int_raw_direct & 0xFFFF) << 16) | (initial_int_raw & 0xFFFF);
            unsafe { (DEBUG_COMPARE_ADDR as *mut u32).write_volatile(compare_value); }
        }

        // Pack: int_raw (8 bits) | int_ena (10 bits) | int_st (10 bits)
        // Status flags will use bits 28-31, so int_raw can only use bits 20-27 (8 bits)
        let initial_state = ((initial_int_raw & 0xFF) << 20)
                          | ((initial_int_ena & 0x3FF) << 10)
                          | (initial_int_st & 0x3FF);
        unsafe { (DEBUG_INT_STATE_ADDR as *mut u32).write_volatile(initial_state); }

        // Counter to track loop iterations
        let mut loop_counter = 0u32;

        loop {
            loop_counter += 1;

            // Update counter every 50 iterations
            if loop_counter % 50 == 0 {
                unsafe { (DEBUG_DATA_ADDR as *mut u32).write_volatile(loop_counter); }
            }

            // BYPASS PAC ENTIRELY - read interrupt registers directly from hardware
            let int_raw_direct = unsafe { (RTC_I2C_INT_RAW_ADDR as *const u32).read_volatile() };
            let int_st_direct = unsafe { (RTC_I2C_INT_ST_ADDR as *const u32).read_volatile() };

            // FIXED: Check INT_ST (masked interrupts) instead of INT_RAW (raw interrupts)
            // INT_ST = INT_RAW & INT_ENA, so we only see enabled interrupts
            let tx_data_bit = (int_st_direct & RTC_I2C_TX_DATA_INT_ST) != 0;  // bit 7
            let rx_data_bit = (int_st_direct & RTC_I2C_RX_DATA_INT_ST) != 0;  // bit 6
            let timeout_bit = (int_st_direct & RTC_I2C_TIME_OUT_INT_ST) != 0; // bit 4
            let ack_err_bit = (int_st_direct & RTC_I2C_ACK_ERR_INT_ST) != 0;  // bit 5

            // Pack bit states for debugging (only on loop 100)
            if loop_counter == 100 {
                const DEBUG_BIT_CHECK: u32 = 0x5000_041C;
                let bit_states = ((tx_data_bit as u32) << 0)
                               | ((rx_data_bit as u32) << 1)
                               | ((timeout_bit as u32) << 2)
                               | ((ack_err_bit as u32) << 3)
                               | ((int_raw_direct & 0xFFF) << 4); // Full raw value from direct read
                unsafe { (DEBUG_BIT_CHECK as *mut u32).write_volatile(bit_states); }
            }

            // Check for successful TX or RX interrupt
            if tx_data_bit || rx_data_bit {
                // Success! Write final state (int_raw only 8 bits to avoid overlap with status flags)
                let final_state = ((int_raw_direct & 0xFF) << 20)
                                | ((int_ena_direct & 0x3FF) << 10)
                                | ((int_st_direct & 0x3FF) << 0)
                                | 0x40000000; // Set bit 30 to indicate success
                unsafe { (DEBUG_INT_STATE_ADDR as *mut u32).write_volatile(final_state); }
                return Ok(());
            }

            // Check for error conditions  (use direct reads)
            if timeout_bit {
                let final_state = ((int_raw_direct & 0xFF) << 20)
                                | ((int_ena_direct & 0x3FF) << 10)
                                | ((int_st_direct & 0x3FF) << 0)
                                | 0x20000000; // Set bit 29 to indicate timeout error
                unsafe { (DEBUG_INT_STATE_ADDR as *mut u32).write_volatile(final_state); }
                return Err(Error::TimeOut);
            }
            if ack_err_bit {
                let final_state = ((int_raw_direct & 0xFF) << 20)
                                | ((int_ena_direct & 0x3FF) << 10)
                                | ((int_st_direct & 0x3FF) << 0)
                                | 0x10000000; // Set bit 28 to indicate ACK error
                unsafe { (DEBUG_INT_STATE_ADDR as *mut u32).write_volatile(final_state); }
                return Err(Error::AckCheckFailed);
            }
            // FIXED: Check INT_ST instead of INT_RAW
            if (int_st_direct & RTC_I2C_ARBITRATION_LOST_INT_ST) != 0 {
                return Err(Error::ArbitrationLost);
            }

            // Handle timeout
            if cycles_to_wait > -1 {
                if timeout >= cycles_to_wait as u32 {
                    // Software timeout - read fresh values RIGHT NOW
                    let timeout_int_raw = unsafe { (RTC_I2C_INT_RAW_ADDR as *const u32).read_volatile() };
                    let timeout_int_ena = unsafe { (RTC_I2C_INT_ENA_ADDR as *const u32).read_volatile() };
                    let timeout_int_st = unsafe { (RTC_I2C_INT_ST_ADDR as *const u32).read_volatile() };

                    // Debug: Also write the raw register value separately
                    const DEBUG_TIMEOUT_RAW: u32 = 0x5000_0428;
                    unsafe { (DEBUG_TIMEOUT_RAW as *mut u32).write_volatile(timeout_int_raw); }

                    let final_state = ((timeout_int_raw & 0xFF) << 20)
                                    | ((timeout_int_ena & 0x3FF) << 10)
                                    | ((timeout_int_st & 0x3FF) << 0)
                                    | 0x80000000; // Set bit 31 to indicate software timeout
                    unsafe { (DEBUG_INT_STATE_ADDR as *mut u32).write_volatile(final_state); }
                    return Err(Error::TimeOut);
                }
                timeout += 1;
            }
        }
    }

    /// Writes bytes to slave with given address
    ///
    /// The first byte in `bytes` is the register address, followed by data bytes.
    /// The hardware automatically sends slave address and register address before data.
    pub fn write(&mut self, address: u8, bytes: &[u8]) -> Result<(), Error> {
        const STATUS_DEBUG_ADDR: u32 = 0x5000_0404;

        // Debug: Entered write()
        unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x17); }

        if bytes.is_empty() {
            return Ok(());
        }

        // Debug: bytes not empty, continuing
        unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x17A); }

        // TEMPORARILY DISABLED: Critical section causes ULP to hang
        // TODO: Investigate why riscv::interrupt::free() doesn't work on ULP
        // riscv::interrupt::free(|| {
        {
            // Debug: Past the block entry
            unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x18); }

            let mut cmd_idx = 0_u8;

            // Set slave address
            self.set_slave_addr(address);

            // First byte is the register address
            self.set_slave_reg_addr(bytes[0]);

            // Data bytes are bytes[1..]
            let data_bytes = &bytes[1..];

            // According to Figure 2.7-2 in TRM, the hardware does this sequence automatically:
            // START -> Slave Addr + W -> Reg Addr -> RSTART -> Slave Addr + W -> Data -> STOP
            // We just configure CMD0 and CMD1 (write operations use CMD0-CMD1 only)

            // CMD0: Write operation - byte_num includes slave addr + reg addr + data
            // The hardware automatically generates the RSTART in the middle
            self.format_cmd(cmd_idx, Opcode::Write, false, false, true, 2 + data_bytes.len() as u8);
            cmd_idx += 1;

            // CMD1: Stop
            self.format_cmd(cmd_idx, Opcode::Stop, false, false, false, 0);

            // Set write mode (bit 27 = 1 in SENS_SAR_I2C_CTRL_REG)
            unsafe {
                self.sens.sar_i2c_ctrl().modify(|r, w| {
                    w.bits(r.bits() | (1 << 27))
                });
            }

            // Enable TX interrupt (modify to preserve other interrupt enables)
            unsafe {
                self.rtc_i2c.int_ena().modify(|r, w| w.bits(r.bits() | RTC_I2C_TX_DATA_INT_ENA));
            }

            // Debug: About to check if data_bytes is empty
            unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x19); }

            // Transmit each data byte (if any)
            if !data_bytes.is_empty() {
                // Debug: data_bytes not empty, entering loop
                unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x1A); }

                // For the FIRST byte, write everything atomically
                if data_bytes.len() > 0 {
                    // Debug: About to start transaction with first byte
                    unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x1B); }

                    // Build control register with all bits atomically for first byte
                    let ctrl = {
                        let mut result = 0u32;
                        result |= address as u32;                          // Slave address (bits 0-7)
                        result |= (bytes[0] as u32) << 11;                 // Register address (bits 11-18)
                        result |= (data_bytes[0] as u32) << 19;            // First data byte (bits 19-26)
                        result |= 1u32 << 27;                              // Write mode (bit 27 = 1)
                        result |= 1u32 << 28;                              // START_FORCE
                        result |= 1u32 << 29;                              // START
                        result
                    };

                    // Write all control bits atomically
                    unsafe {
                        self.sens.sar_i2c_ctrl().write(|w| w.bits(ctrl));
                    }

                    // Debug: Transaction started
                    unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x1C); }

                    // Debug: Write the actual CTRL register value we just wrote
                    const CTRL_DEBUG_ADDR: u32 = 0x5000_040C;
                    unsafe { (CTRL_DEBUG_ADDR as *mut u32).write_volatile(ctrl); }
                }

                // Now loop through ALL data bytes to wait for TX interrupt and send subsequent bytes
                for (i, &byte) in data_bytes.iter().enumerate() {
                    // For bytes after the first, write them to SENS before waiting
                    if i > 0 {
                        // Write subsequent data bytes
                        unsafe {
                            self.sens.sar_i2c_ctrl().modify(|r, w| {
                                let val = (r.bits() & !SENS_SAR_I2C_CTRL_MASTER_TX_DATA_MASK)
                                    | ((byte as u32) << SENS_SAR_I2C_CTRL_MASTER_TX_DATA_SHIFT);
                                w.bits(val)
                            });
                        }
                    }
                    // Note: For i==0, we already wrote it atomically above, so just wait for interrupt

                    // Debug: About to wait for interrupt
                    unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x1D); }

                    // Wait for TX interrupt (for ALL bytes including the first)
                    self.wait_for_interrupt(RTC_I2C_RW_TIMEOUT as i32)?;

                    // Clear TX interrupt
                    unsafe {
                        self.rtc_i2c.int_clr().write(|w| w.bits(RTC_I2C_TX_DATA_INT_CLR));
                    }
                }

                // Clear START bits
                unsafe {
                    self.sens.sar_i2c_ctrl().modify(|r, w| {
                        w.bits(r.bits() & !(1 << 28) & !(1 << 29))
                    });
                }
            }

            Ok(())
        } // End block (was critical section)
    }

    /// Reads bytes from slave with given address and register address into buffer
    ///
    /// This performs a combined write-read I2C transaction:
    /// START + SLAVE_ADDR(W) + REG_ADDR + RESTART + SLAVE_ADDR(R) + DATA + STOP
    fn read_from_register(&mut self, address: u8, reg_addr: u8, buffer: &mut [u8]) -> Result<(), Error> {
        if buffer.is_empty() {
            return Ok(());
        }

        // Debug status address (optional - only used if STATUS_DEBUG_ADDR is set)
        const STATUS_DEBUG_ADDR: u32 = 0x5000_0404;

        // Debug: About to enter critical section
        unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x10); }

        // TEMPORARILY DISABLED: Critical section causes ULP to hang
        // TODO: Investigate why riscv::interrupt::free() doesn't work on ULP
        // riscv::interrupt::free(|| {
        {
            // Clear all command registers at START to ensure clean state
            for i in 0..8 {
                unsafe {
                    self.rtc_i2c.cmd(i).write(|w| w.bits(0));
                }
            }

            // Debug: Entered read_from_register
            unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x11); }
            let mut cmd_idx = 2_u8; // Read operations start at CMD2

            // Set slave address
            self.set_slave_addr(address);

            // Set slave register address
            self.set_slave_reg_addr(reg_addr);

            // CMD2: Write slave addr (2 bytes)
            self.format_cmd(cmd_idx, Opcode::Write, false, false, true, 2);
            cmd_idx += 1;

            // CMD3: Repeated START
            self.format_cmd(cmd_idx, Opcode::Restart, false, false, false, 0);
            cmd_idx += 1;

            // CMD4: Write slave register addr (1 byte)
            self.format_cmd(cmd_idx, Opcode::Write, false, false, true, 1);
            cmd_idx += 1;

            // Read commands
            if buffer.len() > 1 {
                // Read n-1 bytes with ACK
                self.format_cmd(cmd_idx, Opcode::Read, false, false, true, (buffer.len() - 1) as u8);
                cmd_idx += 1;
            }

            // Read last byte with NACK
            self.format_cmd(cmd_idx, Opcode::Read, true, true, true, 1);
            cmd_idx += 1;

            // STOP command
            self.format_cmd(cmd_idx, Opcode::Stop, false, false, false, 0);

            // Debug: Commands formatted
            unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x12); }

            // Clear all interrupts before starting
            unsafe {
                self.rtc_i2c.int_clr().write(|w| w.bits(0xFFFF));
            }

            // Debug: Interrupts cleared
            unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x13); }

            // Enable RX interrupt (modify to preserve other interrupt enables)
            unsafe {
                self.rtc_i2c.int_ena().modify(|r, w| w.bits(r.bits() | RTC_I2C_RX_DATA_INT_ENA));
            }

            // Debug: RX interrupt enabled
            unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x15); }

            // Build the control register value with all bits set atomically
            let ctrl = {
                let mut result = 0u32;
                result |= address as u32;           // Slave address (bits 0-7)
                result |= (reg_addr as u32) << 11;  // Register address (bits 11-18)
                result |= 0u32 << 27;                // Read mode (bit 27 = 0)
                result |= 1u32 << 28;                // START_FORCE
                result |= 1u32 << 29;                // START
                result
            };

            // Start transaction - write all control bits atomically
            unsafe {
                self.sens.sar_i2c_ctrl().write(|w| w.bits(ctrl));
            }

            // Debug: Transaction started, about to wait for interrupt
            unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x16); }

            // Read each byte - use direct indexing instead of iterator
            const DEBUG_BYTE0_ADDR: u32 = 0x5000_0410;
            const DEBUG_BYTE1_ADDR: u32 = 0x5000_0414;
            const DEBUG_BUF_PTR_ADDR: u32 = 0x5000_0420;

            // Debug: write buffer address and both element addresses
            const DEBUG_BUF0_PTR_ADDR: u32 = 0x5000_0424;
            const DEBUG_BUF1_PTR_ADDR: u32 = 0x5000_0428;
            const DEBUG_TEST_ADDR: u32 = 0x5000_042C;
            let buf_ptr = buffer.as_mut_ptr();
            unsafe {
                let buf_base = buf_ptr as u32;
                let buf0_addr = buf_base;
                let buf1_addr = buf_base + 1;
                (DEBUG_BUF_PTR_ADDR as *mut u32).write_volatile(buf_base);
                (DEBUG_BUF0_PTR_ADDR as *mut u32).write_volatile(buf0_addr);
                (DEBUG_BUF1_PTR_ADDR as *mut u32).write_volatile(buf1_addr);

                // Test write: write test pattern using buf_ptr directly
                buf_ptr.write_volatile(0xAA);
                let test0 = buf_ptr.read_volatile();
                buf_ptr.add(1).write_volatile(0xBB);
                let test1 = buf_ptr.add(1).read_volatile();
                let test_result = ((test0 as u32) << 8) | (test1 as u32);
                (DEBUG_TEST_ADDR as *mut u32).write_volatile(test_result);
            }

            let buf_len = buffer.len();
            for idx in 0..buf_len {
                // Wait for RX interrupt
                self.wait_for_interrupt(RTC_I2C_RW_TIMEOUT as i32)?;

                // Read data from RTC_I2C_DATA_REG
                let data_val = self.rtc_i2c.data().read().i2c_rdata().bits();

                // Debug: Write the data value BEFORE writing to buffer
                const DEBUG_WRITE_ADDR: u32 = 0x5000_0434;
                const DEBUG_PTR_ADDR: u32 = 0x5000_0438;
                unsafe {
                    if idx == 0 {
                        let write_ptr_addr = buf_ptr.add(idx) as u32;
                        (DEBUG_WRITE_ADDR as *mut u32).write_volatile(data_val as u32);
                        (DEBUG_PTR_ADDR as *mut u32).write_volatile(write_ptr_addr);
                    }
                }

                // Write using raw pointer arithmetic instead of indexing
                unsafe {
                    buf_ptr.add(idx).write_volatile(data_val);
                }

                // Immediately read back to verify (with volatile)
                let readback = unsafe { buf_ptr.add(idx).read_volatile() };

                // Debug: write BOTH the written value and readback value
                unsafe {
                    if idx == 0 {
                        // Pack: written value (low byte) | readback (high byte)
                        let debug_val = (data_val as u32) | ((readback as u32) << 8);
                        (DEBUG_BYTE0_ADDR as *mut u32).write_volatile(debug_val);
                    } else if idx == 1 {
                        let debug_val = (data_val as u32) | ((readback as u32) << 8);
                        (DEBUG_BYTE1_ADDR as *mut u32).write_volatile(debug_val);
                    }
                }

                // Clear RX interrupt
                unsafe {
                    self.rtc_i2c.int_clr().write(|w| w.bits(RTC_I2C_RX_DATA_INT_CLR));
                }
            }

            // Clear START bits
            unsafe {
                self.sens.sar_i2c_ctrl().modify(|r, w| {
                    w.bits(r.bits() & !(1 << 28) & !(1 << 29))
                });
            }

            Ok(())
        } // End block (was critical section)
    }

    /// Writes bytes to slave then reads bytes
    ///
    /// The first byte in `bytes` is interpreted as the register address.
    /// This performs a combined I2C transaction for reading from a register.
    pub fn write_read(
        &mut self,
        address: u8,
        bytes: &[u8],
        buffer: &mut [u8],
    ) -> Result<(), Error> {
        const STATUS_DEBUG_ADDR: u32 = 0x5000_0404;

        // Debug: Entered write_read
        unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x0F); }

        if bytes.is_empty() {
            return Err(Error::InvalidResponse);
        }

        // First byte is the register address
        let reg_addr = bytes[0];

        // Debug: About to call read_from_register
        unsafe { (STATUS_DEBUG_ADDR as *mut u32).write_volatile(0x0F1); }

        // Perform combined write-read transaction
        self.read_from_register(address, reg_addr, buffer)
    }
}

/// Conjures an RtcI2c instance from thin air
///
/// # Safety
///
/// This steals the RTC_I2C and SENS peripherals. The caller must ensure
/// these peripherals are not used elsewhere and that the HP core has already
/// initialized the pins and peripheral configuration (including clock gates
/// and master mode).
#[doc(hidden)]
pub unsafe fn conjure() -> RtcI2c {
    unsafe {
        RtcI2c {
            rtc_i2c: RTC_I2C::steal(),
            sens: SENS::steal(),
        }
    }
}
