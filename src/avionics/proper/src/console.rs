//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper's USB console (doc/specs/proper.md "Command line: GCL"): the Glider Command Language over the C6's
//! USB-Serial-JTAG, one command a line, each answered with one CC line (`ok ...`, `err <code> ...`), the flight
//! firmware's envelope: an unparsable line `err badargs`, an unknown command `err badcmd <name>`.
//!
//! **The driver is installed**, and stdio goes through it: the nose logger and the flight recorder ran without one,
//! which loses what nobody read and glues the FIFO's last 64 bytes onto the next reply. With it a read waits for its
//! line, and a write with no host attached is dropped after IDF's 50 ms, so a log line never holds the UI loop when
//! proper runs on its cell.

use std::io::BufRead as _;

use esp_idf_svc::sys;
use gcl::Origin;

/// The driver's receive buffer: a pasted script's lines.
const RECEIVE_BYTES: u32 = 1024;

/// The driver's transmit buffer: a `help` reply.
const TRANSMIT_BYTES: u32 = 4096;

/// The console thread's stack.
const STACK: usize = 16 << 10;

/// Installs the USB-Serial-JTAG driver and routes stdio through it; before anything logs.
///
/// Errors: the driver was refused.
pub fn install() -> anyhow::Result<()> {
    let mut config = sys::usb_serial_jtag_driver_config_t {
        tx_buffer_size: TRANSMIT_BYTES,
        rx_buffer_size: RECEIVE_BYTES,
    };
    // SAFETY: a filled config; the driver lives for the program, and stdio switches to it once installed.
    unsafe {
        sys::esp!(sys::usb_serial_jtag_driver_install(&mut config))?;
        sys::esp_vfs_usb_serial_jtag_use_driver();
    }
    Ok(())
}

/// The answer to one line: None for an empty one.
pub fn answer(line: &str) -> Option<String> {
    let message = match cc_protocol::parse(line) {
        Ok(message) => message,
        Err(error) => return Some(cc_protocol::build("err", &["badargs", &format!("{error:?}")], &[])),
    };
    let command = message.command?;
    Some(
        gcl::handle(line, Origin::Console, None, None)
            .unwrap_or_else(|| cc_protocol::build("err", &["badcmd", &command], &[])),
    )
}

/// Starts the console thread: it reads a line, answers it, and waits for the next, forever.
///
/// Errors: the thread could not start.
pub fn spawn() -> anyhow::Result<()> {
    std::thread::Builder::new()
        .name("console".into())
        .stack_size(STACK)
        .spawn(|| {
            let mut line = String::new();
            let mut input = std::io::stdin().lock();
            loop {
                line.clear();
                match input.read_line(&mut line) {
                    Ok(0) => std::thread::sleep(std::time::Duration::from_millis(100)),
                    Ok(_) => {
                        if let Some(reply) = answer(line.trim()) {
                            println!("{reply}");
                        }
                    }
                    Err(error) => {
                        log::warn!("console :: read failed: {error}");
                        std::thread::sleep(std::time::Duration::from_millis(100));
                    }
                }
            }
        })?;
    Ok(())
}
