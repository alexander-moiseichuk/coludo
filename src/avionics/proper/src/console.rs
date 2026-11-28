//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! proper's USB console (doc/specs/proper.md "Command line: GCL"): the Glider Command Language over the C6's
//! USB-Serial-JTAG, one command a line, each answered with one CC line (`ok ...`, `err <code> ...`), the flight
//! firmware's envelope: an unparsable line `err badargs`, an unknown command `err badcmd <name>`.
//!
//! **The driver is installed**: the nose logger and the flight recorder ran without one, which loses what nobody read
//! and glues the FIFO's last 64 bytes onto the next reply. The logs go through IDF's stdio over it (a write with no
//! host attached is dropped after 50 ms, so a log line never holds the UI loop when proper runs on its cell).
//!
//! **The console reads and writes the driver itself**, not stdio: IDF's VFS refuses both directions while its tick
//! hook judges no host present (IDF-14303), and after a power-on boot, the host enumerating after the firmware
//! started, the console stayed deaf and mute (twice on the first board) while a USB reset of the running board
//! never showed it. The driver's own calls need no such judgement. Every reply and printed line goes through
//! [`say`].
//!
//! **And the transmit stall** (the screen's counters proved it on the first board: after a power-on boot every byte
//! sent reached the console, none of its replies reached the host): the ROM's and the bootloader's prints, made while
//! no host read, leave a partial packet in the TX FIFO that nobody marked done, so the host is never offered it, the
//! FIFO never empties, and the driver, which refills it only on that empty interrupt, waits forever. [`commit`] marks
//! the FIFO's data done (USB_SERIAL_JTAG_WR_DONE): once after the install, and again whenever the driver has held
//! bytes for two seconds running.

use std::sync::atomic::{AtomicU32, Ordering};

use esp_idf_svc::sys;
use gcl::Origin;

/// The driver's receive buffer: a pasted script's lines.
const RECEIVE_BYTES: u32 = 1024;

/// The USB-Serial-JTAG's EP1_CONF register (the C6's DR_REG_USB_SERIAL_JTAG_BASE + 4): bit 0 WR_DONE.
const EP1_CONF: usize = sys::DR_REG_USB_SERIAL_JTAG_BASE as usize + 0x4;

/// EP1_CONF's write-done bit: the TX FIFO's data is a packet the host may take.
const WR_DONE: u32 = 1 << 0;

/// How long the console thread waits for bytes before it looks at the transmit side, ticks (1 ms each).
const LOOK_TICKS: u32 = 1000;

/// Marks the TX FIFO's data done, so the host is offered it (a stalled partial packet; with an empty FIFO, a
/// zero-length packet, which the host ignores).
fn commit() {
    // SAFETY: a write-to-trigger bit of the USB-Serial-JTAG's own register; the register's other bits are read-only.
    unsafe { core::ptr::write_volatile(EP1_CONF as *mut u32, WR_DONE) };
}

/// Whether the driver holds bytes it has not handed the host yet.
fn transmit_waiting() -> bool {
    // SAFETY: the installed driver; a zero wait only asks.
    unsafe { sys::usb_serial_jtag_wait_tx_done(0) != sys::ESP_OK }
}

/// The longest line kept; the rest of a longer one is dropped (its command then fails to parse, out loud).
const MOST_LINE: usize = 1024;

/// The driver's transmit buffer: a `help` reply.
const TRANSMIT_BYTES: u32 = 4096;

/// The console thread's stack.
const STACK: usize = 16 << 10;

/// Installs the USB-Serial-JTAG driver and routes stdio (the logs) through it; before anything logs.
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
    // the ROM's and the bootloader's partial packet, if no host read them, offered to the host
    commit();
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

/// The bytes the console thread has read since boot (`status`'s usb_rx: they found the stall above).
pub static RECEIVED: AtomicU32 = AtomicU32::new(0);

/// The bytes the console has handed the driver since boot (`status`'s usb_tx).
pub static SENT: AtomicU32 = AtomicU32::new(0);

/// Whether `line` is one of proper's own log lines (`I (199) tag: ...`) come back: when a host opens the port, the tty
/// echoes what arrives until it is set raw, and a burst of held log lines then reads as commands.
fn echoed_log(line: &str) -> bool {
    let mut characters = line.chars();
    matches!(characters.next(), Some('I' | 'W' | 'E' | 'D' | 'V'))
        && characters.next() == Some(' ')
        && characters.next() == Some('(')
}

/// How long a reply's write may wait for the host to take earlier bytes, ticks (1 ms each).
const WRITE_TICKS: u32 = 200;

/// Writes `line` and a line end to the host through the driver; dropped when no host takes it in time.
pub fn say(line: &str) {
    let mut text = Vec::with_capacity(line.len() + 2);
    text.extend_from_slice(line.as_bytes());
    text.extend_from_slice(b"\r\n");
    let mut sent = 0;
    while sent < text.len() {
        // SAFETY: the installed driver; `text` is valid for the call.
        let written =
            unsafe { sys::usb_serial_jtag_write_bytes(text[sent..].as_ptr().cast(), text.len() - sent, WRITE_TICKS) };
        if written <= 0 {
            return;
        }
        SENT.fetch_add(written as u32, Ordering::Relaxed);
        sent += written as usize;
    }
}

/// Starts the console thread: it reads bytes from the driver, answers each line, and waits for the next, forever.
///
/// Errors: the thread could not start.
pub fn spawn() -> anyhow::Result<()> {
    std::thread::Builder::new()
        .name("console".into())
        .stack_size(STACK)
        .spawn(|| {
            let mut line: Vec<u8> = Vec::new();
            let mut chunk = [0u8; 64];
            let mut waiting = 0;
            loop {
                // SAFETY: the installed driver; `chunk` is valid for the call.
                let count = unsafe {
                    sys::usb_serial_jtag_read_bytes(chunk.as_mut_ptr().cast(), chunk.len() as u32, LOOK_TICKS)
                };
                // the transmit side: bytes held two looks running are a stall, and a commit frees it
                waiting = if transmit_waiting() { waiting + 1 } else { 0 };
                if waiting >= 2 {
                    commit();
                    waiting = 0;
                }
                if count <= 0 {
                    continue;
                }
                RECEIVED.fetch_add(count as u32, Ordering::Relaxed);
                for byte in &chunk[..count as usize] {
                    match byte {
                        b'\n' | b'\r' => {
                            let text = String::from_utf8_lossy(&line).into_owned();
                            line.clear();
                            if echoed_log(&text) {
                                continue;
                            }
                            if let Some(reply) = answer(text.trim()) {
                                say(&reply);
                            }
                        }
                        _ if line.len() < MOST_LINE => line.push(*byte),
                        _ => {}
                    }
                }
            }
        })?;
    Ok(())
}
