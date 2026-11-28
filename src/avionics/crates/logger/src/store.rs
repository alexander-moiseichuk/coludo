//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The `log` partition as a log of 4 KiB sectors (doc/specs/logger.md "The store"), over flash_ring's NOR
//! [`Flash`]: the firmware plugs in `esp_partition_*`, the tests a [`flash_ring::MemoryFlash`] that cuts power.
//!
//! - **The scan** at boot reads every sector's header: a good one is a written sector, an all-0xFF one an erased
//!   slot (proved all 0xFF by a read-back before it is opened), anything else foreign (a torn header, a torn erase,
//!   another build's bytes): erased first.
//! - **The writer** opens the next erased slot after the last one opened, in ring order (the wear spreads), programs
//!   the header, then appends chunks (crate::sector), one program each.
//! - **The eraser** erases one sector a step, while fewer than the reserve the caller asks for are erased: a foreign
//!   slot first, then the oldest written sector that is not protected. It never takes the open sector.
//! - **Flights are never erased.** A launch protects its boot from a sequence number on ([`Flight`], kept by the
//!   firmware in NVS as the old logger kept `flights.txt`): those sectors get their protected byte programmed, and so
//!   does every sector opened protected. When no sector can be erased and none is erased, the store is full of
//!   flights and the writer has nowhere to go.
//!
//! One handle does both jobs: on the C6 one thread writes and erases, so nothing here takes a lock.

use flash_ring::Flash;

use crate::sector::{ERASED, HEADER_BYTES, Header, PROTECTED_AT, SECTOR_BYTES, chunks};

/// A protected flight: its boot's sectors from `first_sequence` on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Flight {
    /// The boot that flew.
    pub boot: u32,
    /// The first sequence number it protects: 30 s before the launch's 3 g began.
    pub first_sequence: u32,
}

impl Flight {
    /// Whether this flight protects a sector of `boot` numbered `sequence`.
    pub fn covers(&self, boot: u32, sequence: u32) -> bool {
        boot == self.boot && sequence >= self.first_sequence
    }
}

/// A written sector, as its header told.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Written {
    /// Its sequence number.
    pub sequence: u32,
    /// The boot that wrote it.
    pub boot: u32,
    /// Whether it is part of a flight.
    pub protected: bool,
}

/// What a slot holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Slot {
    /// Erased: `verified` once a read-back or this boot's erase proved it all 0xFF.
    Erased {
        /// Proved all 0xFF.
        verified: bool,
    },
    /// A written sector.
    Written(Written),
    /// Bytes that are no sector of this layout: erased before anything else.
    Foreign,
}

/// What one [`Store::erase_step`] did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Erasure {
    /// The reserve is held: nothing erased.
    Idle,
    /// Erased the slot.
    Erased(u32),
    /// Below the reserve, but every sector left is protected or open: nothing can be erased.
    Nothing,
}

/// Why a store call failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StoreError<E> {
    /// A flash call failed.
    Flash(E),
    /// No erased slot is left to open.
    Full,
    /// No sector is open.
    NotOpen,
    /// The chunk does not fit the open sector.
    NoRoom,
}

/// The sector being written.
#[derive(Clone, Copy, Debug)]
struct Open {
    /// Its slot.
    slot: u32,
    /// The next byte to program.
    offset: usize,
    /// Its sequence number.
    sequence: u32,
}

/// The partition as a log of sectors.
pub struct Store<F: Flash> {
    /// The partition.
    flash: F,
    /// Every slot.
    slots: Vec<Slot>,
    /// The protected flights.
    flights: Vec<Flight>,
    /// The sector being written.
    open: Option<Open>,
    /// The sequence number the next sector gets.
    next_sequence: u32,
    /// The slot opened last: the next opens after it, in ring order.
    cursor: u32,
}

impl<F: Flash> Store<F> {
    /// The store on `flash`, its slots read from their headers; `flights` are the protected ones (from NVS).
    ///
    /// Errors: a header read failed.
    pub fn scan(flash: F, flights: Vec<Flight>) -> Result<Store<F>, F::Error> {
        let count = (flash.size() as usize / SECTOR_BYTES) as u32;
        let mut slots = Vec::with_capacity(count as usize);
        let (mut newest, mut cursor) = (None, count.saturating_sub(1));
        let mut header = [0u8; HEADER_BYTES];
        for slot in 0..count {
            flash.read(slot * SECTOR_BYTES as u32, &mut header)?;
            let state = match Header::from_bytes(&header) {
                Some((read, protected)) => {
                    if newest.is_none_or(|sequence| read.sequence > sequence) {
                        newest = Some(read.sequence);
                        cursor = slot;
                    }
                    let protected = protected || flights.iter().any(|flight| flight.covers(read.boot, read.sequence));
                    Slot::Written(Written {
                        sequence: read.sequence,
                        boot: read.boot,
                        protected,
                    })
                }
                None if header.iter().all(|&byte| byte == ERASED) => Slot::Erased { verified: false },
                None => Slot::Foreign,
            };
            slots.push(state);
        }
        Ok(Store {
            flash,
            slots,
            flights,
            open: None,
            next_sequence: newest.map_or(1, |sequence| sequence.wrapping_add(1)),
            cursor,
        })
    }

    /// Every slot.
    pub fn slots(&self) -> &[Slot] {
        &self.slots
    }

    /// The protected flights.
    pub fn flights(&self) -> &[Flight] {
        &self.flights
    }

    /// The partition's handle.
    pub fn flash(&self) -> &F {
        &self.flash
    }

    /// Erased slots.
    pub fn erased(&self) -> usize {
        self.slots
            .iter()
            .filter(|slot| matches!(slot, Slot::Erased { .. }))
            .count()
    }

    /// Protected sectors.
    pub fn protected(&self) -> usize {
        self.slots
            .iter()
            .filter(|slot| matches!(slot, Slot::Written(Written { protected: true, .. })))
            .count()
    }

    /// The open sector's sequence number.
    pub fn open_sequence(&self) -> Option<u32> {
        self.open.map(|open| open.sequence)
    }

    /// A sector opened for `header` (its sequence number filled in here, and returned), its protected byte set when
    /// `protected`: the next erased slot after the last one opened, proved all 0xFF first. The sector open before is
    /// closed.
    ///
    /// Errors: no erased slot is left ([`StoreError::Full`]), or a flash call failed (the slot is then foreign).
    pub fn open(&mut self, header: &mut Header, protected: bool) -> Result<u32, StoreError<F::Error>> {
        self.open = None;
        let count = self.slots.len() as u32;
        for step in 1..=count {
            let slot = (self.cursor + step) % count;
            let Slot::Erased { verified } = self.slots[slot as usize] else {
                continue;
            };
            let offset = slot * SECTOR_BYTES as u32;
            if !verified {
                let mut bytes = vec![0u8; SECTOR_BYTES];
                self.flash.read(offset, &mut bytes).map_err(StoreError::Flash)?;
                if bytes.iter().any(|&byte| byte != ERASED) {
                    self.slots[slot as usize] = Slot::Foreign;
                    continue;
                }
            }
            header.sequence = self.next_sequence;
            self.cursor = slot;
            if let Err(error) = self.flash.program(offset, &header.to_bytes(protected)) {
                self.slots[slot as usize] = Slot::Foreign;
                return Err(StoreError::Flash(error));
            }
            self.next_sequence = self.next_sequence.wrapping_add(1);
            self.slots[slot as usize] = Slot::Written(Written {
                sequence: header.sequence,
                boot: header.boot,
                protected,
            });
            self.open = Some(Open {
                slot,
                offset: HEADER_BYTES,
                sequence: header.sequence,
            });
            return Ok(header.sequence);
        }
        Err(StoreError::Full)
    }

    /// The bytes one more chunk may still take in the open sector, its length byte and CRC included; 0 with none open.
    pub fn room(&self) -> usize {
        self.open.map_or(0, |open| SECTOR_BYTES - open.offset)
    }

    /// `chunk` (crate::sector `encode_chunk`'s bytes) programmed at the open sector's end.
    ///
    /// Errors: no sector open, the chunk does not fit (nothing programmed), or the program failed (the sector is then
    /// closed: how much of it landed is unknown, so nothing more goes behind it).
    pub fn append(&mut self, chunk: &[u8]) -> Result<(), StoreError<F::Error>> {
        let open = self.open.as_mut().ok_or(StoreError::NotOpen)?;
        if open.offset + chunk.len() > SECTOR_BYTES {
            return Err(StoreError::NoRoom);
        }
        let offset = open.slot * SECTOR_BYTES as u32 + open.offset as u32;
        if let Err(error) = self.flash.program(offset, chunk) {
            self.open = None;
            return Err(StoreError::Flash(error));
        }
        open.offset += chunk.len();
        Ok(())
    }

    /// The open sector closed: the next chunk needs [`Store::open`].
    pub fn close(&mut self) {
        self.open = None;
    }

    /// `boot`'s sectors from `first_sequence` on protected, now and from here on: the open one and those already
    /// written get their protected byte programmed. Recorded in [`Store::flights`] (the firmware saves them).
    ///
    /// Errors: a program failed (the flight is recorded all the same, and the scan applies it at the next boot).
    pub fn protect(&mut self, boot: u32, first_sequence: u32) -> Result<(), StoreError<F::Error>> {
        let flight = Flight { boot, first_sequence };
        if !self.flights.contains(&flight) {
            self.flights.push(flight);
        }
        let mut failed = None;
        for (slot, state) in self.slots.iter_mut().enumerate() {
            if let Slot::Written(written) = state
                && !written.protected
                && flight.covers(written.boot, written.sequence)
            {
                let offset = slot as u32 * SECTOR_BYTES as u32 + PROTECTED_AT as u32;
                match self.flash.program(offset, &[0x00]) {
                    Ok(()) => written.protected = true,
                    Err(error) => {
                        written.protected = true; // covered by the flight all the same
                        failed = Some(error);
                    }
                }
            }
        }
        failed.map_or(Ok(()), |error| Err(StoreError::Flash(error)))
    }

    /// Whether the eraser could free a sector: a foreign slot, or a written sector neither protected nor open.
    pub fn erasable(&self) -> bool {
        self.candidate().is_some()
    }

    /// The slot the next erase takes: a foreign one first, else the oldest written sector neither protected nor open.
    fn candidate(&self) -> Option<u32> {
        let open = self.open.map(|open| open.slot);
        if let Some(slot) = self.slots.iter().position(|slot| *slot == Slot::Foreign) {
            return Some(slot as u32);
        }
        self.slots
            .iter()
            .enumerate()
            .filter_map(|(slot, state)| match state {
                Slot::Written(written) if !written.protected && open != Some(slot as u32) => {
                    Some((written.sequence, slot as u32))
                }
                _ => None,
            })
            .min()
            .map(|(_, slot)| slot)
    }

    /// One erase, when fewer than `reserve` slots are erased: see [`Store::candidate`].
    ///
    /// Errors: the erase failed (the slot is foreign then, tried again first by the next step).
    pub fn erase_step(&mut self, reserve: usize) -> Result<Erasure, StoreError<F::Error>> {
        if self.erased() >= reserve {
            return Ok(Erasure::Idle);
        }
        let Some(slot) = self.candidate() else {
            return Ok(Erasure::Nothing);
        };
        self.erase(slot)?;
        Ok(Erasure::Erased(slot))
    }

    /// `slot` erased.
    fn erase(&mut self, slot: u32) -> Result<(), StoreError<F::Error>> {
        match self.flash.erase_sector(slot * SECTOR_BYTES as u32) {
            Ok(()) => {
                self.slots[slot as usize] = Slot::Erased { verified: true };
                Ok(())
            }
            Err(error) => {
                self.slots[slot as usize] = Slot::Foreign;
                Err(StoreError::Flash(error))
            }
        }
    }

    /// Every slot erased, the flights forgotten: after a read-out ([`Store::forget_flights`], then
    /// [`Store::clean_slot`] for each slot; the console takes them one at a time).
    ///
    /// Errors: an erase failed (the rest are still tried; the failed slots are foreign).
    pub fn clean(&mut self) -> Result<(), StoreError<F::Error>> {
        self.forget_flights();
        let mut failed = None;
        for slot in 0..self.slots.len() as u32 {
            if let Err(error) = self.clean_slot(slot) {
                failed = Some(error);
            }
        }
        failed.map_or(Ok(()), Err)
    }

    /// The flights forgotten, and the open sector closed: a clean's first step.
    pub fn forget_flights(&mut self) {
        self.open = None;
        self.flights.clear();
    }

    /// One slot of a clean: erased, flight or not, unless already proved erased; true when it was erased now. The
    /// console cleans slot by slot so the sampling loop, and the task watchdog it feeds, never wait on the whole
    /// flash (~28 s for 624 sectors).
    ///
    /// Errors: the erase failed (the slot is foreign then).
    pub fn clean_slot(&mut self, slot: u32) -> Result<bool, StoreError<F::Error>> {
        if self.open.is_some_and(|open| open.slot == slot) {
            self.open = None;
        }
        if self.slots[slot as usize] == (Slot::Erased { verified: true }) {
            return Ok(false);
        }
        self.erase(slot)?;
        Ok(true)
    }

    /// The boots that left sectors, oldest first.
    pub fn boots(&self) -> Vec<u32> {
        let mut boots: Vec<u32> = self
            .slots
            .iter()
            .filter_map(|slot| match slot {
                Slot::Written(written) => Some(written.boot),
                _ => None,
            })
            .collect();
        boots.sort_unstable();
        boots.dedup();
        boots
    }

    /// `boot`'s sectors as (slot, written), in sequence order.
    pub fn sectors_of(&self, boot: u32) -> Vec<(u32, Written)> {
        let mut found: Vec<(u32, Written)> = self
            .slots
            .iter()
            .enumerate()
            .filter_map(|(slot, state)| match state {
                Slot::Written(written) if written.boot == boot => Some((slot as u32, *written)),
                _ => None,
            })
            .collect();
        found.sort_by_key(|(_, written)| written.sequence);
        found
    }

    /// The whole sector in `slot`.
    ///
    /// Errors: the read failed.
    pub fn read(&self, slot: u32) -> Result<Vec<u8>, StoreError<F::Error>> {
        let mut bytes = vec![0u8; SECTOR_BYTES];
        self.flash
            .read(slot * SECTOR_BYTES as u32, &mut bytes)
            .map_err(StoreError::Flash)?;
        Ok(bytes)
    }

    /// The bytes `slot`'s chunks fill (its header included): how much of the sector was written.
    ///
    /// Errors: the read failed.
    pub fn used(&self, slot: u32) -> Result<usize, StoreError<F::Error>> {
        Ok(chunks(&self.read(slot)?).1)
    }
}

#[cfg(test)]
mod tests {
    use flash_ring::MemoryFlash;

    use super::*;
    use crate::sector::{chunks, encode_chunk};

    /// A store of `sectors` sectors over a fresh flash.
    fn store(sectors: usize, flights: Vec<Flight>) -> Store<MemoryFlash> {
        Store::scan(MemoryFlash::new((sectors * SECTOR_BYTES) as u32), flights).unwrap()
    }

    /// A header of `boot`.
    fn header(boot: u32) -> Header {
        Header {
            boot,
            period_us: 1250,
            ..Header::default()
        }
    }

    /// One chunk holding `byte`.
    fn chunk(byte: u8) -> Vec<u8> {
        let mut out = Vec::new();
        encode_chunk(&[byte; 40], &mut out);
        out
    }

    #[test]
    fn sectors_open_in_ring_order_and_read_back_after_a_reboot() {
        let mut store = store(4, Vec::new());
        assert_eq!(store.erased(), 4);
        for (index, byte) in [1u8, 2, 3].iter().enumerate() {
            let sequence = store.open(&mut header(7), false).unwrap();
            assert_eq!(sequence, index as u32 + 1);
            store.append(&chunk(*byte)).unwrap();
        }
        let image = store.flash().image();
        let again = Store::scan(MemoryFlash::from_image(image), Vec::new()).unwrap();
        assert_eq!(again.boots(), [7]);
        let sectors = again.sectors_of(7);
        assert_eq!(
            sectors.iter().map(|(_, written)| written.sequence).collect::<Vec<_>>(),
            [1, 2, 3]
        );
        let first = again.read(sectors[0].0).unwrap();
        assert_eq!(chunks(&first).0, [&[1u8; 40][..]]);
        assert_eq!(again.used(sectors[0].0).unwrap(), HEADER_BYTES + 45);
        // the next sector after a reboot goes on numbering, into the slot after the newest
        let mut again = again;
        assert_eq!(again.open(&mut header(8), false), Ok(4));
        assert_eq!(again.erased(), 0);
        // negative: no erased slot left
        assert_eq!(again.open(&mut header(8), false), Err(StoreError::Full));
        assert_eq!(again.append(&chunk(9)), Err(StoreError::NotOpen));
    }

    #[test]
    fn a_chunk_that_does_not_fit_is_refused_whole() {
        let mut store = store(2, Vec::new());
        store.open(&mut header(1), false).unwrap();
        let mut appended = 0;
        while store.append(&chunk(5)).is_ok() {
            appended += 1;
        }
        assert_eq!(appended, (SECTOR_BYTES - HEADER_BYTES) / 45);
        assert!(store.room() < 45);
        assert_eq!(store.append(&chunk(5)), Err(StoreError::NoRoom));
    }

    #[test]
    fn the_eraser_takes_foreign_slots_then_the_oldest_unprotected() {
        let mut store = store(5, Vec::new());
        for boot in [1, 1, 2, 2] {
            store.open(&mut header(boot), false).unwrap();
            store.append(&chunk(1)).unwrap();
        }
        store.close();
        // boot 1's second sector on is a flight: only boot 1's first and boot 2's may go
        store.protect(1, 2).unwrap();
        assert_eq!(store.protected(), 1);
        assert_eq!(
            store.erase_step(1),
            Ok(Erasure::Idle),
            "one slot is erased: the reserve holds"
        );
        let order: Vec<u32> = (0..3)
            .map(|_| match store.erase_step(5).unwrap() {
                Erasure::Erased(slot) => match store.slots()[slot as usize] {
                    Slot::Erased { verified: true } => slot,
                    other => panic!("{other:?}"),
                },
                other => panic!("{other:?}"),
            })
            .collect();
        assert_eq!(order, [0, 2, 3], "oldest first, the flight's sector passed over");
        // negative: only the flight is left, and it never goes
        assert_eq!(store.erase_step(5), Ok(Erasure::Nothing));
        assert!(!store.erasable());
        assert!(matches!(
            store.slots()[1],
            Slot::Written(Written { protected: true, .. })
        ));
    }

    #[test]
    fn protection_survives_a_reboot_with_or_without_the_flight_list() {
        let mut store = store(4, Vec::new());
        store.open(&mut header(3), false).unwrap();
        store.append(&chunk(1)).unwrap();
        store.open(&mut header(3), false).unwrap();
        store.protect(3, 1).unwrap();
        store.open(&mut header(3), true).unwrap();
        let image = store.flash().image();
        // the protected bytes alone carry it
        let again = Store::scan(MemoryFlash::from_image(image.clone()), Vec::new()).unwrap();
        assert_eq!(again.protected(), 3);
        // and the flight list alone (a program that failed): a fresh flash's headers say unprotected
        let mut plain = super::tests::store(2, Vec::new());
        plain.open(&mut header(9), false).unwrap();
        let listed = Store::scan(
            MemoryFlash::from_image(plain.flash().image()),
            vec![Flight {
                boot: 9,
                first_sequence: 1,
            }],
        )
        .unwrap();
        assert_eq!(listed.protected(), 1);
        // negative: another boot's flight protects nothing here
        let other = Store::scan(
            MemoryFlash::from_image(plain.flash().image()),
            vec![Flight {
                boot: 8,
                first_sequence: 1,
            }],
        )
        .unwrap();
        assert_eq!(other.protected(), 0);
    }

    #[test]
    fn a_power_cut_anywhere_keeps_every_whole_chunk() {
        // the workload: three sectors of chunks, the first two each followed by an erase (of an older boot's
        // sectors); a cut at every flash operation in turn, each tearing the call after its first 7 bytes
        let workload = |store: &mut Store<MemoryFlash>| -> Result<(), StoreError<flash_ring::MemoryError>> {
            for round in 0..3u8 {
                store.open(&mut header(1), round == 2)?;
                for index in 0..20u8 {
                    store.append(&chunk(round * 20 + index))?;
                }
                if round < 2 {
                    store.erase_step(8)?;
                }
            }
            Ok(())
        };
        let mut operations = 0;
        loop {
            let mut store = store(8, Vec::new());
            for _ in 0..2 {
                store.open(&mut header(9), false).unwrap();
                store.append(&chunk(0xEE)).unwrap();
            }
            store.flash.cut_power(operations, 7);
            let finished = workload(&mut store).is_ok();
            let image = store.flash().image();
            let again = Store::scan(MemoryFlash::from_image(image), Vec::new()).unwrap();
            let mut seen = Vec::new();
            for (slot, _) in again.sectors_of(1) {
                for payload in chunks(&again.read(slot).unwrap()).0 {
                    assert_eq!(payload, &[payload[0]; 40][..], "a chunk reads whole or not at all");
                    seen.push(payload[0]);
                }
            }
            // the chunks that read back are the workload's, in order, with no gap
            assert_eq!(
                seen,
                (0..seen.len() as u8).collect::<Vec<_>>(),
                "cut after {operations}"
            );
            if finished {
                assert_eq!(seen.len(), 60);
                break;
            }
            operations += 1;
        }
        assert!(operations > 60);
    }

    #[test]
    fn a_dirty_erased_looking_slot_is_proved_before_it_opens() {
        let flash = MemoryFlash::new(2 * SECTOR_BYTES as u32);
        let mut handle = &flash;
        // the header area erased, a byte further in programmed: a torn erase
        handle.program(1000, &[0x00]).unwrap();
        let mut store = Store::scan(&flash, Vec::new()).unwrap();
        assert_eq!(store.slots()[0], Slot::Erased { verified: false });
        // the open passes over it (now foreign) and takes the next slot
        store.cursor = 1;
        let mut opened = header(1);
        store.open(&mut opened, false).unwrap();
        assert_eq!(store.slots()[0], Slot::Foreign);
        assert!(matches!(store.slots()[1], Slot::Written(_)));
        // and the eraser takes the foreign one first
        assert_eq!(store.erase_step(2), Ok(Erasure::Erased(0)));
    }

    #[test]
    fn clean_erases_everything_and_forgets_the_flights() {
        let mut store = store(3, Vec::new());
        store.open(&mut header(1), true).unwrap();
        store.protect(1, 1).unwrap();
        store.clean().unwrap();
        assert_eq!(store.erased(), 3);
        assert!(store.flights().is_empty());
        assert!(store.boots().is_empty());
    }
}
