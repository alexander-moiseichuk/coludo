//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! The two senses on ADC1 (doc/specs/proper.md "Power and measurement"): the USB 5 V on D2 (GPIO2, channel 2) through
//! its 10k/10k divider, and the cell on MTDI (GPIO5, channel 5) through its 220k/220k divider, both read at 12 dB
//! through IDF's curve-fitting calibration and doubled. Each divider has its trim (crate::settings, `power trim`):
//! the meter's reading over the ADC's, which the first board's 4 % apart 220k pair needed.

use esp_idf_svc::sys;

/// The 5 V sense's channel (D2, GPIO2).
const FIVE: sys::adc_channel_t = sys::adc_channel_t_ADC_CHANNEL_2;

/// The cell sense's channel (MTDI, GPIO5).
const CELL: sys::adc_channel_t = sys::adc_channel_t_ADC_CHANNEL_5;

/// Readings averaged per value.
const SAMPLES: i32 = 16;

/// A trim's unit: parts per million.
const PPM: i64 = 1_000_000;

/// The ADC unit and a calibration per channel.
pub struct Senses {
    /// ADC1.
    unit: sys::adc_oneshot_unit_handle_t,
    /// The 5 V channel's calibration.
    five: sys::adc_cali_handle_t,
    /// The cell channel's calibration.
    cell: sys::adc_cali_handle_t,
    /// The 5 V divider's trim, ppm.
    five_ppm: i64,
    /// The cell divider's trim, ppm.
    cell_ppm: i64,
}

// SAFETY: IDF's handles are usable from any task; the UI loop alone reads them.
unsafe impl Send for Senses {}

impl Senses {
    /// ADC1 set up for both channels, with the dividers' trims (ppm).
    ///
    /// Errors: the unit, a channel or a calibration was refused.
    pub fn new(five_ppm: i64, cell_ppm: i64) -> anyhow::Result<Senses> {
        let unit_config = sys::adc_oneshot_unit_init_cfg_t {
            unit_id: sys::adc_unit_t_ADC_UNIT_1,
            ..Default::default()
        };
        let mut unit: sys::adc_oneshot_unit_handle_t = core::ptr::null_mut();
        // SAFETY: a filled config and a live output; the unit lives for the program.
        sys::esp!(unsafe { sys::adc_oneshot_new_unit(&unit_config, &mut unit) })?;
        let calibration = |channel| -> anyhow::Result<sys::adc_cali_handle_t> {
            let config = sys::adc_oneshot_chan_cfg_t {
                atten: sys::adc_atten_t_ADC_ATTEN_DB_12,
                bitwidth: sys::adc_bitwidth_t_ADC_BITWIDTH_DEFAULT,
            };
            // SAFETY: the live unit and a filled config.
            sys::esp!(unsafe { sys::adc_oneshot_config_channel(unit, channel, &config) })?;
            let scheme = sys::adc_cali_curve_fitting_config_t {
                unit_id: sys::adc_unit_t_ADC_UNIT_1,
                chan: channel,
                atten: sys::adc_atten_t_ADC_ATTEN_DB_12,
                bitwidth: sys::adc_bitwidth_t_ADC_BITWIDTH_DEFAULT,
            };
            let mut handle: sys::adc_cali_handle_t = core::ptr::null_mut();
            // SAFETY: a filled config and a live output; the handle lives for the program.
            sys::esp!(unsafe { sys::adc_cali_create_scheme_curve_fitting(&scheme, &mut handle) })?;
            Ok(handle)
        };
        Ok(Senses {
            unit,
            five: calibration(FIVE)?,
            cell: calibration(CELL)?,
            five_ppm,
            cell_ppm,
        })
    }

    /// The pin's calibrated millivolts, averaged; None when a read failed.
    fn pin_mv(&self, channel: sys::adc_channel_t, calibration: sys::adc_cali_handle_t) -> Option<i32> {
        let mut sum = 0;
        for _ in 0..SAMPLES {
            let (mut raw, mut millivolts) = (0, 0);
            // SAFETY: the live unit and calibration, live outputs.
            unsafe {
                if sys::adc_oneshot_read(self.unit, channel, &mut raw) != sys::ESP_OK
                    || sys::adc_cali_raw_to_voltage(calibration, raw, &mut millivolts) != sys::ESP_OK
                {
                    return None;
                }
            }
            sum += millivolts;
        }
        Some(sum / SAMPLES)
    }

    /// The USB 5 V and the cell, mV, each doubled (the dividers halve) and trimmed.
    pub fn read(&self) -> (Option<i32>, Option<i32>) {
        let scaled = |pin_mv: i32, ppm: i64| (i64::from(pin_mv) * 2 * ppm / PPM) as i32;
        (
            self.pin_mv(FIVE, self.five).map(|pin| scaled(pin, self.five_ppm)),
            self.pin_mv(CELL, self.cell).map(|pin| scaled(pin, self.cell_ppm)),
        )
    }
}
