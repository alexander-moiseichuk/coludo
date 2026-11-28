//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! What the ESP runner (../../bench/src) takes from esp-idf-svc, on the ESP32-S31. esp-idf-hal 0.47 has no pins or
//! peripherals for the chip, so the five hal items the runner uses -- the die's temperature sensor in the
//! peripherals, the sensor's driver and its band, the cores, and the std threads' spawn configuration -- are written
//! here over ESP-IDF's C API, under esp-idf-hal's names and shapes; `sys` is esp-idf-sys, with the chip patched in
//! (../vendor.sh). The runner's sources stay one for every chip.

pub use esp_idf_sys as sys;

/// The esp-idf-hal items the runner uses.
pub mod hal {
    /// The cores.
    pub mod cpu {
        /// A core of the chip, numbered as FreeRTOS numbers them.
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        pub enum Core {
            /// The first core.
            Core0 = 0,
            /// The second core.
            Core1 = 1,
        }
    }

    /// The peripherals the runner takes: the die's temperature sensor.
    pub mod peripherals {
        use core::sync::atomic::{AtomicBool, Ordering};

        use super::temp_sensor::TempSensor;
        use crate::sys;

        /// Set once the peripherals are taken.
        static TAKEN: AtomicBool = AtomicBool::new(false);

        /// The chip's peripherals, as far as the runner uses them.
        pub struct Peripherals {
            /// The die's temperature sensor.
            pub temp_sensor: TempSensor<'static>,
        }

        impl Peripherals {
            /// The peripherals the first time, an error after that, as esp-idf-hal's.
            pub fn take() -> Result<Self, sys::EspError> {
                if TAKEN.swap(true, Ordering::SeqCst) {
                    return Err(sys::EspError::from_infallible::<
                        { sys::ESP_ERR_INVALID_STATE as sys::esp_err_t },
                    >());
                }
                Ok(Self {
                    temp_sensor: TempSensor::new(),
                })
            }
        }
    }

    /// The die's temperature sensor and its driver (ESP-IDF's temperature_sensor API).
    pub mod temp_sensor {
        use core::marker::PhantomData;

        use crate::sys;

        /// The sensor; Peripherals hands out the one there is.
        pub struct TempSensor<'d>(PhantomData<&'d mut ()>);

        impl TempSensor<'_> {
            /// The sensor, for Peripherals::take alone.
            pub(crate) fn new() -> Self {
                Self(PhantomData)
            }
        }

        /// The band the sensor measures in, °C.
        #[derive(Clone, Copy, Debug)]
        pub struct TempSensorConfig {
            /// The band's low end.
            pub range_min: i32,
            /// The band's high end.
            pub range_max: i32,
        }

        impl TempSensorConfig {
            /// ESP-IDF's default band, -10 .. 80 °C.
            pub fn new() -> Self {
                Self {
                    range_min: -10,
                    range_max: 80,
                }
            }
        }

        impl Default for TempSensorConfig {
            fn default() -> Self {
                Self::new()
            }
        }

        /// The sensor, installed.
        pub struct TempSensorDriver<'d> {
            /// ESP-IDF's handle of it.
            handle: sys::temperature_sensor_handle_t,
            /// The sensor the driver holds.
            _sensor: TempSensor<'d>,
        }

        impl<'d> TempSensorDriver<'d> {
            /// `sensor` installed for `config`'s band.
            pub fn new(config: &TempSensorConfig, sensor: TempSensor<'d>) -> Result<Self, sys::EspError> {
                let settings = sys::temperature_sensor_config_t {
                    range_min: config.range_min,
                    range_max: config.range_max,
                    clk_src: sys::soc_periph_temperature_sensor_clk_src_t_TEMPERATURE_SENSOR_CLK_SRC_DEFAULT,
                    ..Default::default()
                };
                let mut handle: sys::temperature_sensor_handle_t = core::ptr::null_mut();
                // SAFETY: the settings live across the call, and ESP-IDF writes the handle.
                sys::esp!(unsafe { sys::temperature_sensor_install(&settings, &mut handle) })?;
                Ok(Self {
                    handle,
                    _sensor: sensor,
                })
            }

            /// The sensor started.
            pub fn enable(&mut self) -> Result<(), sys::EspError> {
                // SAFETY: the handle is installed.
                sys::esp!(unsafe { sys::temperature_sensor_enable(self.handle) })
            }

            /// The die in °C.
            pub fn get_celsius(&self) -> Result<f32, sys::EspError> {
                let mut celsius = 0.0;
                // SAFETY: the handle is installed, and ESP-IDF writes one float.
                sys::esp!(unsafe { sys::temperature_sensor_get_celsius(self.handle, &mut celsius) })?;
                Ok(celsius)
            }
        }

        impl Drop for TempSensorDriver<'_> {
            fn drop(&mut self) {
                // SAFETY: the handle is installed; disabling a sensor that was never enabled only returns an error.
                unsafe {
                    sys::temperature_sensor_disable(self.handle);
                    sys::temperature_sensor_uninstall(self.handle);
                }
            }
        }
    }

    /// Tasks.
    pub mod task {
        /// The FreeRTOS settings of std threads.
        pub mod thread {
            use crate::hal::cpu::Core;
            use crate::sys;

            /// How the next std threads spawned from this thread start (ESP-IDF's pthread configuration).
            #[derive(Clone, Copy, Debug)]
            pub struct ThreadSpawnConfiguration {
                /// The task's name, NUL-terminated; None keeps ESP-IDF's default name.
                pub name: Option<&'static [u8]>,
                /// The stack in bytes.
                pub stack_size: usize,
                /// The FreeRTOS priority.
                pub priority: u8,
                /// Whether the threads the spawned thread spawns take this configuration too.
                pub inherit: bool,
                /// The core, None for either.
                pub pin_to_core: Option<Core>,
            }

            impl Default for ThreadSpawnConfiguration {
                /// ESP-IDF's defaults (the CONFIG_PTHREAD_TASK_* options).
                fn default() -> Self {
                    // SAFETY: returns a plain struct by value.
                    let defaults = unsafe { sys::esp_pthread_get_default_config() };
                    Self {
                        name: None,
                        stack_size: defaults.stack_size,
                        priority: defaults.prio as u8,
                        inherit: defaults.inherit_cfg,
                        pin_to_core: match defaults.pin_to_core {
                            0 => Some(Core::Core0),
                            1 => Some(Core::Core1),
                            _ => None,
                        },
                    }
                }
            }

            impl ThreadSpawnConfiguration {
                /// The configuration applied to the std threads this thread spawns next.
                pub fn set(&self) -> Result<(), sys::EspError> {
                    // SAFETY: returns a plain struct by value.
                    let mut settings = unsafe { sys::esp_pthread_get_default_config() };
                    settings.stack_size = self.stack_size;
                    settings.prio = self.priority.into();
                    settings.inherit_cfg = self.inherit;
                    if let Some(core) = self.pin_to_core {
                        settings.pin_to_core = core as _;
                    }
                    if let Some(name) = self.name {
                        settings.thread_name = name.as_ptr().cast();
                    }
                    // SAFETY: ESP-IDF copies the settings; a name, when given, is 'static and NUL-terminated.
                    sys::esp!(unsafe { sys::esp_pthread_set_cfg(&settings) })
                }
            }
        }
    }
}
