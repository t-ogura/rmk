use byteorder::{BigEndian, ByteOrder, LittleEndian};
use embassy_time::Instant;
use embedded_io_async::{Read, Write};
use rmk_types::action::KeyAction;
use rmk_types::protocol::vial::{VIA_FIRMWARE_VERSION, VIA_PROTOCOL_VERSION, ViaCommand, ViaKeyboardInfo};
use vial::process_vial;

use crate::config::{RmkConfig, VialConfig};
use crate::hid::ViaReport;
use crate::host::context::KeyboardContext;
use crate::host::via::keycode_convert::{from_via_keycode, to_via_keycode};
use crate::keymap::KeyMap;
use crate::{MACRO_SPACE_SIZE, MAX_MACROS, boot};

pub(crate) mod keycode_convert;
mod vial;

/// A tap-hold keycode from VIA / Vial has no room for a morse profile, so
/// [`from_via_keycode`] gives the default one (`u8::MAX`). Writing such a key
/// where a tap-hold key with a profile of its own was keeps that profile: the
/// profile belongs to the position (a thumb key's hold timing, say), and a key
/// rebound in Vial should not quietly lose it. Anything else is written as it
/// comes; a position that had no tap-hold key gets the default profile.
fn keep_profile(old: KeyAction, new: KeyAction) -> KeyAction {
    match (old, new) {
        (KeyAction::TapHold(_, _, profile), KeyAction::TapHold(tap, hold, u8::MAX)) => {
            KeyAction::TapHold(tap, hold, profile)
        }
        _ => new,
    }
}

pub struct VialService<'a> {
    ctx: KeyboardContext<'a>,
    vial_config: VialConfig<'static>,
}

impl<'a> VialService<'a> {
    pub fn new(keymap: &'a KeyMap<'a>, config: &RmkConfig<'static>) -> Self {
        Self {
            ctx: KeyboardContext::new(keymap),
            vial_config: config.vial_config,
        }
    }

    async fn process_via_packet(
        &self,
        report: &mut ViaReport,
        #[cfg(feature = "host_lock")] locker: &crate::host::lock::HostLock<'_>,
    ) {
        let command_id = report.output_data[0];

        // Caller pre-fills `input_data` from `output_data`, so individual arms
        // only need to overwrite the bytes they actually change.
        match command_id.into() {
            ViaCommand::GetProtocolVersion => {
                BigEndian::write_u16(&mut report.input_data[1..3], VIA_PROTOCOL_VERSION);
            }
            ViaCommand::GetKeyboardValue => {
                // Check the second u8
                match report.output_data[1].try_into() {
                    Ok(v) => match v {
                        ViaKeyboardInfo::Uptime => {
                            let value = Instant::now().as_millis() as u32;
                            BigEndian::write_u32(&mut report.input_data[2..6], value);
                        }
                        ViaKeyboardInfo::LayoutOptions => {
                            let layout_option = self.ctx.layout_options();
                            BigEndian::write_u32(&mut report.input_data[2..6], layout_option);
                        }
                        #[cfg(not(feature = "host_lock"))]
                        ViaKeyboardInfo::SwitchMatrixState => {
                            error!("It is not secure to use matrix tester without vial lock");
                        }
                        #[cfg(feature = "host_lock")]
                        ViaKeyboardInfo::SwitchMatrixState if locker.is_unlocked() => {
                            let bitmap = &mut report.input_data[2..];
                            self.ctx.read_matrix_state(bitmap);
                            // Vial wants each row's bytes big-endian (QMK matrix_row_t order).
                            let (rows, cols, _) = self.ctx.keymap_dimensions();
                            let row_len = cols.div_ceil(8);
                            if row_len > 1 {
                                let len = (rows * row_len).min(bitmap.len());
                                for row in bitmap[..len].chunks_mut(row_len) {
                                    row.reverse();
                                }
                            }
                        }
                        ViaKeyboardInfo::FirmwareVersion => {
                            BigEndian::write_u32(&mut report.input_data[2..6], VIA_FIRMWARE_VERSION);
                        }
                        _ => (),
                    },
                    Err(e) => error!("Invalid subcommand: {} of GetKeyboardValue", e),
                }
            }
            ViaCommand::SetKeyboardValue => {
                // Check the second u8
                match report.output_data[1].try_into() {
                    Ok(v) => match v {
                        ViaKeyboardInfo::LayoutOptions => {
                            let layout_option = BigEndian::read_u32(&report.output_data[2..6]);
                            let _ = self.ctx.set_layout_options(layout_option).await;
                        }
                        ViaKeyboardInfo::DeviceIndication => {
                            let _device_indication = report.output_data[2];
                            warn!("SetKeyboardValue - DeviceIndication")
                        }
                        _ => (),
                    },
                    Err(e) => error!("Invalid subcommand: {} of GetKeyboardValue", e),
                }
            }
            ViaCommand::DynamicKeymapGetKeyCode => {
                let layer = report.output_data[1];
                let row = report.output_data[2];
                let col = report.output_data[3];
                let action = self.ctx.get_action(layer, row, col);
                let keycode = to_via_keycode(action);
                info!("Getting keycode: {:02X} at ({},{}), layer {}", keycode, row, col, layer);
                BigEndian::write_u16(&mut report.input_data[4..6], keycode);
            }
            ViaCommand::DynamicKeymapSetKeyCode => {
                let layer = report.output_data[1];
                let row = report.output_data[2];
                let col = report.output_data[3];
                let keycode = BigEndian::read_u16(&report.output_data[4..6]);
                let action = keep_profile(self.ctx.get_action(layer, row, col), from_via_keycode(keycode));
                info!(
                    "Setting keycode: 0x{:02X} at ({},{}), layer {} as {:?}",
                    keycode, row, col, layer, action
                );
                let _ = self.ctx.set_action(layer, row, col, action).await;
            }
            ViaCommand::DynamicKeymapReset => {
                warn!("Dynamic keymap reset -- not supported")
            }
            ViaCommand::CustomSetValue => {
                // backlight/rgblight/rgb matrix/led matrix/audio settings here
                warn!("Custom set value -- not supported")
            }
            ViaCommand::CustomGetValue => {
                // backlight/rgblight/rgb matrix/led matrix/audio settings here
                warn!("Custom get value -- not supported")
            }
            ViaCommand::CustomSave => {
                // backlight/rgblight/rgb matrix/led matrix/audio settings here
                warn!("Custom get value -- not supported")
            }
            ViaCommand::EepromReset => {
                warn!("Resetting storage..");
                self.ctx.reset_storage().await;
                // TODO: Reboot after a eeprom reset?
            }
            ViaCommand::BootloaderJump => {
                warn!("Bootloader jumping");
                boot::jump_to_bootloader();
            }
            ViaCommand::DynamicKeymapMacroGetCount => {
                report.input_data[1] = MAX_MACROS as u8;
            }
            ViaCommand::DynamicKeymapMacroGetBufferSize => {
                BigEndian::write_u16(&mut report.input_data[1..3], MACRO_SPACE_SIZE as u16);
            }
            ViaCommand::DynamicKeymapMacroGetBuffer => {
                let offset = BigEndian::read_u16(&report.output_data[1..3]) as usize;
                let size = report.output_data[3] as usize;
                // The payload is `[4..4 + size]` of a 32-byte report.
                if size <= 28 {
                    let out = &mut report.input_data[4..4 + size];
                    self.ctx.keymap.macros(|m| {
                        let bytes = m.bytes().get(offset..).unwrap_or(&[]);
                        let n = bytes.len().min(size);
                        out[..n].copy_from_slice(&bytes[..n]);
                        out[n..].fill(0);
                    });
                } else {
                    report.input_data[0] = 0xFF;
                }
            }
            ViaCommand::DynamicKeymapMacroSetBuffer => {
                let offset = BigEndian::read_u16(&report.output_data[1..3]) as usize;
                let size = report.output_data[3] as usize;
                if size <= 28 {
                    let changed = self
                        .ctx
                        .keymap
                        .macros(|m| m.write(offset, &report.output_data[4..4 + size]));
                    #[cfg(feature = "storage")]
                    if crate::keyboard::macros::persist(self.ctx.keymap, changed)
                        .await
                        .is_err()
                    {
                        error!("Failed to save the macros");
                    }
                    #[cfg(not(feature = "storage"))]
                    if !changed.is_empty() {
                        warn!("Macros changed but not saved: there is no storage");
                    }
                } else {
                    report.input_data[0] = 0xFF;
                }
            }
            ViaCommand::DynamicKeymapMacroReset => {
                let changed = self.ctx.keymap.macros(|m| m.clear());
                #[cfg(feature = "storage")]
                if crate::keyboard::macros::persist(self.ctx.keymap, changed)
                    .await
                    .is_err()
                {
                    error!("Failed to save the macros");
                }
                #[cfg(not(feature = "storage"))]
                if !changed.is_empty() {
                    warn!("Macros changed but not saved: there is no storage");
                }
            }
            ViaCommand::DynamicKeymapGetLayerCount => {
                report.input_data[1] = self.ctx.keymap_dimensions().2 as u8;
            }
            ViaCommand::DynamicKeymapGetBuffer => {
                let offset = BigEndian::read_u16(&report.output_data[1..3]);
                // size <= 28
                let size = report.output_data[3];
                debug!("Getting keymap buffer, offset: {}, size: {}", offset, size);
                let mut idx = 4;
                let start = (offset / 2) as usize;
                let count = (size / 2) as usize;
                for i in 0..count {
                    let a = self.ctx.get_action_flat(start + i);
                    let kc = to_via_keycode(a);
                    BigEndian::write_u16(&mut report.input_data[idx..idx + 2], kc);
                    idx += 2;
                }
            }
            ViaCommand::DynamicKeymapSetBuffer => {
                debug!("Dynamic keymap set buffer");
                let offset = BigEndian::read_u16(&report.output_data[1..3]);
                // size <= 28
                let size = report.output_data[3];
                let mut idx = 4;
                let (rows, cols, _) = self.ctx.keymap_dimensions();
                for i in 0..(size as usize) {
                    let via_keycode = LittleEndian::read_u16(&report.output_data[idx..idx + 2]);
                    let flat_index = offset as usize + i;
                    let (layer, in_layer) = (flat_index / (rows * cols), flat_index % (rows * cols));
                    let (layer, row, col) = (layer as u8, (in_layer / cols) as u8, (in_layer % cols) as u8);
                    let action = keep_profile(self.ctx.get_action(layer, row, col), from_via_keycode(via_keycode));
                    let _ = self.ctx.set_action(layer, row, col, action).await;
                    idx += 2;
                }
            }
            ViaCommand::DynamicKeymapGetEncoder => {
                warn!("Keymap get encoder -- not supported");
            }
            ViaCommand::DynamicKeymapSetEncoder => {
                warn!("Keymap set encoder -- not supported");
            }
            ViaCommand::Vial => {
                process_vial(
                    report,
                    &self.vial_config,
                    #[cfg(feature = "host_lock")]
                    locker,
                    &self.ctx,
                )
                .await
            }
            ViaCommand::Unhandled => {
                info!("Unknown cmd: {:?}", report.output_data);
                report.input_data[0] = ViaCommand::Unhandled as u8
            }
        }
    }
}

impl VialService<'_> {
    /// Serve 32-byte requests until the connection ends.
    pub async fn run<R: Read, T: Write>(&self, rx: &mut R, tx: &mut T) {
        #[cfg(feature = "host_lock")]
        let locker = crate::host::lock::HostLock::new(
            self.vial_config.unlock_keys,
            self.ctx.keymap,
            self.vial_config.insecure,
            embassy_time::Duration::from_millis(100),
        );
        let mut buf = [0u8; 32];
        loop {
            if rx.read_exact(&mut buf).await.is_err() {
                return;
            }
            let mut report = ViaReport {
                input_data: buf,
                output_data: buf,
            };
            self.process_via_packet(
                &mut report,
                #[cfg(feature = "host_lock")]
                &locker,
            )
            .await;
            if tx.write_all(&report.input_data).await.is_err() {
                return;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use embassy_futures::block_on;
    use rmk_types::action::{Action, KeyAction};
    use rmk_types::keycode::{HidKeyCode, KeyCode};

    use super::*;
    use crate::config::{BehaviorConfig, PositionalConfig};
    use crate::keymap::{KeyMap, KeymapData};

    /// Build a minimal 1x1x1 keymap + `VialService` and run `f` against it.
    fn with_service<R>(f: impl FnOnce(&mut VialService) -> R) -> R {
        with_service_on(KeyAction::No, f)
    }

    /// As [`with_service`], with `key` as the keymap's only key.
    fn with_service_on<R>(key: KeyAction, f: impl FnOnce(&mut VialService) -> R) -> R {
        let mut data = KeymapData::new([[[key]]]);
        let mut behavior = BehaviorConfig::default();
        let positional = PositionalConfig::<1, 1>::default();
        let keymap = block_on(KeyMap::new(&mut data, &mut behavior, &positional));
        let config = RmkConfig::default();
        let mut service = VialService::new(&keymap, &config);
        f(&mut service)
    }

    /// These tests run no storage task, so writes that wait for one would never be
    /// answered; the stand-in answers them.
    fn process(service: &mut VialService, report: &mut ViaReport) {
        #[cfg(feature = "host_lock")]
        let locker = crate::host::lock::HostLock::new(
            service.vial_config.unlock_keys,
            service.ctx.keymap,
            service.vial_config.insecure,
            embassy_time::Duration::from_millis(100),
        );
        block_on(embassy_futures::select::select(
            service.process_via_packet(
                report,
                #[cfg(feature = "host_lock")]
                &locker,
            ),
            crate::test_support::drain_flash_channel(),
        ));
    }

    /// A `DynamicKeymapMacroSetBuffer` (0x0F) report with `offset = 0` and the
    /// given payload `size` byte. The caller mirrors `Runnable::run` by seeding
    /// `input_data` with a copy of `output_data`.
    fn macro_set_buffer_report(size: u8) -> ViaReport {
        let mut output_data = [0u8; 32];
        output_data[0] = 0x0F; // DynamicKeymapMacroSetBuffer
        output_data[3] = size;
        ViaReport {
            input_data: output_data,
            output_data,
        }
    }

    // `output_data` is [u8; 32], so the handler slices `output_data[4..4 + size]`.
    // size == 28 is the largest payload that fits (writes output_data[4..32]).
    #[test]
    fn macro_set_buffer_max_size_ok() {
        with_service(|service| {
            let mut report = macro_set_buffer_report(28);
            process(service, &mut report);
        });
    }

    // size == 29 slices output_data[4..33], which is out of bounds. The sibling
    // DynamicKeymapMacroGetBuffer handler already rejects size > 28 with 0xFF;
    // SetBuffer must do the same instead of panicking.
    #[test]
    fn macro_set_buffer_oversize_rejected() {
        with_service(|service| {
            let mut report = macro_set_buffer_report(29);
            process(service, &mut report);
            assert_eq!(report.input_data[0], 0xFF);
        });
    }

    /// A `GetKeyboardValue(LayoutOptions)` (0x02 0x02) or
    /// `SetKeyboardValue(LayoutOptions)` (0x03 0x02) report carrying `value`
    /// as the big-endian payload.
    fn layout_options_report(command_id: u8, value: u32) -> ViaReport {
        let mut output_data = [0u8; 32];
        output_data[0] = command_id;
        output_data[1] = 0x02; // ViaKeyboardInfo::LayoutOptions
        BigEndian::write_u32(&mut output_data[2..6], value);
        ViaReport {
            input_data: output_data,
            output_data,
        }
    }

    // GetKeyboardValue(LayoutOptions) must return the value written by
    // SetKeyboardValue(LayoutOptions) instead of a hardcoded 0, so the Vial
    // GUI shows the user's selection again after a reconnect.
    #[test]
    fn layout_options_set_then_get_roundtrip() {
        with_service(|service| {
            let mut set = layout_options_report(0x03, 0x00C0_FFEE);
            process(service, &mut set);

            let mut get = layout_options_report(0x02, 0);
            process(service, &mut get);
            assert_eq!(BigEndian::read_u32(&get.input_data[2..6]), 0x00C0_FFEE);
        });
    }

    /// A `DynamicKeymapSetKeyCode` (0x05) report for layer 0, row 0, col 0.
    fn set_keycode_report(keycode: u16) -> ViaReport {
        let mut output_data = [0u8; 32];
        output_data[0] = 0x05; // DynamicKeymapSetKeyCode
        BigEndian::write_u16(&mut output_data[4..6], keycode);
        ViaReport {
            input_data: output_data,
            output_data,
        }
    }

    /// A `DynamicKeymapSetBuffer` (0x13) report writing one keycode at offset 0.
    fn set_buffer_report(keycode: u16) -> ViaReport {
        let mut output_data = [0u8; 32];
        output_data[0] = 0x13; // DynamicKeymapSetBuffer
        output_data[3] = 1;
        LittleEndian::write_u16(&mut output_data[4..6], keycode);
        ViaReport {
            input_data: output_data,
            output_data,
        }
    }

    const KEY_A: Action = Action::Key(KeyCode::Hid(HidKeyCode::A));
    /// `LT(2, KC_SPACE)`
    const LT2_SPACE: u16 = 0x4000 | (2 << 8) | 0x2C;

    /// The morse profile of the keymap's only key, `None` if it is no tap-hold key.
    fn profile_of(service: &VialService) -> Option<u8> {
        match service.ctx.get_action(0, 0, 0) {
            KeyAction::TapHold(_, _, profile) => Some(profile),
            _ => None,
        }
    }

    // A tap-hold key rebound from Vial keeps the profile its position had.
    #[test]
    fn set_keycode_keeps_tap_hold_profile() {
        with_service_on(KeyAction::TapHold(KEY_A, Action::LayerOn(1), 1), |service| {
            let mut report = set_keycode_report(LT2_SPACE);
            process(service, &mut report);
            assert_eq!(
                service.ctx.get_action(0, 0, 0),
                KeyAction::TapHold(Action::Key(KeyCode::Hid(HidKeyCode::Space)), Action::LayerOn(2), 0)
            );
            assert_eq!(profile_of(service), Some(1));
        });
    }

    // The bulk write Vial uses for a whole keymap keeps it as well.
    #[test]
    fn set_buffer_keeps_tap_hold_profile() {
        with_service_on(KeyAction::TapHold(KEY_A, Action::LayerOn(1), 1), |service| {
            let mut report = set_buffer_report(LT2_SPACE);
            process(service, &mut report);
            assert_eq!(profile_of(service), Some(1));
        });
    }

    // A position that held no tap-hold key gets the default profile.
    #[test]
    fn set_keycode_new_tap_hold_gets_default_profile() {
        with_service_on(KeyAction::Single(KEY_A), |service| {
            let mut report = set_keycode_report(LT2_SPACE);
            process(service, &mut report);
            assert_eq!(profile_of(service), Some(u8::MAX));
        });
    }

    // A plain key replaces a tap-hold key as it comes.
    #[test]
    fn set_keycode_plain_key_replaces_tap_hold() {
        with_service_on(KeyAction::TapHold(KEY_A, Action::LayerOn(1), 1), |service| {
            let mut report = set_keycode_report(0x0005); // KC_B
            process(service, &mut report);
            assert_eq!(
                service.ctx.get_action(0, 0, 0),
                KeyAction::Single(Action::Key(KeyCode::Hid(HidKeyCode::B)))
            );
        });
    }
}
