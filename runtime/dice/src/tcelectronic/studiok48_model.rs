// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2020 Takashi Sakamoto

use {
    super::{remote_user_mute::RemoteUserMuteMirror, *},
    protocols::tcelectronic::studio::*,
    std::time::Instant,
};

/// Cached program-slot state used to detect end of remote preset recall.
#[derive(Clone, PartialEq, Eq, Debug)]
struct ProgramSlotBody {
    lineout: StudioLineOutLevel,
    config: StudioConfig,
    mixer: StudioMixerState,
    phys: StudioPhysOut,
}

#[derive(Clone, PartialEq, Eq, Debug)]
struct ProgramSlotSnapshot {
    prog: TcKonnektLoadedProgram,
    body: ProgramSlotBody,
}

#[derive(Default, Debug)]
pub struct Studiok48Model {
    req: FwReq,
    sections: GeneralSections,
    common_ctl: CommonCtl<Studiok48Protocol>,
    lineout_ctl: LineoutCtl,
    remote_ctl: RemoteCtl,
    remote_meter_ctl: RemoteMeterCtl,
    remote_user_mute_mirror: RemoteUserMuteMirror,
    config_ctl: ConfigCtl,
    mixer_state_ctl: MixerStateCtl,
    mixer_meter_ctl: MixerMeterCtl,
    phys_out_ctl: PhysOutCtl,
    ch_strip_state_ctl: ChStripStateCtl<Studiok48Protocol, StudioChStripStates>,
    ch_strip_meter_ctl: ChStripMeterCtl<Studiok48Protocol, StudioChStripMeters>,
    reverb_state_ctl: ReverbStateCtl<Studiok48Protocol, StudioReverbState>,
    reverb_meter_ctl: ReverbMeterCtl<Studiok48Protocol, StudioReverbMeter>,
    hw_state_ctl: HwStateCtl,
    /// Skip syncing per-program mixer/phys/routing until composite mixer notify.
    defer_program_slot_sync: bool,
    program_slot_poll_since: Option<Instant>,
    program_slot_poll_last_at: Option<Instant>,
    program_slot_body_at_change: Option<ProgramSlotBody>,
    program_slot_poll_last: Option<ProgramSlotSnapshot>,
    program_slot_poll_stable: u8,
}

const TIMEOUT_MS: u32 = 20;
/// Minimum wait before treating stable polls as recall-complete (DSP needs time).
const PROGRAM_SLOT_POLL_MIN_MS: u128 = 500;
/// When mixer/phys are identical across presets, still sync after this delay.
const PROGRAM_SLOT_IDENTICAL_PRESET_MS: u128 = 5_000;
/// Fallback when composite mixer notify never arrives.
const PROGRAM_SLOT_RECALL_TIMEOUT_MS: u128 = 60_000;
const PROGRAM_SLOT_POLL_STABLE_COUNT: u8 = 2;
/// Floor on the spacing between recall polls. Element writes and notifications also drive
/// the poll, so without this a burst of either would issue one segment read round per event.
/// Kept below the runtime's background interval so that cadence is never throttled itself.
const PROGRAM_SLOT_POLL_MIN_INTERVAL_MS: u128 = 100;

/// Whether enough time has passed since the previous recall poll to read the device again.
fn program_slot_poll_due(last_at: Option<Instant>) -> bool {
    match last_at {
        Some(at) => at.elapsed().as_millis() >= PROGRAM_SLOT_POLL_MIN_INTERVAL_MS,
        None => true,
    }
}

impl CtlModel<(SndDice, FwNode)> for Studiok48Model {
    fn cache(&mut self, (_, node): &mut (SndDice, FwNode)) -> Result<(), Error> {
        Studiok48Protocol::read_general_sections(
            &mut self.req,
            &node,
            &mut self.sections,
            TIMEOUT_MS,
        )?;

        self.common_ctl
            .cache_whole_params(&mut self.req, node, &mut self.sections, TIMEOUT_MS)?;

        self.lineout_ctl.cache(&mut self.req, node, TIMEOUT_MS)?;
        self.remote_ctl.cache(&mut self.req, node, TIMEOUT_MS)?;
        self.remote_meter_ctl
            .cache(&mut self.req, node, TIMEOUT_MS)?;
        self.config_ctl.cache(&mut self.req, node, TIMEOUT_MS)?;
        self.mixer_state_ctl
            .cache(&mut self.req, node, TIMEOUT_MS)?;
        self.mixer_meter_ctl
            .cache(&mut self.req, node, TIMEOUT_MS)?;
        self.phys_out_ctl.cache(&mut self.req, node, TIMEOUT_MS)?;
        self.ch_strip_state_ctl
            .cache(&mut self.req, node, TIMEOUT_MS)?;
        self.ch_strip_meter_ctl
            .cache(&mut self.req, node, TIMEOUT_MS)?;
        self.reverb_state_ctl
            .cache(&mut self.req, node, TIMEOUT_MS)?;
        self.reverb_meter_ctl
            .cache(&mut self.req, node, TIMEOUT_MS)?;
        self.hw_state_ctl.cache(&mut self.req, node, TIMEOUT_MS)?;

        Ok(())
    }

    fn load(&mut self, card_cntr: &mut CardCntr) -> Result<(), Error> {
        self.common_ctl.load(card_cntr)?;

        self.lineout_ctl.load(card_cntr)?;
        self.remote_ctl.load(card_cntr)?;
        self.config_ctl.load(card_cntr)?;
        self.mixer_state_ctl.load(card_cntr)?;
        self.mixer_meter_ctl.load(card_cntr)?;
        self.phys_out_ctl.load(card_cntr)?;

        self.reverb_state_ctl.load(card_cntr)?;
        self.reverb_meter_ctl.load(card_cntr)?;
        self.ch_strip_state_ctl.load(card_cntr)?;
        self.ch_strip_meter_ctl.load(card_cntr)?;

        self.hw_state_ctl.load(card_cntr)?;

        // Freshly registered elements start with zero/default values in the
        // kernel. Push the state cached from the device so controls such as
        // jack sense are correct before the first notification arrives.
        let mut ids = Vec::new();
        self.get_notified_elem_list(&mut ids);
        for elem_id in ids {
            // Some of these are firmware-owned and registered read-only, so a
            // write is rejected; push everything that is writable.
            let _ = self.sync_elem_value(card_cntr, &elem_id);
        }

        Ok(())
    }

    fn read(&mut self, elem_id: &ElemId, elem_value: &mut ElemValue) -> Result<bool, Error> {
        if self.defer_program_slot_sync && self.is_program_slot_sync_elem(elem_id) {
            return Ok(false);
        }

        if self.common_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else if self.lineout_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else if self.remote_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else if self.config_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else if elem_id.name().as_str() == SRC_GAIN_NAME {
            self.read_mixer_input_gain(elem_value)
        } else if self.mixer_state_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else if self.mixer_meter_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else if self.phys_out_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else if self.reverb_state_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else if self.reverb_meter_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else if self.ch_strip_state_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else if self.ch_strip_meter_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else if self.hw_state_ctl.read(elem_id, elem_value)? {
            Ok(true)
        } else {
            Ok(false)
        }
    }

    fn write(
        &mut self,
        (unit, node): &mut (SndDice, FwNode),
        elem_id: &ElemId,
        elem_value: &ElemValue,
    ) -> Result<bool, Error> {
        if self.common_ctl.write(
            unit,
            &mut self.req,
            node,
            &mut self.sections,
            elem_id,
            elem_value,
            TIMEOUT_MS,
        )? {
            Ok(true)
        } else if self
            .lineout_ctl
            .write(&mut self.req, node, elem_id, elem_value, TIMEOUT_MS)?
        {
            Ok(true)
        } else if self
            .remote_ctl
            .write(&mut self.req, node, elem_id, elem_value, TIMEOUT_MS)?
        {
            Ok(true)
        } else if self
            .config_ctl
            .write(&mut self.req, node, elem_id, elem_value, TIMEOUT_MS)?
        {
            Ok(true)
        } else if elem_id.name().as_str() == SRC_GAIN_NAME {
            self.write_mixer_input_gain(node, elem_value)
        } else if self.mixer_state_ctl.write(
            &mut self.req,
            node,
            elem_id,
            elem_value,
            TIMEOUT_MS,
        )? {
            Ok(true)
        } else if self
            .phys_out_ctl
            .write(&mut self.req, node, elem_id, elem_value, TIMEOUT_MS)?
        {
            Ok(true)
        } else if self.reverb_state_ctl.write(
            &mut self.req,
            node,
            elem_id,
            elem_value,
            TIMEOUT_MS,
        )? {
            Ok(true)
        } else if self.ch_strip_state_ctl.write(
            &mut self.req,
            node,
            elem_id,
            elem_value,
            TIMEOUT_MS,
        )? {
            Ok(true)
        } else if self
            .hw_state_ctl
            .write(&mut self.req, node, elem_id, elem_value, TIMEOUT_MS)?
        {
            Ok(true)
        } else {
            Ok(false)
        }
    }

    fn refresh_after_write(
        &mut self,
        _card_cntr: &mut CardCntr,
        _unit: &mut (SndDice, FwNode),
        elem_id: &ElemId,
    ) -> Result<(), Error> {
        if elem_id.name().as_str() == LOADED_PROGRAM_ELEM_NAME {
            let body_at_change = self.program_slot_body_snapshot();
            self.mark_defer_program_slot_sync(body_at_change);
        }
        Ok(())
    }
}

impl Studiok48Model {
    /// True when the notification carries recalled mixer state.
    ///
    /// The flag itself belongs to the protocol crate; asking the segment keeps the
    /// runtime from drifting out of sync with it.
    pub fn is_mixer_state_notified(&self, msg: u32) -> bool {
        Studiok48Protocol::is_notified_segment(&self.mixer_state_ctl.0, msg)
    }

    fn read_mixer_input_gain(&mut self, elem_value: &mut ElemValue) -> Result<bool, Error> {
        let vals = self.remote_user_mute_mirror.overlay_mixer_input_gain(
            &self.mixer_state_ctl.0.data,
            &self.remote_ctl.0.data,
            &self.remote_meter_ctl.0.data,
        );
        elem_value.set_int(&vals);
        Ok(true)
    }

    fn write_mixer_input_gain(
        &mut self,
        node: &FwNode,
        elem_value: &ElemValue,
    ) -> Result<bool, Error> {
        let mirror_backup = self.remote_user_mute_mirror.clone();
        let mut params = self.mixer_state_ctl.0.data.clone();
        self.remote_user_mute_mirror
            .apply_mixer_input_gain_write(&mut params, elem_value.int());
        match Studiok48Protocol::update_partial_segment(
            &mut self.req,
            node,
            &params,
            &mut self.mixer_state_ctl.0,
            TIMEOUT_MS,
        ) {
            Ok(()) => {
                debug!(params = ?self.mixer_state_ctl.0.data);
                Ok(true)
            }
            Err(err) => {
                self.remote_user_mute_mirror = mirror_backup;
                debug!(?err, "mixer-input-gain write failed; mirror restored");
                Err(err)
            }
        }
    }

    pub fn defer_program_slot_sync_active(&self) -> bool {
        self.defer_program_slot_sync
    }

    fn program_slot_body_snapshot(&self) -> ProgramSlotBody {
        ProgramSlotBody {
            lineout: self.lineout_ctl.0.data,
            config: self.config_ctl.0.data,
            mixer: self.mixer_state_ctl.0.data,
            phys: self.phys_out_ctl.0.data,
        }
    }

    fn program_slot_state_snapshot(&self) -> ProgramSlotSnapshot {
        ProgramSlotSnapshot {
            prog: self.remote_ctl.0.data.prog,
            body: self.program_slot_body_snapshot(),
        }
    }

    fn clear_program_slot_poll(&mut self) {
        self.program_slot_poll_since = None;
        self.program_slot_poll_last_at = None;
        self.program_slot_body_at_change = None;
        self.program_slot_poll_last = None;
        self.program_slot_poll_stable = 0;
    }

    fn begin_program_slot_poll(&mut self, body_at_change: ProgramSlotBody) {
        self.program_slot_body_at_change = Some(body_at_change);
        self.program_slot_poll_last = None;
        self.program_slot_poll_stable = 0;
        self.program_slot_poll_since = Some(Instant::now());
        // First poll after a recall starts must not be throttled.
        self.program_slot_poll_last_at = None;
    }

    fn mark_defer_program_slot_sync(&mut self, body_at_change: ProgramSlotBody) {
        self.defer_program_slot_sync = true;
        self.begin_program_slot_poll(body_at_change);
        debug!("program slot sync deferred until mixer notify or poll completion");
    }

    /// Segments that make up [`ProgramSlotBody`], i.e. the ones recall detection compares.
    fn cache_program_slot_recall_segments(&mut self, node: &FwNode) -> Result<(), Error> {
        self.lineout_ctl.cache(&mut self.req, node, TIMEOUT_MS)?;
        self.config_ctl.cache(&mut self.req, node, TIMEOUT_MS)?;
        self.mixer_state_ctl
            .cache(&mut self.req, node, TIMEOUT_MS)?;
        self.phys_out_ctl.cache(&mut self.req, node, TIMEOUT_MS)?;
        Ok(())
    }

    /// Reverb and channel-strip state is published on recall but never compared, so it is
    /// read once when the recall settles rather than on every poll.
    fn cache_program_slot_effect_segments(&mut self, node: &FwNode) -> Result<(), Error> {
        self.reverb_state_ctl
            .cache(&mut self.req, node, TIMEOUT_MS)?;
        self.ch_strip_state_ctl
            .cache(&mut self.req, node, TIMEOUT_MS)?;
        Ok(())
    }

    fn program_slot_elem_ids(&self) -> Vec<ElemId> {
        let mut ids = Vec::new();
        ids.extend_from_slice(&self.lineout_ctl.1);
        ids.extend_from_slice(&self.config_ctl.1);
        ids.extend_from_slice(&self.mixer_state_ctl.1);
        ids.extend_from_slice(&self.phys_out_ctl.1);
        ids.extend_from_slice(&self.reverb_state_ctl.elem_id_list);
        ids.extend_from_slice(&self.ch_strip_state_ctl.elem_id_list);
        ids
    }

    fn sync_program_slot_elems_to_alsa(&mut self, card_cntr: &mut CardCntr) -> Result<(), Error> {
        for elem_id in self.program_slot_elem_ids() {
            self.sync_elem_value(card_cntr, &elem_id)?;
        }
        Ok(())
    }

    pub fn complete_program_slot_sync(
        &mut self,
        node: &FwNode,
        card_cntr: &mut CardCntr,
    ) -> Result<(), Error> {
        self.cache_program_slot_recall_segments(node)?;
        self.cache_program_slot_effect_segments(node)?;
        self.remote_meter_ctl
            .cache(&mut self.req, node, TIMEOUT_MS)?;
        self.remote_user_mute_mirror.clear();
        debug!("program slot recall sync complete");
        self.defer_program_slot_sync = false;
        self.clear_program_slot_poll();
        self.sync_program_slot_elems_to_alsa(card_cntr)
    }

    /// Poll device segments while defer is active; push ALSA values when recall stabilizes.
    pub fn poll_program_slot_sync(
        &mut self,
        (_, node): &mut (SndDice, FwNode),
        card_cntr: &mut CardCntr,
    ) -> Result<(), Error> {
        if !self.defer_program_slot_sync {
            return Ok(());
        }

        let since = match self.program_slot_poll_since {
            Some(t) => t,
            None => return Ok(()),
        };

        if !program_slot_poll_due(self.program_slot_poll_last_at) {
            return Ok(());
        }
        self.program_slot_poll_last_at = Some(Instant::now());

        self.cache_program_slot_recall_segments(node)?;

        let snapshot = self.program_slot_state_snapshot();
        let elapsed = since.elapsed().as_millis();
        let changed_from_start = self
            .program_slot_body_at_change
            .as_ref()
            .map_or(true, |start| start != &snapshot.body);

        if let Some(last) = &self.program_slot_poll_last {
            if snapshot == *last {
                self.program_slot_poll_stable = self.program_slot_poll_stable.saturating_add(1);
            } else {
                self.program_slot_poll_stable = 1;
            }
        } else {
            self.program_slot_poll_stable = 1;
        }
        self.program_slot_poll_last = Some(snapshot);

        let timed_out = elapsed >= PROGRAM_SLOT_RECALL_TIMEOUT_MS;
        let min_elapsed = elapsed >= PROGRAM_SLOT_POLL_MIN_MS;
        let identical_elapsed = elapsed >= PROGRAM_SLOT_IDENTICAL_PRESET_MS;
        let stable = self.program_slot_poll_stable >= PROGRAM_SLOT_POLL_STABLE_COUNT;

        if timed_out
            || (stable && min_elapsed && changed_from_start)
            || (stable && identical_elapsed && !changed_from_start)
        {
            self.complete_program_slot_sync(node, card_cntr)?;
        }

        Ok(())
    }

    fn elem_in_list(elem_id: &ElemId, list: &[ElemId]) -> bool {
        list.iter().any(|e| {
            e.name() == elem_id.name()
                && e.iface() == elem_id.iface()
                && e.device_id() == elem_id.device_id()
                && e.subdevice_id() == elem_id.subdevice_id()
        })
    }

    fn is_program_slot_sync_elem(&self, elem_id: &ElemId) -> bool {
        [
            &self.lineout_ctl.1[..],
            &self.config_ctl.1[..],
            &self.mixer_state_ctl.1[..],
            &self.phys_out_ctl.1[..],
            &self.reverb_state_ctl.elem_id_list[..],
            &self.ch_strip_state_ctl.elem_id_list[..],
        ]
        .iter()
        .any(|list| Self::elem_in_list(elem_id, list))
    }

    fn sync_elem_value(&mut self, card_cntr: &mut CardCntr, elem_id: &ElemId) -> Result<(), Error> {
        let mut val = ElemValue::new();
        if !self.read(elem_id, &mut val)? {
            return Ok(());
        }
        card_cntr.card.write_elem_value(elem_id, &val)?;
        card_cntr.store_elem_value(elem_id, &val);
        Ok(())
    }
}

impl NotifyModel<(SndDice, FwNode), u32> for Studiok48Model {
    fn get_notified_elem_list(&mut self, elem_id_list: &mut Vec<ElemId>) {
        elem_id_list.extend_from_slice(&self.common_ctl.notified_elem_id_list);
        elem_id_list.extend_from_slice(&self.lineout_ctl.1);
        elem_id_list.extend_from_slice(&self.remote_ctl.1);
        elem_id_list.extend_from_slice(&self.config_ctl.1);
        elem_id_list.extend_from_slice(&self.mixer_state_ctl.1);
        elem_id_list.extend_from_slice(&self.phys_out_ctl.1);
        elem_id_list.extend_from_slice(&self.reverb_state_ctl.elem_id_list);
        elem_id_list.extend_from_slice(&self.ch_strip_state_ctl.elem_id_list);
        elem_id_list.extend_from_slice(&self.hw_state_ctl.1);
    }

    fn parse_notification(
        &mut self,
        unit: &mut (SndDice, FwNode),
        &msg: &u32,
    ) -> Result<(), Error> {
        let node = &unit.1;
        self.common_ctl
            .parse_notification(&self.req, node, &mut self.sections, msg, TIMEOUT_MS)?;
        self.lineout_ctl
            .parse_notification(&self.req, node, msg, TIMEOUT_MS)?;

        let body_at_recall = self.program_slot_body_snapshot();
        let prog_before = self.remote_ctl.0.data.prog;
        self.remote_ctl
            .parse_notification(&self.req, node, msg, TIMEOUT_MS)?;
        if prog_before != self.remote_ctl.0.data.prog {
            self.mark_defer_program_slot_sync(body_at_recall);
        }

        if msg & STUDIO_REMOTE_CONTROLLER_NOTIFY_FLAG > 0 {
            // Master/Dim live in phys-out but raise remote-controller notify
            // (0x08000000), not PHYS_OUT — force-cache affected segments on that bit.
            self.remote_meter_ctl
                .parse_notification(&self.req, node, msg, TIMEOUT_MS)?;
            self.mixer_state_ctl
                .cache(&mut self.req, node, TIMEOUT_MS)?;
            self.phys_out_ctl.cache(&mut self.req, node, TIMEOUT_MS)?;
        }

        self.config_ctl
            .parse_notification(&self.req, node, msg, TIMEOUT_MS)?;
        self.mixer_state_ctl
            .parse_notification(&self.req, node, msg, TIMEOUT_MS)?;
        if Studiok48Protocol::is_notified_segment(&self.mixer_state_ctl.0, msg) {
            self.remote_meter_ctl
                .cache(&mut self.req, node, TIMEOUT_MS)?;
        }
        self.phys_out_ctl
            .parse_notification(&self.req, node, msg, TIMEOUT_MS)?;
        self.reverb_state_ctl
            .parse_notification(&self.req, node, msg, TIMEOUT_MS)?;
        self.ch_strip_state_ctl
            .parse_notification(&self.req, node, msg, TIMEOUT_MS)?;
        self.hw_state_ctl
            .parse_notification(&self.req, node, msg, TIMEOUT_MS)?;

        Ok(())
    }
}

impl MeasureModel<(SndDice, FwNode)> for Studiok48Model {
    fn get_measure_elem_list(&mut self, elem_id_list: &mut Vec<ElemId>) {
        elem_id_list.extend_from_slice(&self.common_ctl.measured_elem_id_list);
        elem_id_list.extend_from_slice(&self.mixer_meter_ctl.1);
        elem_id_list.extend_from_slice(&self.reverb_meter_ctl.elem_id_list);
        elem_id_list.extend_from_slice(&self.ch_strip_meter_ctl.elem_id_list);
    }

    fn measure_states(&mut self, (_, node): &mut (SndDice, FwNode)) -> Result<(), Error> {
        self.common_ctl
            .cache_partial_params(&self.req, node, &mut self.sections, TIMEOUT_MS)?;
        self.mixer_meter_ctl.cache(&self.req, node, TIMEOUT_MS)?;
        if !self.reverb_state_ctl.is_bypassed() {
            self.reverb_meter_ctl.cache(&self.req, node, TIMEOUT_MS)?;
        }
        if !self.ch_strip_state_ctl.are_bypassed() {
            self.ch_strip_meter_ctl.cache(&self.req, node, TIMEOUT_MS)?;
        }
        Ok(())
    }
}

fn generate_channel_labels(name: &str, count: usize) -> Vec<String> {
    (0..count).map(|i| format!("{}-{}", name, i + 1)).collect()
}

fn generate_channel_pair_labels(name: &str, count: usize) -> Vec<String> {
    (0..count)
        .map(|i| format!("{}-{}/{}", name, i * 2 + 1, i * 2 + 2))
        .collect()
}

fn elements_to_str_vector<'a, T: 'a, I, F>(elements: I, element_to_string: F) -> Vec<&'static str>
where
    I: IntoIterator<Item = &'a T>,
    F: Fn(&'a T) -> &'static str,
{
    elements.into_iter().map(element_to_string).collect()
}

fn elements_to_string_vector<'a, T: 'a, I, F>(elements: I, element_to_string: F) -> Vec<String>
where
    I: IntoIterator<Item = &'a T>,
    F: Fn(&'a T) -> String,
{
    elements.into_iter().map(element_to_string).collect()
}

fn src_index_in<T: PartialEq + std::fmt::Debug>(
    entry: &T,
    table: &[T],
    what: &str,
) -> Result<u32, Error> {
    table
        .iter()
        .position(|e| e == entry)
        .map(|i| i as u32)
        .ok_or_else(|| {
            let msg = format!("Unknown {what}: {entry:?}");
            Error::new(FileError::Inval, &msg)
        })
}

fn element_at_or_error<'a, L>(slice: &'a [L], pos: usize, label: &'a str) -> Result<&'a L, Error> {
    slice.get(pos).ok_or_else(|| {
        let upper_bound = slice.len();
        let msg = format!("Index of {label} should be less than {upper_bound}, but {pos}");
        Error::new(FileError::Inval, &msg)
    })
}

fn nominal_signal_level_to_str(level: &NominalSignalLevel) -> &'static str {
    match level {
        NominalSignalLevel::Professional => "+4dBu",
        NominalSignalLevel::Consumer => "-10dBV",
    }
}

#[derive(Default, Debug)]
/// Line-in sensitivity for analog inputs 5–12 (wire segment is `StudioLineOutLevel`).
struct LineoutCtl(Studiok48LineOutLevelSegment, Vec<ElemId>);

const LINE_IN_45_SENSITIVITY_NAME: &str = "line-in-5/6-sensitivity";
const LINE_IN_67_SENSITIVITY_NAME: &str = "line-in-7/8-sensitivity";
const LINE_IN_89_SENSITIVITY_NAME: &str = "line-in-9/10-sensitivity";
const LINE_IN_1011_SENSITIVITY_NAME: &str = "line-in-11/12-sensitivity";

impl LineoutCtl {
    // Enum order matches TC Near: index 0 = -10 dBV (Consumer), index 1 = +4 dBu (Professional).
    const NOMINAL_SIGNAL_LEVELS: [NominalSignalLevel; 2] = [
        NominalSignalLevel::Consumer,
        NominalSignalLevel::Professional,
    ];

    fn cache(&mut self, req: &FwReq, node: &FwNode, timeout_ms: u32) -> Result<(), Error> {
        let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
        debug!(params = ?self.0.data, ?res);
        res
    }

    fn load(&mut self, card_cntr: &mut CardCntr) -> Result<(), Error> {
        let labels =
            elements_to_str_vector(&Self::NOMINAL_SIGNAL_LEVELS, nominal_signal_level_to_str);

        let elem_id =
            ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, LINE_IN_45_SENSITIVITY_NAME, 0);
        card_cntr
            .add_enum_elems(&elem_id, 1, 1, &labels, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id =
            ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, LINE_IN_67_SENSITIVITY_NAME, 0);
        card_cntr
            .add_enum_elems(&elem_id, 1, 1, &labels, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id =
            ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, LINE_IN_89_SENSITIVITY_NAME, 0);
        card_cntr
            .add_enum_elems(&elem_id, 1, 1, &labels, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id =
            ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, LINE_IN_1011_SENSITIVITY_NAME, 0);
        card_cntr
            .add_enum_elems(&elem_id, 1, 1, &labels, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        Ok(())
    }

    fn read(&self, elem_id: &ElemId, elem_value: &mut ElemValue) -> Result<bool, Error> {
        match elem_id.name().as_str() {
            LINE_IN_45_SENSITIVITY_NAME => Self::read_as_index(elem_value, self.0.data.line_45),
            LINE_IN_67_SENSITIVITY_NAME => Self::read_as_index(elem_value, self.0.data.line_67),
            LINE_IN_89_SENSITIVITY_NAME => Self::read_as_index(elem_value, self.0.data.line_89),
            LINE_IN_1011_SENSITIVITY_NAME => Self::read_as_index(elem_value, self.0.data.line_1011),
            _ => Ok(false),
        }
    }

    fn read_as_index(elem_value: &mut ElemValue, level: NominalSignalLevel) -> Result<bool, Error> {
        let pos = Self::NOMINAL_SIGNAL_LEVELS
            .iter()
            .position(|l| level.eq(&l))
            .unwrap();
        elem_value.set_enum(&[pos as u32]);
        Ok(true)
    }

    fn write(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        elem_id: &ElemId,
        elem_value: &ElemValue,
        timeout_ms: u32,
    ) -> Result<bool, Error> {
        match elem_id.name().as_str() {
            LINE_IN_45_SENSITIVITY_NAME => {
                self.write_as_index(req, node, elem_value, timeout_ms, |data, level| {
                    data.line_45 = level
                })
            }
            LINE_IN_67_SENSITIVITY_NAME => {
                self.write_as_index(req, node, elem_value, timeout_ms, |data, level| {
                    data.line_67 = level
                })
            }
            LINE_IN_89_SENSITIVITY_NAME => {
                self.write_as_index(req, node, elem_value, timeout_ms, |data, level| {
                    data.line_89 = level
                })
            }
            LINE_IN_1011_SENSITIVITY_NAME => {
                self.write_as_index(req, node, elem_value, timeout_ms, |data, level| {
                    data.line_1011 = level
                })
            }
            _ => Ok(false),
        }
    }

    fn write_as_index<F>(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        elem_value: &ElemValue,
        timeout_ms: u32,
        cb: F,
    ) -> Result<bool, Error>
    where
        F: Fn(&mut StudioLineOutLevel, NominalSignalLevel),
    {
        let mut params = self.0.data.clone();
        let pos = elem_value.enumerated()[0] as usize;
        element_at_or_error(&Self::NOMINAL_SIGNAL_LEVELS, pos, "nominal level")
            .map(|&l| cb(&mut params, l))?;
        let res =
            Studiok48Protocol::update_partial_segment(req, node, &params, &mut self.0, timeout_ms);
        debug!(params = ?self.0.data, ?res);
        res.map(|_| true)
    }

    fn parse_notification(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        msg: u32,
        timeout_ms: u32,
    ) -> Result<(), Error> {
        if Studiok48Protocol::is_notified_segment(&self.0, msg) {
            let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
            debug!(params = ?self.0.data, ?res);
            res
        } else {
            Ok(())
        }
    }
}

#[derive(Default, Debug)]
struct RemoteCtl(Studiok48RemoteSegment, Vec<ElemId>);

const USER_ASSIGN_NAME: &str = "remote-user-assign";
const EFFECT_BUTTON_MODE_NAME: &str = "remote-effect-button-mode";
const FALLBACK_TO_MASTER_ENABLE_NAME: &str = "remote-fallback-to-master-enable";
const FALLBACK_TO_MASTER_DURATION_NAME: &str = "remote-fallback-to-master-duration";
const KNOB_PUSH_MODE_NAME: &str = "remote-knob-push-mode";

fn src_pair_mode_to_str(entry: &MonitorSrcPairMode) -> &'static str {
    match entry {
        MonitorSrcPairMode::Inactive => "Inactive",
        MonitorSrcPairMode::Active => "Active",
        MonitorSrcPairMode::Fixed => "Fixed",
    }
}

impl RemoteCtl {
    const EFFECT_BUTTON_MODES: [RemoteEffectButtonMode; 2] =
        [RemoteEffectButtonMode::Reverb, RemoteEffectButtonMode::Midi];

    /// TC Near Remote fallback times (wire: milliseconds). "Never" is [`FALLBACK_TO_MASTER_ENABLE_NAME`].
    const FALLBACK_DURATION_LABELS: [&'static str; 9] = [
        "1.0 s", "1.5 s", "2.0 s", "2.5 s", "3.0 s", "4.0 s", "5.0 s", "7.5 s", "10.0 s",
    ];
    const FALLBACK_DURATIONS_MS: [u32; 9] = [1000, 1500, 2000, 2500, 3000, 4000, 5000, 7500, 10000];

    fn fallback_duration_ms_to_index(ms: u32) -> u32 {
        if let Some(pos) = Self::FALLBACK_DURATIONS_MS.iter().position(|&d| d == ms) {
            return pos as u32;
        }
        // Firmware may hold values outside the TC Near preset list; pick the nearest label.
        Self::FALLBACK_DURATIONS_MS
            .iter()
            .enumerate()
            .min_by_key(|(_, &d)| ms.abs_diff(d))
            .map(|(i, _)| i as u32)
            .unwrap_or(0)
    }

    const KNOB_PUSH_MODES: [KnobPushMode; 4] = [
        KnobPushMode::Pan,
        KnobPushMode::GainToReverb,
        KnobPushMode::GainToAux0,
        KnobPushMode::GainToAux1,
    ];

    fn cache(&mut self, req: &FwReq, node: &FwNode, timeout_ms: u32) -> Result<(), Error> {
        let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
        debug!(params = ?self.0.data, ?res);
        res
    }

    fn load(&mut self, card_cntr: &mut CardCntr) -> Result<(), Error> {
        load_prog::<Studiok48Protocol, StudioRemote>(card_cntr)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let labels =
            elements_to_string_vector(&MixerStateCtl::SRC_PAIR_ENTRIES, mixer_src_entry_to_string);
        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, USER_ASSIGN_NAME, 0);
        card_cntr
            .add_enum_elems(
                &elem_id,
                1,
                STUDIO_REMOTE_USER_ASSIGN_COUNT,
                &labels,
                None,
                true,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let labels = elements_to_str_vector(&Self::EFFECT_BUTTON_MODES, effect_button_mode_to_str);
        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, EFFECT_BUTTON_MODE_NAME, 0);
        card_cntr
            .add_enum_elems(&elem_id, 1, 1, &labels, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id = ElemId::new_by_name(
            ElemIfaceType::Mixer,
            0,
            0,
            FALLBACK_TO_MASTER_ENABLE_NAME,
            0,
        );
        card_cntr
            .add_bool_elems(&elem_id, 1, 1, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id = ElemId::new_by_name(
            ElemIfaceType::Mixer,
            0,
            0,
            FALLBACK_TO_MASTER_DURATION_NAME,
            0,
        );
        card_cntr
            .add_enum_elems(&elem_id, 1, 1, &Self::FALLBACK_DURATION_LABELS, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let labels = elements_to_str_vector(&Self::KNOB_PUSH_MODES, knob_push_mode_to_str);
        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, KNOB_PUSH_MODE_NAME, 0);
        card_cntr
            .add_enum_elems(&elem_id, 1, 1, &labels, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        Ok(())
    }

    fn read(&mut self, elem_id: &ElemId, elem_value: &mut ElemValue) -> Result<bool, Error> {
        match elem_id.name().as_str() {
            USER_ASSIGN_NAME => {
                let params = &self.0.data;
                let vals: Vec<u32> = params
                    .user_assigns
                    .iter()
                    .map(|assign| {
                        src_index_in(
                            assign,
                            &MixerStateCtl::SRC_PAIR_ENTRIES,
                            "user assignment source",
                        )
                    })
                    .collect::<Result<_, _>>()?;
                elem_value.set_enum(&vals);
                Ok(true)
            }
            EFFECT_BUTTON_MODE_NAME => {
                let params = &self.0.data;
                let pos = Self::EFFECT_BUTTON_MODES
                    .iter()
                    .position(|m| params.effect_button_mode.eq(m))
                    .unwrap();
                elem_value.set_enum(&[pos as u32]);
                Ok(true)
            }
            FALLBACK_TO_MASTER_ENABLE_NAME => {
                let params = &self.0.data;
                elem_value.set_bool(&[params.fallback_to_master_enable]);
                Ok(true)
            }
            FALLBACK_TO_MASTER_DURATION_NAME => {
                let params = &self.0.data;
                let pos = Self::fallback_duration_ms_to_index(params.fallback_to_master_duration);
                elem_value.set_enum(&[pos]);
                Ok(true)
            }
            KNOB_PUSH_MODE_NAME => {
                let params = &self.0.data;
                let pos = Self::KNOB_PUSH_MODES
                    .iter()
                    .position(|m| params.knob_push_mode.eq(m))
                    .unwrap();
                elem_value.set_enum(&[pos as u32]);
                Ok(true)
            }
            _ => read_prog::<Studiok48Protocol, StudioRemote>(&self.0, elem_id, elem_value),
        }
    }

    fn write(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        elem_id: &ElemId,
        elem_value: &ElemValue,
        timeout_ms: u32,
    ) -> Result<bool, Error> {
        match elem_id.name().as_str() {
            USER_ASSIGN_NAME => {
                let mut params = self.0.data.clone();
                params
                    .user_assigns
                    .iter_mut()
                    .zip(elem_value.enumerated())
                    .try_for_each(|(assign, &val)| {
                        element_at_or_error(
                            &MixerStateCtl::SRC_PAIR_ENTRIES,
                            val as usize,
                            "source of user assignment",
                        )
                        .map(|&s| *assign = s)
                    })?;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            EFFECT_BUTTON_MODE_NAME => {
                let mut params = self.0.data.clone();
                let pos = elem_value.enumerated()[0] as usize;
                element_at_or_error(&Self::EFFECT_BUTTON_MODES, pos, "effect button mode")
                    .map(|&m| params.effect_button_mode = m)?;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            FALLBACK_TO_MASTER_ENABLE_NAME => {
                let mut params = self.0.data.clone();
                params.fallback_to_master_enable = elem_value.boolean()[0];
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            FALLBACK_TO_MASTER_DURATION_NAME => {
                let mut params = self.0.data.clone();
                let pos = elem_value.enumerated()[0] as usize;
                element_at_or_error(&Self::FALLBACK_DURATIONS_MS, pos, "fallback duration")
                    .map(|&ms| params.fallback_to_master_duration = ms)?;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            KNOB_PUSH_MODE_NAME => {
                let mut params = self.0.data.clone();
                let pos = elem_value.enumerated()[0] as usize;
                element_at_or_error(&Self::KNOB_PUSH_MODES, pos, "knob push mode")
                    .map(|&m| params.knob_push_mode = m)?;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            _ => write_prog::<Studiok48Protocol, StudioRemote>(
                &mut self.0,
                req,
                node,
                elem_id,
                elem_value,
                timeout_ms,
            ),
        }
    }

    fn parse_notification(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        msg: u32,
        timeout_ms: u32,
    ) -> Result<(), Error> {
        if Studiok48Protocol::is_notified_segment(&self.0, msg) {
            let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
            debug!(params = ?self.0.data, ?res);
            res
        } else {
            Ok(())
        }
    }
}

#[derive(Default, Debug)]
struct RemoteMeterCtl(Studiok48RemoteMeterSegment);

impl RemoteMeterCtl {
    fn cache(&mut self, req: &FwReq, node: &FwNode, timeout_ms: u32) -> Result<(), Error> {
        let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
        debug!(params = ?self.0.data, ?res);
        res
    }

    fn parse_notification(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        msg: u32,
        timeout_ms: u32,
    ) -> Result<(), Error> {
        if Studiok48Protocol::is_notified_segment(&self.0, msg) {
            self.cache(req, node, timeout_ms)
        } else {
            Ok(())
        }
    }
}

#[derive(Default, Debug)]
struct ConfigCtl(Studiok48ConfigSegment, Vec<ElemId>);

fn opt_iface_mode_to_str(mode: &OptIfaceMode) -> &'static str {
    match mode {
        OptIfaceMode::Adat => "ADAT",
        OptIfaceMode::Spdif => "S/PDIF",
    }
}

fn standalone_clk_src_to_str(src: &StudioStandaloneClkSrc) -> &'static str {
    match src {
        StudioStandaloneClkSrc::Adat => "ADAT",
        StudioStandaloneClkSrc::SpdifOnOpt01 => "S/PDIF-opt-1/2",
        StudioStandaloneClkSrc::SpdifOnOpt23 => "S/PDIF-opt-3/4",
        StudioStandaloneClkSrc::SpdifOnCoax => "S/PDIF-coax",
        StudioStandaloneClkSrc::WordClock => "Word-clock",
        StudioStandaloneClkSrc::Internal => "Internal",
    }
}

fn effect_button_mode_to_str(mode: &RemoteEffectButtonMode) -> &'static str {
    match mode {
        RemoteEffectButtonMode::Reverb => "Reverb",
        RemoteEffectButtonMode::Midi => "Midi",
    }
}

fn knob_push_mode_to_str(mode: &KnobPushMode) -> &'static str {
    match mode {
        KnobPushMode::Pan => "Pan",
        KnobPushMode::GainToReverb => "Reverb",
        KnobPushMode::GainToAux0 => "Aux-1/2",
        KnobPushMode::GainToAux1 => "Aux-3/4",
    }
}

const OPT_IFACE_MODE_NAME: &str = "opt-iface-mode";
const STANDALONE_CLK_SRC_NAME: &str = "standalone-clock-source";
const CLOCK_RECOVERY_NAME: &str = "clock-recovery";

impl ConfigCtl {
    const OPT_IFACE_MODES: [OptIfaceMode; 2] = [OptIfaceMode::Adat, OptIfaceMode::Spdif];

    const STANDALONE_CLK_SRCS: [StudioStandaloneClkSrc; 6] = [
        StudioStandaloneClkSrc::Adat,
        StudioStandaloneClkSrc::SpdifOnOpt01,
        StudioStandaloneClkSrc::SpdifOnOpt23,
        StudioStandaloneClkSrc::SpdifOnCoax,
        StudioStandaloneClkSrc::WordClock,
        StudioStandaloneClkSrc::Internal,
    ];

    fn cache(&mut self, req: &FwReq, node: &FwNode, timeout_ms: u32) -> Result<(), Error> {
        let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
        debug!(params = ?self.0.data, ?res);
        res
    }

    fn load(&mut self, card_cntr: &mut CardCntr) -> Result<(), Error> {
        load_standalone_rate::<Studiok48Protocol, StudioConfig>(card_cntr)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;
        load_midi_sender::<Studiok48Protocol, StudioConfig>(card_cntr)?;

        let labels = elements_to_str_vector(&Self::OPT_IFACE_MODES, opt_iface_mode_to_str);
        let elem_id = ElemId::new_by_name(ElemIfaceType::Card, 0, 0, OPT_IFACE_MODE_NAME, 0);
        let _ = card_cntr.add_enum_elems(&elem_id, 1, 1, &labels, None, true)?;

        let labels = elements_to_str_vector(&Self::STANDALONE_CLK_SRCS, standalone_clk_src_to_str);
        let elem_id = ElemId::new_by_name(ElemIfaceType::Card, 0, 0, STANDALONE_CLK_SRC_NAME, 0);
        let _ = card_cntr.add_enum_elems(&elem_id, 1, 1, &labels, None, true)?;

        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, CLOCK_RECOVERY_NAME, 0);
        let _ = card_cntr.add_bool_elems(&elem_id, 1, 1, true)?;

        Ok(())
    }

    fn read(&mut self, elem_id: &ElemId, elem_value: &mut ElemValue) -> Result<bool, Error> {
        if read_standalone_rate::<Studiok48Protocol, StudioConfig>(&self.0, elem_id, elem_value)? {
            Ok(true)
        } else if read_midi_sender::<Studiok48Protocol, StudioConfig>(&self.0, elem_id, elem_value)?
        {
            Ok(true)
        } else {
            match elem_id.name().as_str() {
                OPT_IFACE_MODE_NAME => {
                    let params = &self.0.data;
                    let pos = Self::OPT_IFACE_MODES
                        .iter()
                        .position(|m| params.opt_iface_mode.eq(m))
                        .unwrap();
                    elem_value.set_enum(&[pos as u32]);
                    Ok(true)
                }
                STANDALONE_CLK_SRC_NAME => {
                    let params = &self.0.data;
                    let pos = Self::STANDALONE_CLK_SRCS
                        .iter()
                        .position(|s| params.standalone_src.eq(s))
                        .unwrap();
                    elem_value.set_enum(&[pos as u32]);
                    Ok(true)
                }
                CLOCK_RECOVERY_NAME => {
                    let params = &self.0.data;
                    elem_value.set_bool(&[params.clock_recovery]);
                    Ok(true)
                }
                _ => Ok(false),
            }
        }
    }

    fn write(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        elem_id: &ElemId,
        elem_value: &ElemValue,
        timeout_ms: u32,
    ) -> Result<bool, Error> {
        if write_standalone_rate::<Studiok48Protocol, StudioConfig>(
            &mut self.0,
            req,
            node,
            elem_id,
            elem_value,
            timeout_ms,
        )? {
            Ok(true)
        } else if write_midi_sender::<Studiok48Protocol, StudioConfig>(
            &mut self.0,
            req,
            node,
            elem_id,
            elem_value,
            timeout_ms,
        )? {
            Ok(true)
        } else {
            match elem_id.name().as_str() {
                OPT_IFACE_MODE_NAME => {
                    let mut params = self.0.data.clone();
                    let pos = elem_value.enumerated()[0] as usize;
                    element_at_or_error(&Self::OPT_IFACE_MODES, pos, "optical interface mode")
                        .map(|&m| params.opt_iface_mode = m)?;
                    let res = Studiok48Protocol::update_partial_segment(
                        req,
                        node,
                        &params,
                        &mut self.0,
                        timeout_ms,
                    );
                    debug!(params = ?self.0.data, ?res);
                    res.map(|_| true)
                }
                STANDALONE_CLK_SRC_NAME => {
                    let mut params = self.0.data.clone();
                    let pos = elem_value.enumerated()[0] as usize;
                    element_at_or_error(&Self::STANDALONE_CLK_SRCS, pos, "standalone clock source")
                        .map(|&s| params.standalone_src = s)?;
                    let res = Studiok48Protocol::update_partial_segment(
                        req,
                        node,
                        &params,
                        &mut self.0,
                        timeout_ms,
                    );
                    debug!(params = ?self.0.data, ?res);
                    res.map(|_| true)
                }
                CLOCK_RECOVERY_NAME => {
                    let mut params = self.0.data.clone();
                    params.clock_recovery = elem_value.boolean()[0];
                    let res = Studiok48Protocol::update_partial_segment(
                        req,
                        node,
                        &params,
                        &mut self.0,
                        timeout_ms,
                    );
                    debug!(params = ?self.0.data, ?res);
                    res.map(|_| true)
                }
                _ => Ok(false),
            }
        }
    }

    fn parse_notification(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        msg: u32,
        timeout_ms: u32,
    ) -> Result<(), Error> {
        if Studiok48Protocol::is_notified_segment(&self.0, msg) {
            let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
            debug!(params = ?self.0.data, ?res);
            res
        } else {
            Ok(())
        }
    }
}

#[derive(Default, Debug)]
struct MixerStateCtl(Studiok48MixerStateSegment, Vec<ElemId>);

const SRC_PAIR_MODE_NAME: &str = "mixer-input-mode";
const SRC_ENTRY_NAME: &str = "mixer-input-source";
const SRC_STEREO_LINK_NAME: &str = "mixer-input-stereo-link";
const SRC_GAIN_NAME: &str = "mixer-input-gain";
const SRC_PAN_NAME: &str = "mixer-input-pan";
const REVERB_SRC_GAIN_NAME: &str = "reverb-input-gain";
const AUX01_SRC_GAIN_NAME: &str = "aux-1/2-input-gain";
const AUX23_SRC_GAIN_NAME: &str = "aux-3/4-input-gain";
const SRC_MUTE_NAME: &str = "mixer-input-mute";

const OUT_DIM_NAME: &str = "mixer-output-dim";
const OUT_VOL_NAME: &str = "mixer-output-volume";
const OUT_DIM_VOL_NAME: &str = "mixer-output-dim-volume";
const REVERB_RETURN_MUTE_NAME: &str = "reverb-return-mute";
const REVERB_RETURN_GAIN_NAME: &str = "reverb-return-gain";

const POST_FADER_NAME: &str = "mixer-post-fader";

const CH_STRIP_AS_PLUGIN_NAME: &str = "channel-strip-as-plugin";
const CH_STRIP_SRC_NAME: &str = "channel-strip-source";
const CH_STRIP_23_AT_MID_RATE: &str = "channel-strip-3/4-at-mid-rate";

const MIXER_ENABLE_NAME: &str = "mixer-direct-monitoring";

const MIXER_INPUT_METER_NAME: &str = "mixer-input-meter";
const MIXER_OUTPUT_METER_NAME: &str = "mixer-output-meter";
const AUX_OUTPUT_METER_NAME: &str = "aux-output-meter";

fn mixer_monitor_src_pairs_iter(state: &StudioMixerState) -> impl Iterator<Item = &MonitorSrcPair> {
    state.src_pairs.iter()
}

fn mixer_monitor_src_pairs_iter_mut(
    state: &mut StudioMixerState,
) -> impl Iterator<Item = &mut MonitorSrcPair> {
    state.src_pairs.iter_mut()
}

fn mixer_monitor_src_params_iter(
    state: &StudioMixerState,
) -> impl Iterator<Item = &MonitorSrcParam> {
    mixer_monitor_src_pairs_iter(state).flat_map(|pair| pair.params.iter())
}

fn mixer_monitor_src_params_iter_mut(
    state: &mut StudioMixerState,
) -> impl Iterator<Item = &mut MonitorSrcParam> {
    mixer_monitor_src_pairs_iter_mut(state).flat_map(|pair| pair.params.iter_mut())
}

impl MixerStateCtl {
    const SRC_PAIR_MODES: [MonitorSrcPairMode; 3] = [
        MonitorSrcPairMode::Inactive,
        MonitorSrcPairMode::Active,
        MonitorSrcPairMode::Fixed,
    ];

    /// Accept unchanged Fixed entries; reject only transitions into or out of Fixed.
    fn validate_src_pair_mode_write(
        current: MonitorSrcPairMode,
        requested: MonitorSrcPairMode,
        pos: usize,
    ) -> Result<(), Error> {
        if requested == MonitorSrcPairMode::Fixed && current != MonitorSrcPairMode::Fixed {
            let msg = format!("The fixed mode is not newly available: {}", pos);
            Err(Error::new(FileError::Inval, &msg))
        } else if current == MonitorSrcPairMode::Fixed && requested != MonitorSrcPairMode::Fixed {
            let msg = format!("The source of mixer is immutable: {}", pos);
            Err(Error::new(FileError::Inval, &msg))
        } else {
            Ok(())
        }
    }

    const SRC_PAIR_ENTRIES: [MixerSrcEntry; 53] = [
        MixerSrcEntry::Unused,
        MixerSrcEntry::Analog(0),
        MixerSrcEntry::Analog(1),
        MixerSrcEntry::Analog(2),
        MixerSrcEntry::Analog(3),
        MixerSrcEntry::Analog(4),
        MixerSrcEntry::Analog(5),
        MixerSrcEntry::Analog(6),
        MixerSrcEntry::Analog(7),
        MixerSrcEntry::Analog(8),
        MixerSrcEntry::Analog(9),
        MixerSrcEntry::Analog(10),
        MixerSrcEntry::Analog(11),
        MixerSrcEntry::Spdif(0),
        MixerSrcEntry::Spdif(1),
        MixerSrcEntry::Adat(0),
        MixerSrcEntry::Adat(1),
        MixerSrcEntry::Adat(2),
        MixerSrcEntry::Adat(3),
        MixerSrcEntry::Adat(4),
        MixerSrcEntry::Adat(5),
        MixerSrcEntry::Adat(6),
        MixerSrcEntry::Adat(7),
        MixerSrcEntry::StreamA(0),
        MixerSrcEntry::StreamA(1),
        MixerSrcEntry::StreamA(2),
        MixerSrcEntry::StreamA(3),
        MixerSrcEntry::StreamA(4),
        MixerSrcEntry::StreamA(5),
        MixerSrcEntry::StreamA(6),
        MixerSrcEntry::StreamA(7),
        MixerSrcEntry::StreamA(8),
        MixerSrcEntry::StreamA(9),
        MixerSrcEntry::StreamA(10),
        MixerSrcEntry::StreamA(11),
        MixerSrcEntry::StreamA(12),
        MixerSrcEntry::StreamA(13),
        MixerSrcEntry::StreamA(14),
        MixerSrcEntry::StreamA(15),
        MixerSrcEntry::StreamB(0),
        MixerSrcEntry::StreamB(1),
        MixerSrcEntry::StreamB(2),
        MixerSrcEntry::StreamB(3),
        MixerSrcEntry::StreamB(4),
        MixerSrcEntry::StreamB(5),
        MixerSrcEntry::StreamB(6),
        MixerSrcEntry::StreamB(7),
        MixerSrcEntry::StreamB(8),
        MixerSrcEntry::StreamB(9),
        MixerSrcEntry::StreamB(10),
        MixerSrcEntry::StreamB(11),
        MixerSrcEntry::StreamB(12),
        MixerSrcEntry::StreamB(13),
    ];

    /// The channel strip effect can also be inserted on mixer output buses:
    /// M.Mix (2), auxiliary mixers (4), and reverb returns (2).
    const CH_STRIP_SRC_ENTRIES: [MixerSrcEntry; 61] = {
        let mut entries = [MixerSrcEntry::Unused; 61];
        let mut i = 0;
        while i < Self::SRC_PAIR_ENTRIES.len() {
            entries[i] = Self::SRC_PAIR_ENTRIES[i];
            i += 1;
        }
        let mut ch = 0;
        while ch < 8 {
            entries[53 + ch] = MixerSrcEntry::Mixer(ch);
            ch += 1;
        }
        entries
    };

    const OUT_LABELS: [&'static str; 3] = ["Main-1/2", "Aux-1/2", "Aux-3/4"];
    const SEND_TARGET_LABELS: [&'static str; 3] = ["Reverb-1/2", "Aux-1/2", "Aux-3/4"];

    const LEVEL_MIN: i32 = -1000;
    const LEVEL_MAX: i32 = 0;
    const LEVEL_STEP: i32 = 1;
    const LEVEL_TLV: DbInterval = DbInterval {
        min: -7200,
        max: 0,
        linear: false,
        mute_avail: false,
    };

    const PAN_MIN: i32 = -50;
    const PAN_MAX: i32 = 50;
    const PAN_STEP: i32 = 1;

    fn cache(&mut self, req: &FwReq, node: &FwNode, timeout_ms: u32) -> Result<(), Error> {
        let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
        debug!(params = ?self.0.data, ?res);
        res
    }

    fn load(&mut self, card_cntr: &mut CardCntr) -> Result<(), Error> {
        let pair_labels = generate_channel_pair_labels("Mixer-source", self.0.data.src_pairs.len());
        let item_labels = elements_to_str_vector(&Self::SRC_PAIR_MODES, src_pair_mode_to_str);
        self.state_add_elem_enum(
            card_cntr,
            SRC_PAIR_MODE_NAME,
            1,
            pair_labels.len(),
            &item_labels,
        )?;
        self.state_add_elem_bool(card_cntr, SRC_STEREO_LINK_NAME, 1, pair_labels.len())?;

        let ch_labels = generate_channel_labels("Mixer-source", self.0.data.src_pairs.len() * 2);
        let item_labels =
            elements_to_string_vector(&Self::SRC_PAIR_ENTRIES, mixer_src_entry_to_string);
        let strip_item_labels =
            elements_to_string_vector(&Self::CH_STRIP_SRC_ENTRIES, mixer_src_entry_to_string);
        self.state_add_elem_enum(card_cntr, SRC_ENTRY_NAME, 1, ch_labels.len(), &item_labels)?;
        self.state_add_elem_level(card_cntr, SRC_GAIN_NAME, 1, ch_labels.len())?;
        self.state_add_elem_pan(card_cntr, SRC_PAN_NAME, 1, ch_labels.len())?;
        self.state_add_elem_level(card_cntr, REVERB_SRC_GAIN_NAME, 1, ch_labels.len())?;
        self.state_add_elem_level(card_cntr, AUX01_SRC_GAIN_NAME, 1, ch_labels.len())?;
        self.state_add_elem_level(card_cntr, AUX23_SRC_GAIN_NAME, 1, ch_labels.len())?;
        self.state_add_elem_bool(card_cntr, SRC_MUTE_NAME, 1, pair_labels.len())?;

        let labels = &Self::OUT_LABELS;
        self.state_add_elem_bool(card_cntr, REVERB_RETURN_MUTE_NAME, 1, labels.len())?;
        self.state_add_elem_level(card_cntr, REVERB_RETURN_GAIN_NAME, 1, labels.len())?;
        self.state_add_elem_bool(card_cntr, OUT_DIM_NAME, 1, labels.len())?;
        self.state_add_elem_level(card_cntr, OUT_VOL_NAME, 1, labels.len())?;
        self.state_add_elem_level(card_cntr, OUT_DIM_VOL_NAME, 1, labels.len())?;

        let labels = &Self::SEND_TARGET_LABELS;
        self.state_add_elem_bool(card_cntr, POST_FADER_NAME, 1, labels.len())?;

        let labels = generate_channel_pair_labels("Channel-strip", 2);
        self.state_add_elem_bool(card_cntr, CH_STRIP_AS_PLUGIN_NAME, 1, labels.len())?;
        let labels = generate_channel_labels("Channel-strip", 4);
        self.state_add_elem_enum(
            card_cntr,
            CH_STRIP_SRC_NAME,
            1,
            labels.len(),
            &strip_item_labels,
        )?;
        self.state_add_elem_bool(card_cntr, CH_STRIP_23_AT_MID_RATE, 1, 1)?;

        self.state_add_elem_bool(card_cntr, MIXER_ENABLE_NAME, 1, 1)?;

        Ok(())
    }

    fn state_add_elem_enum<T: AsRef<str>>(
        &mut self,
        card_cntr: &mut CardCntr,
        name: &str,
        count: usize,
        value_count: usize,
        labels: &[T],
    ) -> Result<(), Error> {
        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, name, 0);
        card_cntr
            .add_enum_elems(&elem_id, count, value_count, &labels, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))
    }

    fn state_add_elem_bool(
        &mut self,
        card_cntr: &mut CardCntr,
        name: &str,
        count: usize,
        value_count: usize,
    ) -> Result<(), Error> {
        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, name, 0);
        card_cntr
            .add_bool_elems(&elem_id, count, value_count, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))
    }

    fn state_add_elem_level(
        &mut self,
        card_cntr: &mut CardCntr,
        name: &str,
        count: usize,
        value_count: usize,
    ) -> Result<(), Error> {
        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, name, 0);
        card_cntr
            .add_int_elems(
                &elem_id,
                count,
                Self::LEVEL_MIN,
                Self::LEVEL_MAX,
                Self::LEVEL_STEP,
                value_count,
                Some(&Into::<Vec<u32>>::into(Self::LEVEL_TLV)),
                true,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))
    }

    fn state_add_elem_pan(
        &mut self,
        card_cntr: &mut CardCntr,
        name: &str,
        count: usize,
        value_count: usize,
    ) -> Result<(), Error> {
        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, name, 0);
        card_cntr
            .add_int_elems(
                &elem_id,
                count,
                Self::PAN_MIN,
                Self::PAN_MAX,
                Self::PAN_STEP,
                value_count,
                None,
                true,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))
    }

    fn read(&mut self, elem_id: &ElemId, elem_value: &mut ElemValue) -> Result<bool, Error> {
        match elem_id.name().as_str() {
            SRC_PAIR_MODE_NAME => {
                let params = &self.0.data;
                let vals: Vec<u32> = mixer_monitor_src_pairs_iter(&params)
                    .map(|pair| {
                        let pos = Self::SRC_PAIR_MODES
                            .iter()
                            .position(|m| pair.mode.eq(m))
                            .unwrap();
                        pos as u32
                    })
                    .collect();
                elem_value.set_enum(&vals);
                Ok(true)
            }
            SRC_STEREO_LINK_NAME => {
                let params = &self.0.data;
                let vals: Vec<bool> = mixer_monitor_src_pairs_iter(&params)
                    .map(|pair| pair.stereo_link)
                    .collect();
                elem_value.set_bool(&vals);
                Ok(true)
            }
            SRC_ENTRY_NAME => {
                let vals: Vec<u32> = mixer_monitor_src_params_iter(&self.0.data)
                    .map(|param| src_index_in(&param.src, &Self::SRC_PAIR_ENTRIES, "mixer source"))
                    .collect::<Result<_, _>>()?;
                elem_value.set_enum(&vals);
                Ok(true)
            }
            SRC_GAIN_NAME => {
                let vals: Vec<i32> = mixer_monitor_src_params_iter(&self.0.data)
                    .map(|param| param.gain_to_main)
                    .collect();
                elem_value.set_int(&vals);
                Ok(true)
            }
            SRC_PAN_NAME => {
                let vals: Vec<i32> = mixer_monitor_src_params_iter(&self.0.data)
                    .map(|param| param.pan_to_main)
                    .collect();
                elem_value.set_int(&vals);
                Ok(true)
            }
            REVERB_SRC_GAIN_NAME => {
                let vals: Vec<i32> = mixer_monitor_src_params_iter(&self.0.data)
                    .map(|param| param.gain_to_reverb)
                    .collect();
                elem_value.set_int(&vals);
                Ok(true)
            }
            AUX01_SRC_GAIN_NAME => {
                let vals: Vec<i32> = mixer_monitor_src_params_iter(&self.0.data)
                    .map(|param| param.gain_to_aux0)
                    .collect();
                elem_value.set_int(&vals);
                Ok(true)
            }
            AUX23_SRC_GAIN_NAME => {
                let vals: Vec<i32> = mixer_monitor_src_params_iter(&self.0.data)
                    .map(|param| param.gain_to_aux1)
                    .collect();
                elem_value.set_int(&vals);
                Ok(true)
            }
            SRC_MUTE_NAME => {
                elem_value.set_bool(&self.0.data.mutes);
                Ok(true)
            }
            OUT_DIM_NAME => {
                let vals: Vec<bool> = self
                    .0
                    .data
                    .mixer_out
                    .iter()
                    .map(|pair| pair.dim_enabled)
                    .collect();
                elem_value.set_bool(&vals);
                Ok(true)
            }
            OUT_VOL_NAME => {
                let vals: Vec<i32> = self.0.data.mixer_out.iter().map(|pair| pair.vol).collect();
                elem_value.set_int(&vals);
                Ok(true)
            }
            OUT_DIM_VOL_NAME => {
                let vals: Vec<i32> = self
                    .0
                    .data
                    .mixer_out
                    .iter()
                    .map(|pair| pair.dim_vol)
                    .collect();
                elem_value.set_int(&vals);
                Ok(true)
            }
            REVERB_RETURN_MUTE_NAME => {
                elem_value.set_bool(&self.0.data.reverb_return_mute);
                Ok(true)
            }
            REVERB_RETURN_GAIN_NAME => {
                elem_value.set_int(&self.0.data.reverb_return_gain);
                Ok(true)
            }
            POST_FADER_NAME => {
                elem_value.set_bool(&self.0.data.post_fader);
                Ok(true)
            }
            CH_STRIP_AS_PLUGIN_NAME => {
                elem_value.set_bool(&self.0.data.ch_strip_as_plugin);
                Ok(true)
            }
            CH_STRIP_SRC_NAME => {
                let params = &self.0.data;
                let vals: Vec<u32> = params
                    .ch_strip_src
                    .iter()
                    .map(|src| {
                        src_index_in(src, &Self::CH_STRIP_SRC_ENTRIES, "channel strip source")
                    })
                    .collect::<Result<_, _>>()?;
                elem_value.set_enum(&vals);
                Ok(true)
            }
            CH_STRIP_23_AT_MID_RATE => {
                elem_value.set_bool(&[self.0.data.ch_strip_23_at_mid_rate]);
                Ok(true)
            }
            MIXER_ENABLE_NAME => {
                elem_value.set_bool(&[self.0.data.enabled]);
                Ok(true)
            }
            _ => Ok(false),
        }
    }

    fn write(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        elem_id: &ElemId,
        elem_value: &ElemValue,
        timeout_ms: u32,
    ) -> Result<bool, Error> {
        match elem_id.name().as_str() {
            SRC_PAIR_MODE_NAME => {
                let mut params = self.0.data.clone();
                mixer_monitor_src_pairs_iter_mut(&mut params)
                    .zip(elem_value.enumerated())
                    .try_for_each(|(pair, &val)| {
                        let pos = val as usize;
                        let mode =
                            *element_at_or_error(&Self::SRC_PAIR_MODES, pos, "mixer source pair")?;
                        // The UI writes the whole pair-mode array; unchanged Fixed
                        // pairs must be accepted, only changing them is forbidden.
                        Self::validate_src_pair_mode_write(pair.mode, mode, pos).map(|_| {
                            pair.mode = mode;
                        })
                    })?;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            SRC_ENTRY_NAME => {
                let mut params = self.0.data.clone();
                mixer_monitor_src_params_iter_mut(&mut params)
                    .zip(elem_value.enumerated())
                    .try_for_each(|(entry, &val)| {
                        let pos = val as usize;
                        element_at_or_error(&Self::SRC_PAIR_ENTRIES, pos, "mixer source entry")
                            .map(|&s| entry.src = s)
                    })?;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            SRC_STEREO_LINK_NAME => {
                let mut params = self.0.data.clone();
                mixer_monitor_src_pairs_iter_mut(&mut params)
                    .zip(elem_value.boolean())
                    .for_each(|(pair, val)| pair.stereo_link = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            SRC_GAIN_NAME => {
                let mut params = self.0.data.clone();
                mixer_monitor_src_params_iter_mut(&mut params)
                    .zip(elem_value.int())
                    .for_each(|(entry, &val)| entry.gain_to_main = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            SRC_PAN_NAME => {
                let mut params = self.0.data.clone();
                mixer_monitor_src_params_iter_mut(&mut params)
                    .zip(elem_value.int())
                    .for_each(|(entry, &val)| entry.pan_to_main = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            REVERB_SRC_GAIN_NAME => {
                let mut params = self.0.data.clone();
                mixer_monitor_src_params_iter_mut(&mut params)
                    .zip(elem_value.int())
                    .for_each(|(entry, &val)| entry.gain_to_reverb = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            AUX01_SRC_GAIN_NAME => {
                let mut params = self.0.data.clone();
                mixer_monitor_src_params_iter_mut(&mut params)
                    .zip(elem_value.int())
                    .for_each(|(entry, &val)| entry.gain_to_aux0 = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            AUX23_SRC_GAIN_NAME => {
                let mut params = self.0.data.clone();
                mixer_monitor_src_params_iter_mut(&mut params)
                    .zip(elem_value.int())
                    .for_each(|(entry, &val)| entry.gain_to_aux1 = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            SRC_MUTE_NAME => {
                let mut params = self.0.data.clone();
                params
                    .mutes
                    .iter_mut()
                    .zip(elem_value.boolean())
                    .for_each(|(d, s)| *d = s);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_DIM_NAME => {
                let mut params = self.0.data.clone();
                params
                    .mixer_out
                    .iter_mut()
                    .zip(elem_value.boolean())
                    .for_each(|(pair, val)| pair.dim_enabled = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_VOL_NAME => {
                let mut params = self.0.data.clone();
                params
                    .mixer_out
                    .iter_mut()
                    .zip(elem_value.int())
                    .for_each(|(pair, &val)| pair.vol = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_DIM_VOL_NAME => {
                let mut params = self.0.data.clone();
                params
                    .mixer_out
                    .iter_mut()
                    .zip(elem_value.int())
                    .for_each(|(pair, &val)| pair.dim_vol = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            REVERB_RETURN_MUTE_NAME => {
                let mut params = self.0.data.clone();
                params
                    .reverb_return_mute
                    .iter_mut()
                    .zip(elem_value.boolean())
                    .for_each(|(d, s)| *d = s);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            REVERB_RETURN_GAIN_NAME => {
                let mut params = self.0.data.clone();
                params
                    .reverb_return_gain
                    .iter_mut()
                    .zip(elem_value.int())
                    .for_each(|(d, s)| *d = *s);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            CH_STRIP_AS_PLUGIN_NAME => {
                let mut params = self.0.data.clone();
                params
                    .ch_strip_as_plugin
                    .iter_mut()
                    .zip(elem_value.boolean())
                    .for_each(|(d, s)| *d = s);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            CH_STRIP_SRC_NAME => {
                let mut params = self.0.data.clone();
                params
                    .ch_strip_src
                    .iter_mut()
                    .zip(elem_value.enumerated())
                    .try_for_each(|(src, &val)| {
                        let pos = val as usize;
                        element_at_or_error(&Self::CH_STRIP_SRC_ENTRIES, pos, "ch strip source")
                            .map(|&s| *src = s)
                    })?;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            CH_STRIP_23_AT_MID_RATE => {
                let mut params = self.0.data.clone();
                params.ch_strip_23_at_mid_rate = elem_value.boolean()[0];
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            POST_FADER_NAME => {
                let mut params = self.0.data.clone();
                params
                    .post_fader
                    .iter_mut()
                    .zip(elem_value.boolean())
                    .for_each(|(d, s)| *d = s);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            MIXER_ENABLE_NAME => {
                let mut params = self.0.data.clone();
                params.enabled = elem_value.boolean()[0];
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            _ => Ok(false),
        }
    }

    fn parse_notification(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        msg: u32,
        timeout_ms: u32,
    ) -> Result<(), Error> {
        if Studiok48Protocol::is_notified_segment(&self.0, msg) {
            let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
            debug!(params = ?self.0.data, ?res);
            res
        } else {
            Ok(())
        }
    }
}

#[derive(Default, Debug)]
struct MixerMeterCtl(Studiok48MixerMeterSegment, Vec<ElemId>);

const LEVEL_MIN: i32 = -1000;
const LEVEL_MAX: i32 = 0;
const LEVEL_STEP: i32 = 1;
const LEVEL_TLV: DbInterval = DbInterval {
    min: -7200,
    max: 0,
    linear: false,
    mute_avail: false,
};

impl MixerMeterCtl {
    fn cache(&mut self, req: &FwReq, node: &FwNode, timeout_ms: u32) -> Result<(), Error> {
        let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
        debug!(params = ?self.0.data, ?res);
        res
    }

    fn load(&mut self, card_cntr: &mut CardCntr) -> Result<(), Error> {
        let meter = &self.0.data;

        [
            (
                MIXER_INPUT_METER_NAME,
                meter.src_inputs.len(),
                "mixer-input",
            ),
            (
                MIXER_OUTPUT_METER_NAME,
                meter.mixer_outputs.len(),
                "mixer_output",
            ),
            (AUX_OUTPUT_METER_NAME, meter.aux_outputs.len(), "aux-output"),
        ]
        .iter()
        .try_for_each(|&(name, count, label)| {
            let labels = generate_channel_labels(label, count);
            let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, name, 0);
            card_cntr
                .add_int_elems(
                    &elem_id,
                    1,
                    LEVEL_MIN,
                    LEVEL_MAX,
                    LEVEL_STEP,
                    labels.len(),
                    Some(&Into::<Vec<u32>>::into(LEVEL_TLV)),
                    false,
                )
                .map(|mut elem_id_list| self.1.append(&mut elem_id_list))
        })
    }

    fn read(&self, elem_id: &ElemId, elem_value: &mut ElemValue) -> Result<bool, Error> {
        match elem_id.name().as_str() {
            MIXER_INPUT_METER_NAME => {
                let params = &self.0.data;
                elem_value.set_int(&params.src_inputs);
                Ok(true)
            }
            MIXER_OUTPUT_METER_NAME => {
                let params = &self.0.data;
                elem_value.set_int(&params.mixer_outputs);
                Ok(true)
            }
            AUX_OUTPUT_METER_NAME => {
                let params = &self.0.data;
                elem_value.set_int(&params.aux_outputs);
                Ok(true)
            }
            _ => Ok(false),
        }
    }
}

#[derive(Default, Debug)]
struct PhysOutCtl(Studiok48PhysOutSegment, Vec<ElemId>);

const MASTER_OUT_DIM_NAME: &str = "master-out-dim";
const MASTER_OUT_VOL_NAME: &str = "master-out-volume";
const MASTER_OUT_DIM_VOL_NAME: &str = "master-out-dim-volume";

const OUT_STEREO_LINK_NAME: &str = "output-stereo-link";
const OUT_MUTE_NAME: &str = "output-mute";
const OUT_SRC_NAME: &str = "output-source";

const OUT_GRP_SELECT_NAME: &str = "output-group:select";
const OUT_GRP_SRC_ENABLE_NAME: &str = "output-group:source-enable";
const OUT_GRP_SRC_TRIM_NAME: &str = "output-group:source-trim";
const OUT_GRP_SRC_DELAY_NAME: &str = "output-group:source-delay";
const OUT_GRP_SRC_ASSIGN_NAME: &str = "output-group:source-assign";
const OUT_GRP_BASS_MANAGEMENT_NAME: &str = "output-group:bass-management";
const OUT_GRP_MAIN_CROSS_OVER_FREQ_NAME: &str = "output-group:main-cross-over-frequency";
const OUT_GRP_MAIN_LEVEL_TO_SUB_NAME: &str = "output-group:main-level-to-sub";
const OUT_GRP_SUB_LEVEL_TO_SUB_NAME: &str = "output-group:sub-level-to-sub";
const OUT_GRP_MAIN_FILTER_FOR_MAIN_NAME: &str = "output-group:main-filter-for-main";
const OUT_GRP_MAIN_FILTER_FOR_SUB_NAME: &str = "output-group:main-filter-for-sub";

fn mixer_src_entry_to_string(entry: &MixerSrcEntry) -> String {
    match entry {
        MixerSrcEntry::Unused => "Unused".to_string(),
        MixerSrcEntry::Analog(ch) => format!("Analog-{}", ch + 1),
        MixerSrcEntry::Spdif(ch) => format!("S/PDIF-{}", ch + 1),
        MixerSrcEntry::Adat(ch) => format!("ADAT-{}", ch + 1),
        MixerSrcEntry::StreamA(ch) => format!("Stream-A-{}", ch + 1),
        MixerSrcEntry::StreamB(ch) => format!("Stream-B-{}", ch + 1),
        MixerSrcEntry::Mixer(ch) => {
            if *ch < 2 {
                format!("Mixer-{}", ch + 1)
            } else if *ch < 6 {
                format!("Aux-{}", ch - 1)
            } else {
                format!("Reverb-{}", ch - 5)
            }
        }
    }
}

fn phys_src_entry_to_string(entry: &PhysSrcEntry) -> String {
    match entry {
        PhysSrcEntry::Unused => "Unused".to_string(),
        PhysSrcEntry::Analog(ch) => format!("Analog-{}", ch + 1),
        PhysSrcEntry::Spdif(ch) => format!("S/PDIF-{}", ch + 1),
        PhysSrcEntry::Adat(ch) => format!("ADAT-{}", ch + 1),
        PhysSrcEntry::StreamA(ch) => format!("Stream-A-{}", ch + 1),
        PhysSrcEntry::StreamB(ch) => format!("Stream-B-{}", ch + 1),
        PhysSrcEntry::Mixer(ch) => {
            if *ch < 2 {
                format!("Mixer-{}", ch + 1)
            } else if *ch < 6 {
                format!("Aux-{}", ch - 1)
            } else {
                format!("Reverb-{}", ch - 5)
            }
        }
    }
}

fn cross_over_freq_to_str(freq: &CrossOverFreq) -> &'static str {
    match freq {
        CrossOverFreq::F50 => "50Hz",
        CrossOverFreq::F80 => "80Hz",
        CrossOverFreq::F95 => "95Hz",
        CrossOverFreq::F110 => "110Hz",
        CrossOverFreq::F115 => "115Hz",
        CrossOverFreq::F120 => "120Hz",
    }
}

fn high_pass_freq_to_str(freq: &HighPassFreq) -> &'static str {
    match freq {
        HighPassFreq::Off => "Off",
        HighPassFreq::Above12 => "12HzAbove",
        HighPassFreq::Above24 => "24HzAbove",
    }
}

fn low_pass_freq_to_str(freq: &LowPassFreq) -> &'static str {
    match freq {
        LowPassFreq::Below12 => "12HzBelow",
        LowPassFreq::Below24 => "24HzBelow",
    }
}

fn phys_out_pair_src_iter(state: &StudioPhysOut) -> impl Iterator<Item = &PhysOutPairSrc> {
    state.out_pair_srcs.iter()
}

fn phys_out_pair_src_iter_mut(
    state: &mut StudioPhysOut,
) -> impl Iterator<Item = &mut PhysOutPairSrc> {
    state.out_pair_srcs.iter_mut()
}

fn phys_out_src_params_iter(state: &StudioPhysOut) -> impl Iterator<Item = &PhysOutSrcParam> {
    phys_out_pair_src_iter(state).flat_map(|pair| pair.params.iter())
}

fn phys_out_src_params_iter_mut(
    state: &mut StudioPhysOut,
) -> impl Iterator<Item = &mut PhysOutSrcParam> {
    phys_out_pair_src_iter_mut(state).flat_map(|pair| pair.params.iter_mut())
}

impl PhysOutCtl {
    const PHYS_OUT_SRCS: [PhysSrcEntry; 61] = [
        PhysSrcEntry::Unused,
        PhysSrcEntry::Analog(0),
        PhysSrcEntry::Analog(1),
        PhysSrcEntry::Analog(2),
        PhysSrcEntry::Analog(3),
        PhysSrcEntry::Analog(4),
        PhysSrcEntry::Analog(5),
        PhysSrcEntry::Analog(6),
        PhysSrcEntry::Analog(7),
        PhysSrcEntry::Analog(8),
        PhysSrcEntry::Analog(9),
        PhysSrcEntry::Analog(10),
        PhysSrcEntry::Analog(11),
        PhysSrcEntry::Spdif(0),
        PhysSrcEntry::Spdif(1),
        PhysSrcEntry::Adat(0),
        PhysSrcEntry::Adat(1),
        PhysSrcEntry::Adat(2),
        PhysSrcEntry::Adat(3),
        PhysSrcEntry::Adat(4),
        PhysSrcEntry::Adat(5),
        PhysSrcEntry::Adat(6),
        PhysSrcEntry::Adat(7),
        PhysSrcEntry::StreamA(0),
        PhysSrcEntry::StreamA(1),
        PhysSrcEntry::StreamA(2),
        PhysSrcEntry::StreamA(3),
        PhysSrcEntry::StreamA(4),
        PhysSrcEntry::StreamA(5),
        PhysSrcEntry::StreamA(6),
        PhysSrcEntry::StreamA(7),
        PhysSrcEntry::StreamA(8),
        PhysSrcEntry::StreamA(9),
        PhysSrcEntry::StreamA(10),
        PhysSrcEntry::StreamA(11),
        PhysSrcEntry::StreamA(12),
        PhysSrcEntry::StreamA(13),
        PhysSrcEntry::StreamA(14),
        PhysSrcEntry::StreamA(15),
        PhysSrcEntry::StreamB(0),
        PhysSrcEntry::StreamB(1),
        PhysSrcEntry::StreamB(2),
        PhysSrcEntry::StreamB(3),
        PhysSrcEntry::StreamB(4),
        PhysSrcEntry::StreamB(5),
        PhysSrcEntry::StreamB(6),
        PhysSrcEntry::StreamB(7),
        PhysSrcEntry::StreamB(8),
        PhysSrcEntry::StreamB(9),
        PhysSrcEntry::StreamB(10),
        PhysSrcEntry::StreamB(11),
        PhysSrcEntry::StreamB(12),
        PhysSrcEntry::StreamB(13),
        PhysSrcEntry::Mixer(0),
        PhysSrcEntry::Mixer(1),
        PhysSrcEntry::Mixer(2),
        PhysSrcEntry::Mixer(3),
        PhysSrcEntry::Mixer(4),
        PhysSrcEntry::Mixer(5),
        PhysSrcEntry::Mixer(6),
        PhysSrcEntry::Mixer(7),
    ];

    const VOL_MIN: i32 = -1000;
    const VOL_MAX: i32 = 0;
    const VOL_STEP: i32 = 1;
    const VOL_TLV: DbInterval = DbInterval {
        min: -7200,
        max: 0,
        linear: false,
        mute_avail: false,
    };

    const OUT_GRPS: [&'static str; 3] = ["Group-A", "Group-B", "Group-C"];

    const CROSS_OVER_FREQS: [CrossOverFreq; 6] = [
        CrossOverFreq::F50,
        CrossOverFreq::F80,
        CrossOverFreq::F95,
        CrossOverFreq::F110,
        CrossOverFreq::F115,
        CrossOverFreq::F120,
    ];

    const HIGH_PASS_FREQS: [HighPassFreq; 3] = [
        HighPassFreq::Off,
        HighPassFreq::Above12,
        HighPassFreq::Above24,
    ];

    const LOW_PASS_FREQS: [LowPassFreq; 2] = [LowPassFreq::Below12, LowPassFreq::Below24];

    const TRIM_MIN: i32 = -20;
    const TRIM_MAX: i32 = 0;
    const TRIM_STEP: i32 = 1;

    const DELAY_MIN: i32 = 0;
    const DELAY_MAX: i32 = 30;
    const DELAY_STEP: i32 = 1;

    fn cache(&mut self, req: &FwReq, node: &FwNode, timeout_ms: u32) -> Result<(), Error> {
        let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
        debug!(params = ?self.0.data, ?res);
        res
    }

    fn load(&mut self, card_cntr: &mut CardCntr) -> Result<(), Error> {
        // For master output.
        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, MASTER_OUT_DIM_NAME, 0);
        card_cntr
            .add_bool_elems(&elem_id, 1, 1, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, MASTER_OUT_VOL_NAME, 0);
        card_cntr
            .add_int_elems(
                &elem_id,
                1,
                Self::VOL_MIN,
                Self::VOL_MAX,
                Self::VOL_STEP,
                1,
                Some(&Into::<Vec<u32>>::into(Self::VOL_TLV)),
                true,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, MASTER_OUT_DIM_VOL_NAME, 0);
        card_cntr
            .add_int_elems(
                &elem_id,
                1,
                Self::VOL_MIN,
                Self::VOL_MAX,
                Self::VOL_STEP,
                1,
                Some(&Into::<Vec<u32>>::into(Self::VOL_TLV)),
                true,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        // For source of output pair.
        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, OUT_STEREO_LINK_NAME, 0);
        card_cntr
            .add_bool_elems(&elem_id, 1, STUDIO_PHYS_OUT_PAIR_COUNT, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, OUT_MUTE_NAME, 0);
        card_cntr
            .add_bool_elems(&elem_id, 1, STUDIO_PHYS_OUT_PAIR_COUNT * 2, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let labels = elements_to_string_vector(&Self::PHYS_OUT_SRCS, phys_src_entry_to_string);
        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, OUT_SRC_NAME, 0);
        card_cntr
            .add_enum_elems(
                &elem_id,
                1,
                STUDIO_PHYS_OUT_PAIR_COUNT * 2,
                &labels,
                None,
                true,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        // For output group.
        let elem_id = ElemId::new_by_name(ElemIfaceType::Card, 0, 0, OUT_GRP_SELECT_NAME, 0);
        card_cntr
            .add_enum_elems(&elem_id, 1, 1, &Self::OUT_GRPS, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id = ElemId::new_by_name(ElemIfaceType::Card, 0, 0, OUT_GRP_SRC_ENABLE_NAME, 0);
        card_cntr
            .add_bool_elems(&elem_id, 1, STUDIO_PHYS_OUT_PAIR_COUNT * 2, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id = ElemId::new_by_name(ElemIfaceType::Card, 0, 0, OUT_GRP_SRC_TRIM_NAME, 0);
        card_cntr
            .add_int_elems(
                &elem_id,
                1,
                Self::TRIM_MIN,
                Self::TRIM_MAX,
                Self::TRIM_STEP,
                STUDIO_PHYS_OUT_PAIR_COUNT * 2,
                None,
                true,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id = ElemId::new_by_name(ElemIfaceType::Card, 0, 0, OUT_GRP_SRC_DELAY_NAME, 0);
        card_cntr
            .add_int_elems(
                &elem_id,
                1,
                Self::DELAY_MIN,
                Self::DELAY_MAX,
                Self::DELAY_STEP,
                STUDIO_PHYS_OUT_PAIR_COUNT * 2,
                None,
                true,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id = ElemId::new_by_name(ElemIfaceType::Card, 0, 0, OUT_GRP_SRC_ASSIGN_NAME, 0);
        card_cntr
            .add_bool_elems(
                &elem_id,
                STUDIO_OUTPUT_GROUP_COUNT,
                STUDIO_PHYS_OUT_PAIR_COUNT * 2,
                true,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id =
            ElemId::new_by_name(ElemIfaceType::Card, 0, 0, OUT_GRP_BASS_MANAGEMENT_NAME, 0);
        card_cntr
            .add_bool_elems(&elem_id, 1, STUDIO_OUTPUT_GROUP_COUNT, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let labels = elements_to_str_vector(&Self::CROSS_OVER_FREQS, cross_over_freq_to_str);
        let elem_id = ElemId::new_by_name(
            ElemIfaceType::Card,
            0,
            0,
            OUT_GRP_MAIN_CROSS_OVER_FREQ_NAME,
            0,
        );
        card_cntr
            .add_enum_elems(&elem_id, 1, STUDIO_OUTPUT_GROUP_COUNT, &labels, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id =
            ElemId::new_by_name(ElemIfaceType::Card, 0, 0, OUT_GRP_MAIN_LEVEL_TO_SUB_NAME, 0);
        card_cntr
            .add_int_elems(
                &elem_id,
                1,
                Self::VOL_MIN,
                Self::VOL_MAX,
                Self::VOL_STEP,
                STUDIO_OUTPUT_GROUP_COUNT,
                Some(&Into::<Vec<u32>>::into(Self::VOL_TLV)),
                true,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id =
            ElemId::new_by_name(ElemIfaceType::Card, 0, 0, OUT_GRP_SUB_LEVEL_TO_SUB_NAME, 0);
        card_cntr
            .add_int_elems(
                &elem_id,
                1,
                Self::VOL_MIN,
                Self::VOL_MAX,
                Self::VOL_STEP,
                STUDIO_OUTPUT_GROUP_COUNT,
                Some(&Into::<Vec<u32>>::into(Self::VOL_TLV)),
                true,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let labels = elements_to_str_vector(&Self::HIGH_PASS_FREQS, high_pass_freq_to_str);
        let elem_id = ElemId::new_by_name(
            ElemIfaceType::Card,
            0,
            0,
            OUT_GRP_MAIN_FILTER_FOR_MAIN_NAME,
            0,
        );
        card_cntr
            .add_enum_elems(&elem_id, 1, STUDIO_OUTPUT_GROUP_COUNT, &labels, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let labels = elements_to_str_vector(&Self::LOW_PASS_FREQS, low_pass_freq_to_str);
        let elem_id = ElemId::new_by_name(
            ElemIfaceType::Card,
            0,
            0,
            OUT_GRP_MAIN_FILTER_FOR_SUB_NAME,
            0,
        );
        card_cntr
            .add_enum_elems(&elem_id, 1, STUDIO_OUTPUT_GROUP_COUNT, &labels, None, true)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        Ok(())
    }

    fn read(&mut self, elem_id: &ElemId, elem_value: &mut ElemValue) -> Result<bool, Error> {
        match elem_id.name().as_str() {
            MASTER_OUT_DIM_NAME => {
                let params = &self.0.data;
                elem_value.set_bool(&[params.master_out.dim_enabled]);
                Ok(true)
            }
            MASTER_OUT_VOL_NAME => {
                let params = &self.0.data;
                elem_value.set_int(&[params.master_out.vol]);
                Ok(true)
            }
            MASTER_OUT_DIM_VOL_NAME => {
                let params = &self.0.data;
                elem_value.set_int(&[params.master_out.dim_vol]);
                Ok(true)
            }
            OUT_STEREO_LINK_NAME => {
                let params = &self.0.data;
                let vals: Vec<bool> = phys_out_pair_src_iter(&params)
                    .map(|pair| pair.stereo_link)
                    .collect();
                elem_value.set_bool(&vals);
                Ok(true)
            }
            OUT_MUTE_NAME => {
                let params = &self.0.data;
                elem_value.set_bool(&params.out_mutes);
                Ok(true)
            }
            OUT_SRC_NAME => {
                let params = &self.0.data;
                let vals: Vec<u32> = phys_out_src_params_iter(params)
                    .map(|params| src_index_in(&params.src, &Self::PHYS_OUT_SRCS, "output source"))
                    .collect::<Result<_, _>>()?;
                elem_value.set_enum(&vals);
                Ok(true)
            }
            OUT_GRP_SELECT_NAME => {
                let params = &self.0.data;
                elem_value.set_enum(&[params.selected_out_grp as u32]);
                Ok(true)
            }
            OUT_GRP_SRC_ENABLE_NAME => {
                let params = &self.0.data;
                elem_value.set_bool(&params.out_assign_to_grp);
                Ok(true)
            }
            OUT_GRP_SRC_TRIM_NAME => {
                let params = &self.0.data;
                let vals: Vec<i32> = phys_out_src_params_iter(params)
                    .map(|params| params.vol)
                    .collect();
                elem_value.set_int(&vals);
                Ok(true)
            }
            OUT_GRP_SRC_DELAY_NAME => {
                let params = &self.0.data;
                let vals: Vec<i32> = phys_out_src_params_iter(params)
                    .map(|params| params.delay)
                    .collect();
                elem_value.set_int(&vals);
                Ok(true)
            }
            OUT_GRP_SRC_ASSIGN_NAME => {
                let params = &self.0.data;
                let index = elem_id.index() as usize;
                elem_value.set_bool(&params.out_grps[index].assigned_phys_outs);
                Ok(true)
            }
            OUT_GRP_BASS_MANAGEMENT_NAME => {
                let params = &self.0.data;
                let vals: Vec<bool> = params
                    .out_grps
                    .iter()
                    .map(|group| group.bass_management)
                    .collect();
                elem_value.set_bool(&vals);
                Ok(true)
            }
            OUT_GRP_MAIN_CROSS_OVER_FREQ_NAME => {
                let params = &self.0.data;
                let vals: Vec<u32> = params
                    .out_grps
                    .iter()
                    .map(|group| {
                        let pos = Self::CROSS_OVER_FREQS
                            .iter()
                            .position(|freq| group.main_cross_over_freq.eq(freq))
                            .unwrap();
                        pos as u32
                    })
                    .collect();
                elem_value.set_enum(&vals);
                Ok(true)
            }
            OUT_GRP_MAIN_LEVEL_TO_SUB_NAME => {
                let params = &self.0.data;
                let vals: Vec<i32> = params
                    .out_grps
                    .iter()
                    .map(|group| group.main_level_to_sub)
                    .collect();
                elem_value.set_int(&vals);
                Ok(true)
            }
            OUT_GRP_SUB_LEVEL_TO_SUB_NAME => {
                let params = &self.0.data;
                let vals: Vec<i32> = params
                    .out_grps
                    .iter()
                    .map(|group| group.sub_level_to_sub)
                    .collect();
                elem_value.set_int(&vals);
                Ok(true)
            }
            OUT_GRP_MAIN_FILTER_FOR_MAIN_NAME => {
                let params = &self.0.data;
                let vals: Vec<u32> = params
                    .out_grps
                    .iter()
                    .map(|group| {
                        let pos = Self::HIGH_PASS_FREQS
                            .iter()
                            .position(|freq| group.main_filter_for_main.eq(freq))
                            .unwrap();
                        pos as u32
                    })
                    .collect();
                elem_value.set_enum(&vals);
                Ok(true)
            }
            OUT_GRP_MAIN_FILTER_FOR_SUB_NAME => {
                let params = &self.0.data;
                let vals: Vec<u32> = params
                    .out_grps
                    .iter()
                    .map(|group| {
                        let pos = Self::LOW_PASS_FREQS
                            .iter()
                            .position(|freq| group.main_filter_for_sub.eq(freq))
                            .unwrap();
                        pos as u32
                    })
                    .collect();
                elem_value.set_enum(&vals);
                Ok(true)
            }
            _ => Ok(false),
        }
    }

    fn write(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        elem_id: &ElemId,
        elem_value: &ElemValue,
        timeout_ms: u32,
    ) -> Result<bool, Error> {
        match elem_id.name().as_str() {
            MASTER_OUT_DIM_NAME => {
                let mut params = self.0.data.clone();
                params.master_out.dim_enabled = elem_value.boolean()[0];
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            MASTER_OUT_VOL_NAME => {
                let mut params = self.0.data.clone();
                params.master_out.vol = elem_value.int()[0];
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            MASTER_OUT_DIM_VOL_NAME => {
                let mut params = self.0.data.clone();
                params.master_out.dim_vol = elem_value.int()[0];
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_STEREO_LINK_NAME => {
                let mut params = self.0.data.clone();
                params
                    .out_pair_srcs
                    .iter_mut()
                    .zip(elem_value.boolean())
                    .for_each(|(pair_src, val)| pair_src.stereo_link = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_MUTE_NAME => {
                let mut params = self.0.data.clone();
                params
                    .out_mutes
                    .iter_mut()
                    .zip(elem_value.boolean())
                    .for_each(|(d, s)| *d = s);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_SRC_NAME => {
                let mut params = self.0.data.clone();
                phys_out_src_params_iter_mut(&mut params)
                    .zip(elem_value.enumerated())
                    .try_for_each(|(entry, &val)| {
                        let pos = val as usize;
                        element_at_or_error(&Self::PHYS_OUT_SRCS, pos, "output source")
                            .map(|&s| entry.src = s)
                    })?;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_GRP_SELECT_NAME => {
                let mut params = self.0.data.clone();
                params.selected_out_grp = elem_value.enumerated()[0] as usize;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_GRP_SRC_ENABLE_NAME => {
                let mut params = self.0.data.clone();
                params
                    .out_assign_to_grp
                    .iter_mut()
                    .zip(elem_value.boolean())
                    .for_each(|(d, s)| *d = s);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_GRP_SRC_TRIM_NAME => {
                let mut params = self.0.data.clone();
                phys_out_src_params_iter_mut(&mut params)
                    .zip(elem_value.int())
                    .for_each(|(entry, &val)| entry.vol = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_GRP_SRC_DELAY_NAME => {
                let mut params = self.0.data.clone();
                phys_out_src_params_iter_mut(&mut params)
                    .zip(elem_value.int())
                    .for_each(|(entry, &val)| entry.delay = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_GRP_SRC_ASSIGN_NAME => {
                let mut params = self.0.data.clone();
                let vals = &elem_value.boolean()[..(STUDIO_PHYS_OUT_PAIR_COUNT * 2)];
                let count = vals.iter().filter(|&v| *v).count();
                if count > STUDIO_MAX_SURROUND_CHANNELS {
                    let msg = format!(
                        "Maximum {} channels are supported for surround channels, but {} given",
                        STUDIO_MAX_SURROUND_CHANNELS, count
                    );
                    Err(Error::new(FileError::Inval, &msg))?;
                }
                let index = elem_id.index() as usize;
                params.out_grps[index]
                    .assigned_phys_outs
                    .copy_from_slice(&vals);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_GRP_BASS_MANAGEMENT_NAME => {
                let mut params = self.0.data.clone();
                params
                    .out_grps
                    .iter_mut()
                    .zip(elem_value.boolean())
                    .for_each(|(out_grp, val)| out_grp.bass_management = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_GRP_MAIN_CROSS_OVER_FREQ_NAME => {
                let mut params = self.0.data.clone();
                params
                    .out_grps
                    .iter_mut()
                    .zip(elem_value.enumerated())
                    .try_for_each(|(out_grp, &pos)| {
                        element_at_or_error(
                            &Self::CROSS_OVER_FREQS,
                            pos as usize,
                            "cross over frequency",
                        )
                        .map(|&freq| out_grp.main_cross_over_freq = freq)
                    })?;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_GRP_MAIN_LEVEL_TO_SUB_NAME => {
                let mut params = self.0.data.clone();
                params
                    .out_grps
                    .iter_mut()
                    .zip(elem_value.int())
                    .for_each(|(out_grp, &val)| out_grp.main_level_to_sub = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_GRP_SUB_LEVEL_TO_SUB_NAME => {
                let mut params = self.0.data.clone();
                params
                    .out_grps
                    .iter_mut()
                    .zip(elem_value.int())
                    .for_each(|(out_grp, &val)| out_grp.sub_level_to_sub = val);
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_GRP_MAIN_FILTER_FOR_MAIN_NAME => {
                let mut params = self.0.data.clone();
                params
                    .out_grps
                    .iter_mut()
                    .zip(elem_value.int())
                    .try_for_each(|(out_grp, &val)| {
                        let pos = val as usize;
                        element_at_or_error(&Self::HIGH_PASS_FREQS, pos, "high pass frequency")
                            .map(|&freq| out_grp.main_filter_for_main = freq)
                    })?;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            OUT_GRP_MAIN_FILTER_FOR_SUB_NAME => {
                let mut params = self.0.data.clone();
                params
                    .out_grps
                    .iter_mut()
                    .zip(elem_value.int())
                    .try_for_each(|(out_grp, &val)| {
                        let pos = val as usize;
                        element_at_or_error(&Self::LOW_PASS_FREQS, pos, "low pass frequency")
                            .map(|&freq| out_grp.main_filter_for_sub = freq)
                    })?;
                let res = Studiok48Protocol::update_partial_segment(
                    req,
                    node,
                    &params,
                    &mut self.0,
                    timeout_ms,
                );
                debug!(params = ?self.0.data, ?res);
                res.map(|_| true)
            }
            _ => Ok(false),
        }
    }

    fn parse_notification(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        msg: u32,
        timeout_ms: u32,
    ) -> Result<(), Error> {
        if Studiok48Protocol::is_notified_segment(&self.0, msg) {
            Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms)
        } else {
            Ok(())
        }
    }
}

fn analog_jack_state_to_str(state: &StudioAnalogJackState) -> &'static str {
    match state {
        StudioAnalogJackState::FrontSelected => "front-selected",
        StudioAnalogJackState::FrontInserted => "front-inserted",
        StudioAnalogJackState::RearSelected => "rear-selected",
        StudioAnalogJackState::RearInserted => "rear-inserted",
    }
}

#[derive(Default, Debug)]
struct HwStateCtl(Studiok48HwStateSegment, Vec<ElemId>);

// TODO: For Jack detection in ALSA applications.
const ANALOG_JACK_STATE_NAME: &str = "analog-jack-state";
const HP_JACK_STATE_NAME: &str = "headphone-jack-state";
const VALID_MASTER_LEVEL_NAME: &str = "valid-master-level";

impl HwStateCtl {
    const ANALOG_JACK_STATES: [StudioAnalogJackState; 4] = [
        StudioAnalogJackState::FrontSelected,
        StudioAnalogJackState::FrontInserted,
        StudioAnalogJackState::RearSelected,
        StudioAnalogJackState::RearInserted,
    ];

    fn cache(&mut self, req: &FwReq, node: &FwNode, timeout_ms: u32) -> Result<(), Error> {
        let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
        debug!(params = ?self.0.data, ?res);
        res
    }

    fn load(&mut self, card_cntr: &mut CardCntr) -> Result<(), Error> {
        load_firewire_led::<Studiok48Protocol, StudioHwState>(card_cntr)?;

        let labels = elements_to_str_vector(&Self::ANALOG_JACK_STATES, analog_jack_state_to_str);
        let elem_id = ElemId::new_by_name(ElemIfaceType::Card, 0, 0, ANALOG_JACK_STATE_NAME, 0);
        card_cntr
            .add_enum_elems(
                &elem_id,
                1,
                STUDIO_ANALOG_JACK_STATE_COUNT,
                &labels,
                None,
                false,
            )
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        // Jack / master-level status is firmware-owned — register read-only so a
        // soft amixer cset cannot stick and look like both phones are inserted.
        let elem_id = ElemId::new_by_name(ElemIfaceType::Card, 0, 0, HP_JACK_STATE_NAME, 0);
        card_cntr
            .add_ro_bool_elems(&elem_id, 1, 2, false)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        let elem_id = ElemId::new_by_name(ElemIfaceType::Card, 0, 0, VALID_MASTER_LEVEL_NAME, 0);
        card_cntr
            .add_ro_bool_elems(&elem_id, 1, 1, false)
            .map(|mut elem_id_list| self.1.append(&mut elem_id_list))?;

        Ok(())
    }

    fn read(&mut self, elem_id: &ElemId, elem_value: &mut ElemValue) -> Result<bool, Error> {
        if read_firewire_led::<Studiok48Protocol, StudioHwState>(&self.0, elem_id, elem_value)? {
            Ok(true)
        } else {
            match elem_id.name().as_str() {
                ANALOG_JACK_STATE_NAME => {
                    let params = &self.0.data;
                    let vals: Vec<u32> = params
                        .analog_jack_states
                        .iter()
                        .map(|state| {
                            let pos = Self::ANALOG_JACK_STATES
                                .iter()
                                .position(|s| state.eq(s))
                                .unwrap();
                            pos as u32
                        })
                        .collect();
                    elem_value.set_enum(&vals);
                    Ok(true)
                }
                HP_JACK_STATE_NAME => {
                    elem_value.set_bool(&self.0.data.hp_state);
                    Ok(true)
                }
                VALID_MASTER_LEVEL_NAME => {
                    elem_value.set_bool(&[self.0.data.valid_master_level]);
                    Ok(true)
                }
                _ => Ok(false),
            }
        }
    }

    fn write(
        &mut self,
        req: &mut FwReq,
        node: &mut FwNode,
        elem_id: &ElemId,
        elem_value: &ElemValue,
        timeout_ms: u32,
    ) -> Result<bool, Error> {
        write_firewire_led::<Studiok48Protocol, StudioHwState>(
            &mut self.0,
            req,
            node,
            elem_id,
            elem_value,
            timeout_ms,
        )
    }

    fn parse_notification(
        &mut self,
        req: &FwReq,
        node: &FwNode,
        msg: u32,
        timeout_ms: u32,
    ) -> Result<(), Error> {
        if Studiok48Protocol::is_notified_segment(&self.0, msg) {
            let res = Studiok48Protocol::cache_whole_segment(req, node, &mut self.0, timeout_ms);
            debug!(params = ?self.0.data, ?res);
            res
        } else {
            Ok(())
        }
    }
}

#[cfg(test)]
impl Studiok48Model {
    fn test_defer_slot_sync(&self) -> bool {
        self.defer_program_slot_sync
    }

    fn test_poll_pending(&self) -> bool {
        self.program_slot_poll_since.is_some()
    }

    fn test_set_defer_slot_sync(&mut self, defer: bool) {
        self.defer_program_slot_sync = defer;
        if defer {
            self.begin_program_slot_poll(self.program_slot_body_snapshot());
        } else {
            self.clear_program_slot_poll();
        }
    }

    fn test_register_mixer_elem(&mut self, name: &str) {
        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, name, 0);
        self.mixer_state_ctl.1.push(elem_id);
    }

    fn test_mixer_out_vol(&mut self, vol: i32) {
        for pair in self.mixer_state_ctl.0.data.mixer_out.iter_mut() {
            pair.vol = vol;
        }
    }

    fn test_remote_fallback_duration(&mut self, ms: u32) {
        self.remote_ctl.0.data.fallback_to_master_duration = ms;
    }

    fn test_user_assign(&mut self, user: usize, src: MixerSrcEntry) {
        self.remote_ctl.0.data.user_assigns[user] = src;
    }

    fn test_mixer_source_at(&mut self, ch: usize, src: MixerSrcEntry, gain: i32) {
        let pair = ch / 2;
        let slot = ch % 2;
        self.mixer_state_ctl.0.data.src_pairs[pair].params[slot].src = src;
        self.mixer_state_ctl.0.data.src_pairs[pair].params[slot].gain_to_main = gain;
    }

    fn test_mutes_high(&mut self, ch: usize, muted: bool) {
        let high = ch - (remote_user_mute::USER_REMOTE_MUTE_MAX_CHANNEL + 1);
        self.mixer_state_ctl.0.data.mutes_high[high] = muted;
    }

    fn test_user_remote_latch(&mut self, user: usize, muted: bool) {
        self.remote_meter_ctl.0.data.user_mutes[user] = muted;
    }

    fn test_clear_remote_gain_shadow(&mut self) {
        self.remote_user_mute_mirror.clear();
    }

    fn test_saved_remote_gain(&self, ch: usize) -> Option<i32> {
        self.remote_user_mute_mirror.saved_gain(ch)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alsactl::CardError;

    #[test]
    fn defer_suppresses_program_slot_sync_elems() {
        let mut model = Studiok48Model::default();
        model.test_set_defer_slot_sync(true);
        model.test_register_mixer_elem(OUT_VOL_NAME);
        model.test_mixer_out_vol(-500);

        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, OUT_VOL_NAME, 0);
        let mut val = ElemValue::new();
        assert!(!model.read(&elem_id, &mut val).unwrap());

        model.test_set_defer_slot_sync(false);
        assert!(model.read(&elem_id, &mut val).unwrap());
        assert_eq!(val.int()[0], -500);
    }

    #[test]
    fn defer_does_not_block_remote_elems() {
        let mut model = Studiok48Model::default();
        model.test_set_defer_slot_sync(true);
        model.test_remote_fallback_duration(500);

        let elem_id = ElemId::new_by_name(
            ElemIfaceType::Mixer,
            0,
            0,
            FALLBACK_TO_MASTER_DURATION_NAME,
            0,
        );
        let mut val = ElemValue::new();
        assert!(model.read(&elem_id, &mut val).unwrap());
        // Off-grid firmware values map to the nearest TC Near preset (1.0 s).
        assert_eq!(val.enumerated()[0], 0);
    }

    #[test]
    fn fallback_duration_enum_matches_tc_near() {
        let mut model = Studiok48Model::default();
        let elem_id = ElemId::new_by_name(
            ElemIfaceType::Mixer,
            0,
            0,
            FALLBACK_TO_MASTER_DURATION_NAME,
            0,
        );
        let mut val = ElemValue::new();

        for (index, &ms) in RemoteCtl::FALLBACK_DURATIONS_MS.iter().enumerate() {
            model.test_remote_fallback_duration(ms);
            assert!(model.read(&elem_id, &mut val).unwrap());
            assert_eq!(val.enumerated()[0], index as u32, "firmware {ms} ms");
        }
    }

    #[test]
    fn fallback_duration_ms_to_index_roundtrip() {
        for (index, &ms) in RemoteCtl::FALLBACK_DURATIONS_MS.iter().enumerate() {
            assert_eq!(RemoteCtl::fallback_duration_ms_to_index(ms), index as u32);
        }
        assert_eq!(RemoteCtl::fallback_duration_ms_to_index(500), 0);
        assert_eq!(RemoteCtl::fallback_duration_ms_to_index(1250), 0);
    }

    /// Flags come from the protocol crate so the test cannot drift from the wire format.
    fn notify_flag<T>() -> u32
    where
        Studiok48Protocol: TcKonnektNotifiedSegmentOperation<T>,
    {
        <Studiok48Protocol as TcKonnektNotifiedSegmentOperation<T>>::NOTIFY_FLAG
    }

    #[test]
    fn mixer_notify_flag_recognized() {
        let model = Studiok48Model::default();
        assert!(!model.is_mixer_state_notified(notify_flag::<StudioRemote>()));
        assert!(model.is_mixer_state_notified(notify_flag::<StudioMixerState>()));
    }

    #[test]
    fn remote_notify_keeps_defer_mixer_notify_completes() {
        let mut model = Studiok48Model::default();
        model.test_set_defer_slot_sync(true);

        assert!(!model.is_mixer_state_notified(notify_flag::<StudioRemote>()));
        assert!(model.test_defer_slot_sync());
        assert!(model.test_poll_pending());

        assert!(model.is_mixer_state_notified(notify_flag::<StudioMixerState>()));
        assert!(model.test_defer_slot_sync());
    }

    #[test]
    fn poll_throttle_spaces_device_reads() {
        assert!(
            program_slot_poll_due(None),
            "first poll must not be delayed"
        );
        assert!(
            !program_slot_poll_due(Some(Instant::now())),
            "a poll that just ran must not read the device again"
        );

        let stale = Instant::now()
            .checked_sub(std::time::Duration::from_millis(
                PROGRAM_SLOT_POLL_MIN_INTERVAL_MS as u64 + 50,
            ))
            .expect("monotonic clock is far enough from its origin");
        assert!(program_slot_poll_due(Some(stale)));
    }

    /// The throttle must not swallow the first poll of a freshly started recall, otherwise
    /// detection would be delayed by a whole interval.
    #[test]
    fn recall_start_clears_poll_throttle() {
        let mut model = Studiok48Model {
            program_slot_poll_last_at: Some(Instant::now()),
            ..Default::default()
        };
        model.test_set_defer_slot_sync(true);
        assert!(program_slot_poll_due(model.program_slot_poll_last_at));
    }

    #[test]
    fn load_requires_alsa_card() {
        let mut card_cntr = CardCntr::default();
        let mut model = Studiok48Model::default();
        let error = model.load(&mut card_cntr).unwrap_err();
        assert_eq!(error.kind::<CardError>(), Some(CardError::Failed));
    }

    #[test]
    fn remote_controller_notify_flag_recognized() {
        assert_eq!(
            notify_flag::<StudioRemoteMeter>(),
            STUDIO_REMOTE_CONTROLLER_NOTIFY_FLAG
        );
        // Master ALSA elems are on phys-out; remote notify must not be mistaken
        // for phys-out notify (parse_notification force-caches both).
        assert_ne!(
            notify_flag::<StudioRemoteMeter>(),
            notify_flag::<StudioPhysOut>()
        );
        // The remote segment notify bit (0x00020000) carries program/remote state,
        // not live remote-controller events (0x08000000).
        assert_ne!(
            STUDIO_REMOTE_CONTROLLER_NOTIFY_FLAG,
            notify_flag::<StudioRemote>()
        );
    }

    #[test]
    fn mixer_input_gain_overlays_mutes_high_for_user_slot() {
        let mut model = Studiok48Model::default();
        model.test_user_assign(2, MixerSrcEntry::Analog(8));
        model.test_mixer_source_at(12, MixerSrcEntry::Analog(8), -200);
        model.test_mutes_high(12, true);

        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, SRC_GAIN_NAME, 0);
        let mut val = ElemValue::new();
        assert!(model.read(&elem_id, &mut val).unwrap());
        assert_eq!(val.int()[12], MixerStateCtl::LEVEL_MIN);
    }

    #[test]
    fn mixer_input_gain_overlays_user_remote_meter_latch() {
        let mut model = Studiok48Model::default();
        model.test_user_assign(2, MixerSrcEntry::Analog(8));
        model.test_mixer_source_at(12, MixerSrcEntry::Analog(8), -200);
        model.test_user_remote_latch(2, true);

        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, SRC_GAIN_NAME, 0);
        let mut val = ElemValue::new();
        assert!(model.read(&elem_id, &mut val).unwrap());
        assert_eq!(val.int()[12], MixerStateCtl::LEVEL_MIN);
    }

    #[test]
    fn program_slot_sync_clears_remote_gain_shadow() {
        let mut model = Studiok48Model::default();
        model.test_user_assign(2, MixerSrcEntry::Analog(8));
        model.test_mixer_source_at(12, MixerSrcEntry::Analog(8), -200);
        model.test_mutes_high(12, true);

        let elem_id = ElemId::new_by_name(ElemIfaceType::Mixer, 0, 0, SRC_GAIN_NAME, 0);
        let mut val = ElemValue::new();
        assert!(model.read(&elem_id, &mut val).unwrap());
        assert_eq!(model.test_saved_remote_gain(12), Some(-200));

        model.test_clear_remote_gain_shadow();
        assert!(model.test_saved_remote_gain(12).is_none());
    }

    #[test]
    fn src_pair_mode_write_accepts_unchanged_fixed() {
        use MonitorSrcPairMode as M;
        assert!(MixerStateCtl::validate_src_pair_mode_write(M::Fixed, M::Fixed, 0).is_ok());
        assert!(MixerStateCtl::validate_src_pair_mode_write(M::Active, M::Inactive, 1).is_ok());
        assert!(MixerStateCtl::validate_src_pair_mode_write(M::Inactive, M::Active, 2).is_ok());
        assert!(MixerStateCtl::validate_src_pair_mode_write(M::Active, M::Fixed, 3).is_err());
        assert!(MixerStateCtl::validate_src_pair_mode_write(M::Fixed, M::Active, 4).is_err());
        assert!(MixerStateCtl::validate_src_pair_mode_write(M::Fixed, M::Inactive, 5).is_err());
    }
}
