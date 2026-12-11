// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 Marco

//! Mirror SHIFT+USER remote mute for mixer channels past the 12-slot ``mixer-input-mute`` array.

use {super::*, protocols::tcelectronic::studio::*, tracing::warn};

/// Last mixer channel index reachable via ``mixer-input-mute`` (channel-indexed layout).
pub const USER_REMOTE_MUTE_MAX_CHANNEL: usize = 11;

pub const MIXER_INPUT_GAIN_MIN: i32 = -1000;

/// Mixer monitor channels exposed as ``mixer-input-gain`` (``src_pairs`` × 2).
pub const MIXER_MONITOR_CHANNEL_COUNT: usize = STUDIO_MIXER_SRC_PAIR_COUNT * 2;

/// Cached pre-remote-mute gains and helpers for ALSA gain overlay.
#[derive(Default, Debug, Clone, PartialEq, Eq)]
pub struct RemoteUserMuteMirror {
    saved_gains: [Option<i32>; MIXER_MONITOR_CHANNEL_COUNT],
}

#[cfg(test)]
impl RemoteUserMuteMirror {
    pub fn saved_gain(&self, ch: usize) -> Option<i32> {
        self.saved_gains[ch]
    }
}

impl RemoteUserMuteMirror {
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// Map each mixer channel (0-23) to the USER button index (0-5) that targets it.
    ///
    /// TC Near allows a USER assignment on a linked stereo pair (the left slot); the
    /// remote on/off key then controls both channels, so the mate inherits the button.
    pub fn user_button_for_channel(
        remote: &StudioRemote,
        mixer: &StudioMixerState,
    ) -> [Option<usize>; MIXER_MONITOR_CHANNEL_COUNT] {
        let mut map = [None; MIXER_MONITOR_CHANNEL_COUNT];
        for (user_i, assign) in remote.user_assigns.iter().enumerate() {
            if *assign == MixerSrcEntry::Unused {
                continue;
            }
            for (ch, param) in mixer_monitor_src_params(mixer).enumerate() {
                if param.src == *assign {
                    if map[ch].is_none() {
                        map[ch] = Some(user_i);
                    }
                    if mixer.src_pairs[ch / 2].stereo_link {
                        let mate = ch ^ 1;
                        if map[mate].is_none() {
                            map[mate] = Some(user_i);
                        }
                    }
                }
            }
        }
        map
    }

    fn linked_mate(mixer: &StudioMixerState, ch: usize) -> Option<usize> {
        mixer
            .src_pairs
            .get(ch / 2)
            .filter(|pair| pair.stereo_link)
            .map(|_| ch ^ 1)
    }

    fn channel_remote_muted(ch: usize, mixer: &StudioMixerState) -> bool {
        if ch <= USER_REMOTE_MUTE_MAX_CHANNEL {
            return false;
        }
        let high = ch - (USER_REMOTE_MUTE_MAX_CHANNEL + 1);
        if mixer.mutes_high[high] {
            return true;
        }
        Self::linked_mate(mixer, ch)
            .filter(|mate| *mate > USER_REMOTE_MUTE_MAX_CHANNEL)
            .map(|mate| mixer.mutes_high[mate - (USER_REMOTE_MUTE_MAX_CHANNEL + 1)])
            .unwrap_or(false)
    }

    /// Explicit mute duck write (strip M / remote path), not a normal level pull.
    fn is_duck_write(val: i32) -> bool {
        val <= MIXER_INPUT_GAIN_MIN
    }

    /// Build ALSA ``mixer-input-gain`` values with the device mute overlay for ch >= 12.
    ///
    /// Only firmware mute bits (`mutes_high`) count. The remote-controller key latch in
    /// `StudioRemoteMeter.user_mutes` can remain set after a program recall while the
    /// device is unmuted, so treating it as a mute produces a false "muted" display.
    pub fn overlay_mixer_input_gain(
        &mut self,
        mixer: &StudioMixerState,
        _remote: &StudioRemote,
        _meter: &StudioRemoteMeter,
    ) -> Vec<i32> {
        let mut vals: Vec<i32> = mixer_monitor_src_params(mixer)
            .map(|param| param.gain_to_main)
            .collect();

        for ch in (USER_REMOTE_MUTE_MAX_CHANNEL + 1)..vals.len() {
            if Self::channel_remote_muted(ch, mixer) {
                if self.saved_gains[ch].is_none() && vals[ch] > MIXER_INPUT_GAIN_MIN {
                    self.saved_gains[ch] = Some(vals[ch]);
                }
                vals[ch] = MIXER_INPUT_GAIN_MIN;
            } else if let Some(saved) = self.saved_gains[ch].take() {
                // Only restore shadow when firmware still shows a ducked min.
                if vals[ch] <= MIXER_INPUT_GAIN_MIN {
                    vals[ch] = saved;
                }
            }
        }

        vals
    }

    /// Apply userspace ``mixer-input-gain`` write, updating firmware params and shadow gains.
    pub fn apply_mixer_input_gain_write(&mut self, params: &mut StudioMixerState, written: &[i32]) {
        if written.len() > MIXER_MONITOR_CHANNEL_COUNT {
            warn!(
                "mixer-input-gain write has {} values; using first {}",
                written.len(),
                MIXER_MONITOR_CHANNEL_COUNT
            );
        }
        let n = written.len().min(MIXER_MONITOR_CHANNEL_COUNT);
        for (ch, &val) in written.iter().take(n).enumerate() {
            if ch <= USER_REMOTE_MUTE_MAX_CHANNEL {
                set_gain_to_main(params, ch, val);
                continue;
            }

            let high = ch - (USER_REMOTE_MUTE_MAX_CHANNEL + 1);
            if high >= params.mutes_high.len() {
                continue;
            }
            // A linked pair is muted as a unit; process it once, from its left member.
            let mate = Self::linked_mate(params, ch);
            if mate.map(|m| m < ch).unwrap_or(false) {
                continue;
            }
            let mate_high = mate.map(|m| m - (USER_REMOTE_MUTE_MAX_CHANNEL + 1));
            let was_muted = params.mutes_high[high]
                || mate_high
                    .map(|h| h < params.mutes_high.len() && params.mutes_high[h])
                    .unwrap_or(false);
            // A real mute always arrives on the primary channel. The mate can be at
            // MIN merely because the UI did a read-modify-write of the overlaid
            // array, so it must never trigger a mute on its own — that would make a
            // second unmute click re-mute the pair.
            let pair_duck = Self::is_duck_write(val);

            if pair_duck {
                if self.saved_gains[ch].is_none() && gain_to_main(params, ch) > MIXER_INPUT_GAIN_MIN {
                    self.saved_gains[ch] = Some(gain_to_main(params, ch));
                }
                set_gain_to_main(params, ch, MIXER_INPUT_GAIN_MIN);
                params.mutes_high[high] = true;
                if let (Some(m), Some(h)) = (mate, mate_high) {
                    if h < params.mutes_high.len() {
                        // Record the mate even when it is already at MIN. Its saved
                        // level may be intentional; on unmute the UI sends MIN for
                        // the mate, so the shadow is the only way to preserve it.
                        if self.saved_gains[m].is_none() {
                            self.saved_gains[m] = Some(gain_to_main(params, m));
                        }
                        set_gain_to_main(params, m, MIXER_INPUT_GAIN_MIN);
                        params.mutes_high[h] = true;
                    }
                }
            } else if was_muted {
                // Unmute: restore shadowed level. UI may send the saved value or 0
                // as a restore sentinel; a non-zero level write wins as the new gain.
                let restore = if val == 0 {
                    self.saved_gains[ch].take().unwrap_or(0)
                } else {
                    self.saved_gains[ch] = None;
                    val
                };
                set_gain_to_main(params, ch, restore);
                params.mutes_high[high] = false;
                if let (Some(m), Some(h)) = (mate, mate_high) {
                    if h < params.mutes_high.len() {
                        // A full-array write may carry an explicit mate level; an
                        // overlay RMW still has the mate at MIN, so use the shadow.
                        let explicit_mate = written
                            .get(m)
                            .copied()
                            .filter(|v| !Self::is_duck_write(*v));
                        let mate_restore = if let Some(v) = explicit_mate {
                            self.saved_gains[m] = None;
                            v
                        } else {
                            self.saved_gains[m].take().unwrap_or(0)
                        };
                        set_gain_to_main(params, m, mate_restore);
                        params.mutes_high[h] = false;
                    }
                }
            } else {
                set_gain_to_main(params, ch, val);
                self.saved_gains[ch] = None;
            }
        }
    }
}

fn mixer_monitor_src_params(state: &StudioMixerState) -> impl Iterator<Item = &MonitorSrcParam> {
    state.src_pairs.iter().flat_map(|pair| pair.params.iter())
}

fn gain_to_main(state: &StudioMixerState, ch: usize) -> i32 {
    if ch >= MIXER_MONITOR_CHANNEL_COUNT {
        return 0;
    }
    let pair = ch / 2;
    let slot = ch % 2;
    state.src_pairs[pair].params[slot].gain_to_main
}

fn set_gain_to_main(state: &mut StudioMixerState, ch: usize, val: i32) {
    if ch >= MIXER_MONITOR_CHANNEL_COUNT {
        return;
    }
    let pair = ch / 2;
    let slot = ch % 2;
    state.src_pairs[pair].params[slot].gain_to_main = val;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mixer_with_source_at(ch: usize, src: MixerSrcEntry) -> StudioMixerState {
        let mut mixer = StudioMixerState::default();
        let pair = ch / 2;
        let slot = ch % 2;
        mixer.src_pairs[pair].params[slot].src = src;
        mixer.src_pairs[pair].params[slot].gain_to_main = -200;
        mixer
    }

    fn mixer_with_linked_pair(ch: usize, src: MixerSrcEntry) -> StudioMixerState {
        let mut mixer = mixer_with_source_at(ch, src);
        mixer.src_pairs[ch / 2].stereo_link = true;
        mixer.src_pairs[ch / 2].params[ch % 2 ^ 1].gain_to_main = -200;
        mixer
    }

    #[test]
    fn user_button_maps_patch_slot() {
        let mut remote = StudioRemote::default();
        remote.user_assigns[2] = MixerSrcEntry::Analog(8); // Analog-9

        let mixer = mixer_with_source_at(12, MixerSrcEntry::Analog(8));

        let map = RemoteUserMuteMirror::user_button_for_channel(&remote, &mixer);
        assert_eq!(map[12], Some(2));
        assert!(map[11].is_none());
    }

    #[test]
    fn linked_pair_assignment_maps_both_channels() {
        let mut remote = StudioRemote::default();
        remote.user_assigns[1] = MixerSrcEntry::Analog(8); // USER 2 → Analog-9

        let mixer = mixer_with_linked_pair(14, MixerSrcEntry::Analog(8));
        let map = RemoteUserMuteMirror::user_button_for_channel(&remote, &mixer);
        assert_eq!(map[14], Some(1));
        assert_eq!(map[15], Some(1), "linked mate inherits the USER button");
    }

    #[test]
    fn stale_remote_latch_does_not_duck_unmuted_pair() {
        let mut remote = StudioRemote::default();
        remote.user_assigns[1] = MixerSrcEntry::Analog(8);
        let mut meter = StudioRemoteMeter::default();
        meter.user_mutes[1] = true; // stale latch after P1 recall / Add Channel

        let mixer = mixer_with_linked_pair(14, MixerSrcEntry::Analog(8));
        let mut mirror = RemoteUserMuteMirror::default();
        let vals = mirror.overlay_mixer_input_gain(&mixer, &remote, &meter);
        assert_eq!(vals[14], -200);
        assert_eq!(vals[15], -200);
        assert!(mirror.saved_gains[14].is_none() && mirror.saved_gains[15].is_none());
    }

    #[test]
    fn linked_pair_mutes_high_ducks_both_channels() {
        let remote = StudioRemote::default();
        let meter = StudioRemoteMeter::default();
        let mut mixer = mixer_with_linked_pair(14, MixerSrcEntry::Analog(8));
        mixer.mutes_high[2] = true;

        let mut mirror = RemoteUserMuteMirror::default();
        let vals = mirror.overlay_mixer_input_gain(&mixer, &remote, &meter);
        assert_eq!(vals[14], MIXER_INPUT_GAIN_MIN);
        assert_eq!(vals[15], MIXER_INPUT_GAIN_MIN);
        assert_eq!(mirror.saved_gains[14], Some(-200));
        assert_eq!(mirror.saved_gains[15], Some(-200));
    }

    #[test]
    fn linked_pair_duck_write_sets_both_mutes_high() {
        let mut mixer = mixer_with_linked_pair(14, MixerSrcEntry::Analog(8));
        let mut mirror = RemoteUserMuteMirror::default();
        let mut written = [-200i32; 24];
        written[14] = MIXER_INPUT_GAIN_MIN;
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert!(mixer.mutes_high[2]);
        assert!(mixer.mutes_high[3], "linked mate is muted too");
        assert_eq!(mirror.saved_gains[14], Some(-200));
        assert_eq!(mirror.saved_gains[15], Some(-200));
    }

    #[test]
    fn mute_saves_mate_already_at_min() {
        let mut mixer = mixer_with_linked_pair(14, MixerSrcEntry::Analog(8));
        mixer.src_pairs[7].params[1].gain_to_main = MIXER_INPUT_GAIN_MIN;
        let mut mirror = RemoteUserMuteMirror::default();

        let mut written = [-200i32; 24];
        written[14] = MIXER_INPUT_GAIN_MIN;
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert_eq!(mirror.saved_gains[14], Some(-200));
        assert_eq!(
            mirror.saved_gains[15],
            Some(MIXER_INPUT_GAIN_MIN),
            "mate at floor must still be shadowed"
        );

        // UI unmute: primary restored, mate still at MIN in the RMW payload.
        let mut written = [-1000i32; 24];
        written[14] = -200;
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert_eq!(mixer.src_pairs[7].params[0].gain_to_main, -200);
        assert_eq!(
            mixer.src_pairs[7].params[1].gain_to_main,
            MIXER_INPUT_GAIN_MIN,
            "intentional mate minimum must survive unmute"
        );
        assert!(mirror.saved_gains[15].is_none());
    }

    #[test]
    fn linked_pair_unmute_restores_both_channels() {
        let mut mixer = mixer_with_linked_pair(14, MixerSrcEntry::Analog(8));
        mixer.mutes_high[2] = true;
        mixer.mutes_high[3] = true;
        mixer.src_pairs[7].params[0].gain_to_main = MIXER_INPUT_GAIN_MIN;
        mixer.src_pairs[7].params[1].gain_to_main = MIXER_INPUT_GAIN_MIN;

        let mut mirror = RemoteUserMuteMirror::default();
        mirror.saved_gains[14] = Some(-200);
        mirror.saved_gains[15] = Some(-200);
        let mut written = [-200i32; 24];
        written[14] = -200;
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert!(!mixer.mutes_high[2] && !mixer.mutes_high[3]);
        assert_eq!(mixer.src_pairs[7].params[0].gain_to_main, -200);
        assert_eq!(mixer.src_pairs[7].params[1].gain_to_main, -200);
    }

    #[test]
    fn unmute_with_overlay_rmw_mate_at_min_works() {
        let remote = StudioRemote::default();
        let meter = StudioRemoteMeter::default();
        let mut mixer = mixer_with_linked_pair(14, MixerSrcEntry::Analog(8));
        mixer.mutes_high[2] = true;
        mixer.mutes_high[3] = true;
        mixer.src_pairs[7].params[0].gain_to_main = MIXER_INPUT_GAIN_MIN;
        mixer.src_pairs[7].params[1].gain_to_main = MIXER_INPUT_GAIN_MIN;

        let mut mirror = RemoteUserMuteMirror::default();
        mirror.saved_gains[14] = Some(-200);
        mirror.saved_gains[15] = Some(-200);
        // The UI sends a restored primary value but the overlaid mate is still MIN.
        let mut written = [-1000i32; 24];
        written[14] = -200;
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert!(!mixer.mutes_high[2] && !mixer.mutes_high[3]);
        assert_eq!(mixer.src_pairs[7].params[0].gain_to_main, -200);
        assert_eq!(mixer.src_pairs[7].params[1].gain_to_main, -200);
        // A second unmute would be a no-op, not a further restore.
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert_eq!(mixer.src_pairs[7].params[0].gain_to_main, -200);
        assert_eq!(mixer.src_pairs[7].params[1].gain_to_main, -200);
        let vals = mirror.overlay_mixer_input_gain(&mixer, &remote, &meter);
        assert_eq!(vals[14], -200);
        assert_eq!(vals[15], -200);
    }

    #[test]
    fn mutes_high_ducks_alsa_gain() {
        let remote = StudioRemote::default();
        let meter = StudioRemoteMeter::default();
        let mut mixer = mixer_with_source_at(12, MixerSrcEntry::Analog(8));
        mixer.mutes_high[0] = true;

        let mut mirror = RemoteUserMuteMirror::default();
        let vals = mirror.overlay_mixer_input_gain(&mixer, &remote, &meter);
        assert_eq!(vals[12], MIXER_INPUT_GAIN_MIN);
        assert_eq!(mirror.saved_gains[12], Some(-200));
    }

    #[test]
    fn remote_latch_alone_is_not_a_device_mute() {
        let mut remote = StudioRemote::default();
        remote.user_assigns[2] = MixerSrcEntry::Analog(8);

        let mut meter = StudioRemoteMeter::default();
        meter.user_mutes[2] = true;

        let mixer = mixer_with_source_at(12, MixerSrcEntry::Analog(8));
        let mut mirror = RemoteUserMuteMirror::default();
        let vals = mirror.overlay_mixer_input_gain(&mixer, &remote, &meter);
        assert_eq!(vals[12], -200);
    }

    #[test]
    fn quiet_fader_is_not_remote_mute_overlay() {
        let mut remote = StudioRemote::default();
        remote.user_assigns[2] = MixerSrcEntry::Analog(8);
        let meter = StudioRemoteMeter::default();
        let mut mixer = mixer_with_source_at(12, MixerSrcEntry::Analog(8));
        mixer.src_pairs[6].params[0].gain_to_main = -619;

        let mut mirror = RemoteUserMuteMirror::default();
        let vals = mirror.overlay_mixer_input_gain(&mixer, &remote, &meter);
        assert_eq!(vals[12], -619);
        assert!(mirror.saved_gains[12].is_none());
    }

    #[test]
    fn unmute_restores_saved_gain() {
        let remote = StudioRemote::default();
        let meter = StudioRemoteMeter::default();
        let mut mixer = mixer_with_source_at(12, MixerSrcEntry::Analog(8));
        mixer.mutes_high[0] = false;
        mixer.src_pairs[6].params[0].gain_to_main = MIXER_INPUT_GAIN_MIN;

        let mut mirror = RemoteUserMuteMirror {
            saved_gains: {
                let mut s = [None; 24];
                s[12] = Some(-200);
                s
            },
        };
        let vals = mirror.overlay_mixer_input_gain(&mixer, &remote, &meter);
        assert_eq!(vals[12], -200);
        assert!(mirror.saved_gains[12].is_none());
    }

    #[test]
    fn write_duck_sets_mutes_high() {
        let mut mixer = mixer_with_source_at(12, MixerSrcEntry::Analog(8));
        let mut mirror = RemoteUserMuteMirror::default();
        let mut written = [-200i32; 24];
        written[12] = MIXER_INPUT_GAIN_MIN;
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert!(mixer.mutes_high[0]);
        assert_eq!(
            mixer.src_pairs[6].params[0].gain_to_main,
            MIXER_INPUT_GAIN_MIN
        );
        assert_eq!(mirror.saved_gains[12], Some(-200));
    }

    #[test]
    fn write_mid_low_level_is_not_mute_duck() {
        let mut mixer = mixer_with_source_at(12, MixerSrcEntry::Analog(8));
        let mut mirror = RemoteUserMuteMirror::default();
        let mut written = [-200i32; 24];
        written[12] = -500;
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert!(!mixer.mutes_high[0]);
        assert_eq!(mixer.src_pairs[6].params[0].gain_to_main, -500);
        assert!(mirror.saved_gains[12].is_none());
    }

    #[test]
    fn write_level_clears_prior_mutes_high() {
        let mut mixer = mixer_with_source_at(12, MixerSrcEntry::Analog(8));
        mixer.mutes_high[0] = true;
        mixer.src_pairs[6].params[0].gain_to_main = MIXER_INPUT_GAIN_MIN;
        let mut mirror = RemoteUserMuteMirror {
            saved_gains: {
                let mut s = [None; 24];
                s[12] = Some(-200);
                s
            },
        };
        let mut written = [-1000i32; 24];
        written[12] = -300;
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert!(!mixer.mutes_high[0]);
        assert_eq!(mixer.src_pairs[6].params[0].gain_to_main, -300);
        assert!(mirror.saved_gains[12].is_none());
    }

    #[test]
    fn write_unmute_restores_saved_gain() {
        let mut mixer = mixer_with_source_at(12, MixerSrcEntry::Analog(8));
        mixer.mutes_high[0] = true;
        mixer.src_pairs[6].params[0].gain_to_main = MIXER_INPUT_GAIN_MIN;
        let mut mirror = RemoteUserMuteMirror {
            saved_gains: {
                let mut s = [None; 24];
                s[12] = Some(-200);
                s
            },
        };
        let mut written = [-1000i32; 24];
        written[12] = 0; // UI unmute sentinel
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert!(!mixer.mutes_high[0]);
        assert_eq!(mixer.src_pairs[6].params[0].gain_to_main, -200);
        assert!(mirror.saved_gains[12].is_none());
    }

    #[test]
    fn write_unmute_with_explicit_level() {
        let mut mixer = mixer_with_source_at(12, MixerSrcEntry::Analog(8));
        mixer.mutes_high[0] = true;
        mixer.src_pairs[6].params[0].gain_to_main = MIXER_INPUT_GAIN_MIN;
        let mut mirror = RemoteUserMuteMirror {
            saved_gains: {
                let mut s = [None; 24];
                s[12] = Some(-200);
                s
            },
        };
        let mut written = [-1000i32; 24];
        written[12] = -350; // UI restored / user-set level
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert!(!mixer.mutes_high[0]);
        assert_eq!(mixer.src_pairs[6].params[0].gain_to_main, -350);
        assert!(mirror.saved_gains[12].is_none());
    }

    #[test]
    fn write_ignores_trailing_extra_values() {
        let mut mixer = mixer_with_source_at(12, MixerSrcEntry::Analog(8));
        let mut mirror = RemoteUserMuteMirror::default();
        let mut written = vec![-200i32; 25];
        written[12] = MIXER_INPUT_GAIN_MIN;
        mirror.apply_mixer_input_gain_write(&mut mixer, &written);
        assert!(mixer.mutes_high[0]);
    }
}
