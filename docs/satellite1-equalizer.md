# Satellite1 speaker EQ

The Satellite1 device in Home Assistant exposes a **Speaker EQ profile**
dropdown with **Bypass**, **Sat1.2 Smart Speaker (10/26)**, and **Sat1.1 Smart
Speaker**. The dropdown shows the XMOS-confirmed profile. It has no selected
value while a new selection is unconfirmed or the EQ is unavailable.

The ESPHome native API action `set_speaker_eq_profile` is also available.
In a Home Assistant automation, use the device's registered action name:

```yaml
action: esphome.<device_name>_set_speaker_eq_profile
data:
  profile_id: bypass
```

`bypass` disables EQ on XMOS. It covers unprocessed playback, so there is no
separate Flat selection.

`sat1_2_smart_speaker` selects the Beta 2 **Sat1.2 Smart Speaker (10/26)** preset.
Its +8 dB preamp and boosted band can engage the limiter; headroom and limiter
behavior have not been verified on hardware for this port.

`sat1_1_smart_speaker` selects **Sat1.1 Smart Speaker**, a port of the
[FutureProofHomes Music Assistant preset](https://docs.futureproofhomes.net/assets/satellite1_eq_preset.txt).
It uses the published +5 dB preamp and six filters with the XMOS limiter set to
−1 dB, 1 ms attack, and 100 ms release. Disable the matching EQ preset in Music
Assistant when using this firmware profile to avoid applying the same EQ twice.
Music Assistant's volume normalization is a separate player setting.

## Define presets at build time

The shipped presets live in [`config/common/dsp.yaml`](../config/common/dsp.yaml)
under `satellite1.speaker_eq.profiles`. Edit or add a profile there and rebuild
ESPHome. Code generation validates the filter parameters and section budget,
then builds read-only profile tables and the dropdown options from the same
list. No XMOS rebuild is needed.

Use a unique, stable `id` for each preset. The API and startup restore use this
ID; `name` is the dropdown label. IDs can be up to 63 characters. Changing
the name, tuning, or list order preserves the saved selection and uses the
new tuning at startup. Renaming or removing the saved ID falls back to
Bypass once XMOS confirms it. Older builds' numeric selections migrate for
the shipped presets and Bypass. Bypass itself is always available on
compatible XMOS firmware and is not part of the list.

## Application and startup

The action queues a selection. The `satellite1.speaker_eq` log reports the
confirmed profile after XMOS publishes any requested routing change and, for an
EQ preset, returns a successful design status and exact slot readback. The action
call itself does not confirm application. The firmware retries transient failures
and reconciles XMOS readback before resending a write. The global command
status is diagnostic only; it does not confirm a write. A new headroom rejection
stops the request. If slot writes cannot be confirmed after three attempts,
the request also stops without saving the selection. Selecting the profile
again starts a new attempt.

Bypass is the default until XMOS confirms another choice. Satellite1 saves only
the confirmed profile ID; the preset coefficients are built into ESP firmware.
After an ESP reboot or XMOS reconnect, the controller waits for compatible XMOS
firmware and restores the saved selection if needed. A failed request does not
replace the saved choice. The EQ operates on the shared playback stream and does
not change DAC routing or select profiles when an output changes.

The component probes XMOS resource 231 for API 1.0 at 48 kHz only after
Satellite1 makes audio available. XMOS firmware that refuses the resource
or reports incompatible capabilities leaves the feature unavailable. The
standard config embeds XMOS `v1.1.0-dev.154`, which provides this resource.
Speaker EQ does not participate in audio startup or firmware update decisions.
