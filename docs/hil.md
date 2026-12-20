# Conducted SDR transmit tests

Use [the offline UHD kit](install.md#uhd-46-offline-kit), a B205mini, a calibrated analyzer or power meter, a second SDR, rated fixed attenuators, coax and a shielded 50 Ω setup. Keep antennas disconnected. Check the worst-case TX level, pad power ratings, minimum path attenuation and each instrument's input limit before enabling TX. Verify the actual level on the analyzer before connecting the receiving SDR. Keep the whole path terminated, including unused splitter ports. Follow the [Ettus B2x0 hardware precautions](https://files.ettus.com/manual_archive/v4.6.0.0/html/page_usrp_b200.html). Stop if attenuation, isolation or input ratings are uncertain.

## Set up a radio

1. Run `sim-uhd hil probe --json`. Record the serial, image inventory, USB controller, clock source and loaded UHD version. Use `uhd_usrp_probe --args serial=SERIAL` to verify channels, antenna selection and references. Discovery alone does not verify loaded FPGA images.
2. Copy `examples/hil_b205mini.toml` and its adjacent `hil/` directory. Replace EXAMPLE0 and the illustrative calibration and losses. Never use the example levels to drive hardware. The scenario's antenna port sets the DUT frequency, sample rate, bandwidth and full scale. Each mapped port streams sc16 on one device channel. Other software outputs can coexist.
3. For a calibration sweep, obtain approval for the entire gain range and continuous transmission. Each tone lasts until you enter a reading. A short-burst-only setup must use an existing measured table. The following example requires a bench cleared for both gain settings.

```sh
sim-uhd calibrate --model b205mini --serial SERIAL --channel 0 \
  --frequencies 915MHz --gains 0,10 --backoff 10dB --rate 4MS/s \
  --tone-offset 100kHz --instrument "meter and fixture ID" --out hil/unit.json
```

Confirm only after checking the displayed settings. Enter dBm at the **radio connector** for the 915.1 MHz tone, correcting the meter reading for the measurement fixture. Enter `q` to abort. The file records measured power plus backoff. Repeat for each channel and intended center frequency. Use the same clock, sample rate, antenna, bandwidth and RF chain when measuring and playing back. Gain and frequency interpolation is linear with no extrapolation. Avoid compression and check intermediate points independently.

Set `calibration = "hil/unit.json"`. Enter the actual DUT path loss once per element under `[[hil.tx]]`, including pads, cable, matrix ports and converter gain (negative loss). For a converter use e.g. `converter = { lo = "1830 MHz", injection = "high" }` with a 915 MHz port and 915 MHz radio IF. A table with `at = "device"` uses IF, while `at = "port"` uses the DUT frequency. High injection conjugates the outgoing IQ.

## Verify timing and power

- Start at minimum gain. Set the port full scale to the measured minimum-gain full scale minus total path loss. Adjust simulated emitter power so the dry-run peak is below full scale and within the instruments' usable range. Check the fixed 32 MHz master clock and 4 MS/s setting. Require no unresolved capacity warnings for the bench.
- Run `sim lint case.toml` and `sim dry-run case.toml` first. Arm the analyzer at 915.1 MHz with gated power measurement over the steady part of the 500 ms burst. Run `sim-uhd run --hil case.toml --out run1` only with the attenuated path connected. Measure at the DUT end. Compare to the CW link power reported for the port by dry-run. Record expected, measured, residual, calibration tolerance and measurement uncertainty. Pass only within the declared tolerance. Investigate clipping, compression or incorrect path loss before continuing.
- Repeat into the second SDR with fixed gain and verify offset, duration, clean spectrum and no receive overflow. Check the manifest's rate, time spec, gain, residual and sample count (2,000,000 for the unshortened example). Require burst acknowledgement and no underflow. Run `sim-uhd replay run1/run/manifest.json` with the radio disconnected. Replay compares digital hashes. RF captures contain independent oscillator and noise errors.
- For multiple radios distribute one 10 MHz reference and PPS, set both `clock_source` and `time_source` to `"external"` on each, and verify lock, equal start timestamps and aligned pulses on a common capture instrument. Measure cable skew separately. For X410 use `model = "x410"`, TX/RX0, channels 0–3, a compatible image and master clock, and `links = 2` for four full-rate channels. Configure actual addresses via `args` and declare measured aggregate NIC capacity and shared PCIe routes. Declaring links does not configure routing or guarantee host throughput.

## Decode reference replies

Use only a facility approved for isolated conducted testing of the reference waveform. A B205mini cannot cover 1030 and 1090 MHz together. To keep the physical center at 915 MHz, copy `examples/reference_modeac.toml` beside the original, retain the simulation's 1030 MHz interrogators and 1090 MHz transponders, and append this antenna port.

```toml
[[antenna_ports]]
name = "replies"
platform = "rx_site"
mount = "mast"
center_frequency = "1090 MHz"
sample_rate = "10 MS/s"
bandwidth = "8 MHz"
full_scale = "-40 dBm"
sinks = ["recording"]
```

Copy the measured device, TX and resource entries, map `port = "replies"`, use a 40 MHz master clock, and set `converter = { lo = "175 MHz", injection = "low" }` under the TX mapping. Capture the 915 MHz IF directly before conversion, with no physical upconverter in this test. Use measured IF losses only and set the actual full scale as above. For a subsecond burst shorten the render duration to 500 ms and compare only frames within that window. Check dry-run again. Start capture before playback at 10 MS/s with at least 8 MHz usable bandwidth. Save single-channel ci16_le or cf32_le SigMF with sample rate, sample start zero and actual center frequency.

Run the prompt 13 decoder on both the capture and the port recording from the same run, on the source machine.

```sh
cargo run --release --locked -p iqsim-testtools --example replies -- capture.sigmf-data
cargo run --release --locked -p iqsim-testtools --example replies -- path/to/replies.sigmf-data
```

Compare clean F1 times after removing the constant start offset, code words and counts. Require a nonempty baseline and matching isolated replies without extra clean frames. Check the Mode A codes present in the window against 4521, 1200 and 6543. Mode C words also print in octal. A downlink-only capture cannot determine interrogation mode by itself. Save the analyzer trace, both recordings, decoder output and privileged manifest separately.

## Optional device smoke test

The source-tree test below uses a 32 MHz master clock and checks a refused 3 MS/s request before sending at 1 MS/s. It transmits zero IQ at 915 MHz, 0 dB gain, for 491.52 ms and then 4.096 ms. The second burst intentionally runs dry. Zero IQ may still produce LO leakage. Use a terminated path and the serial of the intended B205mini. CI skips this test.

```sh
IQSIM_B205MINI_SERIAL=SERIAL cargo test --offline --locked -p iqsim-hil \
  --features uhd --test b205mini -- --ignored --nocapture
```

## Inject a received signal

Use the UHD build and images described in [the offline kit](install.md#uhd-46-offline-kit). Copy [the RX example](../examples/sdr_rx.toml) to `case.toml`. Replace `REPLACE` with the serial from `sim-uhd hil probe` and set measured USB and disk capacities. This example receives 10 ms at 915 MHz and 1 MS/s, then emits the captured envelope from the simulated beacon. The configured 30 dBm is simulated full-scale power. Hardware gain controls the captured codes. The radio does not transmit.

```sh
sim-uhd lint case.toml
sim-uhd run --realtime case.toml --out rx-run
sim-uhd replay rx-run/run/manifest.json
```

Use `sim-uhd dry-run case.toml` for geometry and resource estimates without opening the radio. The survey assumes a full-scale tone at the carrier. Allow time for kernel preparation before the device starts. Output block zero is due 500 ms after the first device sample in this example. Choose a latency that covers packet buffering, filter lookahead, a block and rendering. A missed deadline or stream discontinuity fails the run. Check the error and use a fresh output directory after correcting the cause. Replay needs the matching build and the privileged recording under `run/`. It works with the radio disconnected. Keep these files separate from the consumer recordings.
