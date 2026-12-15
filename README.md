# Radtel RT-950 Pro driver for CHIRP

A [CHIRP](https://github.com/kk7ds/chirp) driver for the Radtel RT-950 Pro
handheld. The radio's clone protocol and memory layout were worked out from
the manufacturer's programming software (CPS v1.3.3). See
[docs/memory_map.md](docs/memory_map.md) for the details.

**Status:** experimental. Downloading and uploading have been tested on a
real RT-950 Pro, including AM channels, CTCSS, DCS and split tones, and a
settings change, and APRS. Back up your radio before uploading.

**Upstream:** the official CHIRP driver is PE1HVH's, now submitted as
[kk7ds/chirp#1778](https://github.com/kk7ds/chirp/pull/1778) (see issue
[#12180](https://chirpmyradio.com/issues/12180)). It subclasses CHIRP's
RT-920 driver and was tested on firmware 0.29 (10 zones of 99 channels).
Its documentation (memory map, protocol, test results) is at
[pe1hvh.github.io/chirp_radtel_rt950pro](https://pe1hvh.github.io/chirp_radtel_rt950pro/),
and owners with other firmware versions are invited to test it and report
back there. My pull request,
[kk7ds/chirp#1776](https://github.com/kk7ds/chirp/pull/1776), is closed in
its favour. This repo stays up for its CPS findings (protocol, memory map,
APRS offsets), which anyone is welcome to use.

## Supported

- 990 channels in 10 zones of 99. Each channel has its frequency, offset,
  tones, power, bandwidth, AM receive (including narrow AM, NAM) and
  name, plus PTT-ID, signalling group, busy lockout, scrambler,
  encryption and FHSS.
- Zone names.
- Zone tabs. The radio's Zone/All Channel setting (Function settings,
  0x9026) picks the view, as in PE1HVH's driver. In Zone Channel Mode, CHIRP
  shows each zone as its own tab, numbered 1–99 and titled with the zone's
  name. In All Channel Mode, it shows one list of 1–990. Change the setting,
  then save and reopen the image to switch views.
- VFO A, B and C.
- Function settings, including side keys, number-key long presses and the
  VFO scan range.
- DTMF: the current ID, code groups 1–15 (the ones a channel can use, as
  in the CPS), PTT ID and timing.
- APRS: callsign, SSID, paths, symbol, fixed position, beacons, forwarding
  and units. Images saved by older versions of the driver have no APRS
  data, and uploading one leaves the radio's APRS settings alone.
- The FM/AM/SSB receiver, laid out as in the CPS's "FM/AM/SSB Modulation"
  window: work mode and modulation mode, then FM, AM and SSB pages with
  the current frequency, 15 channels (frequency and name; SSB adds
  bandwidth and beat offset), steps and RX gain.

## Screenshots

These use a made-up demo image, not data from a real radio.

Zone tabs in Zone Channel Mode, with zone 1 named LOCAL:

![Memories for zone 1](docs/screenshots/memories_zone1.png)

Basic settings:

![Basic settings](docs/screenshots/settings_basic.png)

The FM/AM/SSB receiver's AM and SSB pages:

![AM receiver settings](docs/screenshots/settings_am.png)

![SSB receiver settings](docs/screenshots/settings_ssb.png)

## Use with CHIRP

1. Download `chirp/drivers/radtel_rt950pro.py`.
2. In CHIRP, turn on **Help → Developer Mode** and restart CHIRP.
3. Use **File → Load Module** and pick `radtel_rt950pro.py`.
4. Use **Radio → Download from radio** and choose Radtel, RT-950 Pro.

The module stays loaded only until CHIRP closes, so load it again each time
you start CHIRP.

## Layout

The files mirror their locations in the CHIRP source tree:

| Path | Purpose |
|---|---|
| `chirp/drivers/radtel_rt950pro.py` | the driver |
| `tests/unit/test_radtel_rt950pro.py` | unit tests, using a simulated radio |
| `tests/images/Radtel_RT-950_Pro.img` | synthetic test image for CHIRP's driver tests |
| `docs/driver_setting_docs.patch` | adds the radio to `tests/driver_setting_docs.yaml` |
| `docs/memory_map.md` | protocol and memory map |
| `tools/make_test_image.py` | regenerates the test image |

To run the tests, copy the files into a CHIRP checkout, apply the patch, and
run:

```
python -m pytest tests/unit/test_radtel_rt950pro.py
python -m pytest tests -k RT-950
```

## License

Written by Michael Muir, KM6ZJE.

GPL-3.0, the same as CHIRP.
