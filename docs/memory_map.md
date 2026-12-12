# Radtel RT-950 Pro — protocol and memory map

Source: OEM CPS `BT-RT950PRO_CPS.exe` v1.3.3 (.NET Framework 4, namespace `KDH`),
analysed statically with REA. Main classes: `KDH.RWDataOperation` (serial
protocol and encode/decode), `KDH.QtTables` (tone tables), `KDH.ChannelData`.

## Serial link

115200 baud, 8N1. The CPS times out after 1 s and retries.

| Step | PC sends | Radio replies |
|---|---|---|
| 1 | `PROGRAMBT9000U` | `06` |
| 2 | `F` | 16 bytes (not used) |
| 3 | `M` | 12 bytes: `RT-950`, NUL padded (CPS rejects any other model) |
| 4 | `SEND` + 21 bytes | `06` (selects the XOR key, see below) |
| read | `R` addrH addrL `80` | echo of the 4-byte header + 128 data bytes |
| write | `W` addrH addrL `80` + 128 bytes | `06` |
| APRS read / write | `T` / `X` addrH addrL `80` | separate address space 0x0000–0x0080 |
| end | `E` | — |

### Encryption

The data bytes of every block use the same 4-byte rolling XOR as the
Baofeng UV-17Pro (`baofeng_uv17Pro._crypt`). Key table (20 entries):
`"BHT ", "CO 7", "A ES", ...`. The key index comes from the SEND frame:

```
b4 = frame[4]
idx = (b4 - 32) * 2 + 1  if b4 & 0x20  else  (b4 - 16) * 2
key = frame[4 + idx + 1]
```

The CPS randomises the frame. The driver sends the fixed UV-17Pro frame,
which selects key 1 (`"CO 7"`).

## Address ranges (start, end-exclusive)

| Range | Contents | Driver |
|---|---|---|
| 0x0000–0x7BC0 | 990 channels × 32 bytes (10 zones × 99). 247.5 blocks, so the last block transferred is 0x7B80–0x7BFF. | decoded |
| 0x8000–0x8080 | VFO A / B / C | decoded |
| 0x9000–0x9080 | function settings (3 parts) | decoded |
| 0xA000–0xA180 | DTMF | decoded |
| 0xB000–0xB100 | FM/AM/SSB receiver settings and channels | decoded |
| 0xC000–0xC100 | zone names, 10 × 16 bytes (12 used, 0xFF padded) | decoded |
| 0xD000–0xD300 | FM/AM/SSB channel names | decoded |
| APRS 0x0000–0x0080 | APRS settings (`T`/`X` commands) | decoded |

The CPS reads APRS last, in the same session (`T 00 00 80`, same reply
format and encryption as `R`), and writes it with `X 00 00 80` + 128 bytes
(acked with `06`). The driver stores it in the image at 0xD300–0xD37F.
0xD380–0xD38F is reserved and always 0xFF. The `F` response hasn't been
decoded and may identify the individual radio, so the driver neither stores
nor logs it.
Images saved before this change end at 0xD300. The driver pads them and does
not write APRS from them.

## Channel record (32 bytes)

| Offset | Field |
|---|---|
| 00–03 | RX frequency, little-endian BCD, 10 Hz units |
| 04–07 | TX frequency (same encoding; `FF FF FF FF` = TX off) |
| 08–09 | RX tone, u16 LE |
| 0A–0B | TX tone, u16 LE |
| 0C | low nibble: signalling group 0–14 (shown as 1–15) |
| 0D | low nibble: PTT-ID 0=Off 1=BOT 2=EOT 3=Both |
| 0E | high nibble: scrambler 0–8; low nibble: power 0=High(8 W) 1=Middle(4 W) 2=Low(1 W) |
| 0F | b7 FHSS learn, b6 narrow, b5–4 encryption 0–3, b3 busy lockout, b2 scan add, b1 unused, b0 AM receive |
| 10–12 | FHSS code, 24-bit LE (top bit masked) |
| 13 | `A0` = FHSS code set, `FF` = none |
| 14–1F | name, 12 bytes GB2312, `FF` padded |

A channel is empty if bytes 00–03 are all `FF` or all `00`. The CPS writes
empty channels as 32 × `FF`.

### Tones

- `0x0000`: off.
- High byte non-zero: CTCSS in 0.1 Hz (e.g. 670 = 67.0 Hz). The CPS accepts
  non-standard tones from 60.0 to 260.0 Hz.
- High byte zero, low byte 1–105: DCS normal; 106–210: DCS inverted. The
  table order is `sorted(chirp_common.DTCS_CODES + (645,))`, checked to match
  the CPS table exactly.

## VFO A / B / C (0x8000, 0x8020, 0x8040 — 32 bytes each)

| Offset | Field |
|---|---|
| 00–07 | frequency, one decimal digit per byte, 10 Hz units (e.g. `01 04 05 05 02 05 00 00` = 145.525 MHz) |
| 08–0B | RX / TX tone (same encoding as channels) |
| 0D | low nibble: busy lockout |
| 0E | bits 5–4: offset direction 0 none, 1 +, 2 −; low nibble: signalling group |
| 10 | high nibble: scrambler; low nibble: power |
| 11 | b7 FHSS learn, b6 narrow, b5–4 encryption, b1–0 AM |
| 12 | band 0 VHF, 1 UHF. Greyed out in the CPS and set from the frequency: UHF from 300 MHz. |
| 13 | low nibble: step 2.5/5/6.25/8.33/10/12.5/20/25/50/100 kHz |
| 14–1A | offset, one digit per byte, 100 Hz units (`00 00 00 06 00 00 00` = 0.6 MHz) |

## Function settings (0x9000–0x905F)

Unless noted, each value is the low nibble of its byte (the CPS reads
`byte & 0x0F`, modulo the list length). The CPS writes each byte whole, so
the unused bits become 0; the driver does the same. Option lists are in
`radtel_rt950pro.py`.

The CPS hides two of these: active band (9018) and weather channel (9025).
The driver keeps their bytes but doesn't show them.

| Address | Setting | | Address | Setting |
|---|---|---|---|---|
| 9000 | squelch 0–9 | | 9020 | VOX delay 0.5–2.0 s |
| 9001 | battery save | | 9021 | menu exit time |
| 9002 | VOX level | | 9024 | power-on delay |
| 9003 | backlight timeout | | 9025 | weather channel |
| 9004 | dual watch | | 9026 | zone / all-channel list |
| 9005 | timeout timer | | 9027 | tone scan save |
| 9006 | beep | | 9028 | VOX on/off |
| 9007 | voice prompt | | 9029–902C | side key 1/2 short/long |
| 9008 | language | | 902D–902F | current zone A/B/C |
| 9009 | DTMF sidetone | | 9039 | A/B U/V transfer |
| 900A | scan resume | | 903A | sound transfer |
| 900B | PTT ID | | 903B–903F | keys 0–4 long press (`& 0x1F`) |
| 900C | PTT ID delay | | 9040–9044 | keys 5–9 long press (`& 0x1F`) |
| 900D–900F | display mode A/B/C | | 9045 | FM radio RX interruption |
| 9010 | auto key lock | | 9046 | breathing light |
| 9011 | alarm mode | | 9047 | NOAA alarm |
| 9012 | alarm sound | | 9048 | FM radio backlight |
| 9014 | tail noise clear | | 9049–904A | VFO scan low, u16 LE MHz |
| 9015 | repeater tail clear | | 904B–904C | VFO scan high, u16 LE MHz |
| 9016 | repeater tail detect | | | |
| 9017 | end-of-TX sound | | | |
| 9018 | active band A/B/C | | | |
| 9019 | FM radio (0 = on) | | | |
| 901A | work mode A b1–0, B b3–2, C b5–4 | | | |
| 901B | keypad lock | | | |
| 901C | power-on display | | | |
| 901D | Bluetooth programming | | | |
| 901E | tone burst | | | |

Bytes 9013, 901F, 9022–9023, 9030–9038 and 904D–905F are not used by the CPS.

## DTMF (0xA000–0xA17F)

| Address | Field |
|---|---|
| A000–A004 | current ID, up to 5 digits, index into `0123456789ABCD*#`, `FF` terminated |
| A006 | PTT ID (low nibble) |
| A007 / A008 | digit on time / off time: 50, 100, 200, 300, 500 ms |
| A020 + 16·n | code group n (n = 0–21), up to 6 digits, same encoding. Channels can select only groups 1–15, and the CPS and the driver show only those. |

## Frequency limits (CPS)

- Entry allowed from 18 to 1000 MHz.
- RX only: FM broadcast 65–108 MHz, airband 108–136 MHz (AM).
- RX and TX: 136–174, 200–260, 350–400 and 400–470 MHz.

## APRS (T/X address space 0x00–0x7F, stored in the image at 0xD300)

The CPS writes each option as a whole byte and reads it back as
`byte & 0x0F` modulo the list length, unless noted.

| Offset | Field | | Offset | Field |
|---|---|---|---|---|
| 00 | APRS on/off | | 1B | user-defined symbol (`& 0x7F`, 90 entries) |
| 01 | GPS on/off | | 1C | APRS channel A/B/C |
| 02 | position format | | 1D | priority: call / APRS |
| 03 | speed unit | | 1E | data TX delay |
| 04 | distance unit | | 1F | APRS channel mute |
| 05 | altitude unit | | 20 | decode prompt tone |
| 06 | time zone (`& 0x1F`, −12…+14) | | 21 | RX auto pop-up |
| 07 | `'N'` or `'S'` | | 22 | beacon TX type |
| 08 / 09 / 0A | latitude minutes / degrees / seconds | | 24 | timed beacon interval |
| 0B | `'W'` or `'E'` | | 26 | Mic-E status |
| 0C / 0D / 0E | longitude minutes / degrees / seconds | | 27 | TNC data type |
| 0F–10 | altitude in metres, signed 16-bit LE | | 28 / 29 / 2A | forward channel / routing / wait |
| 11–16 | callsign, ASCII, `FF` padded | | 2B–30, 31 | custom path 1, its SSID |
| 17 | SSID | | 32–37, 38 | custom path 2, its SSID |
| 18 | routing | | 4E | send custom message |
| 19 | position source: fixed / GPS | | 4F–76 | custom message, 40 bytes GB2312, `FF` padded |
| 1A | station symbol | | 77 / 78 | TX data reporting / beacon pop-up time |

Bytes 23, 25, 39–4D and 79–7F are not used by the CPS.

## FM/AM/SSB receiver (0xB000, names at 0xD000)

From the CPS `GetModulationInfo_Parameter` / `SetModulationInfo_Parameter`
and the `FormModulation` window. Each band has 16 entries: entry 0 is the
current frequency ("Cur Freq") and entries 1–15 are channels. Frequencies
are little-endian 16-bit; 0 or 0xFFFF means empty.

| Offset | Field | Values |
|---|---|---|
| 00–1F | FM frequencies ×16 | 10 kHz units, 64.00–108.00 MHz |
| 20 | FM current channel | `% 15`, channels 1–15 |
| 21 | work mode | VFO Mode, CH Mode |
| 22–41 | AM frequencies ×16 | kHz: 153–279, 520–1710, 2300–26100 |
| 42 | AM current channel | `% 15` |
| 43 | modulation mode | FM, AM, LSB, USB, CW |
| 44 | AM RX gain | AGC, 0 … −35 dB |
| 45–94 | SSB channels ×16, 5 bytes each | freq (kHz, 150–30000), bandwidth, beat offset |
| 95 | SSB current channel | `% 15` |
| 96 | SSB step | 1, 5, 10, 100, 500, 1000 kHz |
| 97 | AM step | 1, 5, 10, 100 kHz |
| 98 | SSB RX gain | AGC, 0 … −35 dB |
| 99–FF | unused | the CPS writes FF |

SSB bandwidth is 0.5, 1.0, 1.2, 2.2, 3.0 or 4.0 kHz (CPS default 3.0). The
beat offset is a signed 16-bit value in Hz; the CPS accepts −32760 to
+27240 and stores 0 outside that range.

Names are three tables of 16 × 16 bytes (12 characters used, FF padded):
FM at 0xD000, AM at 0xD100, SSB at 0xD200. Entry 0 of each has no name.

When a channel's frequency is cleared, the CPS also clears its name and
resets the SSB bandwidth and offset. A blank current frequency becomes the
bottom of the band (64.00 MHz, 153 kHz, 150 kHz).

## Notes on what the driver shows

- CTCSS: the CPS accepts any tone from 60.0 to 260.0 Hz. The driver maps
  only the tones in CHIRP's standard list; anything else reads as no tone,
  since CHIRP can't display it.
- The FM/AM/SSB current-channel bytes (0xB020, 0xB042, 0xB095) are hidden
  in the CPS. The driver keeps them unchanged and doesn't show them, as for
  active band (0x9018) and weather channel (0x9025).
