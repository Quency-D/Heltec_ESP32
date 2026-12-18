# LoRaTxButtonControl

**Every power-up or reset starts transmission automatically.** Connect a suitable
antenna or RF dummy load before applying power. Check that the default frequency,
bandwidth, power and duty cycle are appropriate for your hardware and permitted
in your test environment before running the example.

The first packet is `hello 1` at 865.000 MHz, 125 kHz, SF7, CR 4/5 and a requested
22 dBm. Random hopping starts off. All changes, including stopping TX, live only
in RAM. Resetting the board restores the defaults and restarts the packet count.

**To stop**, go to `TX TEST`, hold PRG for 0.5 s to open the menu, release,
tap once to highlight `Stop TX`, then hold to confirm. Repeat with `Start TX`
to resume. A packet already on air finishes even if you stop scheduling.

## Boards and display

Select the matching board in the Heltec ESP32 board package.

| Board | Board macro |
|---|---|
| Heltec WiFi LoRa 32(V4) | `WIFI_LORA_32_V4` |
| WiFi LoRa 32(V4 R8) | `WIFI_LORA_32_V4_R8` |

Use the onboard 128 x 64 OLED and PRG button (GPIO0, active low). The sketch
uses the board's OLED pins and enables the display supply by driving `Vext` low.
**TX starts even if the OLED fails to initialize.**

Where available, set **LoRa FEM Type** to match the RF front end on your board.
The OLED shows the requested power. On V4 R8, the KCT8103L gain table in
`src/driver/sx126x.c` contains only `{0}`. Actual RF output can exceed the
displayed value, including the 22 dBm default.

The sketch calls `Serial.begin(15200)` at startup. It accepts no serial commands
and prints no packet or status logs. Use PRG and the OLED for all controls.
Set **Core Debug Level** and **LoRaWan Debug Level** to **None** to minimize
system logging. Boot messages, activation prompts and library diagnostics may
still appear.

## One-button controls

Tap PRG to cycle through the three pages. Hold for 0.5 s to open the current
page's menu, starting at `Back`. Release between actions. In a menu, tap to
advance and hold to select. The list wraps around.

| Page | Menu item | Default | Choices or limits |
|---|---|---|---|
| TX TEST | Stop TX / Start TX | Running | Stop or resume |
| TX TEST | Frequency | 865.000 MHz | 860.000 to 928.000 MHz |
| TX TEST | Interval | 1000 ms | 100 to 3600000 ms |
| RADIO SETTINGS | Bandwidth | 125 kHz | 125, 250 or 500 kHz |
| RADIO SETTINGS | SF | SF7 | SF5 to SF12 |
| RADIO SETTINGS | CR | 4/5 | 4/5, 4/6, 4/7 or 4/8 |
| RADIO SETTINGS | Power | 22 dBm | -9 to 22 dBm |
| RANDOM HOP | Random hop | OFF | OFF or ON |
| RANDOM HOP | Hop min | 860.000 MHz | 860.000 to 928.000 MHz |
| RANDOM HOP | Hop max | 928.000 MHz | 860.000 to 928.000 MHz |

- **Lists** open on the current value. Tap to advance, then hold to apply.
- **Numbers** show an underline under the active digit. Tap to increment that
  digit, wrapping 9 to 0 without carrying. Hold to move to the next digit.
  Frequencies use 1 kHz resolution. The seven-digit interval uses 1 ms
  resolution, so `0001000 ms` means one second.
- Hold on the last digit to reach `Apply` and `Back`. Tap to switch, then hold
  to confirm. An invalid value displays a reason and leaves the active value
  unchanged. For a number, editing restarts at the first digit.
- Select `Back` to discard an edit and return to the menu. After 30 seconds of
  inactivity the menu closes and discards any unconfirmed change. The OLED stays
  on and opening a menu never pauses TX.

## Reading the TX page

`TX TEST` shows the current or most recent packet's frequency, sequence number
and result. `TX` means sending, `RUN` means waiting for the next packet, and
`STOP / TX` means the final packet is still on air. `STOP` means idle.
`RF err` stops scheduling if the selected frequency fails validation.

This is raw LoRa. Packets carry `hello <number>` with variable length, CRC on
and normal IQ. The preamble is 8 symbols, increased to 12 by the driver for
SF5 and SF6. The interval starts at TX completion or timeout (3000 ms).
Resuming requests the next packet as soon as the radio is free. Confirmed
changes affect future packets. Editing the interval keeps the previous TX end
time as the reference.

With hopping enabled, each packet picks a random frequency starting at
`Hop min` in 100 kHz steps up to and including `Hop max` if aligned. The span
must cover at least two channels when hopping is on. With hopping off, the
limits may be equal. The minimum can never exceed the maximum.
`Fixed freq` on `RADIO SETTINGS` shows the frequency used when hopping is off.
