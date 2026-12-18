# LoRaTxSerialControl

**Connect a suitable antenna or RF dummy load before powering up.** This raw
LoRa test starts sending `hello 1` immediately on first use and resumes sending
with valid saved settings on subsequent boots. Use `lora stop` to pause TX.
The onboard OLED shows the configuration. Send `lora show` at 115200 baud to
read it over serial.

## Supported boards

- Heltec WiFi LoRa 32(V4) (`heltec_wifi_lora_32_V4`, `WIFI_LORA_32_V4`)
- WiFi LoRa 32(V4 R8) (`heltec_wifi_lora_32_V4_R8`, `WIFI_LORA_32_V4_R8`)

Select the matching board and LoRa FEM type in the Heltec ESP32 board package.
The sketch rejects other boards and conflicting board macros.

## RF safety

**The displayed power is a request to the driver.** The current V4 R8
KCT8103L gain table in `src/driver/sx126x.c` contains only `{0}`, so the driver
applies no gain compensation for the external amplifier. Actual RF output can
exceed the requested value, including the 22 dBm default.

Check the frequency, bandwidth, output power and duty cycle allowed at your
location before running this test. The 860-928 MHz range is the sketch's test
range. Check the entire hop range before enabling Random Hop.

## Defaults

| Setting | Default | Accepted range |
|---|---:|---:|
| Fixed frequency | 865000000 Hz | 860000000-928000000 Hz, inclusive |
| Bandwidth | 0 (125 kHz) | 0 (125 kHz), 1 (250 kHz), or 2 (500 kHz) |
| TX power | 22 dBm | -3 to 22 dBm |
| TX interval | 1000 ms | 100-3600000 ms |
| Random Hop | OFF | ON or OFF |
| Hop range | 860000000-928000000 Hz | Within the test frequency range |

## Flash storage and reset

Configuration commands automatically save all seven values, including both
hop limits, in a single versioned NVS record named `config` in the
`loratxserial` namespace. The sketch checks the record length, CRC32, version,
parameter limits and hop range before using any saved value. It commits a
change before applying it and replying `OK`. A matching saved configuration
skips the write. If saving fails, `ERR save failed` leaves the active settings,
scheduler and display unchanged. Retry the command before cycling power.

| Flash contents at boot | Settings | Scheduler |
|---|---|---|
| No record | Defaults | Start immediately |
| Valid record | Saved settings | Start immediately |
| Unreadable, invalid or incompatible record | Defaults | Stop and wait for `lora start` |

The sketch only reads NVS at startup. If the board package has already erased
NVS during recovery, the missing record follows the first-use behavior.
After a read or validation failure, use
`lora show` to inspect the active defaults. A successful configuration command
or `lora reset` can save a fresh record. Start transmission separately with
`lora start` when ready.

`lora reset` restores and saves the defaults without rebooting. It preserves
the current run/stop state and packet counter. A packet already on air finishes
with its original settings.

The run/stop state and packet counter live only in RAM. A power cycle or board
reset starts the packet sequence at `hello 1`, even after `lora stop`.
Sending packets and using `lora help`, `lora show`, `lora start` or `lora stop`
never write the record.

## OLED

The 128 x 64 OLED stays on and shows the default settings on first use.

```text
RUN    FIXED   BW125kHz
F 865000000 Hz
H 860000000-928000000
P 22 dBm       1000 ms
```

The first line shows scheduling (`RUN` or `STOP`), mode (`FIXED` or `HOP`) and
bandwidth. `F` is the fixed frequency, even in hop mode. `H` shows both hop
limits in Hz. The last line shows requested power and the post-TX interval.
The sketch redraws at startup and when the displayed settings or scheduler
state change. Updates requested during TX wait until the radio is idle.
Packet counts, individual hop frequencies and TX events never trigger periodic
redraws. If display initialization fails, serial control and radio operation
remain available.

## Serial port

Use the board's default Arduino `Serial` port at 115200 baud. The sketch only
replies to complete, nonempty command lines, including invalid commands. It
prints no startup banner, packet logs, timeouts or background errors. Boot
messages, activation prompts and low-level diagnostics are controlled separately
by the system and libraries.

The parser is non-blocking. It reads at most 32 bytes per `loop()` pass, accepts
CR, LF, and CRLF line endings, ignores empty lines, and allows at most 127
command bytes. An overlong line is discarded through its line ending and
produces one `ERR command too long` response. An embedded NUL byte invalidates
the entire command and returns `ERR invalid parameter`.

Keywords are case-insensitive. Numeric parameters are decimal and are checked
for missing values, extra values, signs, overflow, and trailing characters.
Unsigned parameters reject a leading minus sign.

## Commands

| Command | Result |
|---|---|
| `lora help` | Print all commands. |
| `lora show` | Print scheduler state and the configuration for the next TX. |
| `lora start` | Start scheduling TX packets. |
| `lora stop` | Stop scheduling packets that have not begun. |
| `lora reset` | Restore and save all default settings without rebooting. |
| `lora freq <Hz>` | Set the fixed-mode frequency. |
| `lora bw <index>` | Set bandwidth to 0 (125 kHz), 1 (250 kHz), or 2 (500 kHz). |
| `lora power <dBm>` | Set TX power from -3 through 22 dBm. |
| `lora interval <ms>` | Set the post-TX interval from 100 through 3600000 ms. |
| `lora hop on` | Enable Random Hop if the range has at least two channels. |
| `lora hop off` | Return to the configured fixed frequency. |
| `lora hop range <minHz> <maxHz>` | Set the inclusive Random Hop range. |

### Example success responses

```text
OK FREQ=865000000
OK BW=0 (125 kHz)
OK POWER=22 dBm
OK INTERVAL=1000 ms
OK HOP=ON
OK HOP=OFF
OK HOP_RANGE=860000000-928000000
OK TX_TEST=RUNNING
OK TX_TEST=STOPPED
OK RESET
```

### Error responses

```text
ERR unknown command
ERR missing parameter
ERR invalid parameter
ERR invalid frequency
ERR invalid bandwidth
ERR invalid tx power
ERR invalid interval
ERR invalid hop range
ERR command too long
ERR save failed
```

### `lora show` field layout

```text
LoRa TX Test:
  State          : RUNNING|STOPPED
  TX In Progress : YES|NO
  Mode           : RANDOM|FIXED
  Frequency      : <Hz> Hz
  Hop Range      : <minHz> - <maxHz> Hz
  Bandwidth      : <index> (<kHz> kHz)
  TX Power       : <dBm> dBm
  Interval       : <ms> ms
```

`Frequency` always reports the configured fixed-mode frequency, even in Random
Hop mode. `TX In Progress` reports whether a packet is currently on air.

## Runtime behavior

Packets carry `hello <number>`. Configuration changes apply to future packets.
`lora stop` prevents new packets and allows any current TX to finish. The sketch
continues accepting commands and servicing radio interrupts and software timers.
Resuming with `lora start` requests an immediate packet once the radio is free.
Repeating `lora start` while running leaves the timer unchanged.

Each TX completion or timeout starts the interval and puts the radio to sleep
to disable the external amplifier between packets. Changing the interval keeps
the previous TX end time as the reference.

The fixed radio parameters are LoRa SF7, coding rate 4/5, an 8-symbol preamble,
variable-length payload, CRC enabled, normal IQ, and a 3000 ms TX timeout.

## Random Hop

Random Hop uses `srand1()` and `randr()` from the LoRaMac utilities. Candidate
frequencies start at the lower limit and use a 100000 Hz step.

```text
channelCount = (max - min) / 100000 + 1
index        = randr(0, channelCount - 1)
frequency    = min + index * 100000
```

The maximum is an inclusive upper bound but does not need to lie on the 100 kHz
grid. Random Hop requires at least two candidate frequencies. A one-channel
range may be stored while Hop is off, but enabling Hop with that range returns
`ERR invalid hop range`.

The sketch checks the test range and `Radio.CheckRfFrequency()` before each
`Radio.SetChannel()`. If the check fails, the scheduler stops silently without
sending or incrementing the packet number. Serial commands remain available.
