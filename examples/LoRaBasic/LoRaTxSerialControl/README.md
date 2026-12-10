# LoRaTxSerialControl

`LoRaTxSerialControl` is a non-blocking raw LoRa TX test for Heltec RC32 and
WiFi LoRa 32(V3). It accepts serial commands at 115200 baud, sends
`hello <number>` packets, and services `Radio.IrqProcess()` on every `loop()`
pass.

This example does not run LoRaWAN and does not save settings to flash. Resetting
the board restores all defaults.

## Supported boards

- Heltec RC32 (`heltec_rc32`, `HELTEC_RC32`)
- Heltec WiFi LoRa 32(V3) (`heltec_wifi_lora_32_V3`, `WIFI_LORA_32_V3`)

The sketch intentionally stops compilation for other boards or conflicting
board macros. Radio pins are selected by the Heltec board package and library;
the sketch does not define them itself.

## RF safety

Connect a suitable antenna or RF dummy load before transmitting. Select a
frequency, bandwidth, power, duty cycle, and test environment that comply with
the regulations for your location. The 860-928 MHz range is only the explicit
test boundary used by this example; it is not a claim that every frequency in
that range is legal in every location. Every requested frequency is also
checked with `Radio.CheckRfFrequency()` before it reaches `Radio.SetChannel()`.

## Defaults

| Setting | Default | Accepted range |
|---|---:|---:|
| Fixed frequency | 865000000 Hz | 860000000-928000000 Hz, inclusive |
| Bandwidth | 0 (125 kHz) | 0 (125 kHz), 1 (250 kHz), or 2 (500 kHz) |
| TX power | 22 dBm | -3 to 22 dBm |
| TX interval | 1000 ms | 100-3600000 ms |
| Random Hop | OFF | ON or OFF |
| Hop range | 860000000-928000000 Hz | Within the test frequency range |

The scheduler starts in `RUNNING` state and schedules the first packet
immediately. The first packet number is 1 and the counter is a `uint32_t`.

## Serial port

Commands, replies, startup text, and TX logs all use the Arduino `Serial`
object at 115200 baud. Its physical connection follows the selected board and
board-menu configuration; RC32 normally uses native USB CDC, while WiFi LoRa
32(V3) uses its configured default `Serial` transport.

The parser is non-blocking. It reads at most 32 bytes per `loop()` pass, accepts
CR, LF, and CRLF line endings, ignores empty lines, and allows at most 127
command bytes. An overlong line is discarded through its line ending and
produces one `ERR command too long` response.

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
| `lora freq <Hz>` | Set the fixed-mode frequency. |
| `lora bw <index>` | Set bandwidth to 0 (125 kHz), 1 (250 kHz), or 2 (500 kHz). |
| `lora power <dBm>` | Set TX power from -3 through 22 dBm. |
| `lora interval <ms>` | Set the post-TX interval from 100 through 3600000 ms. |
| `lora hop on` | Enable Random Hop if the range has at least two channels. |
| `lora hop off` | Return to the configured fixed frequency. |
| `lora hop range <minHz> <maxHz>` | Set the inclusive Random Hop range. |

Successful setters return stable responses:

```text
OK FREQ=865000000
OK BW=0 (125 kHz)
OK POWER=22 dBm
OK INTERVAL=1000 ms
OK HOP=ON
OK HOP_RANGE=860000000-928000000
OK TX_TEST=RUNNING
OK TX_TEST=STOPPED
```

Invalid input returns one of the following responses:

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
ERR internal invalid tx frequency F=<Hz>
```

`lora show` uses this exact field layout:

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

`Frequency` is the saved fixed-mode frequency. In Random Hop mode, the actual
frequency selected for each packet appears in the TX log instead:

```text
TX #<number> F=<Hz>Hz BW=<index> (<kHz> kHz) P=<dBm>dBm
TX done
```

A timed-out transmission ends with `TX Timeout` instead of `TX done`.

## Runtime behavior

`lora show` reports the scheduler state and configuration that the next TX will
use. Frequency and Hop settings are selected before the next packet; bandwidth
and power changes are applied with `Radio.SetTxConfig()` before the next packet.
A setter received during transmission never changes the packet already on air.

`lora stop` stops only future scheduling. It does not abort a packet already in
progress, so that packet still ends through `TX done` or `TX Timeout`. A stopped
scheduler continues accepting commands. Starting it again requests an immediate
packet once any in-progress TX has finished. Repeating `lora start` while the
scheduler is already running is idempotent and does not reset its timer.

The interval is measured from the most recent TX terminal event to the next TX
start. Changing the interval does not reset that timestamp. `TX Timeout` calls
`Radio.Sleep()` before scheduling can resume.

The fixed radio parameters are LoRa SF7, coding rate 4/5, an 8-symbol preamble,
variable-length payload, CRC enabled, normal IQ, and a 3000 ms TX timeout.

## Random Hop

Random Hop uses `srand1()` and `randr()` from the LoRaMac utilities. Candidate
frequencies use a 100000 Hz step:

```text
channelCount = (max - min) / 100000 + 1
index        = randr(0, channelCount - 1)
frequency    = min + index * 100000
```

The maximum is an inclusive upper bound but does not need to lie on the 100 kHz
grid. Random Hop requires at least two candidate frequencies. A one-channel
range may be stored while Hop is off, but enabling Hop with that range returns
`ERR invalid hop range`.

Immediately before each `Radio.SetChannel()`, the selected frequency is checked
again. If that check fails, the sketch sends nothing, does not increment the
packet number, stops the scheduler, and continues accepting serial commands.
