# ESBE CRB122 radio protocol and Flipper Zero app

The ESBE CRB122 keeps a room at the right temperature by turning a mixing valve. A room unit on the wall and
a valve unit by the heating pipes talk to each other over 868 MHz radio. This repository has:

- **[The protocol](#the-protocol)**, worked out from recordings: the messages, byte by byte.
- **[ESBE Monitor](#esbe-monitor)**, a Flipper Zero app that shows both temperatures and the conversation
  between the units, and can change the set temperature.
- **[Tools](#tools-and-tests)** for recording and decoding the messages yourself.

<p>
  <img src="docs/images/screen-main.png" width="49%" alt="Main page: room 23.6 degrees, set 21.5 degrees, valve closed, Bluetooth on">
  <img src="docs/images/screen-live.png" width="49%" alt="Live page: the thermostat says that the room is 23.59 C, the valve answers: got it, fully closed">
</p>

> [!NOTE]
> This is an independent project. The protocol comes from recordings of a CRB122: see [how it was checked](#how-it-was-checked).

## The protocol

### Radio

| | |
|---|---|
| Frequency | 868.950 MHz |
| Modulation | GFSK, 76.8 kbit/s |
| Radio module | Radiocrafts RC1180 (seen on the circuit board) |
| Start of a message | alternating bits, then the sync word `D3 91 D3 91` |
| Scrambling | PN9, the same as the CC1101's data whitening |
| Checksum | CRC-16/CCITT (polynomial 1021, start value FFFF) |
| Security | Open: any receiver in range can read the messages |
| Time on the air | about 2 ms per message |
| Receiver settings that work | 232 kHz filter, 32 kHz deviation (CC1101) |

### Packet structure

![Structure of a message: start bits, sync word, length, system, receiver, five data bytes and a checksum. The data bytes are command, register, value and check.](docs/images/packet.svg)

The same message as text:

```text
├── sent as they are ───┤   ├────────── scrambled with PN9 ───────────┤
AA AA AA AA   D3 91 D3 91   09   98   41   81   08   08 4B   35   02 2F
│             │             │    │    │    │    │    │       │    └ CRC-16 over the five data bytes
│             │             │    │    │    │    │    │       └ check: all five data bytes XOR to FF
│             │             │    │    │    │    │    └ value: 2123 / 90 = 23.59 °C
│             │             │    │    │    │    └ register: room temperature
│             │             │    │    │    └ command: write a new value
│             │             │    │    └ receiver: the valve unit
│             │             │    └ system ID
│             │             └ length: 9 bytes follow
│             └ sync word
└ start bits
```

| Bytes | Field | Contents |
|---|---|---|
| 4 | Start bits | `AA AA AA AA`, alternating ones and zeros |
| 4 | Sync word | `D3 91 D3 91` |
| 1 | Length | `09`: the number of bytes after this one |
| 1 | System ID | Identifies the installation. `98` in these examples |
| 1 | Receiver | `41` = valve unit, `42` = room unit |
| 1 | Command | `80` = read, `81` = write, `01` = answer |
| 1 | Register | `08` = room temperature, `09` = set temperature, `FE` = received |
| 2 | Value | High byte first. `FF FF` in a question |
| 1 | Check | Makes all five data bytes XOR to `FF` |
| 2 | CRC-16 | High byte first. Covers the five data bytes, before scrambling |

**Temperatures** are sent in 1/90 °C: `07 8F` = 1935, and 1935 / 90 = 21.50 °C.

### Who sends what

The room unit always starts, and the valve unit answers about 5 ms later.

```mermaid
sequenceDiagram
    participant R as Room unit (42)
    participant V as Valve unit (41)

    Note over R,V: Every 60 seconds
    R->>V: 81 08 08 4B 35 (the room is 23.59 °C)
    V-->>R: 01 FE 30 00 30 (received, closing, fully closed)

    Note over R,V: When the set temperature is about to change
    R->>V: 80 09 FF FF 76 (what is the set temperature?)
    V-->>R: 01 09 07 8F 7F (it is 21.50 °C)

    Note over R,V: When a new set temperature is confirmed
    R->>V: 81 09 08 CA B5 (set it to 25.00 °C)
    V-->>R: 01 FE 28 00 28 (received, opening, still fully closed)
```

| Sender | Data bytes | Meaning | When |
|---|---|---|---|
| Room unit | `81 08 vv vv cc` | The room temperature is … | Every 60 s |
| Room unit | `80 09 FF FF 76` | What is the set temperature? | The set temperature is about to change |
| Room unit | `81 09 vv vv cc` | The new set temperature is … | A new set temperature is confirmed |
| Valve unit | `01 09 vv vv cc` | The set temperature is … | Answer to `80 09` |
| Valve unit | `01 FE ss 00 cc` | Received, and what the valve is doing | Answer to `81 08` and `81 09` |

`vv vv` is a temperature, `ss` the status and `cc` the check byte.

The set temperature is stored in the valve unit, and the room unit asks for it before each change. So when something else
has changed it, such as the Flipper, the room unit picks up the new value the next time its dial is turned.

### Status byte

| Bit | Meaning |
|---|---|
| `08` | The valve is opening: more heat |
| `10` | The valve is closing: less heat |
| `20` | The valve is fully closed |

They are added together: `30` = closing, and fully closed. `28` = opening, from fully closed.

### All the bytes of some real messages

After unscrambling, from the length to the CRC:

```text
09 98 41  81 08 08 4B 35  02 2F   room unit:  the room is 23.59 °C
09 98 42  01 FE 30 00 30  75 BC   valve unit: received, closing, fully closed
09 98 41  80 09 FF FF 76  12 66   room unit:  what is the set temperature?
09 98 42  01 09 07 8F 7F  49 64   valve unit: it is 21.50 °C
09 98 41  81 09 07 8F FF  FA 3C   room unit:  set it to 21.50 °C
```

[test/messages.txt](test/messages.txt) has 36 recorded messages as they were on the air, still scrambled.

### How it was checked

| | |
|---|---|
| Radio settings and packet structure | Both checks are right in all 36 recorded messages |
| Temperature scale | Matches the room unit's display and the temperatures set on it |
| Status bits | Follow the arrow on the room unit's display, as ESBE's manual explains it |
| Questions and changes | The valve unit answers the Flipper, and the room unit picks up a temperature set from it |

Do you have an ESBE controller too? Please open an issue and tell which model it is, its system ID and what you see.

## ESBE Monitor

A Flipper Zero app that listens to the units and explains what they say. All it needs is the Flipper itself.

<p>
  <img src="docs/images/screen-bytes.png" width="49%" alt="Bytes page: 81 08 08 4B 35 from the thermostat and 01 FE 30 00 30 from the valve, explained byte by byte">
  <img src="docs/images/screen-history.png" width="49%" alt="History page: the last messages with time, sender and meaning">
</p>

| Button | What it does |
|---|---|
| Left / Right | Changes page: main, live, bytes, history, radio |
| Up / Down | Main page: changes the set temperature by 0.1 °C. Sent 5 seconds after the last press |
| | History page: scrolls. Radio page: shows the next system, if there are several |
| OK | Main page: asks the valve for the set temperature. Radio page: "this system is mine" |
| Back | During the countdown: stops the change. Otherwise: closes the app |

The set temperature can be 5 to 30 °C. After a change the app asks the valve what it has stored, and shows that.
The room unit shows the new temperature the next time its dial is turned.
The backlight turns off 10 seconds after the last button press, and the app goes on listening.
Every message is saved on the SD card, in `apps_data/esbe_monitor`.

### How it finds your system

Every message has a system ID. The app finds yours by listening, and changes only that one:

1. It waits until it hears a room unit speak and a valve unit answer. That takes up to a minute.
2. It asks that valve unit for the set temperature right away, so both temperatures show up.
3. It listens for 65 more seconds before you can change anything. A room unit speaks every 60 seconds, so if a neighbour has
   the same kind of system, the app hears it by then.
4. If it heard one system, that one is yours. If it heard several, you choose: go to the radio page, find yours with
   Up/Down and press OK. The main page shows the room temperature of the one you are looking at.

The ID is saved in `apps_data/esbe_monitor/system.txt` on the SD card, and used from then on. Delete the file to start over.
If you know that yours is the only system nearby, press OK on the radio page to skip step 3.

> [!WARNING]
> **The app transmits.** It asks the valve for the set temperature by itself, and Up/Down changes your heating.
> Make sure that the temperatures it shows are your own before you change anything. In Europe, 868.7–869.2 MHz allows
> 25 mW for at most 0.1 % of the time. The app sends about 10 mW, for 2 ms at a time. Elsewhere, check your local rules.

### Install

Build it with [ufbt](https://pypi.org/project/ufbt/):

```sh
pip install ufbt
# the SDK for Unleashed firmware
ufbt update --index-url=https://up.unleashedflip.com/directory.json
# build, install and start the app over USB
cd flipper/esbe_monitor
ufbt launch
```

Use the SDK that matches the firmware on your Flipper. The app runs on Unleashed `unlshd-095`. Sending needs firmware that
allows it on 868.95 MHz, as Unleashed does.

### Bluetooth and Home Assistant

When the app knows your system and has heard both temperatures, it broadcasts them over Bluetooth in the
[BTHome](https://bthome.io) format. Home Assistant finds it by itself, as "ESBE" under *Settings → Devices & services*, if
it has a Bluetooth receiver within range. These are the values:

| In Home Assistant | What it is |
|---|---|
| Temperature 1 | Room temperature |
| Temperature 2 | Set temperature |
| Generic | On = the valve is told to give more heat |
| Opening | On = the valve is open, off = it is fully closed |
| Battery | The Flipper's battery |

The values are updated as long as the app is running. The broadcast is open: anyone nearby can read it.

## Tools and tests

| | |
|---|---|
| [flipper/esbe_monitor](flipper/esbe_monitor) | The app above |
| [flipper/esbe_sniffer](flipper/esbe_sniffer) | The app that made the recordings. It listens, finds the channel and saves the raw bits |
| [tools/decode.py](tools/decode.py) | Decodes the sniffer's recordings: `python3 tools/decode.py capture_*.txt` |
| [test/run.sh](test/run.sh) | Tests both apps and the decoder on a computer, against a simulated radio |

The sniffer takes the bits straight from the radio chip. One bit lasts 13 µs, and the Flipper's own Read RAW is made for pulses
longer than 50 µs.

> [!TIP]
> Look through recordings before you share them. Wireless heat and water meters use 868.95 MHz too, and they send their
> ID and sometimes the reading.

## License

[MIT](LICENSE)
