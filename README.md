# Meshtastic Vehicle Bridge (TruckDuino)

Control a vehicle's remote starter over a [Meshtastic](https://meshtastic.org/) LoRa mesh: remote start, lock and unlock, parking lights, and status, with no cell service or subscription.

An Arduino Pro Mini sits between a Meshtastic node (Heltec V3) and a Fortin EVO remote-start/interface module. Text commands sent on a private Meshtastic channel reach the Pro Mini over serial. The Pro Mini checks a timestamp against a DS3231 real-time clock to reject stale or replayed commands, then forwards the command to the EVO.

> **Status: hobby project, not finished.** Theft detection is still a placeholder, and there are known bugs (see [Known issues](#known-issues)). Treat it as a starting point, not a finished product. You are responsible for anything you wire into your vehicle.

## How it works

```
 Phone / Meshtastic app
        │  LoRa (private channel "serial")
        ▼
 Heltec V3 (Meshtastic, Serial module @ 9600) ──── GPS module
        │  HW serial (Pro Mini pins 0/1)                │ GPS TX tapped
        ▼                                               ▼
 Arduino Pro Mini ◄── I2C ── DS3231 RTC          Pro Mini pin 4 (SoftwareSerial, on demand)
        │  SoftwareSerial (pins 10/11)
        ▼
 Fortin EVO module ──► vehicle
```

## Hardware

| Part | Notes |
|---|---|
| Arduino Pro Mini (ATmega328P) | Runs the sketch |
| Heltec WiFi LoRa 32 V3 | Runs Meshtastic firmware with the Serial module enabled |
| Fortin EVO module | Aftermarket remote start / vehicle interface |
| DS3231 RTC module | Keeps time for the anti-replay check |
| GPS module | Already attached to the Heltec. Its TX line is also wired to the Pro Mini for time sync |

### Pro Mini wiring

| Pro Mini pin | Connects to |
|---|---|
| 0 (RX) / 1 (TX) | Heltec serial-module TX / RX (9600 baud). This is also the debug port |
| 10 (RX) / 11 (TX) | Fortin EVO serial (9600 baud) |
| 4 | GPS module TX (listen only) |
| A4 (SDA) / A5 (SCL) | DS3231 |
| 5 | Leave unconnected (dummy TX for the GPS port) |
| A0 | Leave unconnected (used to seed the random generator) |
| LED_BUILTIN (13) | Status blinks |

## Software setup

1. Install these libraries from the Arduino Library Manager:
   - **DS3231** by NorthernWidget
   - **TinyGPSPlus** by Mikal Hart
2. Open `TruckDuino_Reloaded/TruckDuino_Reloaded.ino`, select **Arduino Pro or Pro Mini**, and upload.
3. Set your time zone near the top of the sketch: `TIMEZONE_OFFSET_SECONDS` (default MST, −7 h) and `ENABLE_DST`. The DST table covers 2025–2034 using US rules.
4. On the Heltec, configure Meshtastic:
   - Create a private channel named `serial` with a strong PSK.
   - Enable the **Serial module** in `TEXTMSG` mode at 9600 baud on the pins wired to the Pro Mini.

In `TEXTMSG` mode, Meshtastic prefixes incoming messages with the sender's short name (e.g. `ABCD: LOCK,...`). The sketch strips a prefix of 1–4 characters.

## Commands

Send these as text on the `serial` channel.

### Vehicle commands (timestamp required)

```
START,<timestamp>
LOCK,<timestamp>
UNLOCK,<timestamp>
LIGHTS,<timestamp>
STATUS,<timestamp>
THEFT,<timestamp>     (placeholder, does nothing yet)
```

`<timestamp>` is your current **local** time in one of these formats:

| Length | Format | Example (2025-06-14 08:30) |
|---|---|---|
| 9 | `YMMDDHHMM` (last digit of year) | `506140830` |
| 10 | `YYMMDDHHMM` | `2506140830` |
| 14 | `YYYYMMDDHHMMSS` | `20250614083000` |

A command is accepted only if its timestamp is within 5 minutes of the RTC (adjusted for DST).

### Clock and maintenance commands

| Command | What it does |
|---|---|
| `SYNC` | Reads time from the GPS for up to 10 s and sets the RTC |
| `MANSYNC` | Replies `NONCE,<16 chars>` for setting the clock manually |
| `SETTIME,YYYYMMDDHHMMSS,<nonce>` | Sets the RTC to local **standard** time using the nonce from `MANSYNC` |
| `DEBUG` | Turns verbose debug output on or off (saved in EEPROM) |

## Security model

- The **Meshtastic channel PSK** is what actually authenticates commands. Anyone with the channel key can control the vehicle, so keep it secret.
- The **timestamp** check stops stale messages, and stops an old captured message from being replayed later. It does **not** stop a replay within the ~5-minute window.
- The **nonce** for `SETTIME` proves the request is fresh. It is not a secret, because it is sent back over the same channel.

## Known issues

1. **Set the clock to standard time.** The RTC stores local *standard* time, and the sketch adds an hour during DST. If you set the clock with `SETTIME` during DST, use standard time (one hour behind the wall clock). `SYNC` handles this for you. DST also switches at midnight, not at 2 AM.
2. **Weak nonce randomness.** `randomSeed(analogRead(A0))` is called each time, so there are at most 1024 possible nonces.
3. **Replays within the window are accepted.** Storing the last accepted timestamp and requiring each new one to be newer would close this.
4. **The EVO command strings are untested placeholders.** The sketch sends plain text such as `START` (plus a line ending) to the EVO. Check this against your EVO module's actual serial protocol. The original design planned to use [EvoLink](https://github.com/psychogenic/EvoLink).
5. **Theft detection** is a placeholder.

## Repository layout

```
TruckDuino_Reloaded/TruckDuino_Reloaded.ino   the sketch
docs/DESIGN.md                                original design notes
```

## License

[MIT](LICENSE)
