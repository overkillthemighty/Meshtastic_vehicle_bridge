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

A command is accepted only if its timestamp is within about 5 minutes of the RTC.

### Clock and maintenance commands

| Command | What it does |
|---|---|
| `SYNC` | Reads time from the GPS for up to 10 s and sets the RTC |
| `MANSYNC` | Replies `NONCE,<16 chars>` for setting the clock manually |
| `SETTIME,YYYYMMDDHHMMSS,<nonce>` | Sets the RTC using the nonce from `MANSYNC` (currently broken, see below) |
| `DEBUG` | Turns verbose debug output on or off (saved in EEPROM) |

## Security model

- The **Meshtastic channel PSK** is what actually authenticates commands. Anyone with the channel key can control the vehicle, so keep it secret.
- The **timestamp** check stops stale messages, and stops an old captured message from being replayed later. It does **not** stop a replay within the ~5-minute window.
- The **nonce** for `SETTIME` proves the request is fresh. It is not a secret, because it is sent back over the same channel.

## Known issues

These came up in a code review and have not been fixed yet:

1. **`SETTIME` always fails.** The text after the command is cut to 15 characters before parsing, so the nonce never arrives and the check always fails. Fix: make `timestampPartBuffer` large enough for `14 + 1 + 16` characters.
2. **Commands near the top of the hour are rejected.** The freshness check subtracts `YMMDDHHMM` values as plain numbers, so 10:59 vs 11:00 counts as a difference of 41, not 1. Fix: convert both times to minutes before comparing.
3. **GPS sync can write an invalid date.** Converting UTC to local time moves the day back without adjusting the month or year. Between 00:00 and 07:00 UTC on the 1st of a month, the RTC gets day `0`.
4. **SETTIME and DST disagree.** GPS sync stores local *standard* time in the RTC, and `getTimeCode()` adds an hour during DST. If you set the clock with `SETTIME` using DST time, every command will be off by an hour. DST also switches at midnight, not at 2 AM.
5. **Debug is on with a fresh chip.** A blank ATmega's EEPROM reads `0xFF`, which counts as debug enabled. Debug output goes to the same serial port as the Heltec, so it gets broadcast on the mesh. Send `DEBUG` once to turn it off.
6. **`SoftwareSerial gpsSerial(4, -1)`.** `-1` is not a valid pin. SoftwareSerial calls `pinMode` and `digitalWrite` on it, which reads past the end of the pin lookup table. Use an unused real pin as the dummy TX.
7. **Weak nonce randomness.** `randomSeed(analogRead(A0))` is called each time, so there are at most 1024 possible nonces.
8. **Replays within the window are accepted.** Storing the last accepted timestamp and requiring each new one to be newer would close this.
9. **The EVO command strings are untested placeholders.** The sketch sends plain text such as `START\n` to the EVO. Check this against your EVO module's actual serial protocol. The original design planned to use [EvoLink](https://github.com/psychogenic/EvoLink).

## Repository layout

```
TruckDuino_Reloaded/TruckDuino_Reloaded.ino   the sketch
docs/DESIGN.md                                original design notes
```
