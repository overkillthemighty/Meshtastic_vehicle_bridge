# Meshtastic Vehicle Bridge

Control a vehicle's remote starter over a [Meshtastic](https://meshtastic.org/) LoRa mesh: remote start, lock and unlock, parking lights, and status, with no cell service or subscription.

An Arduino Pro Mini sits between a Meshtastic node (Heltec V3) and a Fortin EVO remote-start/interface module. Text commands sent on a private Meshtastic channel reach the Pro Mini over serial. The Pro Mini checks a timestamp against a DS3231 real-time clock to reject stale or replayed commands, then sends the command to the EVO using its data-link byte protocol. Events from the EVO (remote start running, door opened, shock sensor and so on) come back as messages on the channel.

> **Status: untested on a vehicle.** The sketch compiles and the logic is complete, but it has not yet been connected to a real EVO module. The EVO byte codes come from a reverse-engineered library and are unconfirmed. Bench-test it first (see [Testing before the vehicle](#testing-before-the-vehicle)). You are responsible for anything you wire into your vehicle.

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
| Fortin EVO-All module | Aftermarket remote start / vehicle interface. Other EVO models may use a different protocol |
| DS3231 RTC module | Keeps time for the anti-replay check |
| GPS module | Already attached to the Heltec. Its TX line is also wired to the Pro Mini for time sync |

### Pro Mini wiring

| Pro Mini pin | Connects to |
|---|---|
| 0 (RX) / 1 (TX) | Heltec serial-module TX / RX (9600 baud). This is also the debug port |
| 10 (RX) / 11 (TX) | Fortin EVO data-link TX / RX (9600 baud). **Check voltage levels first** (see below) |
| 4 | GPS module TX (listen only) |
| A4 (SDA) / A5 (SCL) | DS3231 |
| 5 | Leave unconnected (dummy TX for the GPS port) |
| A0 | Leave unconnected (used to seed the random generator) |
| LED_BUILTIN (13) | Status blinks |

### Connecting the EVO

The EVO-All's data link is a 4-wire connection: two wires for power and two for serial. The library this protocol comes from calls it "RS-232", and no pinout or voltage is published. Before connecting it to the Pro Mini:

- **Measure the EVO's TX line** with a multimeter or scope. If it is 0–5 V logic, you can connect it directly. If it swings negative or above 5 V (true RS-232), you need a level converter such as a MAX3232 module, or the Pro Mini will be damaged.
- **Connect the grounds** of the EVO and the Pro Mini.
- The data-link port may need to be enabled in the EVO's configuration (via Fortin's flash tool).

## Software setup

1. Install these libraries from the Arduino Library Manager:
   - **DS3231** by NorthernWidget
   - **TinyGPSPlus** by Mikal Hart
2. Open `MeshtasticVehicleBridge/MeshtasticVehicleBridge.ino`, select **Arduino Pro or Pro Mini**, and upload.
3. Set your time zone near the top of the sketch: `TIMEZONE_OFFSET_SECONDS` (default MST, −7 h) and `ENABLE_DST`. The DST table covers 2025–2034 using US rules.
4. On the Heltec, configure Meshtastic:
   - Create a private channel named `serial` with a strong PSK.
   - Enable the **Serial module** in `TEXTMSG` mode at 9600 baud on the pins wired to the Pro Mini.

In `TEXTMSG` mode, Meshtastic prefixes incoming messages with the sender's short name (e.g. `ABCD: LOCK,...`). The sketch strips a prefix of 1–4 characters.

## Commands

Send these as text on the `serial` channel.

### Vehicle commands (timestamp required)

| Command | What it does | EVO byte |
|---|---|---|
| `START,<timestamp>` | Remote start | `0x47` |
| `STOP,<timestamp>` | Remote stop | `0x48` |
| `LOCK,<timestamp>` | Lock doors | `0x10` |
| `UNLOCK,<timestamp>` | Unlock doors | `0x11` |
| `LIGHTS,<timestamp>` | Turn the parking lights on for 5 s, to find the vehicle | `0x1B`, then `0x1C` |
| `LIGHTSON,<timestamp>` / `LIGHTSOFF,<timestamp>` | Parking lights on / off | `0x1B` / `0x1C` |
| `STATUS,<timestamp>` | Replies `STATUS door:closed hood:closed trunk:closed engine:off handbrake:on brake:off watch:off` | `0x45` |
| `THEFTON,<timestamp>` / `THEFTOFF,<timestamp>` | Turn theft watch on or off (remembered after power loss) | – |

Every command is sent as a wake-up byte (`0x46`), a 100 ms pause, then the command byte.

`<timestamp>` is your current **local** time in one of these formats:

| Length | Format | Example (2025-06-14 08:30) |
|---|---|---|
| 9 | `YMMDDHHMM` (last digit of year) | `506140830` |
| 10 | `YYMMDDHHMM` | `2506140830` |
| 14 | `YYYYMMDDHHMMSS` | `20250614083000` |

A command is accepted only if its timestamp is within 5 minutes of the RTC (adjusted for DST).

### Messages from the vehicle

These are always sent:
- `Engine running (remote start).` and `Remote start ended.`, when the EVO reports them. Use these to confirm a `START` actually worked.

While theft watch is on, these are also sent as `ALERT: ...`, at most one every 15 s:
- Door, hood or trunk opened
- Vehicle unlocked/disarmed
- Key in ignition, or engine started
- Vehicle moving over 15 mph
- Shock sensor, tilt sensor or alarm pre-warning

Turn theft watch off before using the vehicle yourself, or you will get alerts for your own driving.

### Clock and maintenance commands

| Command | What it does |
|---|---|
| `SYNC` | Reads time from the GPS for up to 10 s and sets the RTC |
| `MANSYNC` | Replies `NONCE,<16 chars>` for setting the clock manually |
| `SETTIME,YYYYMMDDHHMMSS,<nonce>` | Sets the RTC to local **standard** time using the nonce from `MANSYNC` |
| `PING` | Checks the EVO is connected. Replies `EVO link OK.` or `EVO: no reply to ping.` No timestamp needed |
| `DEBUG` | Turns verbose debug output on or off (saved in EEPROM). Debug output, including every byte to and from the EVO, is sent over the mesh |

## Testing before the vehicle

1. **Bench-test with a USB-serial adapter instead of the EVO.** Connect the adapter's RX to Pro Mini pin 11, TX to pin 10, and ground to ground, and open it in a terminal that shows hex at 9600 baud. Send `LOCK,<timestamp>` over the mesh: you should see `46` then `10`. Type single bytes back (for example `50`, door opened, with theft watch on) to check alerts reach your phone.
2. **Connect the EVO** (after checking voltage levels) and send `PING`, then `STATUS`. If `PING` gets no reply but `STATUS` works, the link is fine and the module just doesn't answer pings.
3. **Try harmless commands first:** `LIGHTSON` / `LIGHTSOFF`, then `LOCK` / `UNLOCK`, and `START` last, with the vehicle somewhere safe.

If commands are ignored, try raising `EVO_WAKE_DELAY_MS` near the top of the sketch.

## Security model

- The **Meshtastic channel PSK** is what actually authenticates commands. Anyone with the channel key can control the vehicle, so keep it secret.
- The **timestamp** check stops stale messages, and stops an old captured message from being replayed later. It does **not** stop a replay within the ~5-minute window.
- The **nonce** for `SETTIME` proves the request is fresh. It is not a secret, because it is sent back over the same channel.

## Known issues

1. **The EVO protocol is unconfirmed.** The byte codes come from [EvoLink](https://github.com/psychogenic/EvoLink), a reverse-engineered library from 2014 for the EVO-All. It doesn't say which commands were tested, and the wake-up delay and status bit meanings (1 = open/on) are assumptions. Newer EVO models may not use this protocol at all.
2. **Set the clock to standard time.** The RTC stores local *standard* time, and the sketch adds an hour during DST. If you set the clock with `SETTIME` during DST, use standard time (one hour behind the wall clock). `SYNC` handles this for you. DST also switches at midnight, not at 2 AM.
3. **EVO events are missed during `SYNC`.** The Pro Mini can listen to only one software serial port at a time, so it can't hear the EVO for the 10–12 s a GPS sync takes.
4. **Weak nonce randomness.** `randomSeed(analogRead(A0))` is called each time, so there are at most 1024 possible nonces.
5. **Replays within the window are accepted.** Storing the last accepted timestamp and requiring each new one to be newer would close this.

## Repository layout

```
MeshtasticVehicleBridge/MeshtasticVehicleBridge.ino   the sketch
docs/DESIGN.md                                        original design notes
```

## Credits

The EVO data-link byte codes come from [EvoLink](https://github.com/psychogenic/EvoLink) by Pat Deegan. No EvoLink code is included in this project.

## License

[MIT](LICENSE)
