# Design notes

These are the original planning notes, converted from a Word document. The sketch changed some names after this was written:

| In these notes | In the code |
|---|---|
| `SYNCTIME` | `SYNC` |
| `GETNONCE` | `MANSYNC` |
| `COMMAND,YYYYMMDDHHMM[SS]` | Also accepts 9- and 10-digit timestamps (see README) |
| EvoLink library | Not included. The sketch sends EvoLink's byte codes directly over SoftwareSerial, because EvoLink needs the hardware serial port that the Heltec uses |
| Theft detection (undecided source) | Uses the EVO's door, shock, tilt and motion events (`THEFTON` / `THEFTOFF`) |

---

## Project

**Vehicle Remote Control and Security System**

**Goal:** Long-range remote start and lock/unlock for a vehicle, plus basic security features such as theft detection. A Heltec V3 Meshtastic node handles communication, a GPS module provides time, and an Arduino Pro Mini runs the core logic.

## Hardware

**Heltec V3 Meshtastic node**
- Long-range communication over a private Meshtastic channel.
- Acts as a serial modem, passing data to and from the Arduino Pro Mini over hardware serial.
- Has a GPS module attached, which is also the main time source for the Pro Mini.
- Has a built-in battery management system and is powered by a lithium battery plus the vehicle's electrical system.

**Arduino Pro Mini**
- Runs the core logic.
- Receives commands from the Heltec on the `serial` Meshtastic channel.
- Talks to the DS3231 RTC and the Fortin EVO module.
- Uses the built-in LED for status.

**Fortin EVO module**
- Aftermarket vehicle interface for remote start, lock, unlock and possibly reading vehicle status.
- Connected to the Pro Mini over software serial.

**DS3231 RTC**
- Keeps accurate time for the anti-replay check.
- Connected over I2C.

**Accelerometer / motion sensor (maybe)**
- To be investigated for theft detection. It could connect to the Pro Mini, or the EVO module might provide this.

**GPS module (on the Heltec)**
- Provides positioning to the Heltec. Its TX line is also wired to the Pro Mini for time.

## Communication

- **Meshtastic:** Between the user's device and the vehicle's Heltec, on a private channel named `serial` using the "Simple" profile.
- **Heltec ↔ Pro Mini:** Hardware serial at 9600 baud. The Heltec passes data from the `serial` channel straight through.
- **Pro Mini ↔ Fortin EVO:** Software serial on pins 10 (RX) and 11 (TX) at 9600 baud.
- **Pro Mini ↔ DS3231:** I2C.
- **GPS TX → Pro Mini:** Software serial, listen only, turned on only during a time sync.
- **Pro Mini ↔ USB:** Hardware serial for diagnostics and debugging.

## Functions (on the Pro Mini)

- Receive commands relayed by the Heltec.
- Remote start, lock/unlock and parking lights through the EVO.
- Request and relay vehicle status from the EVO.
- Theft detection: detect vehicle movement.
- Send status updates and theft alerts back over the mesh.
- Anti-replay: check command timestamps against the DS3231, which is synced to GPS time on request.
- Nonce-based manual clock setting.
- GPS time sync on request.

## Security

- A private Meshtastic channel limits who can send commands.
- Timestamps reject stale commands. The RTC is the time source and is synced to GPS on request.
- A two-step nonce exchange protects manual clock setting.

## Clock synchronization

**Primary: GPS on request.** When the sync command arrives, the Pro Mini turns on a software serial port on the GPS TX line, reads NMEA sentences, and updates the DS3231.

**Secondary: manual setting with a nonce.**
1. The user sends `GETNONCE`.
2. The Pro Mini replies `NONCE,<generated_nonce>`.
3. The user sends `SETTIME,YYYYMMDDHHMMSS,<received_nonce>`.
4. The Pro Mini checks the nonce and sets the RTC.

## Commands

Regular commands use the format `COMMAND,YYYYMMDDHHMM[SS]`. `SYNCTIME` triggers a GPS time sync.

## Other

- **Theft detection:** The data source is still undecided (EVO module or a sensor on the Pro Mini).
- **Errors and logging:** Written to the Pro Mini's hardware serial port.
- **Power:** The Heltec manages its own power. The Pro Mini needs a suitable power supply in the vehicle.

## Libraries

- SoftwareSerial
- [EvoLink](https://github.com/psychogenic/EvoLink) (planned, not used in the current sketch)
- [DS3231](https://github.com/NorthernWidget/DS3231)
- TinyGPS++

## Next steps (at the time of writing)

1. Find the GPS module's TX pin on the Heltec setup.
2. Set up software serial on the Pro Mini for the GPS TX line.
3. Parse NMEA time with TinyGPS++.
4. Handle the sync command: start GPS serial, read the time, update the RTC, stop GPS serial.
5. Configure the Heltec: "Simple" profile, channel named `serial`, strong private key, serial at 9600 baud.
6. Test serial in both directions between the mesh and the Pro Mini.
7. Implement the basic command handling for the EVO.
