# MotoTrak

A DIY motorcycle GPS anti-theft tracker and alarm built on an ESP32 with cellular connectivity, motion-triggered theft detection, and full Home Assistant integration over MQTT.

[![Buy Me A Coffee](https://cdn.buymeacoffee.com/buttons/v2/default-yellow.png)](https://www.buymeacoffee.com/puravida13)

![MotoTrak Home Assistant dashboard](images/dashboard.jpg)

*(map redacted)*

## Hardware Used

- **[LilyGo T-SIM7000G](https://github.com/Xinyuan-LilyGO/LilyGo-T-SIM7000G)** - ESP32 dev board with an onboard SIM7000G modem (LTE-M/NB-IoT + GPS)
- **MPU6050** - accelerometer/gyro, used as the motion-triggered theft sensor
- **Magnetic reed switch** (RC-33 style recessed door contact, normally open, closes with the magnet present) wired from GPIO33 to GND - local arm/disarm with a magnet key fob. Replaced the PN532 NFC reader in V7.65 - see [Why the NFC reader was replaced](#why-the-nfc-reader-was-replaced)
- **PN532** - NFC reader (legacy, compiled out by default; set `USE_NFC 1` to bring it back)
- **21700 Li-ion cell** (a high-drain cell is strongly recommended - the SIM7000 modem draws current spikes up to ~2A during LTE transmit/registration
- 16MB flash (used for a 3MB OTA-capable app partition + 9MB LittleFS partition for debug logging - see `partitions.csv`)

## Features

- **Cellular GPS tracking** over LTE-M, published to MQTT (tested on Google Fi's `h2g2` APN, configurable for any carrier)
- **Motion-triggered theft alarm** - MPU6050 wakes the device from sleep; if armed, motion immediately triggers a theft alert and starts periodic GPS pings
- **Magnet key fob arm/disarm** - put the fob on the hidden reed switch, leave it there a few seconds (anywhere from 2 s to a minute - no precise count needed), and take it off: it toggles armed/disarmed (or clears an alarm) once, on removal, from sleep or awake. Contact under 2 s is ignored as a brush (and while asleep and disarmed goes straight back to sleep without powering the modem); a fob left on for 60 s toggles anyway. Home Assistant sends a phone notification on every local arm and disarm, so there's confirmation even without the LED. MQTT ARM/DISARM remains a parallel control path
- **2-minute arm grace** - after any arm (magnet or MQTT) motion isn't checked for 2 minutes; when the grace ends, any motion the MPU6050 latched while you were arming (fob, hands on the bike) is cleared before detection starts, so arming never sets off its own alarm
- **On-demand locate** - a `GPS` command keeps searching for a fix for up to 90 seconds (the GPS is powered off during sleep, so a command picked up on a heartbeat rarely has a fix on the first read), reporting `GPS_SEARCHING_*` while it looks and then `GPS_SENT_*` or `GPS_FAIL_*`
- **Recovery mode** - if a theft alert isn't cleared within 30 minutes, the device drops into a longer-interval GPS "recovery ping" cycle to conserve battery while still reporting location
- **Aggressive power management** - ESP32 light sleep with a 5-minute idle timeout, hourly heartbeat wake (30-minute in recovery mode), and hard failsafe timeouts so the device never gets stuck awake
- **Battery monitoring** with low/critical voltage thresholds and a validity guard against bogus ADC readings
- **On-device debug logger** - a rotating LittleFS log (boot reasons, sleep/wake events, MQTT/LTE failures, theft triggers, telemetry) that survives reboots/crashes, independent of MQTT connectivity, for real post-mortem diagnosis
- **Full Home Assistant integration** - native alarm panel entity, device tracker, battery/signal sensors, and dashboard controls to arm/disarm, locate, and pull/clear the debug log remotely (see [`home-assistant/`](home-assistant/))

## Implementation

### Connectivity

MQTT over the SIM7000's cellular data connection, using [Adafruit IO](https://io.adafruit.com/) as the broker. Feed topics are all built from a single `SECRET_MQTT_USER` value in `secrets.h`, so they stay consistent automatically:

| Feed | Purpose |
|---|---|
| `motogps/csv` | GPS fixes: `speed,lat,lon,alt` |
| `motobatt` | Battery voltage, in millivolts |
| `motosignal` | Cellular signal quality (CSQ) |
| `motostatus` | Human-readable status/event strings |
| `motocmd` | Inbound commands (`ARM`, `DISARM`, `GPS`, `DUMPLOG`, `CLEARLOG`) |
| `motolog` | Chunked debug-log dump, published on `DUMPLOG` |

### LED indicator

The only feedback available without a phone in hand - one onboard LED, several distinct patterns:

| Pattern | Meaning |
|---|---|
| Off | Disarmed and idle |
| Off (held low) | Light sleep |
| 4 quick flashes, then solid on | Boot, or a motion/heartbeat wake-up starting |
| Brief blink every ~5 seconds | Armed and idle (heartbeat pulse) |
| Fast continuous blink | Theft alarm triggered |
| Fast blink for up to 10 seconds after an armed wake | Grace period: put the magnet fob on (then take it off) to disarm before it decides theft vs. legitimate access |
| Solid on | Magnet fob is on the reed switch |
| Fast flash for 3 seconds (after removing the fob) | Magnet toggle confirmed: now **armed** |
| Fast flash for 8 seconds (after removing the fob) | Magnet toggle confirmed: now **disarmed** (or alarm cleared) |
| Two quick flashes | MQTT command confirmed: now armed |
| One long flash (~800ms) | MQTT command confirmed: now disarmed |

### Power/sleep cycle

The device spends almost all of its time in ESP32 **light sleep** (not deep sleep - `setup()` doesn't re-run on a normal wake, so armed/theft state persists across wake cycles without needing RTC-memory tricks). It wakes on:
- A GPIO interrupt from the MPU6050 (motion, only enabled while armed)
- A GPIO interrupt from the reed switch (magnet fob held on it). The reed wake is skipped for any sleep that starts with the magnet still on the switch, so a forgotten fob can't cause a wake loop
- An hourly timer (30 minutes while in recovery/theft-tracking mode)

A true reboot (`setup()` re-running) only happens on power-on, a physical reset, a brownout, or a firmware crash/watchdog reset - which is also exactly what the on-device debug logger's `BOOT` events are for tracking.

### Debug logger

A CSV-formatted log (`millis,batteryV,freeHeap,TAG,message`) stored on a dedicated LittleFS partition, capped in size (`LOG_MAX_BYTES` in the firmware) and rotated to keep two generations. It's deliberately **not** wiped on every boot, so a crash/brownout reboot doesn't destroy the evidence of what led up to it. Pull it over MQTT with the `DUMPLOG` command (chunked, rate-limited to stay under your MQTT broker's throttle), or dump it to serial with the `dumplog` command over USB. Clear it with `CLEARLOG` (over MQTT) or `clearlog` (over serial).

### Home Assistant integration

The tracker talks to Adafruit IO directly. Home Assistant does not: it connects to its own local Mosquitto add-on broker, and a **Mosquitto bridge** mirrors the tracker's feeds between Adafruit IO and that local broker in both directions:

```
tracker  <->  Adafruit IO  <->  Mosquitto bridge  <->  local Mosquitto  <->  Home Assistant
```

See [`home-assistant/`](home-assistant/) for ready-to-use config: the bridge itself (`mosquitto-bridge.conf`), MQTT entities (sensors, device tracker, native alarm panel, switch, buttons), automations (theft/low-battery/geofence alerts, debug-log dump plumbing), a toggle script, and a dashboard card. That folder's README-style comments explain what needs to be customized (your Adafruit IO username, notification service, etc.) - it's written to be dropped into someone else's HA instance, not just mine.

> **Key rotation:** the tracker and the bridge each hold their own copy of your Adafruit IO key (`SECRET_MQTT_PASS` in `secrets.h`, and `remote_password` in the bridge file). If you regenerate the key, update both - whichever one still has the old key silently stops working, and Home Assistant just shows `unknown`.

### Why the NFC reader was replaced

Up to V7.63, local arm/disarm used a PN532 NFC reader whose IRQ line woke the ESP32 when a tag was tapped. It worked, but it was the biggest drain on the battery:

- **To wake the tracker from a tag tap, the PN532 has to stay in active reader mode the whole time the ESP32 sleeps** - RF field on, polling for a card. That alone costs tens of mA. Bench test without the reader: the 21700 went from about 4.13 V to 4.08 V over ~64 hours (a few mA average). With the reader connected: about 4.12 V to 3.83 V in ~21 hours - roughly 70-80 mA average, about 20x the drain.
- **The PN532's low-power mode isn't enough to wake on a tag.** Its PowerDown mode drops it to microamps, but the only "something came near" wake it offers is an external RF field. A passive tag or key fob doesn't produce a field, so a tag tap can't wake it - only an active field (such as a phone with NFC on) can. Power-gating the reader instead would mean it can't hear a tap at all while asleep.

A reed switch has neither problem: it draws nothing at rest and wakes the ESP32 directly on GPIO33 (the old NFC IRQ pin), so standby drain is back to bench levels. The PN532 code is still in the sketch, compiled out with `#define USE_NFC 0`.

Printable parts for the switch housing and a magnet key fob are in [`hardware/`](hardware/).

**Reed switch wiring:** one lead to GPIO33, the other to GND. The firmware uses the internal pull-up (and re-asserts it before every sleep), so the pin reads LOW only while the magnet is present. Use a switch that is *open* with no magnet and *closes* with the magnet near (alarm-contact listings often label this "NC", meaning closed while the door's magnet is present) - check it with a multimeter before mounting.

## Getting Started

### Firmware

1. Copy `secrets.example.h` to `secrets.h` and fill in your Adafruit IO username/key. `secrets.h` is gitignored - it never gets committed.
2. Install the ESP32 board package and these libraries in the Arduino IDE: `Adafruit MPU6050`, `Adafruit Unified Sensor`, `PubSubClient`, `TinyGSM` (plus `Adafruit PN532` only if you set `USE_NFC 1`).
3. Board settings: **ESP32 Dev Module**, Flash Size **16MB**, Partition Scheme **Custom** (picks up `partitions.csv` from the sketch folder automatically).

   > **Note:** `partitions.csv` is laid out for a **16MB flash** board (3MB app / 9MB LittleFS). If your T-SIM7000G (or other ESP32 board) has a different flash size - 4MB and 8MB variants are common - you'll need to adjust the partition table's offsets/sizes to fit, or the build won't flash correctly. Set the matching Flash Size in board settings either way.
4. Update `apn` in the sketch for your carrier if you're not on Google Fi.
5. Compile and flash.

### Home Assistant

1. Set up the Mosquitto bridge to Adafruit IO using [`home-assistant/mosquitto-bridge.conf`](home-assistant/mosquitto-bridge.conf) (setup steps are in the file's header comments).
2. Merge the MQTT entities, automations, script, and dashboard card from [`home-assistant/`](home-assistant/) into your configuration, replacing the `YOUR_...` placeholders.

## Repo Structure

```
moto_trak_gemini_v7_68.ino    Firmware
partitions.csv                 Custom 16MB partition table (3MB app / 9MB LittleFS)
secrets.example.h              Credential template - copy to secrets.h
home-assistant/                HA integration: MQTT entities, automations, script, dashboard, log viewer
hardware/                      3D-printable magnet key fob and reed switch housing (OpenSCAD + STL)
```
