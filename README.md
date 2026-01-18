# Arduino Alt-Az Telescope Mount Controller (UNO R4 WiFi)

Firmware for an Arduino UNO R4 WiFi–based **Alt-Azimuth telescope mount** with a **JSON-over-HTTP API**, **NTP time sync**, and **Stellarium integration** for `goto` by object name. Includes **RA/Dec ↔ Alt/Az** conversions and **tracking** with optional fine rate trims.

---

## Key Features

- Dual-axis step/dir stepper control (**ALT + AZ**) driven by a high-rate timer ISR (**FspTimer**)
- Simple acceleration/deceleration via interval ramp (**START_INTERVAL → MIN_INTERVAL**)
- Shortest-path azimuth wrap-around (avoids long spins)
- **Tracking mode**
  - Converts tracked RA/Dec to Alt/Az continuously using current UTC epoch + site lat/lon
  - Optional micro-rate trims:
    - RA/Dec trims in **arcsec/sec**
    - Alt/Az trims in **steps/sec**
- **NTP time sync** over UDP (`pool.ntp.org`)
- **Stellarium integration** (pull target Alt/Az via HTTP JSON and slew)
- HTTP endpoints for movement, status, calibration, configuration, time, and location

---

## Hardware

- **Board:** Arduino UNO R4 WiFi
- **Motors:** 2× steppers (ALT and AZ)
- **Drivers:** Step/Dir type (A4988/DRV/TMC/etc.)
- **Pinout**
  - **AZ**: `STEP=2`, `DIR=5`
  - **ALT**: `STEP=4`, `DIR=7`

> Update pins and steps/degree constants to match your wiring and gearing.

---

## Dependencies

Arduino libraries / headers used:

- `FspTimer.h`
- `WiFiS3.h`
- `Arduino_JSON.h`
- `digitalWriteFast.h`

---

## Configuration

### WiFi

Edit in the sketch:

```cpp
const char ssid[] = "ssid";
const char pass[] = "password";
```

### Site Location (Lat/Lon)

Defaults are placeholders and should be set via the API.

- `lat` in degrees (positive north, negative south)
- `lon` in degrees (positive east, negative west)

### Steps per Degree

Tune to your mount’s gearing:

```cpp
float az_steps_per_degree  = 13992.2222222;
float alt_steps_per_degree = 6344.322754;
```

### Motion Profile

```cpp
#define START_INTERVAL 650
#define MIN_INTERVAL 10
#define ACCEL_RATE 1
```

- Smaller interval → faster stepping.
- This firmware adjusts `*_step_interval` down (accelerate) and up (decelerate) based on remaining steps.

### Stellarium Connection

```cpp
String stellariumHost = "192.168.1.2";
int stellariumPort = 8091;
```

---

## Build & Flash

1. Open the sketch in Arduino IDE.
2. Select **Board → Arduino UNO R4 WiFi**
3. Install required libraries.
4. Upload.
5. Open Serial Monitor @ **115200** to see:
   - WiFi connection progress
   - Assigned IP
   - NTP sync status

---

## Runtime Overview

- On boot:
  - Connects to WiFi
  - Starts HTTP server on port **80**
  - Attempts **NTP sync**
  - Starts a high-frequency timer ISR for step generation
- Main loop:
  - Accepts HTTP requests and routes them to handlers
  - If tracking is enabled (and no manual “nudge” is active), calls `updateTracking()`

---

## HTTP JSON API

Base URL: `http://<arduino-ip>/`

All endpoints respond with JSON unless otherwise noted.

### Status

#### `GET /system_status`

Returns current position, target position, step counts, calibration, location, epoch time, tracking state, trims, and tracking target name.

```bash
curl http://<arduino-ip>/system_status
```

---

## Motion Commands

#### `GET /move_relative_steps?alt_delta=<steps>&az_delta=<steps>`

Move by relative **steps**.

```bash
curl "http://<arduino-ip>/move_relative_steps?alt_delta=200&az_delta=-200"
```

#### `GET /move_relative_degrees?alt_delta=<deg>&az_delta=<deg>`

Move by relative **degrees**.

```bash
curl "http://<arduino-ip>/move_relative_degrees?alt_delta=1.5&az_delta=-2.0"
```

#### `GET /move_absolute?alt=<deg>&az=<deg>`

Move to absolute **Alt/Az degrees**.

```bash
curl "http://<arduino-ip>/move_absolute?alt=45.0&az=180.0"
```

---

## Tracking

#### `GET /track_on`

Derives RA/Dec from current Alt/Az and enables tracking.

```bash
curl http://<arduino-ip>/track_on
```

#### `GET /track_off`

Stops tracking and clears Alt/Az trim accumulation.

```bash
curl http://<arduino-ip>/track_off
```

#### `GET /set_radec_from_altaz`

Recomputes tracked RA/Dec from current Alt/Az (without moving).

```bash
curl http://<arduino-ip>/set_radec_from_altaz
```

#### `GET /set_from_radec?ra_hours=<h>&dec_degrees=<deg>`

Sets the mount “current” Alt/Az based on provided RA/Dec at the current time and site, and sets `tracked_ra`/`tracked_dec`.

```bash
curl "http://<arduino-ip>/set_from_radec?ra_hours=5.575&dec_degrees=-5.45"
```

---

## Fine Rate Trims

### RA/Dec micro-rate trims (arcsec/sec)

#### `GET /set_radec_rate_trim?dra_asps=<arcsec/s>&ddec_asps=<arcsec/s>`

Sets micro-rate trims in RA/Dec space.

```bash
curl "http://<arduino-ip>/set_radec_rate_trim?dra_asps=-0.05&ddec_asps=0.02"
```

### Alt/Az step-rate trims (steps/sec)

#### `GET /set_altaz_rate_trim?alt_sps=<steps/s>&az_sps=<steps/s>`

Applies continuous trims directly in step space.

```bash
curl "http://<arduino-ip>/set_altaz_rate_trim?alt_sps=0.1&az_sps=-0.2"
```

#### `GET /reset_altaz_rate_trim`

Clears accumulated Alt/Az trim.

```bash
curl http://<arduino-ip>/reset_altaz_rate_trim
```

---

## Time

#### `GET /set_time?epoch=<unix>`

Manually set epoch time (Unix seconds).

```bash
curl "http://<arduino-ip>/set_time?epoch=1737158400"
```

#### `GET /set_time?ntp=true`

Forces an NTP resync.

```bash
curl "http://<arduino-ip>/set_time?ntp=true"
```

---

## Location

#### `POST /set_location?lat=<deg>&lon=<deg>`

Sets observing site latitude and longitude.

```bash
curl -X POST "http://<arduino-ip>/set_location?lat=44.251&lon=-85.401"
```

---

## Stellarium Integration

#### `GET /goto_target?target=<name>`

Fetches the target from Stellarium and slews to computed Alt/Az.

```bash
curl "http://<arduino-ip>/goto_target?target=M42"
```

#### `GET /set_from_target?target=<name>`

Fetches the target from Stellarium and **sets current steps/home** to that Alt/Az (alignment/zeroing).

```bash
curl "http://<arduino-ip>/set_from_target?target=Polaris"
```

---

## Calibration

#### `POST /calibrate_steps_per_degree?target=<name>`

Uses a Stellarium target to estimate steps/degree based on the delta between current steps and home angles.
Also resets current/home/target to the calibration target.

```bash
curl -X POST "http://<arduino-ip>/calibrate_steps_per_degree?target=Polaris"
```

---

## Configuration

#### `GET /set_config?...`

Supported parameters:

- `stepsPerDegreeAlt`
- `stepsPerDegreeAz`
- `trackingInterval`
- `stellariumHost`
- `stellariumPort`
- `altBacklashSteps`
- `azBacklashSteps`
- `maxRotationArcsec`

Example:

```bash
curl "http://<arduino-ip>/set_config?stepsPerDegreeAlt=6400&stepsPerDegreeAz=14000&stellariumHost=192.168.1.2&stellariumPort=8091"
```

---

## Stop

#### `POST /stop`

Stops motion by setting targets to current and disables tracking.

```bash
curl -X POST http://<arduino-ip>/stop
```

---

## Notes / Implementation Details

- Step pulses are generated inside a **timer ISR**, toggling STEP pins via `digitalWriteFast`.
- Motion uses a simple ramp by adjusting `*_step_interval` based on remaining steps.
- Azimuth commands use shortest-path wrap-around math to avoid large rotations.
- Sidereal time uses a linear GMST approximation suitable for mount control.
- This firmware does not enforce mechanical limits (e.g., min/max altitude). Add safeguards before unattended use.

---

