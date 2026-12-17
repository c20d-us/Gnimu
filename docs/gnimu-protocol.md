# The Gnimu protocol

The Gnimu protocol is the open telemetry format for the Gnimu family of devices: one fixed-layout BLE frame, the same on every device. It is specified separately, in [Gnimu-protocol](https://github.com/c20d-us/Gnimu-protocol): `docs/frame.md` there defines every field, the BLE UUIDs and the rules. This page covers only what that spec leaves to each device: what Gnimu fills, and how.

Frame v1 is still in progress, so the layout can change until it's published.

## Building it

The Gnimu protocol is the default [protocol profile](configuration.md#build-variants), so a build with no `--protocol` speaks it. A build speaks either it or RaceBox, not both:

```bash
scripts/flash.sh nrf52840 --build
```

The device then advertises as `Gnimu` followed by its 10-digit device ID.

If a phone has connected to the same board running the other protocol, turn its Bluetooth off and on before connecting again. The board keeps its BLE address but presents a different set of services, and iOS can hold on to the old ones.

## Characteristics

Gnimu provides every characteristic of the spec's [Gnimu service](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md#service-and-characteristics):

| Characteristic | Pairing | What Gnimu uses it for |
|---|---|---|
| Frame | No | One frame per GNSS epoch ([below](#what-gnimu-sends)) |
| Schema | No | The fields Gnimu fills ([below](#schema)) |
| Device info | No | The build, the settings, and the BLE commands it accepts ([below](#device-info)) |
| Console | No | Report-only text commands: `D`, `E`, `V`, `P`, `S` and live status ([below](#console)) |
| Control | Bonded phones only | Commands that change the device: `R`, `O`, `C`, `B`, `U`, `T`, `G` ([below](#control)) |

An app that only reads telemetry never touches Control, so it never sees a pairing prompt.

**RaceBox builds carry the Gnimu service too, without Frame and Schema.** They stream RaceBox packets as usual, and also have Device info, the Console and Control, which work just as described here, along with the bonding window. The service isn't advertised there, since the device advertises RaceBox's, so a client finds it by discovering services once connected; a missing Frame tells it the device is in RaceBox mode.

## What Gnimu sends

**One frame per GNSS epoch,** sent as soon as the receiver's solution arrives, so the frame rate is the navigation rate (20 Hz by default). A receiver without a fix still produces a solution every period, so frames keep coming before the first fix; the fix type shows that there isn't one yet.

| Header field | Gnimu sends |
|---|---|
| Device time | ms since boot |
| State | Always `2` (running): BLE only runs in the Running state |

The GNSS fields follow the spec's [rules for when they're sent as 0](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md#gnss). Where the spec leaves a choice to the device, Gnimu sends:

| Fields | Gnimu sends them |
|---|---|
| Heading of motion | With a fix, and a ground speed of at least 5 km/h (`kGnssHeadingMinKmh`). The receiver's own heading-valid flag only applies in sensor-fusion mode, which the M10 doesn't run, and below walking pace the heading of motion wanders. |
| GNSS time of week | Once the receiver reports its time valid (NAV-PVT's `validTime`), usually well before the UTC timestamp, which waits for the leap seconds |
| IMU accelerations and rates | Whenever the IMU is running, including before the [self-calibration](imu-trim.md) has locked. The axis map always applies; the trim refines it by a few degrees once the car has been parked. |
| Supply voltage, battery charge, charging | XIAO nRF52840 only, from the first battery reading. Supply voltage is the battery voltage. The ESP32 build has nothing to measure its supply with, so it leaves the power block empty. |

The vehicle block is always empty.

## Schema

The Schema characteristic's value, on the XIAO nRF52840:

```json
{"v":1,"d":"Gnimu","r":20,"fill":{"gnss":16383,"imu":63,"power":7}}
```

`r` is `kGnssNavRateHz`. The ESP32 build leaves out `power`.

## Device info

The Device info characteristic carries the build and the settings in effect, the same information as the console's `V` command, and the commands the Console and Control accept:

```json
{"v":1,"build":{"rev":"…","utc":"…","target":"nrf52840"},
 "cfg":{"hardware":"V2","gnss":"GPS+Galileo","nav_hz":20,"dyn_model":"automotive","min_elev":5,
 "imu_axes":"X=+x Y=+y Z=+z","accel_alpha":0.33,"gyro_alpha":0.33,"tx_dbm":-12,
 "batt_cutoff_v":3.30,"batt_critical_v":3.35,"batt_warn_v":3.40,"batt_full_v":4.10,"batt_charged_v":4.10},
 "console":["D","E","E 10","V","P","S","20"],
 "control":["R","O","C","B","U","T","G"]}
```

`console` and `control` list the [Console](#console) and [Control](#control) commands, as the spec describes. The ESP32 build leaves `O` out of `control`, since it has no System OFF.

| `cfg` key | Setting |
|---|---|
| `hardware` | The [hardware profile](configuration.md#hardware-profiles) |
| `gnss` | The enabled constellations, `+`-separated |
| `nav_hz` | `kGnssNavRateHz` |
| `dyn_model` | The receiver's dynamic model |
| `min_elev` | `kGnssMinElevDeg`, in degrees |
| `imu_axes` | The IMU axis map: each vehicle axis, then the sensor axis that feeds it |
| `accel_alpha`, `gyro_alpha` | The [IMU smoothing](configuration.md#smoothing) |
| `tx_dbm` | `kBleTxPowerDbm` |
| `batt_cutoff_v`, `batt_critical_v`, `batt_warn_v`, `batt_full_v`, `batt_charged_v` | The [battery thresholds](configuration.md#battery), XIAO nRF52840 only |

Every value is fixed when the firmware is built. A client should ignore keys it doesn't recognise, since later versions may add some.

## Device Information Service

| Characteristic | Gnimu sends |
|---|---|
| Manufacturer | `kBleManufacturer` (`Gnimu Labs`) |
| Model | The advertised-name prefix (`Gnimu`) |
| Serial number | The 10-digit device ID |
| Firmware revision | The build's version |
| Hardware revision | The board and hardware profile, such as `nrf52840, V2` |

## App setup

An app with a fixed packet layout, rather than one that reads the Schema, needs the frame's service, characteristic, length, and each field's offset, type and scale. The console's `P` command prints them, over USB or the [Console](#console), laid out like such an app's custom-device form. On the XIAO nRF52840:

```
Gnimu Protocol
  Service         9074beb4-2f1a-4b5f-9818-fe2d2277ef05
  Notify          0752d3c3-ceaf-462f-a944-bcc06c57284b
  Packet length   115

  Name                     Type     Offset  Scale
  Device time (ms)         int32         0      1
  Latitude (°)             float64       6      1
  Longitude (°)            float64      14      1
  Altitude MSL (m)         int32        22   1000
  Speed (km/h)             uint16       26    100
  Heading (°)              uint16       28    100
  Horizontal accuracy (m)  uint16       30   1000
  Vertical accuracy (m)    uint16       32   1000
  Speed accuracy (km/h)    uint8        34     10
  PDOP                     uint8        35     10
  Fix type                 uint8        36      1
  Satellites               uint8        37      1
  UTC time (ms)            float64      38      1
  Time accuracy (ns)       uint16       46      1
  GPS time of week (ms)    int32        48      1
  Accel X (g)              int16        52   1000
  Accel Y (g)              int16        54   1000
  Accel Z (g)              int16        56   1000
  Roll rate (°/s)          int16        58     10
  Pitch rate (°/s)         int16        60     10
  Yaw rate (°/s)           int16        62     10
  Battery (V)              uint16      111    100
  Battery (%)              uint8       113      1
  Charging                 uint8       114      1
```

The rows are built from the frame layout and the Schema's fill masks, so the two can't disagree. The ESP32 build has no battery rows.

## Console

The Console is the spec's [text console over BLE](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md#console): the same reports as the [USB console](console.md#commands), readable by any app with no pairing. Turn on its notifications, then write one command per write; each reply ends with the byte `0x04`.

| Command | Reply |
|---|---|
| `D` | The [diagnostics report](console.md#the-diagnostics-report) |
| `E`, `E n` | The [event log](console.md#the-event-log), or its last *n* lines (1 to 3600) |
| `V` | [What the device is](console.md#what-the-device-is) |
| `P` | The [app setup](#app-setup) |
| `S` | Bond status, in the spec's fixed wording, such as `not bonded - bonding window open for 87 s, 1 of 3 bonds kept` |
| a number *n* | `status line once a second` (or `status line off` for `0`), then up to *n* [status lines](console.md#the-status-line), each its own reply starting `> n` |

`C`, `T`, `R`, `O`, `G`, `B` and `U` change the device, and get `not available over BLE without bonding`: they're on [Control](#control). `L` gets `unrecognised command`, since over BLE a number asks for status lines; so does anything else. A number over 3600 gets `number out of range`.

Commands come at most every half second. One sooner gets `busy` straight away; one written while a reply is still going out gets `busy` once it has finished, and of several only the last is answered. A write of only CR or LF gets no reply. A reply goes out one notification per 10 ms behind the frames, so the whole event log takes about a second at an iPhone's MTU.

A reply, as text with its end byte left out:

```
> S
bonded - bonding window closed, 1 of 3 bonds kept
```

## Control

Control is the spec's [Control](https://github.com/c20d-us/Gnimu-protocol/blob/main/docs/frame.md#control): commands that change the device, from a phone that's bonded with it. Each reply is the `> ` line naming the command, then exactly one of `ok`, `confirm`, `busy` or `error` and a reason, then `0x04`.

| Command | Action | Reply |
|---|---|---|
| `R` | Restart | `ok`, then the device restarts |
| `O` | System OFF, on the XIAO nRF52840; cycle the switch or USB to start it again | `ok`, then the device turns off. The ESP32 gets `error not available`. |
| `C` | Clear the statistics counters, as on USB | `ok` |
| `B` | Open the [bonding window](#pairing-and-the-bonding-window) | `ok`, or `error no room for another bond` with three bonds kept |
| `U` | Forget every bond except this phone's | `confirm`; repeated within 10 s, `ok`. `error this phone's bond not found` if the device can't tell which bond is this phone's, in which case it forgets none. |
| `T` | Re-trim the IMU, as on USB | `ok`, or `error imu not running`, `error re-trim already in progress` or `error no trim locked yet` |
| `G` | Reset the GNSS receiver, as on USB | `confirm`; repeated within 10 s, `ok`, then the device restarts |

- **Confirming.** `U` and `G` erase something, so the first write only gets `confirm`. The same command again within 10 seconds goes ahead; any other command in between, or the 10 seconds running out, cancels it.
- **A command that ends the connection replies first.** For `R`, `O` and `G`, the device sends `ok`, then acts 250 ms after it has gone out. A client should expect the disconnect. If the client leaves before the reply arrives, the device still acts.
- **Other commands.** A report command on Control gets `error not available` (they're on the Console), anything else `error unrecognised command`. Commands come at most every half second, with the Console's `busy` rule, counted apart from the Console's.
- **No `error not bonded`.** The spec has it for stacks that pair without bonding. Gnimu never does: writing to Control needs an encrypted link, and both boards refuse to pair outside the bonding window, so an encrypted link always has a bond.
- **Every Control command is logged**, as `Control: U - confirm` and so on, so the [event log](console.md#the-event-log) shows what a phone did.

## Pairing and the bonding window

Pairing is Just Works: one tap, no PIN. A phone pairs the first time an app writes to Control or turns on its notifications, which brings up the operating system's prompt.

- **A new bond is made only while the bonding window is open.** It opens for 2 minutes each time the device powers up, and when asked: `B` over Control from a bonded phone, or `B` on the [USB console](console.md#commands). It closes after 2 minutes, or as soon as a new bond is kept, so each opening lets in one phone. Outside it, a pairing request is refused, and the console logs `BLE: pairing refused - the bonding window is closed`.
- **Gnimu keeps 3 bonds.** With all three kept, the window doesn't open, and `B` says so, until bonds are cleared.
- **Clearing bonds.** `U` over Control forgets every bond except the phone sending it. `U` on the USB console forgets every bond, and drops any connection. A phone whose bond was forgotten still holds its own half, and has to remove it (on iOS, Forget This Device) before it can pair again.
- **Checking first.** An app can ask the Console's `S`, which never prompts: `bonded`, or the window's state and the bonds kept, so it knows whether to offer pairing now, or to ask for `B` or `U` from a phone that's already bonded.

## The reference encoder

The frame is built by the spec's own C++ reference encoder, copied unchanged into [`code/Gnimu/src/core/vendor/gnimu_frame/`](../code/Gnimu/src/core/vendor/gnimu_frame/). The README there names the spec commit it came from. Gnimu's part, converting its units and deciding which fields are sent as 0, is [`app/protocol/GnimuFrame.h`](../code/Gnimu/src/app/protocol/GnimuFrame.h), and the host tests check it byte for byte against the spec's `gnimu-parked` test vector.
