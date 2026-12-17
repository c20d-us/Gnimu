# Console and diagnostics

The firmware talks over the USB serial port at **115200 baud**. Open the Arduino IDE's Serial Monitor, any serial terminal, or `scripts/monitor.sh`, and you get four things:

- a **boot log** that reports every start-up step;
- an on-demand **diagnostics report**;
- an optional **1Hz status line**;
- an **event log** that keeps the boot log and every message since, to read back later.

On a [Gnimu-protocol](gnimu-protocol.md#console) build the same reports can also be read over BLE, from the Console characteristic.

Once it's running, the firmware prints nothing unless you ask or something goes wrong. The console is never needed for normal use; it's there for building, bench testing, and troubleshooting.

---

## Commands

Type a command and press **Enter**. Set the terminal to send a line ending (CR, LF, or both all work). Commands are single letters, upper or lower case, and `E` can take a number.

| Command | What it does |
|---|---|
| `D` | Prints the [diagnostics report](#the-diagnostics-report). |
| `C` | Clears the statistics counters, so the next report covers only what happens from now on. |
| `V` | Prints [what the device is](#what-the-device-is): the build line, the device ID, and the settings the firmware was built with. A BLE client can read the same text over the [Console](gnimu-protocol.md#console), and the same information as JSON from [Device info](gnimu-protocol.md#device-info). |
| `L` | Turns the [status line](#the-status-line) on or off. Left on, it stops by itself after 3600 lines (one hour). |
| `T` | Drops the locked [IMU trim](imu-trim.md) and measures a new one at the next stop. Does nothing if no trim has locked yet. |
| `R` | Restarts the device. The next boot's `Reset:` line says `Restart requested`. |
| `G` | Erases the receiver's saved settings and satellite data, then restarts the device. Because it erases something, the first press only asks: send `G` again within 10 seconds to go ahead, and any other command cancels it. The next boot finds a blank receiver and configures it again, with a run of ⏬ lines, and the first fix takes longer than usual. It does nothing unless the device is running, and it never touches the receiver's [OTP clock setting](#the-cpu-clock-line). |
| `O` | Puts the device into System OFF, on battery boards. Cycle the switch or USB to start it again. Other boards say it isn't available. |
| `E` | Prints the [event log](#the-event-log). `E` and a number, such as `E 20`, prints only its last that many lines (1 to 3600). |
| `P` | Prints what an app needs to read the BLE frame: on a Gnimu-protocol build, the service, characteristic and each field's offset, type and scale ([example](gnimu-protocol.md#app-setup)). RaceBox apps set themselves up, so a RaceBox build says there is nothing to enter. |
| `S` | Whether the [bonding window](gnimu-protocol.md#pairing-and-the-bonding-window) is open, and how many of the 3 bonds are kept. |
| `B` | Opens the bonding window for 2 minutes, so another phone can pair. With all 3 bonds kept, it says so and doesn't open. |
| `U` | Forgets every bond, and drops any connection. Like `G`, the first press only asks: send `U` again within 10 seconds. Each phone then has to forget the device (on iOS, Forget This Device) before it can pair again. |
| a number | Prints exactly that many status lines, 1 to 3600, then stops. `0` stops the status line. |

Anything else is rejected whole and reported, so a stray keypress does nothing:

```
Console: unrecognised input 'x'
Console: number out of range - a count is 0-3600, E takes 1-3600
```

The firmware prints the command list at the end of the boot log as a reminder.

---

## The boot log

Every start-up step reports what it did. Lines that check something end in ✅ when it passed and ❌ when it failed; a GNSS setting that had to be written shows ⏬, and one that could be set but not saved shows ⚠️.

The log runs in this order:

1. **Identity and start.** The `BUILD` line, the device ID and the `Config:` lines (the same lines `V` prints), then `Gnimu starting`, the reason for the last reset, and the watchdog.
2. **Power** (XIAO nRF52840 only). The switch and USB state, and a first battery reading.
3. **GNSS.** Detecting the receiver, one line for every receiver setting the firmware checks, then one for the receiver's CPU clock. The clock line shows ⚠️ when the receiver is on the stock clock (`stock 128 MHz`), when the high clock is programmed but not running yet, or when the clock could not be read.
4. **IMU and BLE.** The IMU start-up, then BLE, which is started last and ends with advertising.
5. **Jobs.** One line per job with how often it runs and its time budget, or `disabled`.
6. **State and commands.** The state the firmware ended up in, and the command list.

A current build also logs `BLE: bonding window open for 120 s` once BLE is advertising, and the `S`, `B`, `U` line in the command list; the two boots below predate them.

Here is a complete boot of each board. Both GNSS receivers had been configured on an earlier boot, so every setting shows ✅.

<details>
<summary>ESP32, built and flashed with the scripts</summary>

```
BUILD,version=2.0.0-rc1,revision=7f7efe5f4d6a,utc=2026-10-11T17:27:43Z,target=esp32
Device ID: 0301821570
Config: board esp32, hardware Reference
Config: GNSS GPS+Galileo, 20 Hz, automotive, min elevation 5°
Config: IMU axes X=+x Y=+y Z=+z, smoothing accel 0.33 gyro 0.33
Config: BLE RaceBox, name "Gnimu-RB 0301821570", TX power -12 dBm
Gnimu starting
Reset: power-on
Watchdog: 5000 ms ✅
Clock started
GNSS: trying 115200 baud
GNSS: detected at 115200 baud ✅
GNSS: NAV-PVT output paused for configuration ✅
GNSS: dynamic model=4 ✅
GNSS: UBX output enable=1 ✅
GNSS: NMEA output enable=0 ✅
GNSS: NMEA DTM rate=0 ✅
GNSS: NMEA GBS rate=0 ✅
GNSS: NMEA GGA rate=0 ✅
GNSS: NMEA GLL rate=0 ✅
GNSS: NMEA GNS rate=0 ✅
GNSS: NMEA GRS rate=0 ✅
GNSS: NMEA GSA rate=0 ✅
GNSS: NMEA GST rate=0 ✅
GNSS: NMEA GSV rate=0 ✅
GNSS: NMEA RLM rate=0 ✅
GNSS: NMEA RMC rate=0 ✅
GNSS: NMEA VLW rate=0 ✅
GNSS: NMEA VTG rate=0 ✅
GNSS: NMEA ZDA rate=0 ✅
GNSS: minimum SV elevation=5 ✅
GNSS: BeiDou B1I signal=0 ✅
GNSS: BeiDou B1C signal=0 ✅
GNSS: GPS L1C/A signal=1 ✅
GNSS: Galileo E1 signal=1 ✅
GNSS: GLONASS L1 signal=0 ✅
GNSS: GPS enable=1 ✅
GNSS: Galileo enable=1 ✅
GNSS: BeiDou enable=0 ✅
GNSS: GLONASS enable=0 ✅
GNSS: QZSS enable=0 ✅
GNSS: SBAS enable=0 ✅
GNSS: setting Nav frequency to 20Hz
GNSS: nav ratio=1 ✅
GNSS: nav rate=50 ✅
GNSS: NAV-PVT output rate=1 ✅
GNSS: CPU clock 192 MHz ✅
GNSS: Configuring PVT callback and auto PVT output
GNSS: PVT callback and auto PVT output enabled ✅
IMU: MPU-6050 detected ✅
IMU: configured, 4g 500deg/s ✅
BLE: TX power -12 dBm (advertising and connected) ✅
BLE: advertising as "Gnimu-RB 0301821570" ✅
Clock: crystal ✅
Job gnss: every 1000 us, budget 4000 us
Job imu: every 10000 us, budget 1000 us
Job battery: disabled
Job power: disabled
Job ble: every 10000 us, budget 2000 us
Job led: every 25000 us, budget 500 us
Job console: every 10000 us, budget 2000 us
Running.
Commands, each ended by Enter:
  D report, E event log (E n: the last n), V version, P protocol
  S BLE bonding: this phone's bond, the window, the bonds kept
  A number 0-3600: that many status lines, one a second; 0 stops
  USB or BLE Control: C clear counters, T re-trim IMU, R restart,
  G reset GNSS, B bonding window, U forget bonds;
    G and U go ahead when sent twice within 10 s
  USB only: L status on/off (up to 3600 lines)
```

</details>

<details>
<summary>XIAO nRF52840, switched on while on USB, built and flashed with the scripts</summary>

```
BUILD,version=2.0.0-rc1,revision=7f7efe5f4d6a,utc=2026-10-11T17:30:08Z,target=nrf52840
Device ID: 1120954722
Config: board nrf52840, hardware V2
Config: GNSS GPS+Galileo, 20 Hz, automotive, min elevation 5°
Config: IMU axes X=+x Y=+y Z=+z, smoothing accel 0.33 gyro 0.33
Config: BLE RaceBox, name "Gnimu-RB 1120954722", TX power -12 dBm
Config: battery cutoff 3.30V, critical 3.35V, warning 3.40V, 100% at 4.10V, charged at 4.10V
Gnimu starting
Reset: software (Power: switch on)
Watchdog: 5000 ms ✅
Power: GNSS rail, IMU and LED held off ✅
Clock started
Battery: 4.17V 100% ⚡ ✅
Power: switch on, USB present
Power: GNSS rail on
GNSS: trying 115200 baud
GNSS: detected at 115200 baud ✅
GNSS: NAV-PVT output paused for configuration ✅
GNSS: dynamic model=4 ✅
GNSS: UBX output enable=1 ✅
GNSS: NMEA output enable=0 ✅
GNSS: NMEA DTM rate=0 ✅
GNSS: NMEA GBS rate=0 ✅
GNSS: NMEA GGA rate=0 ✅
GNSS: NMEA GLL rate=0 ✅
GNSS: NMEA GNS rate=0 ✅
GNSS: NMEA GRS rate=0 ✅
GNSS: NMEA GSA rate=0 ✅
GNSS: NMEA GST rate=0 ✅
GNSS: NMEA GSV rate=0 ✅
GNSS: NMEA RLM rate=0 ✅
GNSS: NMEA RMC rate=0 ✅
GNSS: NMEA VLW rate=0 ✅
GNSS: NMEA VTG rate=0 ✅
GNSS: NMEA ZDA rate=0 ✅
GNSS: minimum SV elevation=5 ✅
GNSS: BeiDou B1I signal=0 ✅
GNSS: BeiDou B1C signal=0 ✅
GNSS: GPS L1C/A signal=1 ✅
GNSS: Galileo E1 signal=1 ✅
GNSS: GLONASS L1 signal=0 ✅
GNSS: GPS enable=1 ✅
GNSS: Galileo enable=1 ✅
GNSS: BeiDou enable=0 ✅
GNSS: GLONASS enable=0 ✅
GNSS: QZSS enable=0 ✅
GNSS: SBAS enable=0 ✅
GNSS: setting Nav frequency to 20Hz
GNSS: nav ratio=1 ✅
GNSS: nav rate=50 ✅
GNSS: NAV-PVT output rate=1 ✅
GNSS: CPU clock 192 MHz ✅
GNSS: Configuring PVT callback and auto PVT output
GNSS: PVT callback and auto PVT output enabled ✅
IMU: LSM6DS3TR-C detected ✅
IMU: configured, 4g 500deg/s ✅
BLE: TX power -12 dBm ✅
BLE: advertising as "Gnimu-RB 1120954722" ✅
Clock: crystal ✅
Job gnss: every 1000 us, budget 4000 us
Job imu: every 10000 us, budget 1000 us
Job battery: every 10000 us, budget 500 us
Job power: every 50000 us, budget 1000 us
Job ble: every 10000 us, budget 2000 us
Job led: every 25000 us, budget 500 us
Job console: every 10000 us, budget 2000 us
Running.
Commands, each ended by Enter:
  D report, E event log (E n: the last n), V version, P protocol
  S BLE bonding: this phone's bond, the window, the bonds kept
  A number 0-3600: that many status lines, one a second; 0 stops
  USB or BLE Control: C clear counters, T re-trim IMU, R restart,
  G reset GNSS, O System OFF, B bonding window, U forget bonds;
    G and U go ahead when sent twice within 10 s
  USB only: L status on/off (up to 3600 lines)
```

</details>

`Reset:` says why the firmware started: `power-on`, `watchdog`, `software`, `reset pin`, and so on. When the firmware restarted itself, the reason follows in brackets, for example `Reset: software (GNSS: epochs stopped)`.

The `BUILD` line identifies the firmware. See [the build stamp](building.md#the-build-stamp) for why an Arduino IDE build shows placeholders in it.

The **device ID** is a 10-digit number derived from the chip's own hardware ID. It is the same on every boot and different on every board, and it is the number in the BLE name the device advertises: `Gnimu <device ID>`, or `Gnimu-RB <device ID>` on a RaceBox build.

### GNSS settings

The receiver keeps its settings in its own flash, so the firmware checks each one at boot and only writes what differs. On a receiver the firmware has configured before, every line shows ✅ and the boot is quick. On a new or factory-reset receiver, the first boot shows a run of ⏬ as the settings are written and saved, and later boots are back to ✅.

### The CPU clock line

The last GNSS line reports the receiver's CPU clock, which sets how fast it can navigate: 20 Hz with two constellations needs the high clock, as [configuration](configuration.md#gnss) explains.

| Line | What it means |
|---|---|
| `GNSS: CPU clock 192 MHz ✅` | The receiver is running the high clock. |
| `GNSS: CPU clock stock 128 MHz ⚠️` | The high clock has not been programmed into the receiver. |
| `GNSS: CPU clock high clock programmed, not active yet ⚠️` | The high clock is programmed, but the receiver is not running it: a setting saved in its flash or battery-backed memory is overriding it. The first step is the `G` command ([above](#commands)): send it twice, and after the restart the line should read `192 MHz`. |
| `GNSS: CPU clock unknown ⚠️` | The receiver did not answer the clock read. |

If the line still says "not active yet" after a `G` reset, run `tools/gnss_ver`: its phase 3 shows the clock on every layer of the receiver's settings.

### When a boot stops early

If start-up can't finish, the log says why and the firmware stays in a fault state with only the console and the status LED running:

| Message | What to check |
|---|---|
| `GNSS not detected at any standard baud rate. Check wiring. Nothing else will start.` | The receiver's power and its TX/RX wiring. |
| `GNSS settings could not be applied. Power-cycle to retry. Everything else stopped.` | Power-cycle. If it repeats, try [`tools/gnss_reset`](../tools/gnss_reset/gnss_reset.ino). |
| `GNSS detected but sending no data. Check its power supply. Everything else stopped.` | The receiver's supply voltage under load. |
| `BLE failed to start. Power-cycle to retry. Everything else stopped.` | Power-cycle. |

The firmware does not retry by itself in a fault state; power-cycle the device, or send `R`, once the cause is fixed. The commands still work, so `D` and `V` are available while you investigate.

If the receiver was working and then goes quiet for two seconds, the firmware restarts itself instead, which runs the whole start-up again.

---

## The event log

Everything the firmware logs, from the first boot line on, is also kept in memory, so `E` can show it later: the boot log even if nothing was listening over USB when it ran, and every message since. It's kept whether or not a host is connected, so a device that booted on battery still has its boot log when you plug it in, or read it over [BLE](gnimu-protocol.md#console).

```
Boot log:
         0.004  BUILD,version=2.0.0-rc1,revision=7f7efe5f4d6a,utc=2026-10-11T17:27:43Z,target=esp32
         0.004  Device ID: 0301821570
…
         1.530  Running.
Events:
        92.117  BLE: client connected
       640.904  BLE: client disconnected
```

- **Each line starts with the time since boot,** in seconds and milliseconds.
- **The boot lines are kept whole,** the first 4 KB of them, which holds a whole boot log. Everything after goes into a rolling 8 KB that keeps the most recent lines, and `E` ends with how many older ones were dropped.
- **A line repeated straight after itself is kept once,** followed by `(repeated n more times)`.
- **Reports aren't logged.** `D`, `V`, `P`, the status line and `E` itself print without being added, so reading the log doesn't fill it. The `V` lines at the top of the boot log are the exception.
- **It starts again at each boot.**

---

## What the device is

`V` prints what the device is and how its firmware was built. The same lines open the boot log.

```
BUILD,version=2.0.0-rc1,revision=7f7efe5f4d6a,utc=2026-10-11T17:30:08Z,target=nrf52840
Device ID: 1120954722
GNSS clock: 192 MHz
Config: board nrf52840, hardware V2
Config: GNSS GPS+Galileo, 20 Hz, automotive, min elevation 5°
Config: IMU axes X=+x Y=+y Z=+z, smoothing accel 0.33 gyro 0.33
Config: BLE RaceBox, name "Gnimu-RB 1120954722", TX power -12 dBm
Config: battery cutoff 3.30V, critical 3.35V, warning 3.40V, 100% at 4.10V, charged at 4.10V
```

The `BUILD` line and the device ID are described under [the boot log](#the-boot-log). The `Config:` lines are the settings from [`Config.h`](configuration.md) as they were compiled into this firmware. They never change while the device runs; they are there so that a device can be asked what it was built with, instead of you having to remember.

| Line | What it shows |
|---|---|
| `GNSS clock` | The receiver's CPU clock, read at start-up: `192 MHz`, `stock 128 MHz`, `high clock programmed, not active yet` ([what to do](#the-cpu-clock-line)), or `unknown`. Unlike the `Config:` lines it reports the receiver, not the build, and is left out of the `V` lines that open the boot log, which print before the receiver is read. |
| `Config: board` | The board the firmware was built for, and the [hardware profile](configuration.md#hardware-profiles) it was built with: the pins and IMU mounting it expects. |
| `Config: GNSS` | The constellations in use, the navigation rate, the receiver's dynamic model, and the minimum satellite elevation. |
| `Config: IMU` | The axis mapping and the smoothing. `X=+x` means the vehicle's X axis is the sensor's x axis, unchanged; `X=-x` means it is reversed. See [mounting orientation](configuration.md#mounting-orientation). |
| `Config: BLE` | The protocol, the advertised BLE name and the transmit power. |
| `Config: battery` | Battery boards only. The cutoff, critical and warning voltages, the voltage shown as 100%, and the voltage at which a finished charge counts as full. |

If the data looks wrong, check these first. An axis that reads backwards, a rate that isn't what you expected, or a device that won't power its GNSS are all settings you can see here.

---

## The diagnostics report

`D` prints a snapshot of everything the firmware is tracking. This report is from a XIAO nRF52840 on USB, about three minutes after start-up, with no app connected:

```
==========================================================================
| job     |   runs | skipped | overruns | max μs | mean μs | max late μs |
--------------------------------------------------------------------------
| gnss    | 163966 |      15 |        0 |   1156 |      46 |        5095 |
| imu     |  16399 |       0 |        0 |    549 |     422 |        1242 |
| battery |  16399 |       0 |        0 |    159 |      14 |        1692 |
| power   |   3280 |       0 |        0 |    240 |     110 |        1799 |
| ble     |  16399 |       0 |        0 |    139 |       6 |        1914 |
| led     |   6560 |       0 |        0 |     57 |      10 |        1922 |
| console |  16398 |       0 |        1 |   4862 |      17 |        1935 |
==========================================================================
| RT:                          168s | Loops:                      180511 |
==========================================================================
Reset: software
GNSS: epochs 3279, missed 0,
     max gap 60572μs, time steps 0
GNSS: 3D fix, 6 SVs,
     hAcc 661mm, tAcc 24ns, pDOP 3.45
IMU: up, Accel XYZ mG 0 0 1000,
     Gyro XYZ c°/s 4 0 -1
IMU: trim locked, tilt 1.2°
BLE: disconnected, MTU 0, sent 0, failed 0,
     refused 0, max send 0μs,
     rx 0 bytes, rx dropped 0
Battery: 4.16V (last peak 4.16V), 100%, switch noise 0
     USB, charging
Console: dropped 0 bytes
```

### The job table

The firmware's work is split into jobs that each run at a fixed rate. One row per job:

| Column | Meaning |
|---|---|
| `runs` | How many times the job has run. |
| `skipped` | Whole periods the job missed because it couldn't start in time. |
| `overruns` | Runs that took longer than the job's time budget. |
| `max μs`, `mean μs` | The longest and the average run, in microseconds. |
| `max late μs` | The longest a run started after it was due. |

A healthy device shows few or no skips and overruns. Printing the report itself takes up to a few milliseconds, during which the other jobs wait. A print that runs past the `console` job's budget is counted as an overrun, and the `gnss` job, which is due every millisecond, counts the periods it waited as skips. That is the report measuring its own cost, not a problem. The report above shows it: console output printed earlier in the session ran over budget once, the `gnss` row's skips and its 5 ms `max late` are the GNSS job waiting behind that output, and no position updates were missed.

`RT` is the uptime in seconds, and `Loops` counts passes of the main loop. `C` clears the table's counters, and every counter in the lines below it, but not `RT`.

The ESP32 has no battery, so its `battery` and `power` jobs show as disabled in the boot log and never run.

### The lines below the table

Each fits in 73 columns, so the report reads unwrapped on a phone over the BLE Console; a longer one continues on an indented line.

| Line | What it shows |
|---|---|
| `Reset:` | Why the firmware started, as in the boot log. |
| `GNSS:` (epochs) | Position updates received, how many were missed, the longest gap between two, and how many times the receiver's clock stepped (normal once or twice as it first acquires time). |
| `GNSS:` (fix) | The current fix, satellites in use, horizontal and time accuracy, and pDOP. `(not yet OK)` means the receiver has a fix but doesn't yet consider it within its accuracy limits. `no epoch yet` means nothing has arrived since boot. |
| `IMU:` (sample) | `up` or `down`, then the latest acceleration in milli-g and rotation in hundredths of a degree per second. At rest on a level surface, expect roughly `0 0 1000`. |
| `IMU:` (trim) | `settling` until the self-calibration locks, then `locked`, with the mounting tilt it measured. |
| `BLE:` | Connection state, the connected app's MTU (0 when none), packets sent, packets the BLE stack rejected, packets not sent because the connection couldn't carry them whole, the longest single send, and bytes written to the device by the app. |
| `Battery:` | Battery boards only. Voltage, charge percentage, and `switch noise`, the power-switch readings rejected as noise; then, on the next line, any of `USB`, `charging`, `full`, `warning`, `critical`, `cutoff requested` that apply. |
| `Console:` | Bytes of console output dropped because the host stopped reading. The firmware drops output rather than wait for a stalled host. |

A few `refused` BLE packets right after an app connects are normal: the receiver hasn't finished negotiating the packet size yet.

---

## The status line

`L`, or a number, starts a line once per second:

```
RT: 301s | BLE: 20Hz | GNSS: 20Hz | Batt: 3.91V 76% | Fix: 3D | SV: 17 | tAcc: 22ns | hAcc: 412mm | Lat: 40.1234567 | Long: -75.1234567 | Accel mG: -3 2 1000 | Gyro c°/s: 0 1 -1 | Trim: 1.3° 🔒
```

| Field | Meaning |
|---|---|
| `RT` | Uptime in seconds. |
| `BLE` | Packets sent to the connected app over the last second. `0Hz` when nothing is connected. |
| `GNSS` | Position updates received over the last second. This should match the configured navigation rate. |
| `Batt` | Battery boards only. Voltage and percentage, with ⚡ while charging. |
| `Fix` | `none`, `2D`, `3D`, `DR`, `GNSS+DR`, or `time`. |
| `SV` | Satellites in use. |
| `tAcc`, `hAcc` | The receiver's time and horizontal accuracy estimates. `unknown` until it has one. |
| `Lat`, `Long` | Position in degrees. |
| `Accel mG` | Acceleration on X, Y, Z in milli-g. |
| `Gyro c°/s` | Rotation rate on X, Y, Z in hundredths of a degree per second. |
| `Trim` | The measured mounting tilt, with ⏳ while the self-calibration is settling and 🔒 once it has locked. |

The `GNSS` rate is the quickest health check there is: a steady `20Hz` with a `3D` fix means the receiver is delivering what the firmware asked for. If it sags as the satellite count climbs, see the note on the receiver's clock setting in the [README](../README.md#three-notes-about-gnss-modules).

> [!NOTE]
> The status line prints your position. Keep that in mind before pasting console output somewhere public.
