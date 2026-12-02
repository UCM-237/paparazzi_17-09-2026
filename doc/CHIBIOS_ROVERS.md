# ChibiOS Rovers and SD-Card Logging

Nov 27, 2026 · updated Dec 2, 2026 · UCM

This guide is for the UCM rover team. It explains how to configure a rover whose Matek autopilot runs **ChibiOS** instead of the bare-metal code, and how to record data on the autopilot's **SD card**. It assumes you already know how to build and upload a rover as described in `doc/JACK_THE_LAD.md` (Part 5).

- **Part 1** explains what changes with ChibiOS and which boards support it.
- **Part 2** configures a new ChibiOS rover, step by step.
- **Part 3** records data on the SD card and reads it on the PC.
- **Part 4** adds your own log file.
- **Part 5** is the checklist for the first test of a board on the bench.
- **Part 6** is a reference: files, limits and known problems.

> **Status (Dec 2, 2026).** The Matek F405-WING ChibiOS port **runs on a real board** (Rover\_Pepa, a F405-WSE, airframe `rover_pepa_chibios.xml`). Telemetry over the XBee, radio control, logging on the SD card and reading the card as a USB disk work. The first bench test found four bugs, now fixed (Part 6, "Bugs found on the first bench test"). GPS, IMU axes and compass have not been checked yet with this firmware (Part 5). Finish Part 5 on the bench before putting a ChibiOS rover on the ground.
>
> **The rovers already configured are not changed.** Their airframes still use the same boards as before (bare metal on the F405 rovers, ChibiOS on Rover\_Satur), and Rover\_Tana and Rover\_Satur build as before. Everything new is in new files, plus small changes to shared files that do not alter those builds (listed in Part 6). The work is in commit `da273bbbe` on the `Jack_the_lad` branch.

## Part 1. Bare metal or ChibiOS

Paparazzi can run on the STM32 autopilots in two ways:

| | Bare metal (libopencm3) | ChibiOS |
| --- | --- | --- |
| How the code runs | One loop that calls every module in turn | A small real-time OS with threads: slow jobs run apart from the control loop |
| SD card | Not usable for logging with files | Log files on a FAT card, readable on a PC |
| USB | Only for flashing (DFU) | Also as a USB disk to copy the logs |
| Board name in the airframe | `matek_f405_wing_v1` | `matek_f405_wing_chibios`, `matek_f765_wing` |

The control code (guidance, GVF, navigation, your modules) is the same C code in both cases. Only the low-level layer (drivers, scheduling) changes.

### Board support

| Board | UCM rovers | Bare metal | ChibiOS | SD-card logging |
| --- | --- | --- | --- | --- |
| Matek F405-WING (F405-SE, F405-WSE) | Rover\_Tana, Rover, Rover\_Anibal, Rover\_Avelino, Rover\_Pepa, ... | `matek_f405_wing_v1` | **`matek_f405_wing_chibios`** (new, runs on Rover\_Pepa) | Yes, card on SPI3 (new, tested) |
| Matek F765-WING | Rover\_Satur | no | `matek_f765_wing` | Yes, card on SDMMC1; add `logger_sd_chibios` to the airframe (compiles, not bench-tested) |
| Matek H743-SLIM | none | no | `matek_h743_slim` | Not checked |

The USB fix of Part 6 (USB VBUS on PA9) was applied to the three boards. The `serial_com` fix applies to every ChibiOS airframe that uses that module.

**The existing rovers are not changed.** Their airframes still use the bare-metal board. A rover moves to ChibiOS only when you create (or edit) its airframe with the ChibiOS board name.

## Part 2. Configuring a new ChibiOS rover

The F405 ChibiOS board was written to be a drop-in replacement for the bare-metal one. Servo numbers, UART names, SPI slaves and the board module are the same, so **an existing F405 airframe works after changing one word**. The example used here is `conf/airframes/UCM/rover_f405_chibios.xml`, a copy of `rover_tana.xml` (aircraft `Rover_F405_ChibiOS`, ID 30).

### Step 1. Copy a working airframe

```bash
cd ~/paparazzi/conf/airframes/UCM
cp rover_tana.xml rover_myname_chibios.xml
```

### Step 2. Change the board of the `ap` target

In the new file, change only the `board` attribute of the `ap` target:

```xml
<!-- before (bare metal) -->
<target name="ap" board="matek_f405_wing_v1">

<!-- after (ChibiOS) -->
<target name="ap" board="matek_f405_wing_chibios">
```

Leave the `nps` target as it is. The rest of the airframe stays as it was: the `board_matek_f405_car` module, the IMU calibration and the `<servos>`, `<commands>` and `<command_laws>` sections.

What is the same on both F405 boards:

| Item | Value |
| --- | --- |
| Servo outputs | S1 is `no="0"`, S2 `no="1"`, ... S8 `no="7"` (S9 `no="8"`, off by default) |
| UARTs | UART1 ... UART6 on the same pads. SBUS on UART2 |
| SPI slaves | 0 = IMU, 1 = OSD, 2 = SD card |
| ADC | `ADC_1` battery voltage, `ADC_2` current, `ADC_3` RSSI (same scale factors) |
| LEDs | LED 1 blue, LED 2 red |

> **F765 rovers use other numbers.** On `matek_f765_wing` the first servo output is `no="1"` (see Rover\_Satur). Do not copy a `<servos>` section between F405 and F765 airframes without checking the numbers.

### Step 3. Add the rover to conf.xml

Add an `<aircraft>` entry with a **new, unused `ac_id`**. Copy an existing entry and change `name`, `ac_id` and `airframe`, or use **Duplicate** in the Paparazzi Center.

> **Close the Paparazzi Center before editing `conf.xml` by hand.** The Center keeps the file in memory and writes it back on any change made in its window, which silently removes the entries you added from outside. If it was open, restart it without touching anything. In this tree `conf/conf.xml` is a link to `conf/airframes/UCM/conf.xml`. If the rover will log to the SD card, use a telemetry file with a `FlightRecorder` process (Part 3, Step 3), for example:

```xml
<aircraft
 name="Rover_F405_ChibiOS"
 ac_id="30"
 airframe="airframes/UCM/rover_f405_chibios.xml"
 radio="radios/UCM/T16SZ_SBUS_rover.xml"
 telemetry="telemetry/default_rover_pidcontrol_sdlog.xml"
 flight_plan="flight_plans/UCM/steering_rover_gvf_mollifiers.xml"
 settings=""
 settings_modules="... modules/logger_sd_chibios.xml modules/logger_rover_csv.xml"
 gui_color="#ffff80800000"
/>
```

The last two entries of `settings_modules` add the logger controls to the GCS settings (Part 3, Step 5).

### Step 4. Build

In the Center select the rover, target `ap`, **Build**. Or, from a terminal:

```bash
cd ~/paparazzi
make AIRCRAFT=Rover_F405_ChibiOS ap.compile
```

The result is in `var/aircrafts/<name>/ap/obj/` (`ap.elf`, `ap.bin`), as for Rover\_Satur. A ChibiOS F405 rover with the three loggers uses about 210 KB of the 1 MB flash.

**If every build fails after a `git pull`** with errors about unknown messages or missing fields, the pull brought new telemetry messages. Regenerate the message code once, then build again:

```bash
cd ~/paparazzi
make pprzlink_protocol
```

After this, `git status` shows `sw/ext/pprzlink` as modified. That is normal: do not commit it.

The build uses the compiler set by `PREFIX` in `conf/Makefile.local`, like the bare-metal boards (see `doc/JACK_THE_LAD.md`, "If your computer has another ARM compiler first in PATH").

### Step 5. Upload

Exactly as for the bare-metal board: hold **BOOT**, plug the USB cable, release, then **Upload** in the Center (or `make AIRCRAFT=<name> ap.upload`). To go back to bare metal, select the old airframe and upload again; nothing on the board needs to be erased.

### Things that differ from bare metal

- **SWD debugging is not available**: pins PA13/PA14 drive the two LEDs, as on bare metal.
- **OSD (SPI2) and the second I2C bus (I2C2) cannot be used at the same time**: the F405 does not have enough DMA streams for SD card + IMU + I2C1 + I2C2 + OSD. The OSD is off on the rovers, and the compass on I2C2 works.
- **S9 / PPM**: the S9 pad (PA8) is either a ninth servo (`<define name="USE_PWM9" value="1"/>`) or the PPM input, not both. The UCM rovers use SBUS, so this does not matter for them.
- **ADC\_4** (on the UART2 TX pad) is off by default so that UART2 TX keeps working.

## Part 3. Logging on the SD card

### Step 1. Prepare the card

- Use a microSD card of 2 to 32 GB (SDHC), FAT32 formatted. exFAT also works.
- Insert it with the board powered off.
- Some old cards do not work in SPI mode. If logging never starts (Part 5), try another brand.

### Step 2. Add the logger modules to the airframe

Put these modules inside the `ap` target (they do not exist in simulation):

```xml
<target name="ap" board="matek_f405_wing_chibios">
  ...
  <!-- SD card logging (ChibiOS only) -->
  <module name="logger_sd_chibios">
    <define name="SDLOG_START_DELAY" value="10"/>      <!-- s after boot -->
    <define name="SDLOG_AUTO_FLUSH_PERIOD" value="2"/> <!-- s -->
  </module>
  <module name="logger_rover_csv"/>       <!-- CSV file, readable on a PC -->
  <module name="flight_recorder"/>        <!-- telemetry messages, binary -->
</target>
```

| Module | What it does | File on the card |
| --- | --- | --- |
| `logger_sd_chibios` | Mounts the card, runs the writer thread, closes the files on power loss. Needed by the other two. | `PPRZ/pprzlog_NNNN.LOG` (text messages, usually almost empty) |
| `flight_recorder` | Records the messages of the `FlightRecorder` telemetry process (Step 3), at rates the radio could not carry. | `FLIGHT_RECORDER/fr_NNNN.LOG` (binary pprzlog) |
| `logger_rover_csv` | Writes one CSV line per period with the rover state. | `ROVER/rov_NNNN.LOG` (CSV text) |

`NNNN` increases at every boot, so a new set of files is created for each run.

Options of `logger_sd_chibios`:

| Define | Default | Meaning |
| --- | --- | --- |
| `SDLOG_START_DELAY` | 30 s | Wait after boot before opening the files. During this time you can plug USB to read the card without creating new files. |
| `SDLOG_AUTO_FLUSH_PERIOD` | 10 s | Data reach the card at least this often. If power is lost without warning, you lose at most this much. |
| `SDLOG_PREFLIGHT_ERROR` | FALSE | If TRUE, the rover refuses to arm when the logger is not running. |

Options of `logger_rover_csv`: `LOGGER_ROVER_CSV_FREQ` (lines per second, default 10), `LOGGER_ROVER_CSV_DIR` (default `"ROVER"`), `LOGGER_ROVER_CSV_PREFIX` (default `"rov_"`).

### Step 3. Choose what the flight recorder records

`flight_recorder` needs a telemetry file with a process named `FlightRecorder`. `conf/telemetry/default_rover_pidcontrol_sdlog.xml` is the normal rover telemetry (`default_rover_pidcontrol.xml`) plus this process:

```xml
<process name="FlightRecorder">
  <mode name="default">
    <message name="ROVER_STATUS"      period="0.5"/>
    <message name="ATTITUDE"          period="0.02"/>   <!-- 50 Hz -->
    <message name="INS"               period="0.02"/>
    <message name="GPS_INT"           period="0.1"/>
    <message name="ROVER_CTRL"        period="0.05"/>
    <message name="IMU_GYRO_SCALED"   period="0.01"/>   <!-- 100 Hz -->
    ...
  </mode>
</process>
```

Add or remove messages as needed. A message cannot be sent faster than the rover's `PERIODIC_FREQUENCY` (100 Hz on the UCM rovers). The `Main` process is unchanged, so the radio link carries the same data as before.

**Lidar scans (RPLIDAR C1).** The process also records `RPLIDAR` (36 sectors and the driver state, 10 Hz) and `RPLIDAR_SCAN` every 0.025 s: one revolution is 4 chunks of 90 bins, so every revolution of the C1 (10 Hz) is recorded, about 8 KB/s. `RPLIDAR_SCAN` is only sent when the airframe sets `<define name="RPLIDAR_SEND_SCAN" value="TRUE"/>` in the `lidar_rplidar` module (Rover\_Pepa\_ChibiOS does). It is not in the `Main` process: the chunks of a scan are shared by all the processes, so a radio copy would take chunks away from the SD card. To record fewer scans, raise the period: 0.05 gives one revolution out of two. After `sd2log.py`, the scans are in the `.data` file like any other message.

### Step 4. Record

1. Power the rover **from its battery**, not only from USB (see the note below).
2. After `SDLOG_START_DELAY` the files are open. The `LOGGER_STATUS` message (in the Messages tool, every 5 s with `default_rover_pidcontrol_sdlog.xml`) shows the status (1 = running) and the names of the open files.
3. Drive. Nothing else is needed.
4. Power off. The files are closed automatically when the battery voltage drops below 5.5 V.

> **Note on power.** The logger watches the battery voltage to close the files cleanly when the battery is unplugged. With USB only (battery at 0 V) it closes the files about 2 s after starting, so nothing is recorded on the bench without a battery.

### Step 5. Get the files

Either:

- **Take the card out** (rover powered off) and read it in a PC card reader, or
- **Use the rover as a USB disk**: with the rover running, plug the USB cable. The logger closes the files, the autopilot stops, and the card appears on the PC as a USB disk (it shows up as `Pprz_sd AutoPilot` in `lsusb`/`dmesg`; the disk name is the card's own label). Copy the files, eject the disk, unplug the cable: the board reboots. Do this only with the rover stopped and on a stand.

  The board reacts to the cable being **plugged in**, not to the cable being there. If the cable was already plugged at boot (for example, left in after a DFU upload), nothing happens: unplug it and plug it again with the rover running. On the F405 the card is on SPI and the USB is full speed, so copying is slow (a few hundred KB/s). The file dates are not real (the board has no clock); use the number `NNNN` to order the runs.

### Step 6. Read the files

**CSV file** (`ROVER/rov_NNNN.LOG`): it is plain text with a header line, so a spreadsheet, Matlab or Python opens it directly:

```python
import pandas as pd
df = pd.read_csv("rov_0003.LOG")
df.plot(x="x_m", y="y_m")               # trajectory
df.plot(x="time_s", y="speed_ms")
```

Columns: `time_s` (since boot), `ap_mode`, `gps_fix` (3 = 3D fix), `gps_sv`, `x_m`, `y_m` (east and north from the navigation origin), `speed_ms`, `psi_deg` (heading), `vsupply_V`, then `cmd_0`, `cmd_1`, ... in the order of the `<commands>` section of the airframe (on Rover\_Tana: THROTTLE, STEERING).

**Flight recorder** (`FLIGHT_RECORDER/fr_NNNN.LOG`): convert it into a normal Paparazzi log with **Extract SD logs** in the Center, or from a terminal:

```bash
cd ~/paparazzi
PAPARAZZI_HOME=$PWD PAPARAZZI_SRC=$PWD python3 sw/logalizer/sd2log.py /media/$USER/<card>/FLIGHT_RECORDER/fr_0003.LOG
```

The result goes to `var/logs/` as a `.log`/`.data` pair. Open it with the Log Plotter or replay it, as with telemetry logs (`doc/JACK_THE_LAD.md`, Part 5, Step 6). Convert it on the same computer and configuration used to build the firmware, because the converter reads the aircraft's configuration.

## Part 4. Adding your own log file

To record the internal variables of your own module, copy the pattern of `sw/airborne/modules/loggers/logger_rover_csv.c`. It has three steps:

```c
#include "modules/loggers/sdlog_chibios.h"

static FileDes my_file = -1;

void my_logger_periodic(void)
{
  // 1. wait until the SD logger has mounted the card
  if (pprzLogFile == -1) {
    return;
  }
  // 2. open the file once: /MYDIR/myl_NNNN.LOG
  if (my_file == -1) {
    char name[32];
    SdioError err = sdLogOpenLog(&my_file, "MYDIR", "myl_", 2 /* flush, s */,
                                 LOG_APPEND_TAG_AT_CLOSE_DISABLED, 10 /* MB */,
                                 LOG_PREALLOCATION_DISABLED, name, sizeof(name));
    if (err != SDLOG_OK && err != SDLOG_CANNOT_EXPAND) {
      return;       // see SDLOG_NUM_FILES below
    }
    sdLogWriteLog(my_file, "time,my_a,my_b\n");   // header
  }
  // 3. one line per call, printf syntax
  sdLogWriteLog(my_file, "%.3f,%.4f,%d\n", get_sys_time_float(), my_a, my_b);
}
```

Rules:

- **Writing is cheap.** `sdLogWriteLog` only copies the text into a queue. The card is written by a separate thread, so it is safe to call from a periodic function at 10-50 Hz. Avoid more than about 5 KB/s per file.
- **Each `sdLogWriteLog` call writes at most 298 characters**; longer text is cut. Split them into several calls if needed.
- **Short names**: keep the directory and prefix short (letters and digits). The extension is always `.LOG`.
- **Number of open files**: the F405 board allows 3 files at the same time (pprzlog + flight recorder + one more). For a fourth one add `<define name="SDLOG_NUM_FILES" value="4"/>` to the `ap` target. Each extra file uses 8 KB of RAM; the F405 has about 20 KB free.
- In the module XML, add `<depends>logger_sd_chibios</depends>` and give the periodic function a frequency (`freq="10"`), as `conf/modules/logger_rover_csv.xml` does.

## Part 5. First test of a board (bench checklist)

The pin assignment of the ChibiOS F405 board was taken from the bare-metal board file and the STM32F405 datasheet. The USB-detection pin (PC13) and the SD card pins (SPI3 on PB3-PB5, chip select PC14) also match the INAV (`MATEKF405SE`) and ArduPilot (`MatekF405-Wing`) definitions of this board. It must be checked once on real hardware before use. Do it with the **wheels off the ground**, the battery connected and the USB cable at hand. Write down the result of each line.

| # | Check | Expected |
| --- | --- | --- |
| 1 | Upload `Rover_F405_ChibiOS` (DFU), power from the battery | Blue LED blinks (system running) |
| 2 | Flight session with the XBee | Rover appears in PprzGCS, battery voltage correct (compare with a multimeter) |
| 3 | GPS outdoors | `GPS_INT` fix = 3 |
| 4 | IMU: tilt and rotate the board | Attitude in PprzGCS follows; same axis signs as with bare metal |
| 5 | Compass (I2C2) | Heading changes when the rover is turned |
| 6 | RC transmitter (SBUS, UART2) | Manual mode drives throttle and steering |
| 7 | Servo outputs S3, S4 (`no="2"`, `no="3"`) | Steering servo and ESC respond, same direction as bare metal |
| 8 | LIDAR (UART6), serial link (UART5) | Same data as with bare metal |
| 9 | SD card: wait `SDLOG_START_DELAY` + 30 s, power off, read the card | `PPRZ`, `FLIGHT_RECORDER`, `ROVER` folders with non-empty files |
| 10 | USB disk: plug USB while running | The card appears as a USB disk; after unplugging, the board reboots |
| 11 | Convert the `fr_` file with `sd2log.py` | `.log`/`.data` open in the Log Plotter |

Result of the first test, Rover\_Pepa (F405-WSE, `Rover_Pepa_ChibiOS`), Dec 2, 2026: steps 1, 2, 6, 7, 9 and 10 pass (step 6 after the `serial_com` fix, step 10 after the USB fixes). Pepa has a RPLIDAR C1 on UART6 instead of the TFMini: it works after the spin-up fix of the `lidar_rplidar` driver (`RPLIDAR` message, status `SCANNING`). Steps 3, 4, 5, the serial link of step 8 and step 11 not done yet.

If step 9 fails, look at `LOGGER_STATUS` in the Messages tool: status 1 = running, 0 = not started yet (wait for `SDLOG_START_DELAY`), 2 = error, the card could not be mounted or written (try another card, check that it is FAT32). If step 10 fails while step 9 works, check the USB-detection pin: PC13 on the F405-WING, PA15 on the F765-WING (the same pins INAV and ArduPilot use for these boards).

### If the firmware seems dead

Symptom: the blue LED blinks but there is no telemetry and the radio does nothing. The blue LED is driven by its own thread, so it keeps blinking even when the autopilot loop is stuck.

Use the debug copy of the airframe, `rover_pepa_chibios_debug.xml` (aircraft `Rover_Pepa_Debug`, ID 34). It is `rover_pepa_chibios.xml` with the `uart_heartbeat` module on UART1 instead of the XBee telemetry (which moves to UART4). Connect a USB-serial adapter to UART1 (board TX1 to adapter RX, and GND) and read it at 115200 baud:

```bash
picocom -b 115200 /dev/ttyUSB0
```

| You see | Meaning |
| --- | --- |
| Nothing | UART1 does not transmit: check the wiring and the port |
| `pprz ac=34 boot` once, then nothing | The modules start, but the autopilot loop hangs on its first turn |
| `pprz ac=34 alive n=... t=...` every second | The autopilot loop runs; `n` and `t` grow together, `mode` follows the radio switch |

For another rover, copy its ChibiOS airframe and make the same telemetry change. `Rover_F405_Debug` (ID 32) is the same test for the `rover_f405_chibios.xml` airframe.

## Part 6. Reference

### Files

| File | Purpose |
| --- | --- |
| `conf/boards/matek_f405_wing_chibios.makefile` | Board definition used by the airframe (`board="matek_f405_wing_chibios"`) |
| `sw/airborne/boards/mateksys/F405-WING/board.cfg` | Pin table: one line per pin. Edit this, not `board.h` |
| `sw/airborne/boards/mateksys/F405-WING/gen_board_h.py` | Generates `board.h`: `python3 gen_board_h.py board.cfg board.h` |
| `sw/airborne/boards/mateksys/F405-WING/board.h` | Generated ChibiOS pin setup |
| `sw/airborne/boards/mateksys/F405-WING/mcuconf_board.h` | Clocks (8 MHz crystal, 168 MHz), timers, DMA, SD logger buffers |
| `sw/airborne/boards/mateksys/F405-WING/matekF405-WING.h` | Paparazzi view of the board: LEDs, servos, ADC, UART, SPI, SD card |
| `sw/airborne/arch/chibios/mcu_periph/sdio_mmc_spi_arch.c` | SD card on a SPI bus (ChibiOS MMC\_SPI driver) |
| `conf/modules/logger_rover_csv.xml`, `sw/airborne/modules/loggers/logger_rover_csv.[ch]` | CSV logger and template |
| `conf/telemetry/default_rover_pidcontrol_sdlog.xml` | Rover telemetry + `LOGGER_STATUS` + FlightRecorder process |
| `conf/airframes/UCM/rover_f405_chibios.xml` | Example airframe (copy of `rover_tana.xml`) |
| `conf/airframes/UCM/rover_pepa_chibios.xml` | Rover\_Pepa on ChibiOS (ID 33), the first one run on a real board |
| `conf/airframes/UCM/rover_pepa_chibios_debug.xml` | Same with the UART1 heartbeat (ID 34), see "If the firmware seems dead" |
| `conf/modules/uart_heartbeat.xml`, `sw/airborne/modules/debug/uart_heartbeat.[ch]` | Plain-text line on a UART at boot and every second |

Changes to existing shared files, which do not change how the existing rovers build:

- `conf/modules/logger_sd_chibios.xml`: new option `SDLOG_SPI` (default FALSE) that selects the SPI backend. Boards with the card on SDIO are unchanged.
- `sw/airborne/mcu_periph/sdio.h`, `sw/airborne/modules/loggers/sdlog_chibios/sdLog.c`: the SD driver type is chosen by that option (one line in `sdLog.c`).
- `sw/airborne/boards/mateksys/F765-WING/matekF765-WING.h`: USB-detection pin set to PA15 (it was a FIXME), so `logger_sd_chibios` compiles on the F765. Rover\_Satur does not use the SD logger, so its firmware does not change.
- `sw/airborne/modules/loggers/sdlog_chibios/sdLog.[ch]`: the logger's internal message type is renamed from `LogMessage` to `SdLogMessage`. The old name clashed with the `LogMessage` frame of the `serial_com` module of the boats, so a boat with `serial_com` and the SD logger did not compile. Only the name changes.
- `conf/Makefile.chibios`: ChibiOS builds now use the compiler set by `PREFIX` in `conf/Makefile.local`, as the bare-metal builds always did. Before, they took the first `arm-none-eabi-gcc` in PATH.
- `conf/modules/lidar_tfmini.xml` defines `USE_LIDAR_TFMINI`; `firmwares/rover/guidance/rover_guidance_steering.c`, `modules/com/serial_com.c` and `modules/ins/ins_ekf.c` use the TFMini only when it is set. A rover without a TFMini (Rover\_Pepa on ChibiOS, which has a RPLIDAR C1 on UART6) can now leave the module out: the obstacle-avoidance distance is then 0 (no obstacle), as with a TFMini module and no sensor. Airframes with the TFMini build as before.
- Fixes of the first bench test (next section): `sw/airborne/modules/com/serial_com.[ch]`, `sw/airborne/modules/loggers/sdlog_chibios/usb_msd.c`, and the board files of the three Matek ChibiOS boards (`F405-WING/gen_board_h.py` and `board.h`, `F765-WING/matekF765-WING.cfg` and `board.h`, `FC-H743-SLIM/board.cfg` and `board.h`).

### What has been checked

Only builds, no hardware. These targets were built after the changes:

| Aircraft | Board | Target | Result |
| --- | --- | --- | --- |
| Rover\_F405\_ChibiOS | `matek_f405_wing_chibios` | `ap`, `nps` | OK (210 KB flash, about 23 KB of heap free) |
| Rover\_Tana | `matek_f405_wing_v1` (bare metal) | `ap` | OK, unchanged |
| Rover\_Satur | `matek_f765_wing` (ChibiOS) | `ap` | OK, unchanged |
| Rover\_Satur + `logger_sd_chibios` (temporary copy) | `matek_f765_wing` | `ap` | OK: SD logging now compiles on the F765 |
| PANACHE\_1 (ENAC, card on SDIO) | Tawaki | `ap` | OK: the SDIO SD backend is still used |

### Porting another board to ChibiOS

The same method works for other STM32F4 autopilots:

1. Copy `sw/airborne/boards/mateksys/F405-WING/` to a new folder.
2. Rewrite `board.cfg` from the board's pinout (an INAV or Betaflight target file lists all pins). Run `gen_board_h.py`.
3. Adapt `mcuconf_board.h`: crystal (`STM32_PLLM_VALUE` = crystal in MHz), timers used for servos, DMA streams.
4. Adapt the board header: servos, ADC, SPI slaves, SD card bus.
5. Copy and adapt `conf/boards/matek_f405_wing_chibios.makefile`.

### Bugs found on the first bench test (Dec 2, 2026)

| Symptom | Cause | Fix |
| --- | --- | --- |
| Blue LED blinks, but no telemetry and the radio does not drive the motors | `serial_com.h` defined `SET_BIT`/`CLEAR_BIT` taking a bit number. With ChibiOS, the ST header `stm32f4xx.h`, included later, redefines them taking a mask (the "SET\_BIT redefined" warnings of the build). The loop of `serial_ping()` then never ended and the autopilot thread hung on its first turn. Bare metal does not include that header, so it was not affected. | The macros are now `SERIAL_SET_BIT`, `SERIAL_CLEAR_BIT`, `SERIAL_CHECK_BIT`, `SERIAL_RESET_BUFFER`, `SERIAL_SET_BIT_IF`, with `1U <<` (bit 31 is used). Every ChibiOS airframe with `serial_com` had this bug. `serial_com copy.c` (not built) still uses the old names. |
| The USB disk never appears while the XBee telemetry runs | PA9 is UART1 TX on these boards, but the USB peripheral of the STM32 also senses VBUS on PA9 unless the board says otherwise. The USB only connected while UART1 TX stayed high, never with the telemetry running. | `#define BOARD_OTG_NOVBUSSENS` in the board files of the F405-WING, F765-WING and H743-SLIM. The cable is still detected by Paparazzi on its own pin (PC13 on the F405, PA15 on the F765). |
| The USB disk appears, then stops answering at the first read | The USB mass-storage thread had a 1 KB stack, enough with SDIO cards but not with the card on SPI (MMC\_SPI driver), which goes much deeper at each block read. The stack check then halts the system. | Stack raised to 4 KB in `usb_msd.c` (`USB_MSD_THREAD_STACK_SIZE`). Only the F405 has the card on SPI. |
| Aircraft entries disappear from `conf.xml` | The Paparazzi Center rewrites `conf.xml` from memory | Edit `conf.xml` only with the Center closed (Part 2, Step 3) |

### Known problems

- **F765 SD logging, USB-detection pin**: the Matek F765-WING board file had no USB-detection pin (marked FIXME in Paparazzi), so `logger_sd_chibios` did not compile on the F765. It is now set to PA15, the `USB_DETECT_PIN` of the INAV MATEKF765 target (ArduPilot does not define a USB-detection pin for this board, and Matek's page does not give it). It compiles, but has not been tested on a board yet. The INAV file does not say "WING" in its name, so check it on the bench: with the rover running, plugging USB must turn the card into a USB disk (Part 5, step 10). To log on a F765 rover, add `<module name="logger_sd_chibios"/>` to its airframe (the card is on SDMMC1, no `SDLOG_SPI` needed).
- **`gvf_pnorm.c`, gradient used before it is computed**: in `sw/airborne/modules/guidance/gvf/trajectories/gvf_pnorm.c` the gradient (`grad->nx`, `grad->ny`) is assigned from `g1`, `g2` before they are computed (compiler warning "'g1' is used uninitialized"). It affects the p-norm trajectory on bare metal and ChibiOS, and the flight plan of Rover\_Pepa uses it. Not fixed yet: move the two assignments below the lines that compute `g1` and `g2`.
- **Bare-metal F405 board file, SPI3**: `boards/matek_f405_wing_v1.h` sets alternate function 5 for SPI3, but on the STM32F405 the SD card pins (PB3-PB5) need AF6 for SPI3. So the bare-metal SD logger (`logger_sd_spi_direct`) cannot work on this board as it is. The ChibiOS board uses AF6. The bare-metal file was not changed because no current rover uses SPI3.
