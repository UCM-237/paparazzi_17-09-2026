# ChibiOS Rovers and SD-Card Logging

Nov 27, 2026 · UCM

This guide is for the UCM rover team. It explains how to configure a rover whose Matek autopilot runs **ChibiOS** instead of the bare-metal code, and how to record data on the autopilot's **SD card**. It assumes you already know how to build and upload a rover as described in `doc/JACK_THE_LAD.md` (Part 5).

- **Part 1** explains what changes with ChibiOS and which boards support it.
- **Part 2** configures a new ChibiOS rover, step by step.
- **Part 3** records data on the SD card and reads it on the PC.
- **Part 4** adds your own log file.
- **Part 5** is the checklist for the first test of a board on the bench.
- **Part 6** is a reference: files, limits and known problems.

> **Status (Nov 27, 2026).** The Matek F405-WING ChibiOS port and the SD card over SPI compile and the simulation (`nps`) builds, but **they have not yet run on a real board**. Do Part 5 on the bench before putting a rover on the ground with this firmware. Until then, keep using the bare-metal configuration for experiments.
>
> **Boat branch (`Jack_the_lad_boat`).** This is the same work as on `Jack_the_lad` (commits `da273bbbe` and `a6e8727f1`), adapted to the boats: the example is the boat `Boyi2_ChibiOS` (`boat_f405_v2_chibios.xml`, a copy of Boyi2's `boat_f405_v2.xml`) instead of a rover. Everything else in this guide applies to boats and rovers alike: where it says "rover", read "boat".
>
> **The boats already configured are not changed.** Their airframes still use the bare-metal board, and Boyi, Boyi2 and Boyi\_Test build as before. Everything new is in new files, plus small changes to shared files that do not alter those builds (listed in Part 6).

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
| Matek F405-WING (F405-SE, F405-WSE) | Boyi, Boyi2, CYANOA, Boyi\_Test; the F405 rovers | `matek_f405_wing_v1` | **`matek_f405_wing_chibios`** (new) | Yes, card on SPI3 (new) |
| Matek F765-WING | Rover\_Satur | no | `matek_f765_wing` | Yes, card on SDMMC1; add `logger_sd_chibios` to the airframe (compiles, not bench-tested) |
| Matek H743-SLIM | none | no | `matek_h743_slim` | Not checked |

**The existing rovers are not changed.** Their airframes still use the bare-metal board. A rover moves to ChibiOS only when you create (or edit) its airframe with the ChibiOS board name.

## Part 2. Configuring a new ChibiOS rover

The F405 ChibiOS board was written to be a drop-in replacement for the bare-metal one. Servo numbers, UART names, SPI slaves and the board module are the same, so **an existing F405 airframe works after changing one word**. The example used here is `conf/airframes/UCM/boat_f405_v2_chibios.xml`, a copy of `boat_f405_v2.xml` (aircraft `Boyi2_ChibiOS`, ID 30).

### Step 1. Copy a working airframe

```bash
cd ~/paparazzi/conf/airframes/UCM
cp boat_f405_v2.xml boat_myname_chibios.xml
```

### Step 2. Change the board of the `ap` target

In the new file, change only the `board` attribute of the `ap` target:

```xml
<!-- before (bare metal) -->
<target name="ap" board="matek_f405_wing_v1">

<!-- after (ChibiOS) -->
<target name="ap" board="matek_f405_wing_chibios">
```

Leave the `nps` target as it is. The rest of the airframe stays as it was: the board module (`board_matek_f405_boat_v2` on the boats), the IMU calibration and the `<servos>`, `<commands>` and `<command_laws>` sections.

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

Add an `<aircraft>` entry with a **new, unused `ac_id`**. Copy an existing entry and change `name`, `ac_id` and `airframe`, or use **Duplicate** in the Paparazzi Center. If the rover will log to the SD card, use a telemetry file with a `FlightRecorder` process (Part 3, Step 3), for example:

```xml
<aircraft
 name="Boyi2_ChibiOS"
 ac_id="30"
 airframe="airframes/UCM/boat_f405_v2_chibios.xml"
 radio="radios/UCM/T16SZ_SBUS_rover.xml"
 telemetry="telemetry/default_rover_pidcontrol_sdlog.xml"
 flight_plan="flight_plans/Defaults/Default_Guajaraz.xml"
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
make AIRCRAFT=Boyi2_ChibiOS ap.compile
```

The result is in `var/aircrafts/<name>/ap/obj/` (`ap.elf`, `ap.bin`), as for any other aircraft. A ChibiOS F405 boat with the three loggers uses about 250 KB of the 1 MB flash (a rover about 210 KB).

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

### Step 6. Read the files

**CSV file** (`ROVER/rov_NNNN.LOG`): it is plain text with a header line, so a spreadsheet, Matlab or Python opens it directly:

```python
import pandas as pd
df = pd.read_csv("rov_0003.LOG")
df.plot(x="x_m", y="y_m")               # trajectory
df.plot(x="time_s", y="speed_ms")
```

Columns: `time_s` (since boot), `ap_mode`, `gps_fix` (3 = 3D fix), `gps_sv`, `x_m`, `y_m` (east and north from the navigation origin), `speed_ms`, `psi_deg` (heading), `vsupply_V`, then `cmd_0`, `cmd_1`, ... in the order of the `<commands>` section of the airframe (on Boyi2: MLEFT, MRIGHT, GAIN2).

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
| 1 | Upload `Boyi2_ChibiOS` (DFU), power from the battery | Blue LED blinks (system running) |
| 2 | Flight session with the XBee | Rover appears in PprzGCS, battery voltage correct (compare with a multimeter) |
| 3 | GPS outdoors | `GPS_INT` fix = 3 |
| 4 | IMU: tilt and rotate the board | Attitude in PprzGCS follows; same axis signs as with bare metal |
| 5 | Compass (I2C2) | Heading changes when the rover is turned |
| 6 | RC transmitter (SBUS, UART2) | Manual mode drives throttle and steering |
| 7 | Servo outputs S2, S3 (`no="1"`, `no="2"`) | Left and right motors respond, same direction as bare metal |
| 8 | LIDAR (UART6), serial link (UART5) | Same data as with bare metal |
| 9 | SD card: wait `SDLOG_START_DELAY` + 30 s, power off, read the card | `PPRZ`, `FLIGHT_RECORDER`, `ROVER` folders with non-empty files |
| 10 | USB disk: plug USB while running | The card appears as a USB disk; after unplugging, the board reboots |
| 11 | Convert the `fr_` file with `sd2log.py` | `.log`/`.data` open in the Log Plotter |

If step 9 fails, look at `LOGGER_STATUS` in the Messages tool: status 1 = running, 0 = not started yet (wait for `SDLOG_START_DELAY`), 2 = error, the card could not be mounted or written (try another card, check that it is FAT32). If step 10 fails while step 9 works, check the USB-detection pin: PC13 on the F405-WING, PA15 on the F765-WING (the same pins INAV and ArduPilot use for these boards).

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
| `conf/airframes/UCM/boat_f405_v2_chibios.xml` | Example airframe (copy of `boat_f405_v2.xml`, Boyi2) |

Changes to existing shared files, which do not change how the existing rovers build:

- `conf/modules/logger_sd_chibios.xml`: new option `SDLOG_SPI` (default FALSE) that selects the SPI backend. Boards with the card on SDIO are unchanged.
- `sw/airborne/mcu_periph/sdio.h`, `sw/airborne/modules/loggers/sdlog_chibios/sdLog.c`: the SD driver type is chosen by that option (one line in `sdLog.c`).
- `sw/airborne/boards/mateksys/F765-WING/matekF765-WING.h`: USB-detection pin set to PA15 (it was a FIXME), so `logger_sd_chibios` compiles on the F765. Rover\_Satur does not use the SD logger, so its firmware does not change.
- `sw/airborne/modules/loggers/sdlog_chibios/sdLog.[ch]`: the logger's internal message type is renamed from `LogMessage` to `SdLogMessage`. The old name clashed with the `LogMessage` frame of the `serial_com` module of the boats, so a boat with `serial_com` and the SD logger did not compile. Only the name changes.
- `conf/Makefile.chibios`: ChibiOS builds now use the compiler set by `PREFIX` in `conf/Makefile.local`, as the bare-metal builds always did. Before, they took the first `arm-none-eabi-gcc` in PATH.

### What has been checked

Only builds, no hardware. These targets were built after the changes:

| Aircraft | Board | Target | Result |
| --- | --- | --- | --- |
| Boyi2\_ChibiOS | `matek_f405_wing_chibios` | `ap`, `nps` | OK (249 KB flash) |
| Boyi2, Boyi, Boyi\_Test | `matek_f405_wing_v1` (bare metal) | `ap` | OK, unchanged |
| CYANOA | `matek_f405_wing_v1` (bare metal) | `ap` | Fails, **already before these changes**: its flight plan has no `BZ0` waypoint (`WP_BZ0` undeclared) |

On the `Jack_the_lad` branch, with the same shared code, these were also checked: the rovers Rover\_F405\_ChibiOS, Rover\_Tana and Rover\_Satur (F765, ChibiOS), Rover\_Satur with `logger_sd_chibios` added (SD logging on the F765), and PANACHE\_1 (ENAC, card on SDIO).

### Porting another board to ChibiOS

The same method works for other STM32F4 autopilots:

1. Copy `sw/airborne/boards/mateksys/F405-WING/` to a new folder.
2. Rewrite `board.cfg` from the board's pinout (an INAV or Betaflight target file lists all pins). Run `gen_board_h.py`.
3. Adapt `mcuconf_board.h`: crystal (`STM32_PLLM_VALUE` = crystal in MHz), timers used for servos, DMA streams.
4. Adapt the board header: servos, ADC, SPI slaves, SD card bus.
5. Copy and adapt `conf/boards/matek_f405_wing_chibios.makefile`.

### Known problems

- **F765 SD logging, USB-detection pin**: the Matek F765-WING board file had no USB-detection pin (marked FIXME in Paparazzi), so `logger_sd_chibios` did not compile on the F765. It is now set to PA15, the `USB_DETECT_PIN` of the INAV MATEKF765 target (ArduPilot does not define a USB-detection pin for this board, and Matek's page does not give it). It compiles, but has not been tested on a board yet. The INAV file does not say "WING" in its name, so check it on the bench: with the rover running, plugging USB must turn the card into a USB disk (Part 5, step 10). To log on a F765 rover, add `<module name="logger_sd_chibios"/>` to its airframe (the card is on SDMMC1, no `SDLOG_SPI` needed).
- **Bare-metal F405 board file, SPI3**: `boards/matek_f405_wing_v1.h` sets alternate function 5 for SPI3, but on the STM32F405 the SD card pins (PB3-PB5) need AF6 for SPI3. So the bare-metal SD logger (`logger_sd_spi_direct`) cannot work on this board as it is. The ChibiOS board uses AF6. The bare-metal file was not changed because no current rover uses SPI3.
