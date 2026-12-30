## SITL in gazebo 8 with ArduCopterPlugin
SITL (software in the loop) simulator allows you to run betaflight/cleanflight without any hardware.
Currently only tested on Ubuntu 16.04, x86_64, gcc (Ubuntu 5.4.0-6ubuntu1~16.04.4) 5.4.0 20160609.

### install gazebo 8
see here: [Installation](http://gazebosim.org/tutorials?cat=install)

### copy & modify world
for Ubunutu 16.04:
`cp /usr/share/gazebo-8/worlds/iris_arducopter_demo.world .`

change `real_time_update_rate` in `iris_arducopter_demo.world`:
`<real_time_update_rate>0</real_time_update_rate>`
to
`<real_time_update_rate>100</real_time_update_rate>`
***this suggest set to non-zero***

`100` mean what speed your computer should run in (Hz).
Faster computer can set to a higher rate.
see [here](http://gazebosim.org/tutorials?tut=modifying_world&cat=build_world#PhysicsProperties) for detail.
`max_step_size` should NOT higher than `0.0025` as I tested.
smaller mean more accurate, but need higher speed CPU to run as realtime.

### build betaflight
run `make TARGET=SITL`

#### Windows
Build with MinGW-w64 (POSIX threads), from Linux or WSL:
```
sudo apt install gcc-mingw-w64-x86-64-posix
make TARGET=SITL SITL_CROSS_PREFIX=x86_64-w64-mingw32-
```
or in an MSYS2 UCRT64 shell (`pacman -S make git python openssl mingw-w64-ucrt-x86_64-gcc`): `make TARGET=SITL`.

Run `obj/betaflight_<version>_SITL.exe --ip 127.0.0.1` (static, no DLLs needed).

### Lockstep
With `--lockstep`, FDM timestamps drive the scheduler after boot. Wait for a reply before sending the next packet.
SITL blocks arming (`NOSIM`) until the first advancing flight packet. No packets means no clock progress.

A sender can append two 32-bit unsigned integers after the magnetic field vector in `fdm_packet`.
Bit 0 of the first word marks idle packets that advance lockstep time while keeping arming disabled.
Bit 1 pauses the clock. The second word is the cumulative RC packet count for lockstep.
Senders that count RC packets wrap from `UINT32_MAX` to 1. Zero is reserved for senders without a count.
In lockstep or when these words are present, the reply appends the FDM and SITL timestamps in seconds
as two doubles at byte 16 of the motor packet and byte 72 of the raw packet.

### Optional motor RPM

Build with `make TARGET=SITL OPTIONS=ENABLE_SITL_RPM=1`. Use a separate working directory.
This build adds the RPM filter settings.

For up to four motors, send a 216-byte FDM packet. Keep the first 200 bytes unchanged.
At byte 200, send four 32-bit floats in motor order.
Use mechanical RPM, zero for a stopped motor and NaN for a missing reading. Direction does not affect the filter.

Select DShot, set `dshot_bidir = ON` and set `motor_poles` to the motor's pole count.
This integration converts motor RPM to electrical periods before the virtual ESC encodes them.
Send readings before arming. Each motor needs a valid reading, including zero at rest.
In lockstep, send RPM on each advancing step. Pauses do not expire telemetry.
Other valid FDM packet sizes disable virtual telemetry and do not block arming.
Send RPM without waiting for MSP to report bidirectional DShot. MSP reports active telemetry.

### Test clock replay
Build with `EXTRA_FLAGS="-DSITL_REPLAY_WALLCLOCK"` to include `--replay-clock`.
Replay is off by default and cannot be combined with `--lockstep`.
With this option, SITL waits for a test driver to grant wall time in nanoseconds (uint64) on UDP port 9008.
It returns two uint64 values on localhost port 9009, either 1 and the reached time or 2 and the processed packet's port.
`--instance n` adds `10 * n` to both ports. `--localhost-only` also limits the replay listener to loopback.

### settings
to avoid simulation speed slow down, suggest to set some settings belows:

In `configuration` page:

1. `ESC/Motor`: `PWM`, disable `Motor PWM speed Sparted from PID speed`
2. `PID loop frequency` as high as it can.

### start and run
1. start betaflight: `./obj/main/betaflight_SITL.elf`
2. start gazebo: `gazebo --verbose ./iris_arducopter_demo.world`
4. connect your transmitter and fly/test, I used a app to send `MSP_SET_RAW_RC`, code available [here](https://github.com/cs8425/msp-controller).

### note
betaflight	->	gazebo	`udp://127.0.0.1:9002`
gazebo	->	betaflight	`udp://127.0.0.1:9003`

By default, SITL listens on all interfaces for TCP serial connections (including MSP) and UDP state and RC input.
Use `--localhost-only` to bind these listeners to `127.0.0.1` on Linux or Windows.
To make this the default, build with `make TARGET=SITL EXTRA_FLAGS=-DSITL_LOCALHOST_ONLY`.
`--ip` sets the destination for simulator output.
`--instance n` adds `10 * n` to each port, including UART1 on TCP port `5761` and UDP ports `9003` (state) and `9004` (RC).

For QGroundControl, run `set telemetry_1_uart = UART2` and `set telemetry_1_protocol = MAVLINK` in the CLI, save, restart SITL (`save` exits it), then add a TCP link to `127.0.0.1:5762` in QGroundControl.

The virtual Blackbox device writes logs in the working directory. Each run starts at `LOG00001.BFL` and skips existing files, so it can fill gaps in the numbering.
A separate thread writes the data. If a disk operation fails or the 1 MiB queue fills, SITL reports the error and stops logging until restart.
Normal exit drains the queue. Forcing the process to stop can lose pending data.

SITL saves settings to `eeprom.bin` in the working directory. Use a separate directory per instance.
Back up the file before changing builds. SITL keeps compatible groups and rewrites the file with defaults for missing or incompatible groups. The console prints the number of each of those groups (listed in `src/main/pg/pg_ids.h`) and says why when it resets the full configuration.
A corrupt file, a different EEPROM version or a different board identifier resets the full configuration.

### OSD
Build with `OPTIONS=ENABLE_SITL_OSD=1` to send the OSD over MSP DisplayPort. Example for UART2 (`tcp://127.0.0.1:5762`):
```
serial 1 1 115200 57600 0 115200
feature OSD
set osd_displayport_device = MSP
set osd_uart = UART2
set vcd_video_system = HD
save
```

### Turtle mode
SITL emulates a DShot ESC that obeys the spin direction commands. PWM stays the default; to use turtle mode:
```
set motor_pwm_protocol = DSHOT600
save
```
