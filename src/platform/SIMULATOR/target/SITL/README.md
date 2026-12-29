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

A sender can append one or two 32-bit unsigned integers after the magnetic field vector in `fdm_packet`.
Bit 0 of the first word marks idle packets that advance lockstep time while keeping arming disabled.
Bit 1 pauses the clock. The optional second word is the cumulative RC packet count for lockstep.
Senders that count RC packets wrap from `UINT32_MAX` to 1. Zero is reserved for senders without a count.
In lockstep or when these words are present, the reply appends the FDM and SITL timestamps in seconds
as two doubles at byte 16 of the motor packet and byte 72 of the raw packet.

### Shared memory in lockstep

With `--lockstep`, local simulators on Windows, Linux and macOS can use shared memory.
UDP still works without any changes. SITL replies on the transport that delivered the accepted FDM packet.
Each instance serves one shared-memory client. Start over with UDP after a restart or if discovery fails.

**Windows.** Open one `Local\betaflight-sitl-ring1-<port>` mapping per UDP port in the same session.
Ports 9001 through 9004 plus 10 per instance carry raw motor output, motor output, FDM and RC respectively.
Each mapping holds one ring. Before switching, check that all four opened and that the raw output ring's
answered timestamp matches the FDM timestamp echoed in the latest UDP reply. Release all views on disconnect.

**Linux and macOS.** Run both processes as the same user. Wakeups use loopback.
The POSIX name is `/bf-sitl-r1-<uid>-<motor-port>`. Use the effective UID and motor port `9002 + 10 * instance`.
Open it with `shm_open` and use `fstat` to check for at least 262784 bytes before mapping
the first 262784 bytes. The reported size can be rounded up to a page.
SITL owns this name and prints it when the four queues are ready.
Only SITL creates or unlinks it.
The lock file `/tmp/bf-sitl-<uid>/ring1-<motor-port>.lock` stays in place across runs.
A client should check that the write lock reported by `F_GETLK` matches the owner PID in the mapping.
After a restart, reopen the name and verify the new owner before using it.
A clean SITL exit unlinks the mapping. A restart replaces any mapping left by an interrupted run.

Version 1 has a 128-byte header with a 32-bit owner PID at byte 0. Read it with acquire ordering.
Zero means the mapping is not ready. The four rings follow in the order motor output, raw motor output,
FDM input, and RC input.

**Ring layout on all platforms.** Each ring has a 128-byte header and 256 slots of 256 bytes.
The header contains a 32-bit head at byte 0, a double holding the last answered FDM timestamp at byte 8
(on the raw output ring, read atomically), a 32-bit tail at byte 64, and a 32-bit sleep flag at byte 68.
A slot has a 32-bit length and up to 252 bytes of the unchanged UDP payload. Values use native byte order.

Each ring has one producer and one consumer. The producer reads tail with acquire ordering, writes
the slot at `head % 256`, and publishes head + 1 with sequentially consistent ordering.
A full ring drops the datagram. The consumer reads head with sequentially consistent ordering,
takes the slot at `tail % 256`, and releases tail + 1. The counters are unsigned and wrap.
A receiver that waits in UDP select sets the sleep flag with sequentially consistent ordering and
checks the ring again before sleeping. After publishing head, a sender that sees the sleep flag set
with a sequentially consistent load sends a one-byte UDP wakeup to the corresponding port.
The receiver clears the flag with sequentially consistent ordering when it wakes.

### Optional motor RPM

Build with `make TARGET=SITL OPTIONS=ENABLE_SITL_RPM=1`. Run in a separate directory.
The extra filter settings can cause SITL to reset an older `eeprom.bin`.
Select DShot, set `dshot_bidir = ON` and set `motor_poles` to match the simulated motors.

Append four or eight 32-bit floats to the 192-byte FDM packet (208 or 224 bytes total).
Use eight slots for more than four motors and pad unused slots with NaN.
Each value is the time in microseconds for one electrical revolution, in motor order.
For example, a 14-pole motor at 6,000 RPM
makes 700 electrical revolutions per second. Send `1000000 / 700` (about 1,429 microseconds).
SITL encodes the periods for the bidirectional DShot decoder.

Send zero for a stopped motor and NaN for a missing reading. Each motor needs a valid
reading before arming. Telemetry only activates when the packet covers all configured motors.
Existing senders can keep their current packets. MSP motor settings report the configured value
even when no simulator is connected.

Electrical periods start at byte 192 without the lockstep words. Senders using the two
lockstep words can append four or eight mechanical speeds in RPM at byte 200 (216 or
232 bytes total). A 200-byte packet carries the two words only.
Both speed formats use the same bidirectional DShot decoder.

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
To make this the default, build with `make TARGET=SITL OPTIONS=ENABLE_SITL_LOCALHOST_ONLY=1`.
`--ip` sets the destination for simulator output.
`--instance n` adds `10 * n` to each port, including UART1 on TCP port `5761` and UDP ports `9003` (state) and `9004` (RC).

For QGroundControl, run `set telemetry_1_uart = UART2` and `set telemetry_1_protocol = MAVLINK` in the CLI, save, restart SITL (`save` exits it), then add a TCP link to `127.0.0.1:5762` in QGroundControl.

The virtual Blackbox device writes logs in the working directory. Numbering starts after the highest visible log, wraps at 99999 and skips existing files.
A separate thread writes the data. If a disk operation fails or the 1 MiB queue fills, SITL reports the error and stops logging until restart.
Normal exit drains the queue. Forcing the process to stop can lose pending data.

SITL saves settings to `eeprom.bin` in the working directory. Use a separate directory per instance.
Back up the file before changing builds. SITL keeps compatible groups and rewrites the file with defaults for missing or incompatible groups. The console prints the number of each of those groups (listed in `src/main/pg/pg_ids.h`) and says why when it resets the full configuration.
When SITL rewrites `eeprom.bin`, it silently drops groups that the current build does not include.
A corrupt file, a different EEPROM version or a different board identifier resets the full configuration.
If the system group is missing or incompatible, SITL cannot check the board identifier and keeps the other compatible groups.

### Test clock replay
Build with `OPTIONS=ENABLE_SITL_REPLAY_CLOCK=1` and run with `--replay-clock` to let a local test script control time.
SITL starts at zero. Send the next absolute time in nanoseconds (one native-endian uint64) to localhost UDP port 9008.
SITL replies on localhost port 9009 with two uint64 values, either (1, time reached) or (2, input port).
Wait for the clock to stop, send one state or RC packet at a time and wait for its acknowledgement before advancing time.
An acknowledgement confirms receipt only. SITL ignores sensor values before the gyro is ready and at replay time zero.
After startup, advance the replay clock by at least one microsecond and send a state packet to establish timing.
Send the next state packet within 500 ms to apply sensor values. After a longer gap, the first packet sets timing again.
`--instance n` adds `10 * n` to both ports.
The Blackbox writer opens the file in a separate thread, so the first logged frame can differ between runs.
Replay and `--lockstep` cannot be used together.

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
