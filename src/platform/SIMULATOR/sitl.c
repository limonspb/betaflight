/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include <errno.h>
#include <time.h>

#include "common/maths.h"

#include "build/debug.h"

#include "drivers/adc.h"
#include "drivers/exti.h"
#include "drivers/io.h"
#include "drivers/dma.h"
#include "drivers/dshot.h"
#include "drivers/dshot_command.h"
#include "drivers/motor_impl.h"
#include "drivers/serial.h"
#include "drivers/serial_tcp.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "drivers/usb_io.h"
#include "drivers/pwm_output.h"
#include "drivers/servo_impl.h"
#include "drivers/pwm_output_impl.h"
#include "drivers/light_led.h"

#include "drivers/timer.h"
#include "timer_def.h"

#include "drivers/accgyro/accgyro_virtual.h"
#include "drivers/barometer/barometer_virtual.h"
#include "drivers/compass/compass_virtual.h"
#include "drivers/pitot/pitot_virtual.h"
#include "flight/imu.h"
#include "flight/position.h"
#include "flight/rpm_filter.h"

#include "config/feature.h"
#include "config/config.h"
#include "config/config_streamer.h"
#include "config/config_streamer_impl.h"
#include "config/config_eeprom_impl.h"

#include "scheduler/scheduler.h"
#include "fc/tasks.h"

#include "pg/rx.h"
#include "pg/motor.h"

#include "rx/rx.h"
#include "rx/spektrum.h"

#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/runtime_config.h"
#include "sensors/adcinternal.h"
#include "sensors/current.h"
#include "sensors/gyro.h"
#include "sensors/sensors.h"
#include "sensors/voltage.h"
#include "pg/flight_plan.h"

#include "io/gps.h"
#include "io/gps_virtual.h"

#include "dyad.h"
#include "udplink.h"
#include "sitl_attitude.h"
#include "sitl_sensors.h"
#include "sitl_gyro.h"
#include "sitl_rate.h"
#include "sitl_dshot.h"
#ifdef _WIN32
#include "sitl_win32.h"
#endif

// ENABLE_GAZEBO_BRIDGE selects the Gazebo-specific packet handling below
// (pressure derived from altitude, attitude quaternion conjugation). target.h
// defaults it to 1; configs set 0 for the legacy bridges. Require it to be
// explicitly 0 or 1 so an accidental non-boolean value (which would quietly read
// as "Gazebo") fails the build instead.
STATIC_ASSERT((ENABLE_GAZEBO_BRIDGE) == 0 || (ENABLE_GAZEBO_BRIDGE) == 1,
              ENABLE_GAZEBO_BRIDGE_must_be_0_or_1);

uint32_t SystemCoreClock;

enum {
    FDM_SENSOR_BYTES = offsetof(fdm_packet, flags),
    FDM_CONTROL_BYTES = FDM_SENSOR_BYTES + 2 * sizeof(uint32_t),
    FDM_PERIOD_BYTES_4 = FDM_SENSOR_BYTES + 4 * sizeof(float),
    FDM_PERIOD_BYTES_8 = FDM_SENSOR_BYTES + 8 * sizeof(float),
    FDM_RPM_BYTES_4 = FDM_CONTROL_BYTES + 4 * sizeof(float),
    FDM_RPM_BYTES_8 = FDM_CONTROL_BYTES + 8 * sizeof(float),
};

// Keep one extra byte to distinguish oversized datagrams from complete RPM packets.
static union {
    fdm_packet pkt;
    uint8_t bytes[FDM_RPM_BYTES_8 + 1];
} fdm;

#if ENABLE_SITL_RPM
STATIC_ASSERT(offsetof(fdm_packet, motor_rpm) == 200 && sizeof(fdm_packet) == FDM_RPM_BYTES_8, sitl_motor_rpm_layout);
static int fdmSize;
static float fdmPeriods[SITL_DSHOT_MOTORS];
static uint8_t dshotMotorPoles;
static sitlDshotSample_t dshotSample;

static void publishDshotTelemetry(const fdm_packet *pkt, bool reconnect)
{
    const uint8_t poles = __atomic_load_n(&dshotMotorPoles, __ATOMIC_RELAXED);
    if (poles < MOTOR_POLE_COUNT_MIN) {
        return;
    }

    int bytes = fdmSize - FDM_SENSOR_BYTES;
    if (fdmSize == FDM_RPM_BYTES_4 || fdmSize == FDM_RPM_BYTES_8) {
        bytes = fdmSize - FDM_CONTROL_BYTES;
        for (unsigned i = 0; i < bytes / sizeof(float); i++) {
            fdmPeriods[i] = sitlMotorPeriodUs(pkt->motor_rpm[i], poles);
        }
    }
    sitlDshotReceive(&dshotSample, fdmPeriods, bytes, reconnect);
}
#endif // ENABLE_SITL_RPM
static rc_packet rcPkt;
static servo_packet pwmPkt;
static servo_packet_raw pwmRawPkt;

// written by the FDM thread, read by the battery tasks
static uint16_t adcSamples[ADC_SOURCE_COUNT];

void adcInit(const struct adcConfig_s *config)
{
    UNUSED(config);
}

uint16_t adcGetValue(adcSource_e source)
{
    return (source > ADC_NONE && source < ADC_SOURCE_COUNT) ? __atomic_load_n(&adcSamples[source], __ATOMIC_RELAXED) : 0;
}

static bool rc_received = false;
static bool fdm_received = false;

static struct timespec start_time;
static double simRate = 1.0;
static sitlRateEstimator_t simRateEstimator;
static sitlPause_t simPause;
static pthread_mutex_t clockLock = PTHREAD_MUTEX_INITIALIZER;
#define SITL_FDM_TIMEOUT_US (500 * 1000)  // no FDM packet for this long: no simulator
#define SITL_RAW_OUTPUT_INTERVAL_US (50 * 1000)  // 20 Hz
static uint64_t lastFdmRealUs;
static pthread_t tcpWorker, udpWorker, udpWorkerRC;
static atomic_bool workerRunning = true;
static udpLink_t stateLink, pwmLink, pwmRawLink, rcLink;
// A lockstep simulator waits for one reply per FDM packet: keep the newest outputs until the next one
static pthread_mutex_t outputLock;
static bool fdmSinceReply;
static bool fdmFlagsPresent;  // the last FDM packet had the flags field: echo it in the reply
static bool replyEchoOn;      // outputLock
static double replyFdmTimestamp;
static bool outputsWaiting;
static servo_packet pwmPktOut;
static servo_packet_raw pwmRawPktOut;
static pthread_mutex_t mainLoopLock;
static char simulator_ip[32] = "127.0.0.1";

// --lockstep, all Betaflight time comes from the FDM timestamps. Each FDM packet moves the clock as much as
// its timestamp; the main loop runs the cycles up to there, sends one reply and receives the next packet itself: a step
// needs no other thread. No packet, no time
#define SITL_LOCKSTEP_MAX_PASSES 64  // scheduler passes at one time
#define SITL_LOCKSTEP_SPIN_READS 100000  // clock reads in one pass that mean a wait for time: log, move 1 us
// Poll briefly after a fast reply. Fall back to select() when packets slow down.
#define SITL_LOCKSTEP_QUICK_US 200
#define SITL_LOCKSTEP_QUICK_KEEP_US 20000
static bool lockstep = false;
static pthread_t mainThread;
static uint64_t lockstepNs;          // the clock; atomic, the main loop writes it
static bool lockstepRunning;         // atomic: the main loop runs, booting is over
// Only the main loop accesses the following lockstep state.
static sitlLockstep_t lockstepTime;  // the time the FDM packets gave
static bool lockstepReplyDue;        // the last packet moved the time: reply when the main loop is there
static uint32_t lockstepReads;       // clock reads since the last pass
static bool lockstepIdle = true;
// RC datagrams received; a bridge that counts the ones it sent in the FDM packet's rc_packet_count gets each
// step's RC applied at that step (one still in flight is waited for, not left for the next step)
static sitlLockstepRc_t lockstepRc;
static bool lockstepRcResyncSaid;

static const char *configFilePath = NULL;

// GPX track logging for post-flight visualisation (enabled with --gpx)
static FILE *gpxTrackFile = NULL;
static bool gpxHeaderWritten = false;
static bool gpxEnabled = false;

#if ENABLE_FLIGHT_PLAN
static const char *gpxWaypointTypeName(uint8_t type)
{
    switch (type) {
    case WAYPOINT_TYPE_FLYOVER: return "FLYOVER";
    case WAYPOINT_TYPE_FLYBY:   return "FLYBY";
    case WAYPOINT_TYPE_HOLD:    return "HOLD";
    case WAYPOINT_TYPE_LAND:    return "LAND";
    default:                    return "UNKNOWN";
    }
}
#endif

static void gpxTrackOpen(void)
{
    gpxTrackFile = fopen("sitl_track.gpx", "w");
    if (gpxTrackFile) {
        fprintf(gpxTrackFile,
            "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
            "<gpx version=\"1.1\" creator=\"Betaflight SITL\"\n"
            "     xmlns=\"http://www.topografix.com/GPX/1/1\">\n");

#if ENABLE_FLIGHT_PLAN
        // Flight plan waypoints as GPX points of interest
        const flightPlanConfig_t *plan = flightPlanConfig();
        for (uint8_t i = 0; i < plan->waypointCount && i < MAX_WAYPOINTS; i++) {
            const waypoint_t *wp = &plan->waypoints[i];
            fprintf(gpxTrackFile,
                "  <wpt lat=\"%.7f\" lon=\"%.7f\">\n"
                "    <ele>%.2f</ele>\n"
                "    <name>WP%d %s</name>\n"
                "  </wpt>\n",
                (double)wp->latitude / 1e7,
                (double)wp->longitude / 1e7,
                (double)wp->altitude / 100.0,
                i, gpxWaypointTypeName(wp->type));
        }
#endif

        fprintf(gpxTrackFile,
            "  <trk>\n"
            "    <name>SITL Flight Track</name>\n"
            "    <trkseg>\n");
        gpxHeaderWritten = true;
    }
}

static void gpxTrackWrite(double lat, double lon, double altM)
{
    if (!gpxTrackFile) {
        gpxTrackOpen();
    }
    if (!gpxTrackFile) {
        return;
    }
    char iso[32];
    const time_t now = time(NULL);
    struct tm tm_utc;
    gmtime_r(&now, &tm_utc);
    strftime(iso, sizeof(iso), "%Y-%m-%dT%H:%M:%SZ", &tm_utc);
    fprintf(gpxTrackFile,
        "      <trkpt lat=\"%.7f\" lon=\"%.7f\">\n"
        "        <ele>%.2f</ele>\n"
        "        <time>%s</time>\n"
        "      </trkpt>\n",
        lat, lon, altM, iso);
    fflush(gpxTrackFile);
}

static void gpxTrackClose(void)
{
    if (gpxTrackFile && gpxHeaderWritten) {
        fprintf(gpxTrackFile,
            "    </trkseg>\n"
            "  </trk>\n"
            "</gpx>\n");
        fclose(gpxTrackFile);
        gpxTrackFile = NULL;
        gpxHeaderWritten = false;
        printf("[SITL] GPS track written to sitl_track.gpx\n");
    }
}

#if defined(SITL_LOCALHOST_ONLY) && SITL_LOCALHOST_ONLY
const char *sitlBindAddress = "127.0.0.1";
#else
const char *sitlBindAddress = NULL; // NULL listens on all interfaces.
#endif
int sitlPortOffset = 0; // INSTANCE_PORT_STRIDE * --instance, also used by serial_tcp.c
#define PORT_PWM_RAW    (9001 + sitlPortOffset)    // Out
#define PORT_PWM        (9002 + sitlPortOffset)    // Out
#define PORT_STATE      (9003 + sitlPortOffset)    // In
#define PORT_RC         (9004 + sitlPortOffset)    // In
#define INSTANCE_PORT_STRIDE 10    // per-instance port shift, wider than either block (8 TCP, 4 UDP)
#define INSTANCE_MAX         99

#ifdef SITL_REPLAY_WALLCLOCK
// Test only: --replay-clock makes a real-time run repeatable. The test script
// grants wall time (uint64 ns) on UDP port base+8. Only the main thread moves the clock: a sleep by its length, a
// cycle counter read by 1 us; at the grant it says "reached" to base+9 and waits for the next grant. The FDM and
// RC threads say when they are done with a packet (udplink.c), and the script sends the next event only then.
#define SITL_REPLAY_SPIN_READS 10000000
static bool replayOn;
static pthread_t replayMainThread;
static uint64_t replayWallNs;   // atomic, the main thread writes it
static uint64_t replayGrantNs;  // main thread
static uint32_t replayReads;    // main thread: clock reads since the clock last moved
static udpLink_t replayCtlLink, replayAckLink;
static pthread_mutex_t replayAckLock = PTHREAD_MUTEX_INITIALIZER;

static void replayInit(void)
{
    replayMainThread = pthread_self();
    if (udpInit(&replayCtlLink, sitlBindAddress, 9008 + sitlPortOffset, true) != 0 || udpInit(&replayAckLink, "127.0.0.1", 9009 + sitlPortOffset, false) != 0) {
        fprintf(stderr, "[SITL] replay: no sockets\n");
        exit(1);
    }
    printf("[SITL] replay: wall clock from UDP port %d\n", 9008 + sitlPortOffset);
}

static void replaySendAck(uint32_t kind, uint64_t value)
{
    const uint64_t msg[2] = { kind, value };
    pthread_mutex_lock(&replayAckLock);
    udpSend(&replayAckLink, msg, sizeof(msg));
    pthread_mutex_unlock(&replayAckLock);
}

void sitlReplayPacketDone(int port)
{
    if (replayOn) {
        replaySendAck(2, (uint64_t)port);
    }
}

static bool replayIsMain(void)
{
    return replayOn && pthread_equal(pthread_self(), replayMainThread);
}

// The main thread: the wall clock moves ns, waiting at each grant for the next one
static void replayAdvance(uint64_t ns)
{
    const uint64_t targetNs = __atomic_load_n(&replayWallNs, __ATOMIC_RELAXED) + ns;
    replayReads = 0;
    while (targetNs > replayGrantNs) {
        __atomic_store_n(&replayWallNs, replayGrantNs, __ATOMIC_RELEASE);
        replaySendAck(1, replayGrantNs);
        uint64_t grant = 0;
        int n = -1;
        while (n != (int)sizeof(grant)) {
            fd_set fds;
            struct timeval tv = { 1, 0 };
            FD_ZERO(&fds);
            FD_SET(replayCtlLink.fd, &fds);
            if (select(replayCtlLink.fd + 1, &fds, NULL, NULL, &tv) == 1) {
                n = recvfrom(replayCtlLink.fd, (char *)&grant, sizeof(grant), 0, NULL, NULL);
            }
        }
        if (grant > replayGrantNs) {
            replayGrantNs = grant;
        }
    }
    __atomic_store_n(&replayWallNs, targetNs, __ATOMIC_RELEASE);
}

static uint64_t replayNowNs(void)
{
    // A loop on the main thread waiting for the wall clock: say so and move it
    if (replayIsMain() && ++replayReads > SITL_REPLAY_SPIN_READS) {
        printf("[SITL] replay: the main thread waits for the wall clock, moving it 1 us\n");
        replayAdvance(1000);
    }
    return __atomic_load_n(&replayWallNs, __ATOMIC_ACQUIRE);
}
#endif

int targetParseArgs(int argc, char * argv[])
{
    mainThread = pthread_self();
#ifdef _WIN32
    sitlWinInit();
#else
    // A log file or a pipe gets each line at once, also when SITL is killed later
    setvbuf(stdout, NULL, _IOLBF, 0);
#endif

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            printf("Betaflight SITL\n");
            printf("Usage: %s [options]\n", argv[0]);
            printf("Options:\n");
            printf("  --ip <address>     Simulator output IP address (default: %s)\n", simulator_ip);
            printf("  --localhost-only   Bind TCP serial and UDP inputs to 127.0.0.1\n");
#ifdef CONFIG_IN_FILE
            printf("  --config <file>    Load CLI config file, save to EEPROM, and exit\n");
#endif
            printf("  --instance <n>     Add %d * n to all UDP and TCP ports, to run multiple instances\n", INSTANCE_PORT_STRIDE);
            printf("  --gpx              Write GPS track to sitl_track.gpx\n");
            printf("  --lockstep         The clock moves only with the FDM timestamps, one reply per FDM packet\n");
#ifdef SITL_REPLAY_WALLCLOCK
            printf("  --replay-clock     Use wall time from the UDP test driver (test builds only)\n");
#endif
            printf("  --help, -h         Show this help message\n");
            exit(0);
#ifdef CONFIG_IN_FILE
        } else if (strcmp(argv[i], "--config") == 0 && i + 1 < argc) {
            configFilePath = argv[++i];
#endif
        } else if (strcmp(argv[i], "--ip") == 0 && i + 1 < argc) {
            strncpy(simulator_ip, argv[++i], sizeof(simulator_ip) - 1);
            simulator_ip[sizeof(simulator_ip) - 1] = '\0';
        } else if (strcmp(argv[i], "--localhost-only") == 0) {
            sitlBindAddress = "127.0.0.1";
        } else if (strcmp(argv[i], "--instance") == 0 && i + 1 < argc) {
            const char *arg = argv[++i];
            char *end;
            const long instance = strtol(arg, &end, 10);
            const bool isNumber = end != arg && *end == '\0';
            if (!isNumber || instance < 0 || instance > INSTANCE_MAX) {
                fprintf(stderr, "[SITL] Invalid instance: %s (must be 0 to %d)\n", arg, INSTANCE_MAX);
                exit(1);
            }
            sitlPortOffset = INSTANCE_PORT_STRIDE * instance;
        } else if (strcmp(argv[i], "--gpx") == 0) {
            gpxEnabled = true;
        } else if (strcmp(argv[i], "--lockstep") == 0) {
            lockstep = true;
#ifdef SITL_REPLAY_WALLCLOCK
        } else if (strcmp(argv[i], "--replay-clock") == 0) {
            replayOn = true;
#endif
        } else {
            fprintf(stderr, "[SITL] Unknown argument: %s (use --help for usage)\n", argv[i]);
            exit(1);
        }
    }

#ifdef CONFIG_IN_FILE
    if (configFilePath) {
        FILE *fp = fopen(configFilePath, "r");
        if (!fp) {
            fprintf(stderr, "[SITL] Config file not found: %s\n", configFilePath);
            exit(1);
        }
        fclose(fp);
        printf("[SITL] Config file: %s (will load, save to EEPROM, and exit)\n", configFilePath);
    }
#endif

#ifdef SITL_REPLAY_WALLCLOCK
    if (replayOn) {
        if (lockstep) {
            fprintf(stderr, "[SITL] --replay-clock and --lockstep require different clocks\n");
            exit(1);
        }
        replayInit();
    }
#endif
    printf("[SITL] The SITL will output to IP %s:%d (Gazebo) and %s:%d (RealFlightBridge)\n",
           simulator_ip, PORT_PWM, simulator_ip, PORT_PWM_RAW);
    if (lockstep) {
        printf("[SITL] lockstep: the clock moves only with the FDM timestamps\n");
    }
    return 0;
}

#ifdef CONFIG_IN_FILE
const char *targetGetConfigFile(void)
{
    return configFilePath;
}
#endif

int lockMainPID(void)
{
    // Lockstep runs the sensors and PID loop on this thread.
    return lockstep ? 0 : pthread_mutex_trylock(&mainLoopLock);
}

#define RAD2DEG (180.0 / M_PI)
#define ACC_SCALE (256 / 9.80665)
#define GYRO_SCALE (16.4)

// A packet with servo_packet_echo after it, at the next 8-byte boundary
static void sendWithEcho(udpLink_t *link, const void *pkt, size_t size, const servo_packet_echo *echo)
{
    uint8_t buf[sizeof(servo_packet_raw) + 8 + sizeof(servo_packet_echo)];
    const size_t at = (size + 7) & ~(size_t)7;
    memset(buf, 0, at);
    memcpy(buf, pkt, size);
    memcpy(buf + at, echo, sizeof(*echo));
    udpSend(link, buf, at + sizeof(*echo));
}

// With outputLock held
static void sendReply(void)
{
    if (replyEchoOn) {
        const servo_packet_echo echo = { replyFdmTimestamp, micros64() * 1e-6 };
        sendWithEcho(&pwmLink, &pwmPktOut, sizeof(servo_packet), &echo);
        sendWithEcho(&pwmRawLink, &pwmRawPktOut, sizeof(servo_packet_raw), &echo);
    } else {
        udpSend(&pwmLink, &pwmPktOut, sizeof(servo_packet));
        udpSend(&pwmRawLink, &pwmRawPktOut, sizeof(servo_packet_raw));
    }
    fdmSinceReply = false;
    outputsWaiting = false;
}

// One reply for each FDM packet: now if outputs are waiting, else with the next motor update. A paused main loop
// sends nothing: reply now with the last outputs (a simulator may resend a frame until it gets one)
static void replyToFdm(bool paused, double timestamp)
{
    pthread_mutex_lock(&outputLock);
    replyEchoOn = fdmFlagsPresent;
    replyFdmTimestamp = timestamp;
    if (outputsWaiting || paused) {
        sendReply();
    } else {
        fdmSinceReply = true;
    }
    pthread_mutex_unlock(&outputLock);
}

static void printPause(bool paused)
{
    printf("[SITL] simulator %s\n", paused ? "paused" : "resumed");
}

static bool sitlClockAdvance(void);

static void applyFdmSensors(const fdm_packet *pkt, double deltaSim, uint64_t realtime_now)
{
#if !ENABLE_SIMULATOR_IMU_SYNC
    UNUSED(deltaSim);
#endif
#if !defined(USE_VIRTUAL_GPS)
    UNUSED(realtime_now);
#endif
    struct gyroDev_s *gyroDev = __atomic_load_n(&virtualGyroDev, __ATOMIC_ACQUIRE);
    if (gyroDev == NULL) {
        return; // SITL is still booting
    }

    int16_t x,y,z;
    // See sitlAccBodyFromSim() for the frame conversion.
    double accX, accY, accZ;
    sitlAccBodyFromSim(pkt->imu_linear_acceleration_xyz, ENABLE_GAZEBO_BRIDGE, &accX, &accY, &accZ);
    x = constrain(accX * ACC_SCALE, -32767, 32767);
    y = constrain(accY * ACC_SCALE, -32767, 32767);
    z = constrain(accZ * ACC_SCALE, -32767, 32767);
    struct accDev_s *accDev = __atomic_load_n(&virtualAccDev, __ATOMIC_ACQUIRE);
    if (accDev) { // NULL while booting and with acc_hardware = NONE
        virtualAccSet(accDev, x, y, z);
    }

    // Map simulator IMU angular velocity (FRD sensor frame) onto Betaflight gyro
    // axes; see sitlGyroBodyFromSim() for the frame conversion.
    double gyroRoll, gyroPitch, gyroYaw;
    sitlGyroBodyFromSim(pkt->imu_angular_velocity_rpy, &gyroRoll, &gyroPitch, &gyroYaw);
    x = constrain(gyroRoll  * GYRO_SCALE * RAD2DEG, -32767, 32767);
    y = constrain(gyroPitch * GYRO_SCALE * RAD2DEG, -32767, 32767);
    z = constrain(gyroYaw   * GYRO_SCALE * RAD2DEG, -32767, 32767);
    virtualGyroSet(gyroDev, x, y, z);
#if ENABLE_GAZEBO_BRIDGE
    // Gazebo plugin doesn't fill pkt->pressure; derive from altitude using the
    // standard atmosphere model: P = 101325 * (1 - 2.25577e-5 * h)^5.25588
    const double altMeters = pkt->position_xyz[2];
    const int32_t pressure = (int32_t)(101325.0 * pow(1.0 - 2.25577e-5 * altMeters, 5.25588));
    virtualBaroSet(pressure, 2500);
#else
    // Legacy bridges (X-Plane, RealFlight) supply pressure directly in fdm_packet
    virtualBaroSet((int32_t)pkt->pressure, 2500);
#endif
    const voltageSensorADCConfig_t *vbat = voltageSensorADCConfig(VOLTAGE_SENSOR_ADC_VBAT);
    const uint16_t vrefMv = getVrefMv();
    __atomic_store_n(&adcSamples[ADC_BATTERY], sitlAdcVoltageSample(pkt->battery_voltage, vbat->vbatscale,
                     vbat->vbatresdivval, vbat->vbatresdivmultiplier, vrefMv), __ATOMIC_RELAXED);
    __atomic_store_n(&adcSamples[ADC_CURRENT], sitlAdcCurrentSample(pkt->battery_current,
                     currentSensorADCConfig()->scale, currentSensorADCConfig()->offset, vrefMv), __ATOMIC_RELAXED);
    // A pressure that is not a number would stay in the pitot filter
    virtualPitotSet(sitlPitotPressure(pkt->pitot_pressure), VIRTUAL_PITOT_TEMPERATURE_K);
    // Reconstruct the body-to-world (NWU) attitude quaternion from the packet.
    // Consumed by the direct-attitude path and by the virtual mag feed, which
    // must use the same rotation or mag fusion fights the fed attitude.
#if ENABLE_GAZEBO_BRIDGE
    // See sitlGazeboAttitudeQuat() for the frame conversion. The Euler display
    // and every rMat vector consumer (position estimator, mag fusion) then agree
    // at any heading.
    float att[4];
    sitlGazeboAttitudeQuat(pkt->imu_orientation_quat, att);
    const float attQw = att[0];
    const float attQx = att[1];
    const float attQy = att[2];
    const float attQz = att[3];
#else
    // Legacy bridges send the body-to-world quaternion directly
    const float attQw = pkt->imu_orientation_quat[0];
    const float attQx = pkt->imu_orientation_quat[1];
    const float attQy = pkt->imu_orientation_quat[2];
    const float attQz = pkt->imu_orientation_quat[3];
#endif

#if defined(USE_VIRTUAL_MAG)
    int16_t magSamples[3];
    if (sitlMagSamples(pkt->magnetic_field_xyz, magSamples)) {
        virtualMagSet(magSamples[0], magSamples[1], magSamples[2]);
    } else {
        // Synthetic earth field, NWU, 4096 counts: 60° inclination and 2° east
        // declination so every body component is generically nonzero
        // (compassEnabledAndCalibrated requires nonzero x, y and z). The 2°
        // heading bias is negligible against scenario tolerances; the vertical
        // component is ignored by imuCalcMagErr's horizontal projection.
        static const float fieldN = 2046.8f;
        static const float fieldW = -71.5f;
        static const float fieldU = -3547.2f;
        // v_body = R(q)^T * v_world
        const float r00 = 1.0f - 2.0f * (attQy * attQy + attQz * attQz);
        const float r01 = 2.0f * (attQx * attQy - attQw * attQz);
        const float r02 = 2.0f * (attQx * attQz + attQw * attQy);
        const float r10 = 2.0f * (attQx * attQy + attQw * attQz);
        const float r11 = 1.0f - 2.0f * (attQx * attQx + attQz * attQz);
        const float r12 = 2.0f * (attQy * attQz - attQw * attQx);
        const float r20 = 2.0f * (attQx * attQz - attQw * attQy);
        const float r21 = 2.0f * (attQy * attQz + attQw * attQx);
        const float r22 = 1.0f - 2.0f * (attQx * attQx + attQy * attQy);
        const float magX = r00 * fieldN + r10 * fieldW + r20 * fieldU;
        const float magY = r01 * fieldN + r11 * fieldW + r21 * fieldU;
        const float magZ = r02 * fieldN + r12 * fieldW + r22 * fieldU;
        virtualMagSet(lrintf(magX), lrintf(magY), lrintf(magZ));
    }
#endif

#if !defined(USE_IMU_CALC)
#if defined(SET_IMU_FROM_EULER)
    // set from Euler
    double qw = pkt->imu_orientation_quat[0];
    double qx = pkt->imu_orientation_quat[1];
    double qy = pkt->imu_orientation_quat[2];
    double qz = pkt->imu_orientation_quat[3];
    double ysqr = qy * qy;
    double xf, yf, zf;

    // roll (x-axis rotation)
    double t0 = +2.0 * (qw * qx + qy * qz);
    double t1 = +1.0 - 2.0 * (qx * qx + ysqr);
    xf = atan2(t0, t1) * RAD2DEG;

    // pitch (y-axis rotation)
    double t2 = +2.0 * (qw * qy - qz * qx);
    t2 = t2 > 1.0 ? 1.0 : t2;
    t2 = t2 < -1.0 ? -1.0 : t2;
    yf = asin(t2) * RAD2DEG; // from wiki

    // yaw (z-axis rotation)
    double t3 = +2.0 * (qw * qz + qx * qy);
    double t4 = +1.0 - 2.0 * (ysqr + qz * qz);
    zf = atan2(t3, t4) * RAD2DEG;
    imuSetAttitudeRPY(xf, -yf, zf); // yes! pitch was inverted!!
#else
    imuSetAttitudeQuat(attQw, attQx, attQy, attQz);
#endif
#endif

#if defined(USE_VIRTUAL_GPS)
    const double longitude = pkt->position_xyz[0];
    const double latitude = pkt->position_xyz[1];
    const double altitude = pkt->position_xyz[2];
    // The arm-disabled configuration pump has no flight position. A real
    // flight can start at (0,0), so use the protocol flag, not a value test.
    const bool idleFdm = lockstep && (pkt->flags & SITL_FDM_FLAG_IDLE) != 0;
    const bool validFix = !idleFdm && fabs(latitude) <= 90.0 && fabs(longitude) <= 180.0;


#if ENABLE_GAZEBO_BRIDGE
    // Gazebo Harmonic's SphericalFromLocalPosition inverts horizontal position
    // deltas: moving East in the ENU world frame produces DECREASING longitude,
    // and moving North produces DECREASING latitude. Mirror the GPS position
    // around the initial origin to correct this 180° horizontal inversion.
    // Assumes the first FDM packet arrives while the vehicle is at its spawn
    // position; attach the simulator before starting the world to guarantee
    // this. A cleaner fix is to have the Gazebo plugin pass the world origin
    // in fdm_packet — left as a follow-up.
    static double originLat = 0, originLon = 0;
    static bool gpsOriginSet = false;
    if (idleFdm) {
        gpsOriginSet = false;
    } else if (!gpsOriginSet && validFix) {
        originLat = latitude;
        originLon = longitude;
        gpsOriginSet = true;
    }
    const double correctedLat = 2.0 * originLat - latitude;
    const double correctedLon = 2.0 * originLon - longitude;
#else
    const double correctedLat = latitude;
    const double correctedLon = longitude;
#endif

    const double speed = sqrt(sq(pkt->velocity_xyz[0]) + sq(pkt->velocity_xyz[1]));
    const double speed3D = sqrt(sq(pkt->velocity_xyz[0]) + sq(pkt->velocity_xyz[1]) + sq(pkt->velocity_xyz[2]));
    // Plugin provides ENU velocity when spherical coords configured: [0]=East, [1]=North.
    // Course = atan2(East, North) gives standard aviation bearing from North, clockwise.
    double course = atan2(pkt->velocity_xyz[0], pkt->velocity_xyz[1]) * RAD2DEG;
    if (course < 0.0) {
        course += 360.0;
    }
    // velocity_xyz is ENU: NED velN = [1], velE = [0], velD = -[2]
    // Out-of-range lat/lon is a test-harness sentinel for GPS loss: skip the
    // update so the virtual GPS goes stale. Kept as a range check because
    // -ffast-math folds isnan() to false. Real bridges send valid coordinates.
    if (validFix) {
        setVirtualGPS(correctedLat, correctedLon, altitude, speed, speed3D, course,
                      pkt->velocity_xyz[1], pkt->velocity_xyz[0], -pkt->velocity_xyz[2]);
    }

    if (gpxEnabled && validFix) {
        static uint64_t lastGpxTimeUs = 0;
        if (realtime_now - lastGpxTimeUs >= 1000000) {
            lastGpxTimeUs = realtime_now;
            gpxTrackWrite(correctedLat, correctedLon, altitude);
        }
    }
#endif

#if ENABLE_SIMULATOR_IMU_SYNC
    imuSetHasNewData(deltaSim*1e6);
    imuUpdateAttitude(micros());
#endif
}

static void printStatus(void)
{
    const armingDisableFlags_e flags = getArmingDisableFlags();
    if (flags) {
        printf("[SITL] t=%dms Arming disabled:", (int)millis());
        for (unsigned i = 0; i < ARMING_DISABLE_FLAGS_COUNT; i++) {
            const armingDisableFlags_e flag = (1u << i);
            if (flags & flag) {
                printf(" %s", getArmingDisableFlagName(flag));
            }
        }
        printf("\n");
    }

#if defined(USE_GPS)
    printf("[SITL] t=%dms  spd=%.2fm/s  pos=(%d,%d)  alt=%.2fm  att=(%.1f,%.1f,%.1f)",
        (int)millis(),
        (double)gpsSol.groundSpeed * 0.01,
        gpsSol.llh.lat, gpsSol.llh.lon,
        (double)getAltitudeCm() * 0.01,
        (double)attitude.values.roll * 0.1,
        (double)attitude.values.pitch * 0.1,
        (double)attitude.values.yaw * 0.1);
    printf("\n");
#endif
}

static void updateState(const fdm_packet* pkt)
{
    static double last_timestamp = 0; // in seconds
    static uint64_t last_realtime = 0; // in uS

    struct gyroDev_s *gyroDev = __atomic_load_n(&virtualGyroDev, __ATOMIC_ACQUIRE);
    if (gyroDev == NULL) {
        return; // SITL is still booting
    }

    const uint64_t realtime_now = micros64_real();
    const bool flaggedPause = (pkt->flags & SITL_FDM_FLAG_PAUSED) != 0;
    if (!last_realtime || realtime_now > last_realtime + SITL_FDM_TIMEOUT_US) {
        pthread_mutex_lock(&clockLock);
        const bool resumed = sitlClockAdvance();
#if ENABLE_SITL_RPM
        if (!flaggedPause) {
            publishDshotTelemetry(pkt, true);
        } else {
            sitlDshotReceive(&dshotSample, NULL, 0, true);
        }
#endif // ENABLE_SITL_RPM
        lastFdmRealUs = realtime_now;
        // A step after a long gap ends a pause
        const bool pauseChanged = (last_realtime || flaggedPause)
            && sitlPauseUpdateFlagged(&simPause, flaggedPause, pkt->timestamp - last_timestamp,
                                      (realtime_now - last_realtime) * 1e-6);
        const bool paused = simPause.paused;
        simRate = 1.0;
        pthread_mutex_unlock(&clockLock);
        if (resumed) {
            printPause(false);
        }
        if (pauseChanged) {
            printPause(paused);
        }
        last_timestamp = pkt->timestamp;
        last_realtime = realtime_now;
        sitlRateEstimatorReset(&simRateEstimator);
        replyToFdm(paused, pkt->timestamp);
        return;
    }

    const double deltaSim = pkt->timestamp - last_timestamp;  // in seconds
    if (deltaSim < 0 && !flaggedPause) { // don't use old packet
        return;
    }

    if (!flaggedPause) {
        applyFdmSensors(pkt, deltaSim, realtime_now);
    }

    const double deltaReal = (realtime_now - last_realtime) * 1e-6;
    pthread_mutex_lock(&clockLock);
    sitlClockAdvance();  // the time until now runs at the old rate
    lastFdmRealUs = realtime_now;
    const bool wasFlagged = simPause.flagged;
    const bool pauseChanged = sitlPauseUpdateFlagged(&simPause, flaggedPause, deltaSim, deltaReal);
    const bool paused = simPause.paused;
    if (!flaggedPause) {
#if ENABLE_SITL_RPM
        publishDshotTelemetry(pkt, false);
#endif // ENABLE_SITL_RPM
    }
    if (!flaggedPause && !wasFlagged) {
        sitlRateEstimatorUpdate(&simRateEstimator, deltaSim, deltaReal, &simRate);
    }
    pthread_mutex_unlock(&clockLock);
    if (pauseChanged) {
        printPause(paused);
    }

    last_timestamp = pkt->timestamp;
    last_realtime = realtime_now;

    // Periodic status (about 1 Hz)
    static uint64_t lastDebugTimeUs = 0;
    if (realtime_now - lastDebugTimeUs >= 1000000) {
        lastDebugTimeUs = realtime_now;
        printStatus();
    }

    replyToFdm(paused, pkt->timestamp);

#if ENABLE_SIMULATOR_GYROPID_SYNC
    pthread_mutex_unlock(&mainLoopLock); // can run main loop
#endif
}

_Static_assert(sizeof(fdm.bytes) <= UDP_RING_BYTES && sizeof(rc_packet) <= UDP_RING_BYTES
    && sizeof(servo_packet_raw) + 8 + sizeof(servo_packet_echo) <= UDP_RING_BYTES, "SITL packet exceeds shared memory slot");

// Returns true when an FDM packet came (in fdm.pkt)
static bool receiveFdm(uint32_t timeoutMs)
{
    // Fields the packet leaves out keep these values
    fdm.pkt.battery_voltage = -1.0;
    fdm.pkt.battery_current = -1.0;
    fdm.pkt.pitot_pressure = 0.0;
    memset(fdm.pkt.magnetic_field_xyz, 0, sizeof(fdm.pkt.magnetic_field_xyz));
    fdm.pkt.flags = 0;
    fdm.pkt.rc_packet_count = 0;
    const int n = udpRecv(&stateLink, fdm.bytes, sizeof(fdm.bytes), timeoutMs);
    if (n < (int)FDM_PACKET_SIZE_BASIC || (n < FDM_SENSOR_BYTES && n % sizeof(double) != 0)) {
        return false;
    }
    // RC packets received before the reply must not change its transport.
    stateLink.viaRing = pwmLink.viaRing = pwmRawLink.viaRing = stateLink.fromRing;
    // Part of the field vector: not simulated
    if (n < (int)(offsetof(fdm_packet, magnetic_field_xyz) + sizeof(fdm.pkt.magnetic_field_xyz))) {
        memset(fdm.pkt.magnetic_field_xyz, 0, sizeof(fdm.pkt.magnetic_field_xyz));
    }
    if (!fdm_received) {
        printf("[SITL] new fdm %d t:%f from %s:%d\n", n, fdm.pkt.timestamp, inet_ntoa(stateLink.recv.sin_addr), stateLink.recv.sin_port);
        fdm_received = true;
    }
#if ENABLE_SITL_RPM
    fdmSize = n;
    if (n == FDM_PERIOD_BYTES_4 || n == FDM_PERIOD_BYTES_8) {
        // Electrical periods occupy the same bytes as the optional lockstep words.
        memcpy(fdmPeriods, fdm.bytes + FDM_SENSOR_BYTES, n - FDM_SENSOR_BYTES);
    }
#endif // ENABLE_SITL_RPM
    fdmFlagsPresent = n == offsetof(fdm_packet, rc_packet_count) || n == FDM_CONTROL_BYTES
        || n == FDM_RPM_BYTES_4 || n == FDM_RPM_BYTES_8;
    if (!fdmFlagsPresent) {
        fdm.pkt.flags = 0;
        fdm.pkt.rc_packet_count = 0;
    }
    return true;
}

// Not with --lockstep: the main loop receives the FDM packets
static void* udpThread(void* data)
{
    UNUSED(data);

    while (workerRunning) {
        if (receiveFdm(100)) {
            updateState(&fdm.pkt);
        }
    }

    printf("udpThread end!!\n");
    return NULL;
}

static int16_t linkPercent(float percent)
{
    if (!sitlIsFinite((double)percent) || percent < 0.0f) {
        return -1;
    }
    return percent > 100.0f ? 100 : (int16_t)lrintf(percent);
}

// Returns true when a datagram came
static bool receiveRc(uint32_t timeoutMs, uint32_t sent, int64_t fdmNs)
{
    // Fields the packet leaves out keep these values
    rcPkt.rssi = -1.0f;
    rcPkt.link_quality = -1.0f;
    const int n = udpRecv(&rcLink, &rcPkt, sizeof(rc_packet), timeoutMs);
    if (n >= (int)RC_PACKET_SIZE_BASIC && n % sizeof(float) == 0) {
        if (lockstep && !sitlLockstepRcReceive(&lockstepRc, sent, rcPkt.timestamp, fdmNs)) {
            return true;
        }
        if (!rc_received) {
            printf("[SITL] new rc %d: t:%f AETR: %d %d %d %d AUX1-4: %d %d %d %d\n", n, rcPkt.timestamp,
                rcPkt.channels[0], rcPkt.channels[1],rcPkt.channels[2],rcPkt.channels[3],
                rcPkt.channels[4], rcPkt.channels[5],rcPkt.channels[6],rcPkt.channels[7]);

            rc_received = true;
        }
        rxUpdateUdpLinkStatus(linkPercent(rcPkt.rssi), linkPercent(rcPkt.link_quality));
        rxUpdateUdpChannels(rcPkt.channels, SIMULATOR_MAX_RC_CHANNELS);
    }
    return n >= 0;
}

// Read only queued packets. A count also keeps RC for the next step in the socket.
static void drainRc(uint32_t sent)
{
    for (unsigned i = 0; i < 64; i++) {
        if (sent && (int32_t)(sent - lockstepRc.count) <= 0) {
            break;
        }
        if (!receiveRc(0, sent, 0)) {
            break;
        }
    }
}

// Not with --lockstep: the main loop reads the RC packets before each step
static void *udpRCThread(void *data)
{
    UNUSED(data);

    while (workerRunning) {
        receiveRc(100, 0, 0);
    }

    printf("udpRCThread end!!\n");
    return NULL;
}

static void* tcpThread(void* data)
{
    UNUSED(data);

    dyad_init();
    dyad_setTickInterval(0.2f);
    // also the longest the UARTs' output waits to be sent
    dyad_setUpdateTimeout(0.001f);

    while (workerRunning) {
        tcpDyadUpdate();
    }

    dyad_shutdown();
    printf("tcpThread end!!\n");
    return NULL;
}

// system
void systemInit(void)
{
    int ret;

    clock_gettime(CLOCK_MONOTONIC, &start_time);
    printf("[system]Init...\n");

    // Close the GPX track file cleanly on exit
    atexit(gpxTrackClose);

    SystemCoreClock = 500 * 1e6; // virtual 500MHz

    if (pthread_mutex_init(&outputLock, NULL) != 0) {
        printf("Create outputLock error!\n");
        exit(1);
    }

    if (pthread_mutex_init(&mainLoopLock, NULL) != 0) {
        printf("Create mainLoopLock error!\n");
        exit(1);
    }

    ret = pthread_create(&tcpWorker, NULL, tcpThread, NULL);
    if (ret != 0) {
        printf("Create tcpWorker error!\n");
        exit(1);
    }

    const int pwmResult = udpInit(&pwmLink, simulator_ip, PORT_PWM, false);
    printf("[SITL] init PwmOut UDP link to gazebo %s:%d...%d\n", simulator_ip, PORT_PWM, pwmResult);

    const int rawResult = udpInit(&pwmRawLink, simulator_ip, PORT_PWM_RAW, false);
    printf("[SITL] init PwmOut UDP link to RF9 %s:%d...%d\n", simulator_ip, PORT_PWM_RAW, rawResult);

    const int stateResult = udpInit(&stateLink, sitlBindAddress, PORT_STATE, true);
    printf("[SITL] start UDP server @%d...%d\n", PORT_STATE, stateResult);

    const int rcResult = udpInit(&rcLink, sitlBindAddress, PORT_RC, true);
    printf("[SITL] start UDP server for RC input @%d...%d\n", PORT_RC, rcResult);

    if (!lockstep) {
        ret = pthread_create(&udpWorker, NULL, udpThread, NULL);
        if (ret != 0) {
            printf("Create udpWorker error!\n");
            exit(1);
        }

        ret = pthread_create(&udpWorkerRC, NULL, udpRCThread, NULL);
        if (ret != 0) {
            printf("Create udpRCThread error!\n");
            exit(1);
        }
    } else {
#if UDP_POSIX_SHM
        if (pwmResult || rawResult || stateResult || rcResult) {
            fprintf(stderr, "[SITL] Shared memory needs all four UDP sockets\n");
            return;
        }
#endif
        udpLink_t *const links[] = { &pwmLink, &pwmRawLink, &stateLink, &rcLink };
        udpShare(links, ARRAYLEN(links));
    }
}

static void stopWorkers(void)
{
    workerRunning = false;
    pthread_join(tcpWorker, NULL);
    if (!lockstep) {
        pthread_join(udpWorker, NULL);
        pthread_join(udpWorkerRC, NULL);
    }
}

void systemReset(void)
{
    printf("[system]Reset!\n");
    stopWorkers();
    exit(0);
}
void systemResetToBootloader(bootloaderRequestType_e requestType)
{
    UNUSED(requestType);

    printf("[system]ResetToBootloader!\n");
    stopWorkers();
    exit(0);
}

void timerInit(void)
{
    printf("[timer]Init...\n");
}

void failureMode(failureMode_e mode)
{
    printf("[failureMode]!!! %d\n", mode);
    while (1);
}

void indicateFailure(failureMode_e mode, int repeatCount)
{
    UNUSED(repeatCount);
    printf("Failure LED flash for: [failureMode]!!! %d\n", mode);
}

// Time part
// Thanks ArduPilot
uint64_t nanos64_real(void)
{
#ifdef SITL_REPLAY_WALLCLOCK
    if (replayOn) {
        return replayNowNs();
    }
#endif
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (ts.tv_sec*1e9 + ts.tv_nsec) - (start_time.tv_sec*1e9 + start_time.tv_nsec);
}

uint64_t micros64_real(void)
{
#ifdef SITL_REPLAY_WALLCLOCK
    if (replayOn) {
        return replayNowNs() / 1000;
    }
#endif
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1.0e6*((ts.tv_sec + (ts.tv_nsec*1.0e-9)) - (start_time.tv_sec + (start_time.tv_nsec*1.0e-9)));
}

uint64_t millis64_real(void)
{
#ifdef SITL_REPLAY_WALLCLOCK
    if (replayOn) {
        return replayNowNs() / (1000 * 1000);
    }
#endif
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1.0e3*((ts.tv_sec + (ts.tv_nsec*1.0e-9)) - (start_time.tv_sec + (start_time.tv_nsec*1.0e-9)));
}

static sitlClock_t simClock;

// The main loop and the FDM thread both use the clock: hold clockLock. Returns true when a paused simulator quit
static bool sitlClockAdvance(void)
{
    const uint64_t resumeNs = (lastFdmRealUs + SITL_FDM_TIMEOUT_US) * 1000;
    return sitlClockUpdate(&simClock, &simPause, &simRate, nanos64_real(), resumeNs);
}

static uint64_t sitlClockNs(void)
{
    pthread_mutex_lock(&clockLock);
    const bool resumed = sitlClockAdvance();
    const uint64_t ns = simClock.simNs;
    pthread_mutex_unlock(&clockLock);
    if (resumed) {
        printPause(false);
    }

    return ns;
}

static void microsleep(uint32_t usec);

static bool isMainThread(void)
{
    return pthread_equal(pthread_self(), mainThread);
}

// --lockstep
static uint64_t lockstepClockNs(void)
{
    if (isMainThread()) {
        if (!__atomic_load_n(&lockstepRunning, __ATOMIC_ACQUIRE)) {
            // Booting: each read moves the clock 1 us, so a wait for the clock ends the same way every run
            return __atomic_add_fetch(&lockstepNs, 1000, __ATOMIC_RELAXED);
        }
        // A loop waiting for the clock inside one pass would never end: say so and move it
        if (++lockstepReads > SITL_LOCKSTEP_SPIN_READS) {
            lockstepReads = 0;
            static bool told;
            if (!told) {
                told = true;
                printf("[SITL] lockstep: the main loop waits for a clock that only FDM packets move, moving it 1 us\n");
            }
            return __atomic_add_fetch(&lockstepNs, 1000, __ATOMIC_RELEASE);
        }
    }
    return __atomic_load_n(&lockstepNs, __ATOMIC_ACQUIRE);
}

// --lockstep, the main loop: a wait moves the clock while booting. Later only the FDM packets move it, and a wait
// (for the TCP thread to send, for a display) sleeps in wall time
static void lockstepDelayUs(uint64_t us)
{
    if (!__atomic_load_n(&lockstepRunning, __ATOMIC_ACQUIRE)) {
        __atomic_add_fetch(&lockstepNs, us * 1000, __ATOMIC_RELAXED);
    } else {
        microsleep(us < 100000 ? (uint32_t)us : 100000);
    }
}

static void lockstepReply(void);
static bool lockstepReceive(void);
static void lockstepFdm(const fdm_packet *pkt);

// --lockstep, the main loop after each scheduler pass, in place of its sleep. Passes run at one time until one runs
// no new task, then the clock moves to the gyro task's next start once an FDM packet's time reaches it
static void lockstepMainStep(void)
{
    static unsigned passes;      // at this time
    static unsigned tasksRun;    // tasks that ran at this time
    static uint32_t nextGyroUs;

    const uint64_t nowUs = __atomic_load_n(&lockstepNs, __ATOMIC_RELAXED) / 1000;
    if (!__atomic_load_n(&lockstepRunning, __ATOMIC_RELAXED)) {
        setArmingDisabled(ARMING_DISABLED_NO_SIMULATOR);
        sitlLockstepInit(&lockstepTime, nowUs * 1000);
        __atomic_store_n(&lockstepNs, nowUs * 1000, __ATOMIC_RELAXED);
        __atomic_store_n(&lockstepRunning, true, __ATOMIC_RELEASE);
        printf("[SITL] lockstep: booted at %u us, waiting for FDM packets (NOSIM)\n", (unsigned)nowUs);
    }

    lockstepReads = 0;
    const uint32_t now32 = (uint32_t)nowUs;
    unsigned ran = 0;
    for (unsigned taskId = 0; taskId < TASK_COUNT; taskId++) {
        if (getTask(taskId)->lastExecutedAtUs == now32) {
            ran++;
        }
    }
    const uint32_t gyroUs = schedulerGetNextGyroCycles();
    const bool progress = ran > tasksRun || gyroUs != nextGyroUs;
    tasksRun = ran;
    nextGyroUs = gyroUs;
    if (progress && ++passes < SITL_LOCKSTEP_MAX_PASSES) {
        return;  // another pass at this time
    }

    // PID cycles per second of Betaflight time, for the status line
    static uint32_t second;
    static uint32_t pidCycles;
    if (nowUs / 1000000 != second) {
        if (second) {
            printf("[SITL] lockstep t=%us pid %u/s\n", (unsigned)second, (unsigned)pidCycles);
            printStatus();
        }
        second = nowUs / 1000000;
        pidCycles = 0;
    }
    if (getTask(TASK_PID)->lastExecutedAtUs == now32) {
        pidCycles++;
    }
    uint64_t nextUs = sitlLockstepNextUs(nowUs, gyroUs);
    if (nextUs == nowUs) {
        nextUs++;  // the gyro task is due and did not run: do not stay here
    }
    passes = 0;
    tasksRun = 0;

    while (nextUs * 1000 > lockstepTime.targetNs && workerRunning) {
        if (lockstepReplyDue) {
            lockstepReply();
        }
        if (lockstepReceive()) {
            lockstepFdm(&fdm.pkt);
        }
    }
    __atomic_store_n(&lockstepNs, nextUs * 1000, __ATOMIC_RELEASE);
}

// Reply before the next receive overwrites fdm.pkt.timestamp.
static void lockstepReply(void)
{
    pthread_mutex_lock(&outputLock);
    replyEchoOn = true;
    replyFdmTimestamp = fdm.pkt.timestamp;
    udpShareAnswered(&pwmRawLink, replyFdmTimestamp);
    sendReply();
    pthread_mutex_unlock(&outputLock);
    lockstepReplyDue = false;
}

// Waits up to 100 ms for the next FDM packet; returns true when one came
static bool lockstepReceive(void)
{
    static uint64_t quickUs;  // the last packet that came quickly
    const uint64_t fromUs = micros64_real();
    if (quickUs && fromUs - quickUs < SITL_LOCKSTEP_QUICK_KEEP_US) {
        do {
            if (receiveFdm(0)) {
                quickUs = micros64_real();
                return true;
            }
        } while (micros64_real() - fromUs < SITL_LOCKSTEP_QUICK_US);
    }
    if (!receiveFdm(100)) {
        return false;
    }
    const uint64_t nowUs = micros64_real();
    if (nowUs - fromUs < SITL_LOCKSTEP_QUICK_US) {
        quickUs = nowUs;
    }
    return true;
}

// --lockstep, the main loop done with the time it had: takes the packet's sensors, RC and time. The reply follows when the
// main loop has run to that time; a packet that moves no time gets it now
static void lockstepFdm(const fdm_packet *pkt)
{
    sitlLockstep_t next = lockstepTime;
    const uint64_t cycleNs = (uint64_t)getTask(TASK_GYRO)->attribute->desiredPeriodUs * 1000;
    const uint64_t fromNs = next.targetNs;
    sitlLockstepResult_e result = SITL_LOCKSTEP_REPEAT;
    const bool paused = (pkt->flags & SITL_FDM_FLAG_PAUSED) != 0;
    if (!paused && workerRunning) {
        result = sitlLockstepUpdate(&next, pkt->timestamp, cycleNs);
    }
    if (result != SITL_LOCKSTEP_REPEAT) {
        if (result == SITL_LOCKSTEP_REBASE) {
            printf("[SITL] lockstep: FDM time %.6f s is Betaflight's %.6f s\n", pkt->timestamp,
                   next.targetNs * 1e-9);
        }
        // RC sent before this packet counts from this step on. rc_packet_count != 0: the bridge's count of RC packets
        // sent; wait (up to 50 ms) until that many came, so a datagram still in flight is not applied a step late
        if (fdmFlagsPresent && pkt->rc_packet_count != 0) {
            const uint32_t sent = pkt->rc_packet_count;
            const bool rebased = result == SITL_LOCKSTEP_REBASE;
            sitlLockstepRcBegin(&lockstepRc, sent, rebased);
            const uint64_t waitFromUs = micros64_real();
            while ((int32_t)(sent - lockstepRc.count) > 0) {
                if (micros64_real() - waitFromUs >= 50000) {
                    if (!lockstepRcResyncSaid) {
                        printf("[SITL] lockstep: %d RC packet(s) the FDM packet counts did not come in 50 ms: counting from here\n",
                               (int)(int32_t)(sent - lockstepRc.count));
                        lockstepRcResyncSaid = true;
                    }
                    sitlLockstepRcTimeout(&lockstepRc, sent, next.timestampNs);
                    break;
                }
                receiveRc(1, sent, next.timestampNs);
            }
            // Drain queued RC on a rebase or when the count may include late packets.
            for (unsigned i = 0; (rebased || lockstepRc.missing) && i < 64 && receiveRc(0, sent, next.timestampNs); i++) {
                if (lockstepRc.count != sent) {
                    if (lockstepRc.missing) {
                        lockstepRc.missing--;
                    }
                    lockstepRc.count = sent;
                }
            }
        } else {
            sitlLockstepRcBegin(&lockstepRc, 0, result == SITL_LOCKSTEP_REBASE);
            drainRc(0);
        }
        applyFdmSensors(pkt, (next.targetNs - fromNs) * 1e-9, next.targetNs / 1000);
#if ENABLE_SITL_RPM
        publishDshotTelemetry(pkt, result == SITL_LOCKSTEP_REBASE);
#endif // ENABLE_SITL_RPM

        // no flight, arming stays disabled. The main loop waits: the arming flags are free to change
        const bool idle = (pkt->flags & SITL_FDM_FLAG_IDLE) != 0;
        if (idle) {
            setArmingDisabled(ARMING_DISABLED_NO_SIMULATOR);
        } else if (lockstepIdle) {
            unsetArmingDisabled(ARMING_DISABLED_NO_SIMULATOR);
        }
        if (idle != lockstepIdle) {
            printf("[SITL] lockstep: %s\n", idle ? "idle, arming disabled (NOSIM)" : "flight");
            lockstepIdle = idle;
        }

        lockstepTime = next;
        lockstepReplyDue = true;
        return;
    }
    if (workerRunning && sitlLockstepHold(&next, pkt->timestamp)) {
        // RC can continue while the clock is stopped. Do not wait or reset the count.
        drainRc(pkt->rc_packet_count);
        if (paused) {
            lockstepTime = next;
        }
    }

    lockstepReply();
}

uint64_t micros64(void)
{
    return (lockstep ? lockstepClockNs() : sitlClockNs()) / 1000;
}

uint64_t millis64(void)
{
    return (lockstep ? lockstepClockNs() : sitlClockNs()) / (1000 * 1000);
}

uint32_t micros(void)
{
    return micros64() & 0xFFFFFFFF;
}

uint32_t millis(void)
{
    return millis64() & 0xFFFFFFFF;
}

int32_t clockCyclesToMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo10thMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo100thMicros(int32_t clockCycles)
{
    return clockCycles;
}

uint32_t clockMicrosToCycles(uint32_t micros)
{
    return micros;
}

uint32_t getCycleCounter(void)
{
#ifdef SITL_REPLAY_WALLCLOCK
    if (replayIsMain()) {
        replayAdvance(1000);  // the scheduler polls it for the gyro task's start
    }
#endif
    return (uint32_t) (micros64() & 0xFFFFFFFF);
}

static void microsleep(uint32_t usec)
{
#ifdef SITL_REPLAY_WALLCLOCK
    if (replayIsMain()) {
        replayAdvance(usec * 1000ULL);
        return;
    }
#endif
#ifdef _WIN32
    sitlWinSleepUs(usec);
#else
    struct timespec ts;
    ts.tv_sec = 0;
    ts.tv_nsec = usec*1000UL;
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) ;
#endif
}

static double sitlCurrentRate(void)
{
    pthread_mutex_lock(&clockLock);
    const double rate = simRate;
    pthread_mutex_unlock(&clockLock);
    return rate;
}

void delayMicroseconds(uint32_t us)
{
    if (lockstep && isMainThread()) {
        lockstepDelayUs(us);
        return;
    }
    microsleep(us / sitlCurrentRate());
}

void delayMicroseconds_real(uint32_t us)
{
    if (lockstep) {
        // The main loop's only caller: no sleep, the FDM packets move the clock
        lockstepMainStep();
        return;
    }
#ifdef SITL_REPLAY_WALLCLOCK
    if (replayIsMain()) {
        replayAdvance(us * 1000ULL);
        return;
    }
#endif
#ifdef _WIN32
    sitlWinLoopDelayUs(us);
#else
    microsleep(us);
#endif
}

void delay(uint32_t ms)
{
    if (lockstep) {
        if (isMainThread()) {
            lockstepDelayUs(ms * 1000ULL);
        } else {
            microsleep(ms * 1000);
        }
        return;
    }

    uint64_t start = millis64();

    while ((millis64() - start) < ms) {
        microsleep(1000);
    }
}

// PWM part
static pwmOutputPort_t servos[MAX_SUPPORTED_SERVOS];

// real value to send
static int16_t motorsPwm[MAX_SUPPORTED_MOTORS];
static int16_t servosPwm[MAX_SUPPORTED_SERVOS];
static int16_t idlePulse;

void servoDevInit(const servoDevConfig_t *servoConfig)
{
    printf("[SITL] Init servos num %d rate %d center %d\n", MAX_SUPPORTED_SERVOS,
           servoConfig->servoPwmRate, servoConfig->servoCenterPulse);
    for (uint8_t servoIndex = 0; servoIndex < MAX_SUPPORTED_SERVOS; servoIndex++) {
        servos[servoIndex].enabled = true;
    }
}

pwmOutputPort_t *pwmGetMotors(void)
{
    return pwmMotors;
}

static float pwmConvertFromExternal(uint16_t externalValue)
{
    return (float)externalValue;
}

static uint16_t pwmConvertToExternal(float motorValue)
{
    return (uint16_t)motorValue;
}

static void pwmDisableMotors(void)
{
    // NOOP
}

static void pwmWriteMotor(uint8_t index, float value)
{
    if (index < MAX_SUPPORTED_MOTORS) {
        motorsPwm[index] = value - idlePulse;
    }

    if (index < pwmRawPkt.motorCount) {
        pwmRawPkt.pwm_output_raw[index] = value;
    }
}

static void pwmWriteMotorInt(uint8_t index, uint16_t value)
{
    pwmWriteMotor(index, (float)value);
}

static void pwmShutdownPulsesForAllMotors(void)
{
    // NOOP
}

#if ENABLE_SITL_RPM
bool useDshotTelemetry;
dshotTelemetryCycleCounters_t dshotDMAHandlerCycleCounters;

static void setDshotTelemetryActive(bool active, bool reset)
{
    if (useDshotTelemetry != active || (active && reset)) {
        useDshotTelemetry = active;
        dshotCleanTelemetryData();
        memset(dshotTelemetryQuality, 0, sizeof(dshotTelemetryQuality));
        for (unsigned i = 0; i < dshotMotorCount; i++) {
            DEBUG_SET(DEBUG_RPM_FILTER, i, 0);  //!< [index:0..7] Motor {1|2|3|4|5|6|7|8} Frequency [unit:Hz]
            DEBUG_SET(DEBUG_DSHOT_RPM_TELEMETRY, i, 0);  //!< [index:0..7] Motor {1|2|3|4|5|6|7|8} [unit:100eRPM]
            DEBUG_SET(DEBUG_DSHOT_RPM_ERRORS, i, 0);  //!< [index:0..7] Motor {1|2|3|4|5|6|7|8} Invalid [unit:0.01%]
        }
        initDshotTelemetry(gyro.targetLooptime);
        rpmFilterInit(rpmFilterConfig(), gyro.targetLooptime);
    }
}
#endif // ENABLE_SITL_RPM

static void sendMotorPackets(void)
{
    if (lockstep) {
        // Publish the latest outputs for the reply at the end of the step.
        pthread_mutex_lock(&outputLock);
        pwmPktOut = pwmPkt;
        pwmRawPktOut = pwmRawPkt;
        pthread_mutex_unlock(&outputLock);
        return;
    }

    const uint64_t nowUs = micros64_real();
    pthread_mutex_lock(&clockLock);
    const bool noSimulator = !lastFdmRealUs || nowUs > lastFdmRealUs + SITL_FDM_TIMEOUT_US;
    pthread_mutex_unlock(&clockLock);

#if ENABLE_SITL_RPM
    if (noSimulator) {
        setDshotTelemetryActive(false, false);
    }
#endif // ENABLE_SITL_RPM

    pthread_mutex_lock(&outputLock);
    pwmPktOut = pwmPkt;
    pwmRawPktOut = pwmRawPkt;
    if (fdmSinceReply) {
        sendReply();
    } else {
        outputsWaiting = true;
        // Without FDM packets, send the raw outputs at 20 Hz: RealFlightBridge waits for them before its first FDM packet
        static uint64_t lastRawUs;
        if (noSimulator && nowUs >= lastRawUs + SITL_RAW_OUTPUT_INTERVAL_US) {
            udpSend(&pwmRawLink, &pwmRawPktOut, sizeof(servo_packet_raw));
            lastRawUs = nowUs;
        }
    }
    pthread_mutex_unlock(&outputLock);
}

static void pwmCompleteMotorUpdate(void)
{
    // send to simulator
    // for gazebo8 ArduCopterPlugin remap, normal range = [0.0, 1.0], 3D rang = [-1.0, 1.0]

    double outScale = 1000.0;
    if (featureIsEnabled(FEATURE_3D)) {
        outScale = 500.0;
    }

    for (int i = 0; i < 4; i++) {
        pwmPkt.motor_speed[i] = motorsPwm[i] / outScale;
    }

    sendMotorPackets();
}

void servoWrite(uint8_t index, float value)
{
    servosPwm[index] = value;
    if (index + pwmRawPkt.motorCount < SIMULATOR_MAX_PWM_CHANNELS) {
        // In pwmRawPkt, we put servo right after the motors.
        pwmRawPkt.pwm_output_raw[index + pwmRawPkt.motorCount] = value;
    }
}

static const motorVTable_t vTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = pwmConvertFromExternal,
    .convertMotorToExternal = pwmConvertToExternal,
    .enable = pwmEnableMotors,
    .disable = pwmDisableMotors,
    .isMotorEnabled = pwmIsMotorEnabled,
    .decodeTelemetry = motorDecodeTelemetryNull,
    .write = pwmWriteMotor,
    .writeInt = pwmWriteMotorInt,
    .updateComplete = pwmCompleteMotorUpdate,
    .shutdown = pwmShutdownPulsesForAllMotors,
    .requestTelemetry = NULL,
    .isMotorIdle = NULL,
    .getMotorIO = NULL,
};

bool motorPwmDevInit(motorDevice_t *device, const motorDevConfig_t *motorConfig, uint16_t _idlePulse)
{
    UNUSED(motorConfig);

    if (!device) {
        return false;
    }

    pwmMotorCount = device->count;
    device->vTable = &vTable;

    printf("Initialized motor count %d\n", pwmMotorCount);
    pwmRawPkt.motorCount = pwmMotorCount;

    idlePulse = _idlePulse;

    for (int motorIndex = 0; motorIndex < MAX_SUPPORTED_MOTORS && motorIndex < pwmMotorCount; motorIndex++) {
        pwmMotors[motorIndex].enabled = true;
    }

    return true;
}

#ifdef USE_DSHOT
static uint16_t dshotValues[MAX_SUPPORTED_MOTORS];
static bool dshotReversed[MAX_SUPPORTED_MOTORS];

static void dshotWriteMotorInt(uint8_t index, uint16_t value)
{
    if (index >= pwmMotorCount || index >= MAX_SUPPORTED_MOTORS) {
        return;
    }

    if (dshotCommandIsProcessing()) {
        value = dshotCommandGetCurrent(index);
    }
    dshotValues[index] = value;
}

static void dshotWriteMotor(uint8_t index, float value)
{
    dshotWriteMotorInt(index, lrintf(value));
}

static bool dshotIsMotorIdle(unsigned index)
{
    return index >= MAX_SUPPORTED_MOTORS || dshotValues[index] == DSHOT_CMD_MOTOR_STOP;
}

static void dshotRequestTelemetry(unsigned index)
{
    UNUSED(index);
}

static void dshotCompleteMotorUpdate(void)
{
    // As the hardware DShot drivers: skip the update while a queued command waits for its output window
    if (dshotCommandQueueEmpty() || dshotCommandOutputIsEnabled(dshotMotorCount)) {
        const bool is3D = featureIsEnabled(FEATURE_3D);
        for (unsigned i = 0; i < pwmMotorCount && i < MAX_SUPPORTED_MOTORS; i++) {
            const float speed = sitlDshotMotorSpeed(dshotValues[i], is3D, &dshotReversed[i]);
            if (i < ARRAYLEN(pwmPkt.motor_speed)) {
                pwmPkt.motor_speed[i] = speed;
            }
            if (i < ARRAYLEN(pwmRawPkt.pwm_output_raw)) {
                pwmRawPkt.pwm_output_raw[i] = dshotConvertToExternal(dshotValues[i]);
            }
        }
    }

    sendMotorPackets();
}

#if ENABLE_SITL_RPM
static bool dshotDecodeTelemetry(void)
{
    pthread_mutex_lock(&clockLock);
    const sitlDshotSample_t sample = dshotSample;
    dshotSample = (sitlDshotSample_t){0};
    pthread_mutex_unlock(&clockLock);
    if (sample.pending) {
        // A legacy sender supplies no telemetry. Do not require it for arming.
        setDshotTelemetryActive(sample.motorCount && sample.motorCount >= dshotMotorCount, sample.reset);
    }
    if (!useDshotTelemetry) {
        return false;
    }

    const timeMs_t now = millis();
    for (unsigned i = 0; i < dshotMotorCount; i++) {
        const uint16_t period = sample.period[i];
        if (!period) {
            continue; // No ESC reply.
        }
        updateDshotTelemetryQuality(&dshotTelemetryQuality[i], true, now);
        dshotTelemetryState.readCount++;
        dshotTelemetryState.motorState[i].rawValue = period;
    }
    // The motor frequency filters run at the loop rate, even between ESC replies.
    dshotTelemetryState.rawValueState = DSHOT_RAW_VALUE_STATE_NOT_PROCESSED;
    return true;
}
#endif // ENABLE_SITL_RPM

static const motorVTable_t dshotVTable = {
    .postInit = motorPostInitNull,
    .convertExternalToMotor = dshotConvertFromExternal,
    .convertMotorToExternal = dshotConvertToExternal,
    .enable = pwmEnableMotors,
    .disable = pwmDisableMotors,
    .isMotorEnabled = pwmIsMotorEnabled,
#if ENABLE_SITL_RPM
    .decodeTelemetry = dshotDecodeTelemetry,
#endif // ENABLE_SITL_RPM
    .write = dshotWriteMotor,
    .writeInt = dshotWriteMotorInt,
    .updateComplete = dshotCompleteMotorUpdate,
    .shutdown = pwmShutdownPulsesForAllMotors,
    .requestTelemetry = dshotRequestTelemetry,
    .isMotorIdle = dshotIsMotorIdle,
    .getMotorIO = NULL,
};

bool dshotPwmDevInit(motorDevice_t *device, const motorDevConfig_t *config)
{
    UNUSED(config);

    if (!device) {
        return false;
    }

    pwmMotorCount = device->count;
    dshotMotorCount = device->count;
#if ENABLE_SITL_RPM
    const bool bidir = config->useDshotTelemetry && dshotMotorCount <= SITL_DSHOT_MOTORS;
    __atomic_store_n(&dshotMotorPoles, bidir ? motorConfig()->motorPoleCount : 0, __ATOMIC_RELAXED);
#endif // ENABLE_SITL_RPM
    device->vTable = &dshotVTable;

    printf("Initialized DShot motor count %d\n", pwmMotorCount);
    pwmRawPkt.motorCount = pwmMotorCount;

    for (int motorIndex = 0; motorIndex < MAX_SUPPORTED_MOTORS && motorIndex < pwmMotorCount; motorIndex++) {
        pwmMotors[motorIndex].enabled = true;
    }

    return true;
}
#endif

// stack part
char _estack;
char _Min_Stack_Size;

// virtual EEPROM
static FILE *eepromFd = NULL;

#if ENABLE_EEPROM_GROUP_RECOVERY
void reportEEPROMReset(configResetReason_e reason)
{
    printf("[CONFIG] all settings set to defaults: %s\n",
        reason == CONFIG_RESET_EMPTY || reason == CONFIG_RESET_CORRUPT ? "no valid stored configuration (new or damaged file)"
        : reason == CONFIG_RESET_VERSION ? "stored by another EEPROM version"
        : "stored for another board");
}

void reportEEPROMGroupReset(const pgRegistry_t *reg, uint8_t version, uint16_t size)
{
    printf("[CONFIG] group %d reset to defaults (stored version %d size %d, this build version %d size %d)\n",
        pgN(reg), version, size, pgVersion(reg), (int)pgSize(reg));
}

void reportEEPROMGroupMissing(uint16_t pgn)
{
    printf("[CONFIG] group %d set to defaults (not stored)\n", pgn);
}
#endif

bool loadEEPROMFromFile(void)
{
    if (eepromFd != NULL) {
        fprintf(stderr, "[FLASH_Unlock] eepromFd != NULL\n");
        return false;
    }

    // open or create
    eepromFd = fopen(EEPROM_FILENAME, "rb+");
    if (eepromFd != NULL) {
        // obtain file size:
        fseek(eepromFd, 0, SEEK_END);
        size_t lSize = ftell(eepromFd);
        rewind(eepromFd);

        size_t n = fread(eepromData, 1, sizeof(eepromData), eepromFd);
        if (n == lSize) {
            printf("[FLASH_Unlock] loaded '%s', size = %lu / %lu\n", EEPROM_FILENAME,
                   (unsigned long)lSize, (unsigned long)sizeof(eepromData));
        } else {
            fprintf(stderr, "[FLASH_Unlock] failed to load '%s'\n", EEPROM_FILENAME);
            return false;
        }
    } else {
        printf("[FLASH_Unlock] created '%s', size = %lu\n", EEPROM_FILENAME, (unsigned long)sizeof(eepromData));
        if ((eepromFd = fopen(EEPROM_FILENAME, "wb+")) == NULL) {
            fprintf(stderr, "[FLASH_Unlock] failed to create '%s'\n", EEPROM_FILENAME);
            return false;
        }

        if (fwrite(eepromData, sizeof(eepromData), 1, eepromFd) != 1) {
            fprintf(stderr, "[FLASH_Unlock] write failed: %s\n", strerror(errno));
            return false;
        }
    }
    return true;
}

void configUnlock(void)
{
    loadEEPROMFromFile();
}

configStreamerResult_e configLock(void)
{
    if (eepromFd == NULL) {
        fprintf(stderr, "[FLASH_Lock] eeprom is not unlocked\n");
        return CONFIG_RESULT_FAILURE;
    }

    const bool writeOk = fseek(eepromFd, 0, SEEK_SET) == 0 &&
        fwrite(eepromData, 1, sizeof(eepromData), eepromFd) == sizeof(eepromData);
    const int closeResult = fclose(eepromFd);
    eepromFd = NULL;

    if (!writeOk || closeResult != 0) {
        fprintf(stderr, "[FLASH_Lock] failed to save '%s'\n", EEPROM_FILENAME);
        return CONFIG_RESULT_FAILURE;
    }

    printf("[FLASH_Lock] saved '%s'\n", EEPROM_FILENAME);
    return CONFIG_RESULT_SUCCESS;
}

configStreamerResult_e configWriteWord(uintptr_t address, config_streamer_buffer_type_t *buffer)
{
    STATIC_ASSERT(CONFIG_STREAMER_BUFFER_SIZE == sizeof(uint32_t), "CONFIG_STREAMER_BUFFER_SIZE does not match written size");

    if ((address >= (uintptr_t)eepromData) && (address + sizeof(uint32_t) <= (uintptr_t)ARRAYEND(eepromData))) {
        memcpy((void*)address, buffer, sizeof(config_streamer_buffer_type_t));
        printf("[FLASH_ProgramWord]%p = %08x\n", (void*)address, *((uint32_t*)address));
    } else {
        printf("[FLASH_ProgramWord]%p out of range!\n", (void*)address);
    }
    return CONFIG_RESULT_SUCCESS;
}

void IOConfigGPIO(IO_t io, ioConfig_t cfg)
{
    UNUSED(io);
    UNUSED(cfg);
    printf("IOConfigGPIO\n");
}

void spektrumBind(rxConfig_t *rxConfig)
{
    UNUSED(rxConfig);
    printf("spektrumBind\n");
}

void debugInit(void)
{
    printf("debugInit\n");
}

void unusedPinsInit(void)
{
    printf("unusedPinsInit\n");
}

void IOHi(IO_t io)
{
    UNUSED(io);
}

void IOLo(IO_t io)
{
    UNUSED(io);
}

void IOInitGlobal(void)
{
    // NOOP
}

IO_t IOGetByTag(ioTag_t tag)
{
    UNUSED(tag);
    return NULL;
}

bool usbCableIsInserted(void)
{
    return false;
}

bool usbCableIsActive(void)
{
    return false;
}

void EXTIInit(void)
{
    // NOOP
}

void uartPinConfigure(const serialPinConfig_t *pSerialPinConfig)
{
    UNUSED(pSerialPinConfig);
}
