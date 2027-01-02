/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdbool.h>
#include <limits.h>
#include <cmath>

extern "C" {
    #include "platform.h"
    #include "build/debug.h"

    #include "common/axis.h"
    #include "common/maths.h"
    #include "common/vector.h"

    #include "config/feature.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "pg/rx.h"

    #include "drivers/accgyro/accgyro.h"
    #include "drivers/compass/compass.h"
    #include "drivers/sensor.h"

    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "fc/rc.h"

    #include "flight/imu.h"
#if ENABLE_TAILSITTER
    #include "flight/tailsitter.h"
    #include "flight/tailsitter_heading.h"
    #include "pg/tailsitter.h"
#endif
    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "flight/position.h"
    #include "flight/position_estimator.h"

    #include "io/gps.h"

    #include "rx/rx.h"

    #include "pg/autopilot.h"
    #include "pg/autopilot_wing.h"

    #include "sensors/acceleration.h"
    #include "sensors/barometer.h"
    #include "sensors/compass.h"
    #include "sensors/gyro.h"
    #include "sensors/sensors.h"

    void imuComputeRotationMatrix(void);
    void imuComputeQuaternionFromRPY(int16_t initialRoll, int16_t initialPitch, int16_t initialYaw);
    void imuUpdateEulerAngles(void);
    void imuMahonyAHRSupdate(float dt,
                             float gx, float gy, float gz,
                             bool useAcc, float ax, float ay, float az,
                             float headingErrMag, float headingErrCog,
                             const float dcmKpGain);
    float imuCalcMagErr(void);
    float imuCalcCourseErr(float courseOverGround);
    void imuRemoveCentripetalAcc(vector3_t *accAdc, const vector3_t *gyroRadS, float speedMs);
    float imuWingTurnSpeedMs(timeUs_t nowUs, float dtS, const vector3_t *gyroRadS);
    extern quaternion_t q;
    extern matrix33_t rMat;
    extern bool attitudeIsEstablished;

    PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);
    PG_REGISTER(barometerConfig_t, barometerConfig, PG_BAROMETER_CONFIG, 0);
    PG_REGISTER(gpsConfig_t, gpsConfig, PG_GPS_CONFIG, 0);
    PG_REGISTER(autopilotConfig_t, autopilotConfig, PG_AUTOPILOT, 0);

    PG_RESET_TEMPLATE(featureConfig_t, featureConfig,
        .enabledFeatures = 0
    );
}

#include "unittest_macros.h"
#include "gtest/gtest.h"

const float sqrt2over2 = sqrtf(2) / 2.0f;

void quaternion_from_axis_angle(quaternion_t* q, float angle, float x, float y, float z) {
    vector3_t a = {{x, y, z}};
    vector3Normalize(&a, &a);
    q->w = cos(angle / 2);
    q->x = a.x * sin(angle / 2);
    q->y = a.y * sin(angle / 2);
    q->z = a.z * sin(angle / 2);
}

#if !ENABLE_TAILSITTER
TEST(FlightImuTest, TestCalculateRotationMatrix)
{
    #define TOL 1e-6

    // No rotation
    q.w = 1.0f;
    q.x = 0.0f;
    q.y = 0.0f;
    q.z = 0.0f;

    imuComputeRotationMatrix();

    EXPECT_FLOAT_EQ(1.0f, rMat.m[NWU_N][X]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_N][Y]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_N][Z]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_W][X]);
    EXPECT_FLOAT_EQ(1.0f, rMat.m[NWU_W][Y]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_W][Z]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_U][X]);
    EXPECT_FLOAT_EQ(0.0f, rMat.m[NWU_U][Y]);
    EXPECT_FLOAT_EQ(1.0f, rMat.m[NWU_U][Z]);

    // 90 degrees around Z axis
    q.w = sqrt2over2;
    q.x = 0.0f;
    q.y = 0.0f;
    q.z = sqrt2over2;

    imuComputeRotationMatrix();

    EXPECT_NEAR(0.0f, rMat.m[NWU_N][X], TOL);
    EXPECT_NEAR(-1.0f, rMat.m[NWU_N][Y], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_N][Z], TOL);
    EXPECT_NEAR(1.0f, rMat.m[NWU_W][X], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_W][Y], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_W][Z], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_U][X], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_U][Y], TOL);
    EXPECT_NEAR(1.0f, rMat.m[NWU_U][Z], TOL);

    // 60 degrees around X axis
    q.w = 0.866f;
    q.x = 0.5f;
    q.y = 0.0f;
    q.z = 0.0f;

    imuComputeRotationMatrix();

    EXPECT_NEAR(1.0f, rMat.m[NWU_N][X], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_N][Y], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_N][Z], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_W][X], TOL);
    EXPECT_NEAR(0.5f, rMat.m[NWU_W][Y], TOL);
    EXPECT_NEAR(-0.866f, rMat.m[NWU_W][Z], TOL);
    EXPECT_NEAR(0.0f, rMat.m[NWU_U][X], TOL);
    EXPECT_NEAR(0.866f, rMat.m[NWU_U][Y], TOL);
    EXPECT_NEAR(0.5f, rMat.m[NWU_U][Z], TOL);
}

TEST(FlightImuTest, TestUpdateEulerAngles)
{
    // No rotation
    memset(&rMat, 0.0, sizeof(float) * 9);

    imuUpdateEulerAngles();

    EXPECT_EQ(0, attitude.values.roll);
    EXPECT_EQ(0, attitude.values.pitch);
    EXPECT_EQ(0, attitude.values.yaw);

    // 45 degree yaw
    memset(&rMat, 0.0, sizeof(float) * 9);
    rMat.m[NWU_N][X] = sqrt2over2;
    rMat.m[NWU_N][Y] = sqrt2over2;
    rMat.m[NWU_W][X] = -sqrt2over2;
    rMat.m[NWU_W][Y] = sqrt2over2;

    imuUpdateEulerAngles();

    EXPECT_EQ(0, attitude.values.roll);
    EXPECT_EQ(0, attitude.values.pitch);
    EXPECT_EQ(450, attitude.values.yaw);
}

TEST(FlightImuTest, TestComputeQuaternionFromRPY)
{
    const quaternion_t savedQ = q;
    const attitudeEulerAngles_t savedAttitude = attitude;

    q.w = 1.0f;
    q.x = 0.0f;
    q.y = 0.0f;
    q.z = 0.0f;
    imuComputeRotationMatrix();

    imuComputeQuaternionFromRPY(0, 0, 900);
    imuUpdateEulerAngles();

    EXPECT_NEAR(sqrt2over2, q.w, 1e-6f);
    EXPECT_NEAR(0.0f, q.x, 1e-6f);
    EXPECT_NEAR(0.0f, q.y, 1e-6f);
    EXPECT_NEAR(-sqrt2over2, q.z, 1e-6f);
    EXPECT_EQ(900, attitude.values.yaw);

    q = savedQ;
    attitude = savedAttitude;
    imuComputeRotationMatrix();
}

TEST(FlightImuTest, TestSmallAngle)
{
    const float r1 = 0.898;
    const float r2 = 0.438;

    // given
    imuConfigMutable()->small_angle = 25;
    imuConfigure(0, 0);
    attitudeIsEstablished = true;

    // and
    memset(&rMat, 0.0, sizeof(float) * 9);

    // when
    imuComputeRotationMatrix();

    // expect
    EXPECT_FALSE(isUpright());

    // given
    rMat.m[NWU_N][X] = r1;
    rMat.m[NWU_N][Z] = r2;
    rMat.m[NWU_U][X] = -r2;
    rMat.m[NWU_U][Z] = r1;

    // when
    imuComputeRotationMatrix();

    // expect
    EXPECT_FALSE(isUpright());

    // given
    memset(&rMat, 0.0, sizeof(float) * 9);

    // when
    imuComputeRotationMatrix();

    // expect
    EXPECT_FALSE(isUpright());
}
#endif

testing::AssertionResult DoubleNearWrapPredFormat(const char* expr1, const char* expr2,
                                                  const char* abs_error_expr, const char* wrap_expr, double val1,
                                                  double val2, double abs_error, double wrap) {
    const double diff = remainder(val1 - val2, wrap);
    if (fabs(diff) <= abs_error) return testing::AssertionSuccess();

    return testing::AssertionFailure()
        << "The difference between " << expr1 << " and " << expr2 << " is "
        << diff << " (wrapped to 0 .. " << wrap_expr << ")"
        << ", which exceeds " << abs_error_expr << ", where\n"
        << expr1 << " evaluates to " << val1 << ",\n"
        << expr2 << " evaluates to " << val2 << ", and\n"
        << abs_error_expr << " evaluates to " << abs_error << ".";
}

#define EXPECT_NEAR_DEG(val1, val2, abs_error)                \
    EXPECT_PRED_FORMAT4(DoubleNearWrapPredFormat, val1, val2, \
                        abs_error, 360.0)

#define EXPECT_NEAR_RAD(val1, val2, abs_error)                \
    EXPECT_PRED_FORMAT4(DoubleNearWrapPredFormat, val1, val2, \
                        abs_error, 2 * M_PI)

#if !ENABLE_TAILSITTER
class MahonyFixture : public ::testing::Test {
protected:
    vector3_t gyro;
    bool useAcc;
    vector3_t acc;
    bool useMag;
    vector3_t magEF;
    float cogGain;
    float cogDeg;
    float dcmKp;
    float dt;
    void SetUp() override {
        vector3Zero(&gyro);
        useAcc = false;
        vector3Zero(&acc);
        cogGain = 0.0;   // no cog
        cogDeg  = 0.0;
        dcmKp = .25;     // default dcm_kp
        dt = 1e-2;       // 100Hz update

        imuConfigure(0, 0);
        // level, poiting north
        setOrientationAA(0, {{1,0,0}});        // identity
    }
    virtual void setOrientationAA(float angleDeg, vector3_t axis) {
        quaternion_from_axis_angle(&q, DEGREES_TO_RADIANS(angleDeg), axis.x, axis.y, axis.z);
        imuComputeRotationMatrix();
    }

    float wrap(float angle) {
        angle = fmod(angle, 360);
        if (angle < 0) angle += 360;
        return angle;
    }
    float angleDiffNorm(vector3_t *a, vector3_t* b, vector3_t weight = {{1,1,1}}) {
        vector3_t tmp;
        vector3Scale(&tmp, b, -1);
        vector3Add(&tmp, &tmp, a);
        for (int i = 0; i < 3; i++)
            tmp.v[i] *= weight.v[i];
        for (int i = 0; i < 3; i++)
            tmp.v[i] = std::remainder(tmp.v[i], 360.0);
        return vector3Norm(&tmp);
    }
    // run Mahony for some time
    // return time it took to get within 1deg from target
    float imuIntegrate(float runTime, vector3_t * target) {
        float alignTime = -1;
        for (float t = 0; t < runTime; t += dt) {
            //     if (fmod(t, 1) < dt) printf("MagBF=%.2f %.2f %.2f\n", magBF.x, magBF.y, magBF.z);
            float headingErrMag = 0;
            if (useMag) {   // not implemented yet
                headingErrMag = imuCalcMagErr();
            }
            float headingErrCog = 0;
            if (cogGain > 0) {
                headingErrCog = imuCalcCourseErr(DEGREES_TO_RADIANS(cogDeg)) * cogGain;
            }

            imuMahonyAHRSupdate(dt,
                                gyro.x, gyro.y, gyro.z,
                                useAcc, acc.x, acc.y, acc.z,
                                headingErrMag, headingErrCog,
                                dcmKp);
            imuUpdateEulerAngles();
            // if (fmod(t, 1) < dt) printf("%3.1fs - %3.1f %3.1f %3.1f\n", t, attitude.values.roll / 10.0f, attitude.values.pitch / 10.0f, attitude.values.yaw / 10.0f);
            // remember how long it took
            if (alignTime < 0) {
                vector3_t rpy = {{attitude.values.roll / 10.0f, attitude.values.pitch / 10.0f, attitude.values.yaw / 10.0f}};
                float error = angleDiffNorm(&rpy, target);
                if (error < 1)
                    alignTime = t;
            }
        }
        return alignTime;
    }
};

class YawTest: public MahonyFixture, public testing::WithParamInterface<float> {
};

TEST_P(YawTest, TestCogAlign)
{
    cogGain = 1.0;
    cogDeg = GetParam();
    const float rollDeg = 30;    // 30deg pitch forward
    setOrientationAA(rollDeg, {{0, 1, 0}});
    vector3_t expect = {{0, rollDeg, wrap(cogDeg)}};
    // integrate IMU. about 25s is enough in worst case
    float alignTime = imuIntegrate(80, &expect);

    imuUpdateEulerAngles();
    // quad stays level
    EXPECT_NEAR_DEG(attitude.values.roll / 10.0, expect.x, .1);
    EXPECT_NEAR_DEG(attitude.values.pitch / 10.0, expect.y, .1);
    // yaw is close to CoG direction
    EXPECT_NEAR_DEG(attitude.values.yaw / 10.0, expect.z, 1);  // error < 1 deg
    if (alignTime >= 0) {
        printf("[          ] Aligned to %.f deg in %.2fs\n", cogDeg, alignTime);
    }
}

TEST_P(YawTest, TestMagAlign)
{
    float initialAngle = GetParam();

    // level, rotate to param heading
    quaternion_from_axis_angle(&q, -DEGREES_TO_RADIANS(initialAngle), 0, 0, 1);
    imuComputeRotationMatrix();

    vector3_t expect = {{0, 0, 0}};    // expect zero yaw

    vector3_t magBF = {{1, 0, .5}};    // use arbitrary Z component, point north

    mag.magADC = magBF;

    useMag = true;
    // integrate IMU. about 25s is enough in worst case
    float alignTime = imuIntegrate(30, &expect);

    imuUpdateEulerAngles();
    // quad stays level
    EXPECT_NEAR_DEG(attitude.values.roll / 10.0, expect.x, .1);
    EXPECT_NEAR_DEG(attitude.values.pitch / 10.0, expect.y, .1);
    // yaw is close to north (0 deg)
    EXPECT_NEAR_DEG(attitude.values.yaw / 10.0, expect.z, 1.0);  // error < 1 deg
    if (alignTime >= 0) {
        printf("[          ] Aligned from %.f deg in %.2fs\n", initialAngle, alignTime);
    }
}

// The heading reference has to hold for each declination that the setting allows.
TEST(FlightImuTest, TestMagErrOverDeclinationRange)
{
    const int16_t savedDeclination = imuConfig()->mag_declination;

    // level, heading true north, so the body frame is the earth frame (NWU)
    q = QUATERNION_INITIALIZE;
    imuComputeRotationMatrix();

    for (int declination = -IMU_MAG_DECLINATION_MAX; declination <= IMU_MAG_DECLINATION_MAX; declination += 50) {
        imuConfigMutable()->mag_declination = declination;
        imuConfigure(0, 0);

        // magnetic north is clockwise from true north for a positive declination
        const float declinationRad = DEGREES_TO_RADIANS(declination / 10.0f);
        mag.magADC = {{ cosf(declinationRad), -sinf(declinationRad), 0.0f }};
        EXPECT_NEAR(0.0f, imuCalcMagErr(), 1e-3f) << "declination " << declination;

        // a field 10 degrees further clockwise gives a 10 degree error
        const float offsetRad = declinationRad + DEGREES_TO_RADIANS(10.0f);
        mag.magADC = {{ cosf(offsetRad), -sinf(offsetRad), 0.0f }};
        EXPECT_NEAR(sinf(DEGREES_TO_RADIANS(10.0f)), imuCalcMagErr(), 1e-3f) << "declination " << declination;
    }

    imuConfigMutable()->mag_declination = savedDeclination;
    imuConfigure(0, 0);
}

INSTANTIATE_TEST_SUITE_P(
  TestAngles, YawTest,
  ::testing::Values(
      0, 45, -45, 90, 180, 270, 720+45
      ));
#endif

class AccErrorTest : public ::testing::Test {
protected:
    static constexpr float dt = 0.002f;

    const imuConfig_t savedConfig = *imuConfig();
    const uint8_t savedFlags = armingFlags;
    const quaternion_t savedAttitude = q;
    const bool savedEstablished = attitudeIsEstablished;

    void SetUp() override
    {
        imuConfigMutable()->imu_dcm_kp = 2500;
        imuConfigMutable()->imu_dcm_ki = 0;
        imuConfigMutable()->imu_acc_correction_limit = true;
        imuConfigure(450, 0);
        armingFlags = 0;
        believe(0.0f);
        run(dt, 0.0f);
        armingFlags = ARMED;
    }

    void TearDown() override
    {
        *imuConfigMutable() = savedConfig;
        imuConfigure(450, 0);
        armingFlags = savedFlags;
        q = savedAttitude;
        imuComputeRotationMatrix();
        attitudeIsEstablished = savedEstablished;
    }

    void believe(float pitchDeg)
    {
        quaternion_from_axis_angle(&q, DEGREES_TO_RADIANS(pitchDeg), 0, 1, 0);
        imuComputeRotationMatrix();
    }

    float errorDeg(void)
    {
        return RADIANS_TO_DEGREES(acosf(constrainf(rMat.m[2][2], -1.0f, 1.0f)));
    }

    // a level craft pushed forward at pushG, its gyro drifting; the largest error on the way
    float run(float seconds, float pushG, float driftDps = 0.0f)
    {
        float worst = 0.0f;
        for (float t = 0.0f; t < seconds; t += dt) {
            imuMahonyAHRSupdate(dt, 0.0f, DEGREES_TO_RADIANS(driftDps), 0.0f, true, pushG, 0.0f, 1.0f, 0.0f, 0.0f, 0.25f);
            worst = fmaxf(worst, errorDeg());
        }
        return worst;
    }

    // seconds until the error has come under 3 degrees
    float recover(float fromDeg)
    {
        armingFlags = 0;
        run(dt, 0.0f);
        armingFlags = ARMED;
        believe(fromDeg);
        float t = 0.0f;
        while (errorDeg() > 3.0f && t < 100.0f) {
            run(dt, 0.0f);
            t += dt;
        }
        return t;
    }
};

TEST_F(AccErrorTest, APushDoesNotTurnTheAttitudeFar)
{
    // A level craft gaining about 10 m/s looks tilted by 14 degrees.
    EXPECT_LT(run(4.0f, 0.25f), 2.1f);
    EXPECT_LT(run(4.0f, -0.25f), 2.1f);
    EXPECT_LT(errorDeg(), 0.3f);
}

TEST_F(AccErrorTest, ALongPushTurnsItNoFurtherThanItLooks)
{
    EXPECT_LT(run(40.0f, 0.15f), 8.6f);
}

TEST_F(AccErrorTest, AWrongAttitudeComesBack)
{
    EXPECT_LT(recover(15.0f), 15.0f);
    EXPECT_LT(recover(45.0f), 12.0f);
    EXPECT_LT(recover(90.0f), 12.0f);
    EXPECT_LT(recover(170.0f), 12.0f);
    EXPECT_LT(recover(-170.0f), 12.0f);
}

TEST_F(AccErrorTest, GyroDriftIsHeld)
{
    // up to half a degree a second as ever
    EXPECT_LT(run(60.0f, 0.0f, 0.45f), 2.0f);
    // more than that first has to open the limit, and then settles
    EXPECT_LT(run(60.0f, 0.0f, 1.0f), 10.5f);
    EXPECT_LT(run(60.0f, 0.0f, 1.0f), 4.5f);
    EXPECT_LT(run(60.0f, 0.0f, 2.0f), 8.5f);
    EXPECT_LT(errorDeg(), 6.5f);
}

TEST_F(AccErrorTest, DisarmedTheWholeErrorIsCorrected)
{
    armingFlags = 0;
    believe(40.0f);
    const float before = errorDeg();
    run(0.5f, 0.0f);
    // 0.25/s of sin(40 deg)
    EXPECT_NEAR(before - RADIANS_TO_DEGREES(0.5f * 0.25f * sinf(DEGREES_TO_RADIANS(38.0f))), errorDeg(), 0.2f);
}

TEST_F(AccErrorTest, DisarmingForgetsThePush)
{
    run(4.0f, 0.4f);
    armingFlags = 0;
    run(dt, 0.0f);
    believe(0.0f);
    armingFlags = ARMED;
    EXPECT_LT(run(4.0f, 0.25f), 2.1f);
}

TEST_F(AccErrorTest, OffMatchesUnrestrictedCorrectionAndForgetsThePush)
{
    armingFlags = 0;
    EXPECT_GT(run(4.0f, 0.25f), 8.0f);
    const quaternion_t unrestricted = q;

    armingFlags = ARMED;
    run(4.0f, 0.4f);
    imuConfigMutable()->imu_acc_correction_limit = false;
    believe(0.0f);
    run(4.0f, 0.25f);
    EXPECT_EQ(unrestricted.w, q.w);
    EXPECT_EQ(unrestricted.x, q.x);
    EXPECT_EQ(unrestricted.y, q.y);
    EXPECT_EQ(unrestricted.z, q.z);

    imuConfigMutable()->imu_acc_correction_limit = true;
    believe(0.0f);
    EXPECT_LT(run(4.0f, 0.25f), 2.1f);
}

TEST_F(AccErrorTest, GpsHeadingResetStartsWithNoApparentSpeed)
{
    run(4.0f, 0.4f);
    imuComputeQuaternionFromRPY(0, 0, 900);
    EXPECT_LT(run(4.0f, 0.25f), 2.1f);
}

// A steady coordinated level turn in the body frame (X forward, Y left, Z up).
// Positive bank is right wing down, which turns the aircraft clockwise seen
// from above, i.e. negative about earth up.
struct CoordinatedTurn {
    vector3_t up;               // earth up
    vector3_t gyroRadS;
    vector3_t specificForceG;
};

static CoordinatedTurn coordinatedTurn(float bankDeg, float speedMs)
{
    const float bank = DEGREES_TO_RADIANS(bankDeg);
    const float turnRate = -G_ACCELERATION * tanf(bank) / speedMs;

    CoordinatedTurn turn;
    turn.up = {{ 0.0f, sinf(bank), cosf(bank) }};
    vector3Scale(&turn.gyroRadS, &turn.up, turnRate);
    // gravity reaction plus the centripetal acceleration: no side force, 1 / cos(bank) g on Z
    turn.specificForceG = {{ 0.0f, 0.0f, 1.0f / cosf(bank) }};
    return turn;
}

static bool testIsFixedWing;
#if ENABLE_TAILSITTER
static bool testCompassReady = true;
static bool testTailsitterActive, testTailsitterConfigured;
#endif
static bool testGpsNewData;
static uint32_t testSensors = SENSOR_ACC;
static float testGyroDps[XYZ_AXIS_COUNT];

#if !ENABLE_TAILSITTER
TEST(FlightImuWingTest, CentripetalRemovalLeavesGravityInACoordinatedTurn)
{
    acc.dev.acc_1G = 512;

    for (const float bankDeg : { 20.0f, -20.0f, 45.0f, -45.0f }) {
        const CoordinatedTurn turn = coordinatedTurn(bankDeg, 15.0f);
        vector3_t accAdc;
        vector3Scale(&accAdc, &turn.specificForceG, acc.dev.acc_1G);

        imuRemoveCentripetalAcc(&accAdc, &turn.gyroRadS, 15.0f);

        EXPECT_NEAR(0.0f, accAdc.x, 1e-3f) << bankDeg;
        EXPECT_NEAR(turn.up.y * acc.dev.acc_1G, accAdc.y, 1e-2f) << bankDeg;
        EXPECT_NEAR(turn.up.z * acc.dev.acc_1G, accAdc.z, 1e-2f) << bankDeg;
    }
}
#endif

// imu.c keeps the time of its previous update across tests
static timeUs_t timeUs;

class CoordinatedTurnTest : public ::testing::Test {
protected:
    static constexpr float bankDeg = 20.0f;
    static constexpr float speedMs = 15.0f;
    static constexpr float dt = 0.01f;

    void SetUp() override
    {
        imuConfigMutable()->imu_dcm_kp = 2500;
        imuConfigMutable()->imu_dcm_ki = 0;
        imuConfigure(0, 0);

        acc.dev.acc_1G = 512;
        acc.dev.acc_1G_rec = 1.0f / acc.dev.acc_1G;
        acc.isAccelUpdatedAtLeastOnce = true;
        vector3Zero(&mag.magADC);

        armingFlags = ARMED;
        stateFlags = GPS_FIX;
        gpsSol.numSat = 12;
        gpsSol.groundSpeed = speedMs * 100;
        testSensors = SENSOR_ACC | SENSOR_GPS;
        testIsFixedWing = true;
        autopilotWingConfigMutable()->cruiseSpeed = lrintf(speedMs * 10.0f);

        quaternion_from_axis_angle(&q, DEGREES_TO_RADIANS(bankDeg), 1, 0, 0);
        imuComputeRotationMatrix();
        imuUpdateEulerAngles();
    }

    void TearDown() override
    {
        armingFlags = 0;
        stateFlags = 0;
        testSensors = SENSOR_ACC;
        testIsFixedWing = false;
        memset(testGyroDps, 0, sizeof(testGyroDps));
        memset(gyro.gyroADCf, 0, sizeof(gyro.gyroADCf));
    }

    // The GPS reporting the track at seconds into the turn, through windEastMs of wind.
    void reportTrack(float seconds, float windEastMs)
    {
        const float headingRad = G_ACCELERATION * tanf(DEGREES_TO_RADIANS(bankDeg)) / speedMs * seconds;
        const float eastMs = speedMs * sinf(headingRad) + windEastMs;
        const float northMs = speedMs * cosf(headingRad);
        gpsSol.groundSpeed = lrintf(hypotf(eastMs, northMs) * 100.0f);
        gpsSol.groundCourse = lrintf(fmodf(RADIANS_TO_DEGREES(atan2f(eastMs, northMs)) + 360.0f, 360.0f) * 10.0f);
        gpsSol.llh.lat = lrintf(seconds * 1000.0f);
        testGpsNewData = true;
    }

    // fly the turn for the given time, the GPS reporting at 10 Hz; the worst roll and pitch errors from
    // settleS in, degrees
    void fly(float seconds, float *maxRollErrDeg, float *maxPitchErrDeg, float windEastMs = 0.0f, float settleS = 0.0f)
    {
        const CoordinatedTurn turn = coordinatedTurn(bankDeg, speedMs);
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            testGyroDps[axis] = RADIANS_TO_DEGREES(turn.gyroRadS.v[axis]);
            gyro.gyroADCf[axis] = testGyroDps[axis];
        }
        vector3Scale(&acc.accADC, &turn.specificForceG, acc.dev.acc_1G);
        acc.accMagnitude = vector3Norm(&acc.accADC) * acc.dev.acc_1G_rec;

        *maxRollErrDeg = 0.0f;
        *maxPitchErrDeg = 0.0f;
        float headingChangeDeg = 0.0f;
        int steps = 0;
        for (float t = 0.0f; t < seconds; t += dt) {
            const int16_t previousYaw = attitude.values.yaw;
            if (steps++ % 10 == 0) {
                reportTrack(t, windEastMs);
            }
            timeUs += lrintf(dt * 1e6f);
            imuUpdateAttitude(timeUs);
            headingChangeDeg += remainderf(attitude.values.yaw - previousYaw, 3600.0f) / 10.0f;
            if (t >= settleS) {
                *maxRollErrDeg = fmaxf(*maxRollErrDeg, fabsf(attitude.values.roll / 10.0f - bankDeg));
                *maxPitchErrDeg = fmaxf(*maxPitchErrDeg, fabsf(attitude.values.pitch / 10.0f));
            }
        }
        // a right bank turns clockwise: heading increases at g tan(bank) / V
        const float expectedHeadingChangeDeg = RADIANS_TO_DEGREES(G_ACCELERATION * tanf(DEGREES_TO_RADIANS(bankDeg)) / speedMs) * seconds;
        EXPECT_NEAR(expectedHeadingChangeDeg, headingChangeDeg, 0.1f * expectedHeadingChangeDeg);
    }
};

#if ENABLE_TAILSITTER
TEST_F(CoordinatedTurnTest, TailsitterUsesGpsCourseOnlyInForwardFlight)
{
    const bool savedHeading = canUseGPSHeading;
    imuInit();
    testCompassReady = false;
    testTailsitterConfigured = true;
    canUseGPSHeading = false;
    gpsSol.groundCourse = 900;
    gpsSol.groundSpeed = 1200;

    const auto setPitch = [](float angleDeg) {
        quaternion_from_axis_angle(&q, DEGREES_TO_RADIANS(-angleDeg), 0, 1, 0);
        imuComputeRotationMatrix();
        imuUpdateEulerAngles();
        for (int i = 0; i < XYZ_AXIS_COUNT; i++) {
            acc.accADC.v[i] = rMat.m[NWU_U][i] * acc.dev.acc_1G;
        }
        acc.accMagnitude = 1.0f;
    };
    const auto coast = []() {
        for (int i = 0; i < 500; i++) {
            testGpsNewData = i % 10 == 0;
            timeUs += 10000;
            imuUpdateAttitude(timeUs);
        }
    };

    // A lateral GPS track must not align yaw to the track, even before hover is selected.
    setPitch(80);
    coast();
    EXPECT_NEAR(0.0f, rMat.m[NWU_W][Z], 0.01f);
    EXPECT_FALSE(canUseGPSHeading);

    // As the nose approaches level during the transition, the track can still be sideways.
    testTailsitterActive = true;
    setPitch(0);
    coast();
    EXPECT_NEAR(0.0f, rMat.m[NWU_W][X], 0.01f);
    gpsSol.groundCourse = 0;
    coast();
    EXPECT_FALSE(canUseGPSHeading);

    // Once cruise is established, an aligned track can qualify the heading again.
    testTailsitterActive = false;
    coast();
    EXPECT_TRUE(canUseGPSHeading);
    testTailsitterActive = true;
    gpsSol.groundCourse = 900;
    coast();
    EXPECT_TRUE(canUseGPSHeading);
    EXPECT_NEAR(0.0f, rMat.m[NWU_W][X], 0.01f);

    testCompassReady = true;
    testTailsitterActive = false;
    testTailsitterConfigured = false;
    canUseGPSHeading = savedHeading;
}
#else
TEST_F(CoordinatedTurnTest, WingHoldsTheBankOnGpsSpeed)
{
    float maxRollErr, maxPitchErr;
    fly(60.0f, &maxRollErr, &maxPitchErr);

    EXPECT_LT(maxRollErr, 1.0f);
    EXPECT_LT(maxPitchErr, 1.0f);
}

TEST_F(CoordinatedTurnTest, WingHoldsTheBankTurningThroughAWind)
{
    float maxRollErr, maxPitchErr;
    // from a few seconds in, once the turn has shown the airspeed
    fly(60.0f, &maxRollErr, &maxPitchErr, 5.0f, 5.0f);

    EXPECT_LT(maxRollErr, 1.0f);
    EXPECT_LT(maxPitchErr, 1.0f);
}

TEST_F(CoordinatedTurnTest, TurningThroughAWindTheSpeedIsTheAirspeed)
{
    const CoordinatedTurn turn = coordinatedTurn(bankDeg, speedMs);
    float slowest = 1e3f, fastest = 0.0f, slowestOverGround = 1e3f, fastestOverGround = 0.0f;
    timeUs_t nowUs = 0;
    for (int i = 0; i < 6000; i++) {
        const float t = i * dt;
        if (i % 10 == 0) {
            reportTrack(t, 5.0f);
        }
        nowUs += lrintf(dt * 1e6f);
        const float speed = imuWingTurnSpeedMs(nowUs, dt, &turn.gyroRadS);
        if (t > 5.0f) {
            slowest = fminf(slowest, speed);
            fastest = fmaxf(fastest, speed);
            slowestOverGround = fminf(slowestOverGround, gpsSol.groundSpeed * 0.01f);
            fastestOverGround = fmaxf(fastestOverGround, gpsSol.groundSpeed * 0.01f);
        }
    }
    EXPECT_NEAR(speedMs, slowest, 0.5f);
    EXPECT_NEAR(speedMs, fastest, 0.5f);
    EXPECT_GT(fastestOverGround - slowestOverGround, 9.0f);
}

TEST_F(CoordinatedTurnTest, RollingFromOneTurnIntoAnotherTheSpeedStaysNearTheAirspeed)
{
    // turning at 0.3 rad/s one way, then the other, the GPS reporting the track 100 ms late through 5 m/s of wind
    const CoordinatedTurn turn = coordinatedTurn(bankDeg, speedMs);
    const vector3_t up = turn.up;
    float headingRad = 0.0f;
    float delayedEastMs = 0.0f, delayedNorthMs = speedMs;
    float worstErr = 0.0f;
    timeUs_t nowUs = 0;
    for (int i = 0; i < 3000; i++) {
        const float t = i * dt;
        const float turnRadS = (fmodf(t, 10.0f) < 5.0f) ? 0.3f : -0.3f;
        headingRad += turnRadS * dt;
        if (i % 10 == 0) {
            gpsSol.groundSpeed = lrintf(hypotf(delayedEastMs, delayedNorthMs) * 100.0f);
            gpsSol.groundCourse = lrintf(fmodf(RADIANS_TO_DEGREES(atan2f(delayedEastMs, delayedNorthMs)) + 360.0f, 360.0f) * 10.0f);
            gpsSol.llh.lat = i;
            testGpsNewData = true;
            delayedEastMs = speedMs * sinf(headingRad) + 5.0f;
            delayedNorthMs = speedMs * cosf(headingRad);
        }
        vector3_t gyroRadS;
        vector3Scale(&gyroRadS, &up, -turnRadS);
        nowUs += lrintf(dt * 1e6f);
        const float speed = imuWingTurnSpeedMs(nowUs, dt, &gyroRadS);
        if (t > 5.0f) {
            worstErr = fmaxf(worstErr, fabsf(speed - speedMs));
        }
    }
    EXPECT_LT(worstErr, 3.0f);
}

TEST_F(CoordinatedTurnTest, TurningSlowlyANoisyGpsWithAGlitchDoesNotThrowTheSpeedOff)
{
    // at 10 deg/s, where the turn just shows the airspeed, through 5 m/s of wind; the GPS velocity has
    // 0.1 m/s of noise and once a second jumps 5 m/s for a fix
    const float turnRadS = DEGREES_TO_RADIANS(10.0f);
    const vector3_t gyroRadS = {{ 0.0f, 0.0f, -turnRadS }};
    uint32_t seed = 1;
    const auto noiseMs = [&seed]() {
        seed = seed * 1664525u + 1013904223u;
        return 0.1f * ((seed >> 8) * (2.0f / 16777216.0f) - 1.0f) * sqrtf(3.0f);
    };
    float worstErr = 0.0f;
    timeUs_t nowUs = 0;
    for (int i = 0; i < 6000; i++) {
        const float t = i * dt;
        if (i % 10 == 0) {
            const float headingRad = turnRadS * t;
            const float glitchMs = (i % 100 == 50) ? 5.0f : 0.0f;
            const float eastMs = speedMs * sinf(headingRad) + 5.0f + noiseMs() + glitchMs;
            const float northMs = speedMs * cosf(headingRad) + noiseMs();
            gpsSol.groundSpeed = lrintf(hypotf(eastMs, northMs) * 100.0f);
            gpsSol.groundCourse = lrintf(fmodf(RADIANS_TO_DEGREES(atan2f(eastMs, northMs)) + 360.0f, 360.0f) * 10.0f);
            gpsSol.llh.lat = i;
            testGpsNewData = true;
        }
        nowUs += lrintf(dt * 1e6f);
        const float speed = imuWingTurnSpeedMs(nowUs, dt, &gyroRadS);
        if (t > 5.0f) {
            worstErr = fmaxf(worstErr, fabsf(speed - speedMs));
        }
    }
    EXPECT_LT(worstErr, 3.0f);
}

TEST_F(CoordinatedTurnTest, AGpsTrackNoTurnCouldGiveReadsNoFasterThanTwiceTheCruiseSpeed)
{
    // the track running away at 1 g while the heading turns at 10 deg/s
    const vector3_t gyroRadS = {{ 0.0f, 0.0f, -DEGREES_TO_RADIANS(10.0f) }};
    timeUs_t nowUs = 0;
    float speed = 0.0f;
    for (int i = 0; i < 300; i++) {
        if (i % 10 == 0) {
            gpsSol.groundSpeed = lrintf(G_ACCELERATION * i * dt * 100.0f);
            gpsSol.groundCourse = 900;
            gpsSol.llh.lat = i;
            testGpsNewData = true;
        }
        nowUs += lrintf(dt * 1e6f);
        speed = imuWingTurnSpeedMs(nowUs, dt, &gyroRadS);
    }
    EXPECT_LE(speed, 2.0f * speedMs);
}

TEST_F(CoordinatedTurnTest, WithTheGpsQuietTheSpeedIsTheLastGroundspeed)
{
    const CoordinatedTurn turn = coordinatedTurn(bankDeg, speedMs);
    timeUs_t nowUs = 0;
    float speed = 0.0f;
    for (int i = 0; i < 2000; i++) {
        if (i % 10 == 0 && i < 1500) {
            reportTrack(i * dt, 5.0f);
        }
        nowUs += lrintf(dt * 1e6f);
        speed = imuWingTurnSpeedMs(nowUs, dt, &turn.gyroRadS);
    }
    EXPECT_FLOAT_EQ(gpsSol.groundSpeed * 0.01f, speed);
}

TEST_F(CoordinatedTurnTest, WithTheGpsRepeatingItsLastFixTheSpeedIsTheLastGroundspeed)
{
    const CoordinatedTurn turn = coordinatedTurn(bankDeg, speedMs);
    timeUs_t nowUs = 0;
    float speed = 0.0f;
    for (int i = 0; i < 2000; i++) {
        if (i % 10 == 0) {
            if (i < 1500) {
                reportTrack(i * dt, 5.0f);
            } else {
                testGpsNewData = true;
            }
        }
        nowUs += lrintf(dt * 1e6f);
        speed = imuWingTurnSpeedMs(nowUs, dt, &turn.gyroRadS);
    }
    EXPECT_FLOAT_EQ(gpsSol.groundSpeed * 0.01f, speed);
}

TEST_F(CoordinatedTurnTest, FlyingStraightTheSpeedIsTheGroundspeed)
{
    const vector3_t still = {{ 0.0f, 0.0f, 0.0f }};
    float speed = 0.0f;
    timeUs_t nowUs = 0;
    for (int i = 0; i < 1000; i++) {
        if (i % 10 == 0) {
            reportTrack(0.0f, 5.0f);
            gpsSol.llh.lat = i;
        }
        nowUs += lrintf(dt * 1e6f);
        speed = imuWingTurnSpeedMs(nowUs, dt, &still);
    }
    EXPECT_NEAR(hypotf(5.0f, speedMs), speed, 0.01f);
}

TEST_F(CoordinatedTurnTest, WingHoldsTheBankOnTheCruiseSpeedWithoutGps)
{
    stateFlags = 0;

    float maxRollErr, maxPitchErr;
    fly(60.0f, &maxRollErr, &maxPitchErr);

    EXPECT_LT(maxRollErr, 1.0f);
    EXPECT_LT(maxPitchErr, 1.0f);
}
#endif

// STUBS

extern "C" {
    extern boxBitmask_t rcModeActivationMask;
    float rcCommand[4];
    float rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT];

    gyro_t gyro;
#if ENABLE_TAILSITTER
    static bool testGyroOverflow;
    bool gyroOverflowDetected(void) { return testGyroOverflow; }
#endif
    acc_t acc;
    mag_t mag;

    gpsSolutionData_t gpsSol;
    gpsLocation_t GPS_home_llh;

    bool gpsHasNewData(uint16_t *)
    {
        const bool fresh = testGpsNewData;
        testGpsNewData = false;
        return fresh;
    }

    uint8_t debugMode;
    int16_t debug[DEBUG16_VALUE_COUNT];

    uint8_t stateFlags;
    uint16_t flightModeFlags;
    uint8_t armingFlags;

    pidProfile_t *currentPidProfile;

    uint16_t enableFlightMode(flightModeFlags_e mask) {
        return flightModeFlags |= (mask);
    }

    uint16_t disableFlightMode(flightModeFlags_e mask) {
        return flightModeFlags &= ~(mask);
    }

    bool sensors(uint32_t mask) {
        return mask & testSensors;
    };

    uint32_t millis(void) { return 0; }
#if ENABLE_TAILSITTER
    uint32_t micros(void) { return timeUs; }
    bool compassEnabledAndCalibrated(void) { return testCompassReady; }
#else
    uint32_t micros(void) { return 0; }
    bool compassEnabledAndCalibrated(void) { return true; }
#endif
    bool baroIsCalibrated(void) { return true; }
    void performBaroCalibrationCycle(void) {}
    float baroCalculateAltitude(void) { return 0; }
    bool gyroGetAccumulationAverage(float *) { return false; }
    bool accGetAccumulationAverage(float *) { return false; }
    void mixerSetThrottleAngleCorrection(int) {};
    bool gpsRescueIsRunning(void) { return false; }
    bool isFixedWing(void) { return testIsFixedWing; }
#if ENABLE_TAILSITTER
    tailsitterConfig_t tailsitterConfig_System;
    bool failsafeIsActive(void) { return false; }
    bool rxAreFlightChannelsValid(void) { return true; }
    void tailsitterSetSwitchAssigned(bool assigned) { testTailsitterConfigured = assigned; }
    bool tailsitterConfigured(void) { return testIsFixedWing && testTailsitterConfigured; }
    bool tailsitterUsesHoverFrame(void) { return testTailsitterActive; }
    bool tailsitterActive(void) { return testTailsitterActive; }
    bool tailsitterInCruise(void) { return armingFlags && !testTailsitterActive; }
    bool tailsitterInHover(void) { return testTailsitterActive; }
    float tailsitterReferenceAngleDeg(void) { return testTailsitterActive ? 90.0f - tailsitterConfig()->thrustTrimDeg : 0.0f; }
    bool tailsitterKnifeFrame(vector3_t *, vector3_t *, vector3_t *) { return false; }
    float tailsitterForwardFlightWeight(void) { return testTailsitterActive ? 0.0f : 1.0f; }
#endif
    void pinioBoxTaskControl(void) {}
    void schedulerIgnoreTaskExecTime(void) {}
    void schedulerIgnoreTaskStateTime(void) {}
    void schedulerSetNextStateTime(timeDelta_t) {}
    bool schedulerGetIgnoreTaskExecTime() { return false; }
    float gyroGetFilteredDownsampled(int axis) { return testGyroDps[axis]; }
    float baroUpsampleAltitude()  { return 0.0f; }
    float getBaroAltitude(void) { return 3000.0f; }
    float getRcDeflectionAbs(int) { return 0.0f; }

    void positionEstimatorInit(void) { }
    void positionEstimatorUpdate(void) { }
    void positionEstimatorResetZ(void) { }
    bool positionEstimatorIsValidZ(void) { return false; }
    float positionEstimatorGetAltitudeCm(void) { return 0.0f; }
    float positionEstimatorGetVerticalVelocity(void) { return 0.0f; }
    float positionEstimatorGetVerticalAcceleration(void) { return 0.0f; }
    float positionEstimatorGetTrustZ(void) { return 0.0f; }
    static positionEstimate3d_t stubEstimate = {};
    const positionEstimate3d_t *positionEstimatorGetEstimate(void) { return &stubEstimate; }
    bool positionEstimatorGetGpsAltOffsetCm(float *offsetCm)
    {
        *offsetCm = 1000.0f;
        return true;
    }
}

#if ENABLE_TAILSITTER
class TailsitterHeadingTest : public CoordinatedTurnTest {
protected:
    void SetUp() override
    {
        CoordinatedTurnTest::SetUp();
        debugMode = DEBUG_TAILSITTER_HEADING;
        testCompassReady = false;
        testTailsitterActive = true;
        testTailsitterConfigured = true;
        gpsSol.groundCourse = 0;
        gpsSol.groundSpeed = 0;
        stubEstimate.isValidXY = stubEstimate.isValidZ = true;
        stubEstimate.position.v[ENU_U] = 1200;
        imuInit();
        setAttitude(90);
        coast(20);
    }

    void TearDown() override
    {
        debugMode = DEBUG_NONE;
        testGyroOverflow = false;
        flightModeFlags = 0;
        testCompassReady = true;
        testTailsitterActive = false;
        testTailsitterConfigured = false;
        *tailsitterConfigMutable() = {};
        stubEstimate = {};
        imuInit();
        CoordinatedTurnTest::TearDown();
    }

    static void setAttitude(int noseUp, int heading = 0)
    {
        imuComputeQuaternionFromRPY(0, -10 * noseUp, heading * 10);
        imuUpdateEulerAngles();
        for (int i = 0; i < XYZ_AXIS_COUNT; ++i) {
            acc.accADC.v[i] = rMat.m[NWU_U][i] * acc.dev.acc_1G;
        }
        acc.accMagnitude = 1.0f;
    }

    static void reportVelocityCmS(float east, float north)
    {
        gpsSol.groundSpeed = lrintf(hypotf(east, north));
        gpsSol.groundCourse = lrintf(fmodf(RADIANS_TO_DEGREES(atan2f(east, north)) + 360, 360) * 10);
        stubEstimate.velocity.v[ENU_E] = east;
        stubEstimate.velocity.v[ENU_N] = north;
    }

    static void leanRight()
    {
        const float trim = DEGREES_TO_RADIANS(tailsitterConfig()->thrustTrimDeg);
        testGyroDps[X] = 20.0f * sinf(trim);
        testGyroDps[Z] = -20.0f * cosf(trim);
        for (int step = 1; step <= 6; ++step) {
            const float roll = DEGREES_TO_RADIANS(2 * step);
            const vector3_t up = {{cosf(trim) * cosf(roll), sinf(roll), sinf(trim) * cosf(roll)}};
            vector3Scale(&acc.accADC, &up, acc.dev.acc_1G);
            coast(10);
        }
        testGyroDps[X] = testGyroDps[Z] = 0;
    }

    static void coast(int ticks, bool gpsFresh = true, bool magFresh = true)
    {
        for (int i = 0; i < ticks; ++i) {
            timeUs += 10000;
            testGpsNewData = gpsFresh && i % 10 == 0;
            if (magFresh && testCompassReady && i % 5 == 0) {
                mag.lastSampleUs = timeUs;
            }
            imuUpdateAttitude(timeUs);
        }
    }
};

TEST_F(TailsitterHeadingTest, ControlAttitudeFollowsTheFrameAcrossVertical)
{
    for (int yaw : {0, 45, 90, 210, 300}) {
        for (int trim : {0, 7, -10}) {
            tailsitterConfigMutable()->thrustTrimDeg = trim;
            for (int noseUp : {89, 90, 91, 90, 89}) {
                setAttitude(noseUp, yaw);
                const attitudeEulerAngles_t physical = attitude;
                const attitudeEulerAngles_t control = imuControlAttitude();
                EXPECT_NEAR_DEG(yaw, 0.1f * control.values.yaw, 0.2f);
                EXPECT_NEAR(90 - trim - noseUp, 0.1f * control.values.pitch, 0.2f);
                EXPECT_NEAR(0.0f, control.values.roll, 1);
                EXPECT_EQ(physical.values.yaw, attitude.values.yaw);
            }
        }
    }
    testTailsitterActive = false;
    EXPECT_EQ(attitude.values.yaw, imuControlAttitude().values.yaw);
}

TEST_F(TailsitterHeadingTest, VerticalCompassConvergesAndStaleReadingsExpire)
{
    testCompassReady = true;
    for (int yaw : {90, -90, 135, -45}) {
        setAttitude(90);
        const float a = DEGREES_TO_RADIANS(yaw);
        mag.magADC = {{ -0.7f, sinf(a), -cosf(a) }};
        coast(4000);
        EXPECT_TRUE(imuIsHeadingValid());
        EXPECT_EQ(1, debug[0]); // compass
        EXPECT_EQ(1, debug[1]);
        EXPECT_EQ(0, debug[3]);
        EXPECT_NEAR_DEG(yaw, 0.1f * imuControlAttitude().values.yaw, 0.25f);
        EXPECT_NEAR(1.0f, rMat.m[NWU_U][X], 0.001f);
    }
    coast(1996, true, false);
    EXPECT_TRUE(imuIsHeadingValid());
    EXPECT_EQ(200, debug[3]);
    EXPECT_EQ(2, debug[1]);
    EXPECT_EQ(0, debug[6]);
    const int uncertainty = debug[2];
    coast(1, true, false);
    EXPECT_NEAR(uncertainty, debug[2], 1);
    mag.magADC = {{ 1.0f, 0.0f, 0.0f }};
    coast(200);
    EXPECT_EQ(220, debug[3]);
    EXPECT_EQ(2, debug[1]);
    coast(49000);
    EXPECT_FALSE(imuIsHeadingValid());
    EXPECT_EQ(1, debug[0]);
    EXPECT_EQ(3, debug[1]);
    EXPECT_EQ(450, debug[2]);
}

TEST_F(TailsitterHeadingTest, MagneticDipCannotDisguiseHeadingError)
{
    testCompassReady = true;
    // In vertical hover body X carries the dip. The weaker horizontal field
    // points right, 90 degrees from the expected direction of north.
    mag.magADC = {{ -1.0f, 0.12f, 0.0f }};
    coast(200);
    EXPECT_EQ(1, debug[6]);
    EXPECT_FALSE(imuIsHeadingValid());
    setAttitude(90, 90);
    coast(100);
    EXPECT_TRUE(imuIsHeadingValid());
}

TEST_F(TailsitterHeadingTest, RepeatedReceiverTimestampDoesNotRefreshGps)
{
    tailsitterHeadingReset();
    gpsSol.time = 1234;
    coast(100);
    imuSetTailsitterHeadingRecovery(true);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    EXPECT_EQ(0, debug[7]);
    gpsSol.time = 0;
}

TEST_F(TailsitterHeadingTest, SlowGpsCannotStartARecoveryLean)
{
    tailsitterHeadingReset();
    for (unsigned i = 0; i < 5; i++) {
        coast(1);
        imuSetTailsitterHeadingRecovery(true);
        EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
        coast(99, false);
    }
    for (unsigned i = 0; i < 5; i++) {
        coast(1);
        coast(19, false);
    }
    imuSetTailsitterHeadingRecovery(true);
    EXPECT_TRUE(imuTailsitterHeadingRecoveryActive());
}

TEST_F(TailsitterHeadingTest, CompassRemainsAvailableThroughLongWingTurn)
{
    testTailsitterActive = false;
    testCompassReady = true;
    mag.magADC = {{1, 0, 0}};
    setAttitude(0);
    coast(300);
    gyro.gyroADCf[FD_YAW] = testGyroDps[Z] = 14;
    // Rotate the measured field with the airframe at the compass cadence.
    for (int i = 0; i < 6000; i++) {
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            mag.magADC.v[axis] = rMat.m[NWU_N][axis];
        }
        coast(5);
    }
    EXPECT_TRUE(imuIsHeadingValid());
    EXPECT_FALSE(canUseGPSHeading);
    testGyroOverflow = true;
    coast(1);
    EXPECT_FALSE(imuIsHeadingValid());
}

TEST_F(TailsitterHeadingTest, SustainedWingTurnDoesNotExtendHoverHeadingTrust)
{
    testTailsitterActive = false;
    setAttitude(0);
    gpsSol.groundSpeed = 1800;
    coast(800);
    ASSERT_TRUE(canUseGPSHeading);
    gyro.gyroADCf[FD_YAW] = testGyroDps[Z] = 14;
    coast(30000);
    EXPECT_TRUE(canUseGPSHeading);
    EXPECT_TRUE(imuIsHeadingValid());
    EXPECT_FALSE(tailsitterHeadingValid(timeUs));
    EXPECT_EQ(450, debug[2]);
    testTailsitterActive = true;
    EXPECT_FALSE(imuIsHeadingValid());
    gyro.gyroADCf[FD_YAW] = testGyroDps[Z] = 0;
    coast(1);
    EXPECT_FALSE(canUseGPSHeading);
}

TEST_F(TailsitterHeadingTest, UncommandedMotionCannotRefreshHeading)
{
    gpsSol.groundCourse = 2700;
    gpsSol.groundSpeed = 900;
    coast(500);
    EXPECT_FALSE(imuIsHeadingValid());

    testTailsitterActive = false;
    gpsSol.groundCourse = 0;
    gpsSol.groundSpeed = 1200;
    setAttitude(0);
    coast(800);
    ASSERT_TRUE(imuIsHeadingValid());
    EXPECT_EQ(2, debug[0]); // cruise GPS
    EXPECT_EQ(0, debug[3]);

    testTailsitterActive = true;
    gpsSol.groundSpeed = 0;
    setAttitude(90);
    testGyroDps[X] = 0.5f;
    coast(1000);
    EXPECT_TRUE(imuIsHeadingValid());
    EXPECT_EQ(100, debug[3]);
    coast(5000);
    EXPECT_FALSE(imuIsHeadingValid());
    EXPECT_FALSE(canUseGPSHeading);
    EXPECT_NEAR_DEG(-30, 0.1f * imuControlAttitude().values.yaw, 0.2f);

    testGyroDps[X] = 0;
    testTailsitterActive = false;
    setAttitude(0, 330);
    gpsSol.groundSpeed = 1200;
    coast(800);
    EXPECT_TRUE(imuIsHeadingValid());
    EXPECT_NEAR_DEG(0, 0.1f * attitude.values.yaw, 0.2f);
    coast(1991, false);
    EXPECT_TRUE(imuIsHeadingValid());
    EXPECT_EQ(200, debug[3]);
    EXPECT_EQ(0, debug[7]); // GPS loss cannot refresh, gyro propagation can continue.
    coast(1000, false);
    EXPECT_EQ(300, debug[3]);
    EXPECT_EQ(2, debug[1]);
    EXPECT_TRUE(imuIsHeadingValid());
}

TEST_F(TailsitterHeadingTest, HeadingUncertaintyGrowsThroughoutSlowDriftAndResetsOnCompassFix)
{
    EXPECT_EQ(0, debug[1]);
    EXPECT_EQ(-1, debug[3]);
    EXPECT_FALSE(imuIsHeadingValid());
    testTailsitterActive = false;
    gpsSol.groundSpeed = 1200;
    setAttitude(0);
    coast(800);
    ASSERT_TRUE(tailsitterHeadingValid(timeUs));
    ASSERT_EQ(80, debug[2]); // cruise GPS, tenths of a degree
    ASSERT_EQ(1, debug[1]);

    testTailsitterActive = true;
    gpsSol.groundSpeed = 0;
    setAttitude(90);
    testGyroDps[X] = 0.05f;
    int uncertainty = debug[2];
    for (int seconds = 1; seconds <= 120; ++seconds) {
        coast(100);
        EXPECT_EQ(2, debug[0]); // last source remains cruise GPS
        EXPECT_EQ(2, debug[1]); // propagated
        EXPECT_EQ(seconds * 10, debug[3]);
        EXPECT_GE(debug[2], uncertainty);
        EXPECT_LE(debug[2] - uncertainty, 2);
        EXPECT_EQ(2, debug[1]);
        EXPECT_TRUE(imuIsHeadingValid());
        uncertainty = debug[2];
    }
    EXPECT_NEAR_DEG(-6, 0.1f * imuControlAttitude().values.yaw, 0.3f);
    EXPECT_NEAR(243, debug[2], 1); // 8 degrees plus elapsed drift and 6 degrees of slow yaw
    imuSetTailsitterHeadingRecovery(true);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());

    testGyroDps[X] = 0;
    testCompassReady = true;
    mag.magADC = {{ -0.7f, 0.0f, -1.0f }};
    coast(100);
    EXPECT_EQ(1, debug[0]);
    EXPECT_EQ(1, debug[1]);
    EXPECT_TRUE(imuIsHeadingValid());
    EXPECT_EQ(50, debug[2]); // compass
}

TEST_F(TailsitterHeadingTest, SlowYawAndBiasAreIndistinguishableUntilAnIndependentCorrection)
{
    // Three different histories give identical measurements on the tail. A
    // rate request cannot confirm the actual response, even if the pilot is
    // deliberately turning. Gravity is invariant to rotation about earth up.
    const float trim = DEGREES_TO_RADIANS(7);
    tailsitterConfigMutable()->thrustTrimDeg = 7;
    for (float actualDps : {0.0f, 0.25f, 0.5f}) {
        imuInit();
        setAttitude(83);
        testCompassReady = true;
        mag.magADC = {{ sinf(trim), 0, -cosf(trim) }};
        coast(100);
        ASSERT_TRUE(imuIsHeadingValid());
        testCompassReady = false;
        const float biasDps = 0.5f - actualDps;
        testGyroDps[X] = cosf(trim) * (actualDps + biasDps);
        testGyroDps[Z] = sinf(trim) * (actualDps + biasDps);
        coast(3000);
        EXPECT_EQ(2, debug[1]);
        EXPECT_NEAR_DEG(-15, 0.1f * imuControlAttitude().values.yaw, 0.25f);
        EXPECT_NEAR(241, debug[2], 1); // same uncertainty for all three motion histories
        coast(3500);
        EXPECT_FALSE(imuIsHeadingValid());
        EXPECT_EQ(450, debug[2]);
        EXPECT_EQ(3, debug[1]);
        EXPECT_NEAR_DEG(-32.5f, 0.1f * imuControlAttitude().values.yaw, 0.25f);

        // Stop the turn and restore an independent field at the actual yaw.
        testGyroDps[X] = testGyroDps[Z] = 0;
        testCompassReady = true;
        const float trueYaw = -65.0f * actualDps;
        const float yaw = DEGREES_TO_RADIANS(trueYaw);
        mag.magADC = {{ sinf(trim) * cosf(yaw), sinf(yaw), -cosf(trim) * cosf(yaw) }};
        coast(30);
        EXPECT_FALSE(imuIsHeadingValid());
        coast(2400);
        ASSERT_TRUE(imuIsHeadingValid());
        EXPECT_EQ(1, debug[0]);
        EXPECT_EQ(1, debug[1]);
        EXPECT_EQ(0, debug[3]);
        EXPECT_NEAR_DEG(trueYaw, 0.1f * imuControlAttitude().values.yaw, 0.25f);
    }
}

TEST_F(TailsitterHeadingTest, ContradictoryCompassAndGyroLossRequireRequalification)
{
    armingFlags = 0;
    testCompassReady = true;
    mag.magADC = {{ -0.7f, 0.0f, -1.0f }};
    coast(100);
    ASSERT_TRUE(imuIsHeadingValid());
    armingFlags = ARMED;
    mag.magADC.z = 1.0f;
    coast(1);
    EXPECT_FALSE(imuIsHeadingValid());
    EXPECT_EQ(3, debug[1]);
    EXPECT_EQ(450, debug[2]);
    mag.magADC.z = -1.0f;
    coast(20);
    EXPECT_FALSE(imuIsHeadingValid());
    coast(40);
    ASSERT_TRUE(imuIsHeadingValid());

    testGyroOverflow = true;
    coast(2);
    testGyroOverflow = false;
    EXPECT_FALSE(imuIsHeadingValid());
    coast(60);
    ASSERT_TRUE(imuIsHeadingValid());
    timeUs += 200000;
    EXPECT_FALSE(imuIsHeadingValid());
    EXPECT_FALSE(tailsitterHeadingValid(timeUs));
    coast(2);
    EXPECT_FALSE(imuIsHeadingValid());
    EXPECT_EQ(3, debug[1]);
    coast(60);
    EXPECT_TRUE(imuIsHeadingValid());
    imuInit();
    EXPECT_FALSE(imuIsHeadingValid());
}

TEST_F(TailsitterHeadingTest, CompassDisagreementIncreasesUncertainty)
{
    testCompassReady = true;
    mag.magADC = {{ -0.7f, 0.0f, -1.0f }};
    coast(100);
    ASSERT_TRUE(imuIsHeadingValid());

    const float error = DEGREES_TO_RADIANS(30);
    mag.magADC = {{ -0.7f, sinf(error), -cosf(error) }};
    coast(1);
    EXPECT_EQ(2, debug[1]);
    EXPECT_NEAR(318, debug[2], 1);
}

TEST_F(TailsitterHeadingTest, CruiseContradictionAndDisarmDoNotCarryTrust)
{
    testTailsitterActive = false;
    gpsSol.groundSpeed = 1200;
    setAttitude(0);
    coast(800);
    ASSERT_TRUE(imuIsHeadingValid());
    gpsSol.groundCourse = 1800;
    coast(1);
    EXPECT_EQ(3, debug[1]);
    EXPECT_FALSE(imuIsHeadingValid());
    gpsSol.groundCourse = 0;
    coast(100);
    EXPECT_TRUE(imuIsHeadingValid());
    armingFlags = 0;
    coast(1);
    EXPECT_FALSE(imuIsHeadingValid());
    EXPECT_EQ(0, debug[0]);
    EXPECT_EQ(0, debug[1]);
    EXPECT_EQ(-1, debug[3]);
}

TEST_F(TailsitterHeadingTest, RecoveryAlignsToGainedVelocityWithoutChangingTilt)
{
    for (int course : {90, 190, 270}) {
        imuInit();
        gpsSol.groundSpeed = 0;
        gpsSol.groundCourse = (course + 90) % 360 * 10;
        tailsitterConfigMutable()->thrustTrimDeg = 7;
        setAttitude(83);
        coast(20);
        imuSetTailsitterHeadingRecovery(true);
        ASSERT_TRUE(imuTailsitterHeadingRecoveryActive());
        leanRight();
        for (int k = 1; k < 40 && imuTailsitterHeadingRecoveryActive(); k++) {
            gpsSol.groundSpeed = k * 20;
            coast(10);
        }
        EXPECT_TRUE(imuIsHeadingValid());
        EXPECT_EQ(3, debug[0]); // controlled lean
        EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
        EXPECT_NEAR_DEG(course, 0.1f * imuControlAttitude().values.yaw, 5.0f);
        EXPECT_NEAR(12.0f, imuControlAttitude().values.roll * 0.1f, 0.2f);
    }
}

TEST_F(TailsitterHeadingTest, ColdStartUsesTheVelocityIncrementDespiteCrossDrift)
{
    // Start the estimator at its power-up orientation. Feed only accelerometer,
    // gyro and GPS samples from here, including the lean's specific force.
    q = {{1, 0, 0, 0}};
    imuInit();
    armingFlags = 0;
    tailsitterConfigMutable()->thrustTrimDeg = 7;
    const float trim = DEGREES_TO_RADIANS(7);
    const vector3_t thrust = {{cosf(trim), 0, sinf(trim)}};
    vector3Scale(&acc.accADC, &thrust, acc.dev.acc_1G);
    coast(300);
    EXPECT_NEAR(0, imuControlAttitude().values.pitch, 2);
    EXPECT_FALSE(imuIsHeadingValid());

    // Drift south at 1 m/s while the aircraft faces north. Absolute GPS
    // track still points southeast during the commanded right lean.
    armingFlags = ARMED;
    gpsSol.groundCourse = 1800;
    gpsSol.groundSpeed = 100;
    coast(20);
    imuSetTailsitterHeadingRecovery(true);
    ASSERT_TRUE(imuTailsitterHeadingRecoveryActive());
    float eastCmS = 0;
    for (int k = 0; k < 40 && imuTailsitterHeadingRecoveryActive(); ++k) {
        const float rollRate = k < 6 ? 20.0f : 0.0f;
        testGyroDps[X] = sinf(trim) * rollRate;
        testGyroDps[Z] = -cosf(trim) * rollRate;
        const float lean = DEGREES_TO_RADIANS(k < 6 ? 2 * k + 1 : 12);
        vector3Scale(&acc.accADC, &thrust, acc.dev.acc_1G / cosf(lean));
        gpsSol.groundCourse = lrintf(RADIANS_TO_DEGREES(atan2f(eastCmS, -100.0f)) * 10.0f);
        gpsSol.groundSpeed = lrintf(hypotf(eastCmS, 100.0f));
        coast(10);
        eastCmS += G_ACCELERATION * 100.0f * tanf(lean) * 0.1f;
    }
    EXPECT_TRUE(imuIsHeadingValid());
    EXPECT_EQ(3, debug[0]);
    EXPECT_NEAR_DEG(0, 0.1f * imuControlAttitude().values.yaw, 5.0f);
    EXPECT_GT(gpsSol.groundCourse, 1000);
}

TEST_F(TailsitterHeadingTest, EdgewiseResponseIsIndependentOfSteadyEastOrWestDrift)
{
    for (float drift : {-200.0f, 200.0f}) {
        imuInit();
        setAttitude(90);
        reportVelocityCmS(drift, -60);
        coast(60);
        EXPECT_FALSE(imuIsHeadingValid());
        imuSetTailsitterHeadingRecovery(true);
        ASSERT_TRUE(imuTailsitterHeadingRecoveryActive());
        leanRight();
        for (int k = 1; k <= 22 && imuTailsitterHeadingRecoveryActive(); ++k) {
            reportVelocityCmS(drift + k * 20, -60);
            coast(10);
        }
        EXPECT_TRUE(imuIsHeadingValid());
        EXPECT_EQ(3, debug[0]);
        EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
        EXPECT_NEAR_DEG(0, 0.1f * imuControlAttitude().values.yaw, 2.0f);
    }
}

TEST_F(TailsitterHeadingTest, ElevatedDriftNeedsStableFreshAndConsistentVelocity)
{
    reportVelocityCmS(260, 0);
    coast(60);
    imuSetTailsitterHeadingRecovery(true);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    for (int i = 0; i < 8; ++i) {
        reportVelocityCmS(185 + 15 * (i % 2), 0);
        coast(10);
    }
    imuSetTailsitterHeadingRecovery(true);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());

    reportVelocityCmS(200, 0);
    coast(60);
    stubEstimate.velocity.v[ENU_E] = -200;
    imuSetTailsitterHeadingRecovery(true);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    stubEstimate.velocity.v[ENU_E] = 200;
    coast(20, false);
    imuSetTailsitterHeadingRecovery(true);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    coast(60);
    imuSetTailsitterHeadingRecovery(true);
    ASSERT_TRUE(imuTailsitterHeadingRecoveryActive());
    leanRight();
    // A slow velocity change under constant wind cannot teach a heading.
    for (int k = 1; k <= 15; ++k) {
        reportVelocityCmS(200 + k * 5, 0);
        coast(10);
    }
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    EXPECT_FALSE(imuIsHeadingValid());
}

TEST_F(TailsitterHeadingTest, ChangingDirectionDuringDriftRecoveryRejectsTheObservation)
{
    reportVelocityCmS(-200, 0);
    coast(60);
    imuSetTailsitterHeadingRecovery(true);
    ASSERT_TRUE(imuTailsitterHeadingRecoveryActive());
    leanRight();
    for (int k = 1; k <= 6; ++k) {
        reportVelocityCmS(-200 + k * 20, 0);
        coast(10);
    }
    ASSERT_TRUE(imuTailsitterHeadingRecoveryActive());
    reportVelocityCmS(-80, 60);
    coast(10);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    EXPECT_FALSE(imuIsHeadingValid());
}

TEST_F(TailsitterHeadingTest, RecoveryRequiresFreshFixClearanceAndBoundedTravel)
{
    stubEstimate.position.v[ENU_U] = 950;
    imuSetTailsitterHeadingRecovery(true);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    stubEstimate.position.v[ENU_U] = 1200;
    gpsSol.groundSpeed = 300;
    imuSetTailsitterHeadingRecovery(true);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    gpsSol.groundSpeed = 0;
    imuSetTailsitterHeadingRecovery(true);
    ASSERT_TRUE(imuTailsitterHeadingRecoveryActive());
    stubEstimate.position.v[ENU_E] += 3100;
    coast(2);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    imuSetTailsitterHeadingRecovery(true);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());

    imuSetTailsitterHeadingRecovery(false);
    imuSetTailsitterHeadingRecovery(true);
    ASSERT_TRUE(imuTailsitterHeadingRecoveryActive());
    coast(60, false);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    EXPECT_FALSE(imuIsHeadingValid());
}

TEST_F(TailsitterHeadingTest, HoverCanRecoverAfterCruiseHeadingExpires)
{
    testTailsitterActive = false;
    setAttitude(0);
    gpsSol.groundSpeed = 1200;
    coast(800);
    ASSERT_TRUE(imuIsHeadingValid());

    testTailsitterActive = true;
    setAttitude(90);
    gpsSol.groundSpeed = 0;
    testGyroDps[X] = 0.5f;
    coast(6000);
    ASSERT_FALSE(imuIsHeadingValid());
    EXPECT_NEAR_DEG(-30, 0.1f * imuControlAttitude().values.yaw, 0.2f);

    testGyroDps[X] = 0;
    imuSetTailsitterHeadingRecovery(true);
    ASSERT_TRUE(imuTailsitterHeadingRecoveryActive());
    gpsSol.groundCourse = 900;
    leanRight();
    for (int k = 1; k < 40 && imuTailsitterHeadingRecoveryActive(); k++) {
        gpsSol.groundSpeed = k * 20;
        coast(10);
    }
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    EXPECT_TRUE(imuIsHeadingValid());
    EXPECT_EQ(3, debug[0]);
    EXPECT_NEAR_DEG(0, 0.1f * imuControlAttitude().values.yaw, 5.0f);
}

TEST_F(TailsitterHeadingTest, ReleasingPitchDuringRightLeanRejectsTheMixedAcceleration)
{
    setAttitude(67);
    imuSetTailsitterHeadingRecovery(true);
    ASSERT_TRUE(imuTailsitterHeadingRecoveryActive());
    EXPECT_NEAR(23.0f, imuTailsitterHeadingRecoveryPitchDeg(), 0.2f);
    setAttitude(90);
    leanRight();
    gpsSol.groundCourse = 1100;
    for (int k = 1; k < 30; ++k) {
        gpsSol.groundSpeed = k * 20;
        coast(10);
    }
    EXPECT_FALSE(imuIsHeadingValid());
}

TEST_F(TailsitterHeadingTest, ForwardLeanCannotQualifyAnEdgewiseManeuver)
{
    imuSetTailsitterHeadingRecovery(true);
    setAttitude(78);
    gpsSol.groundCourse = 900;
    for (int k = 1; k < 30; ++k) {
        gpsSol.groundSpeed = k * 20;
        coast(10);
    }
    EXPECT_FALSE(imuIsHeadingValid());
    EXPECT_TRUE(imuTailsitterHeadingRecoveryActive());
}

TEST_F(TailsitterHeadingTest, StationaryRecoveryTimesOutAndLatches)
{
    imuSetTailsitterHeadingRecovery(true);
    coast(799);
    EXPECT_TRUE(imuTailsitterHeadingRecoveryActive());
    coast(1);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    imuSetTailsitterHeadingRecovery(true);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    EXPECT_FALSE(imuIsHeadingValid());
}

TEST_F(TailsitterHeadingTest, SuddenVelocityJumpCannotQualify)
{
    imuSetTailsitterHeadingRecovery(true);
    ASSERT_TRUE(imuTailsitterHeadingRecoveryActive());
    coast(400);
    gpsSol.groundSpeed = 450;
    coast(1);
    EXPECT_FALSE(imuTailsitterHeadingRecoveryActive());
    EXPECT_FALSE(imuIsHeadingValid());
}
#endif
