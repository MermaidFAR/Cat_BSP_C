#include "bsp_bmi088.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

uint64_t test_now_us = 10000;
unsigned interrupt_mask = 0;
const float GRAVITY_ACCELERATION = 9.8015f;

Struct_SPI_Manage_Object SPI2_Manage_Object = {0};

bool BMI088_Accel_Init(Struct_BMI088_Accel *self, bool heater_enable)
{
    BMI088_Accel_Set_Heater_Enable(self, heater_enable);
    return true;
}

bool BMI088_Gyro_Init(Struct_BMI088_Gyro *self)
{
    (void) self;
    return true;
}

static Struct_BMI088_Gyro_Sample next_gyro_sample = {0};
static bool next_gyro_ready = false;

bool BMI088_Gyro_Pop_Sample(Struct_BMI088_Gyro *self, Struct_BMI088_Gyro_Sample *sample)
{
    (void) self;
    if (!next_gyro_ready)
    {
        return false;
    }
    *sample = next_gyro_sample;
    next_gyro_ready = false;
    return true;
}

static void expect(bool condition, const char *message)
{
    if (!condition)
    {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}

static bool near_f(float actual, float expected, float tol)
{
    return isfinite(actual) && fabsf(actual - expected) <= tol;
}

static void Start_For_Test(Struct_BMI088 *imu, bool heater_enable)
{
    expect(BMI088_Init(imu), "BMI088 initialization failed");
    BMI088_Accel_Set_Heater_Enable(&imu->BMI088_Accel, heater_enable);
}

static float Raw_VQF_Yaw(const Struct_BMI088 *imu)
{
    return Quaternion_To_Euler(Filter_VQF_Get_Quaternion_6D(&imu->Filter_VQF)).Data[0];
}

static void Step(Struct_BMI088 *imu, uint64_t timestamp_us, Struct_Vec3_f32 raw_gyro,
                 Struct_Vec3_f32 raw_accel, bool fuse_accel, bool gyro_valid)
{
    test_now_us = timestamp_us;
    next_gyro_sample = (Struct_BMI088_Gyro_Sample){.Timestamp_Us = timestamp_us, .Valid = gyro_valid};
    memcpy(next_gyro_sample.Gyro_Rad_S, raw_gyro.Data, sizeof(raw_gyro.Data));
    next_gyro_ready = true;
    imu->Vector_Pending_Accel = raw_accel;
    imu->Pending_Accel_Timestamp = fuse_accel ? timestamp_us : timestamp_us + 1000;
    imu->Pending_Accel_Valid = true;
    imu->Accel_Observation_Pending = true;
    BMI088_Calculate(imu);
}

/* Construct the test motion independently of the quaternion implementation under test. */
static Struct_Mat3_f32 euler_matrix(float yaw, float pitch, float roll)
{
    const float cy = cosf(yaw), sy = sinf(yaw), cp = cosf(pitch), sp = sinf(pitch), cr = cosf(roll), sr = sinf(roll);
    return (Struct_Mat3_f32){{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
                              sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
                              -sp, cp * sr, cp * cr}};
}

static Struct_Mat3_f32 transpose(Struct_Mat3_f32 m)
{
    Struct_Mat3_f32 t;
    for (size_t i = 0; i < 3; ++i)
        for (size_t j = 0; j < 3; ++j)
            t.Data[3 * i + j] = m.Data[3 * j + i];
    return t;
}

static Struct_Vec3_f32 subtract_offset(Struct_Vec3_f32 v, const float offset[3])
{
    for (size_t i = 0; i < 3; ++i)
        v.Data[i] -= offset[i];
    return v;
}
static void test_default_identity(void)
{
    Struct_BMI088 imu = {0};
    const Struct_Mat3_f32 mount = BMI088_Get_Mount_Rotation(&imu);
    const Struct_Vec3_f32 gyro_offset = BMI088_Get_Fixed_Gyro_Offset(&imu);
    for (uint32_t r = 0; r < 3; r++)
    {
        expect(near_f(gyro_offset.Data[r], 0.0f, 1.0e-7f), "default gyro offset must be zero");
        for (uint32_t c = 0; c < 3; c++)
        {
            const float expected = r == c ? 1.0f : 0.0f;
            expect(near_f(mount.Data[3 * r + c], expected, 1.0e-7f), "default mount rotation must be identity");
            expect(near_f(BMI088_Get_Calibration(&imu).Accel_Affine[r * 3 + c], expected, 1.0e-7f),
                   "default accel affine must be identity");
        }
        expect(near_f(BMI088_Get_Calibration(&imu).Accel_Bias_G[r], 0.0f, 1.0e-7f),
               "default accel bias must be zero");
    }

    // Even with heater enabled, default calibration must not distort flat upright gravity.
    Start_For_Test(&imu, true);
    expect(imu.VQF_Config.Gyro_D_T == 0.0005f && imu.Accel_Interval_Us == 4000U &&
               imu.VQF_Config.Parameter.Motion_Bias_Estimation_Enable && imu.VQF_Config.Parameter.Rest_Bias_Estimation_Enable,
           "zero instance must load the multi-rate VQF defaults");
    Step(&imu, 1000, Vec3_Create(0.0f, 0.0f, 0.0f), Vec3_Create(0.0f, 0.0f, GRAVITY_ACCELERATION), true, true);

    const Struct_Vec3_f32 euler = BMI088_Get_Euler_Angle(&imu);
    const Struct_Vec3_f32 accel_body = BMI088_Get_Accel_Body(&imu);
    expect(near_f(BMI088_Get_Accel_Norm(&imu), GRAVITY_ACCELERATION, 1.0e-4f), "upright accel norm distorted");
    expect(near_f(euler.Data[0], 0.0f, 1.0e-4f), "upright yaw must be 0");
    expect(near_f(euler.Data[1], 0.0f, 1.0e-4f), "upright pitch must be 0");
    expect(near_f(euler.Data[2], 0.0f, 1.0e-4f), "upright roll must be 0");
    expect(near_f(accel_body.Data[0], 0.0f, 1.0e-4f) &&
               near_f(accel_body.Data[1], 0.0f, 1.0e-4f) &&
               near_f(accel_body.Data[2], 0.0f, 1.0e-4f),
           "stationary linear accel must be zero");

    // Upside-down raw gravity must also preserve exact 1g norm and zero pitch without fixed roll bias.
    Struct_BMI088 inverted = {0};
    Start_For_Test(&inverted, true);
    Step(&inverted, 1000, Vec3_Create(0.0f, 0.0f, 0.0f), Vec3_Create(0.0f, 0.0f, -GRAVITY_ACCELERATION), true, true);
    const Struct_Vec3_f32 inv_euler = BMI088_Get_Euler_Angle(&inverted);
    expect(near_f(BMI088_Get_Accel_Norm(&inverted), GRAVITY_ACCELERATION, 1.0e-4f), "inverted accel norm distorted");
    expect(near_f(inv_euler.Data[1], 0.0f, 1.0e-4f), "inverted pitch must be 0");
    expect(near_f(fabsf(inv_euler.Data[2]), PI, 1.0e-4f), "inverted roll must be +-pi");
}

static void test_calibration_independent_of_heater(void)
{
    Struct_BMI088 imu = {0};
    Struct_BMI088_Calibration cal;
    BMI088_Calibration_Default(&cal);
    cal.Accel_Affine[0] = 1.02f;
    cal.Accel_Affine[4] = 0.98f;
    cal.Accel_Affine[8] = 1.01f;
    cal.Accel_Bias_G[0] = -0.02f;
    cal.Accel_Bias_G[1] = 0.01f;
    cal.Accel_Bias_G[2] = -0.01f;
    cal.Gyro_Zero_Offset[0] = -0.01f;
    cal.Gyro_Zero_Offset[1] = 0.02f;
    cal.Gyro_Zero_Offset[2] = -0.03f;
    expect(BMI088_Set_Calibration(&imu, &cal), "valid calibration should be accepted");

    // Heater disabled: calibration must still take effect.
    Start_For_Test(&imu, false);
    const Struct_Vec3_f32 raw_accel = Vec3_Create(
        0.02f / 1.02f * GRAVITY_ACCELERATION,
        -0.01f / 0.98f * GRAVITY_ACCELERATION,
        (1.0f + 0.01f) / 1.01f * GRAVITY_ACCELERATION);
    const Struct_Vec3_f32 raw_gyro = Vec3_Create(0.01f, -0.02f, 0.03f);
    Step(&imu, 1000, raw_gyro, raw_accel, true, true);

    const Struct_Vec3_f32 accel_out = BMI088_Get_Original_Accel(&imu);
    const Struct_Vec3_f32 gyro_out = BMI088_Get_Fixed_Corrected_Gyro(&imu);
    expect(near_f(accel_out.Data[0], 0.0f, 1.0e-4f), "calibrated accel x mismatch");
    expect(near_f(accel_out.Data[1], 0.0f, 1.0e-4f), "calibrated accel y mismatch");
    expect(near_f(accel_out.Data[2], GRAVITY_ACCELERATION, 1.0e-4f), "calibrated accel z mismatch");
    expect(near_f(gyro_out.Data[0], 0.0f, 1.0e-6f) &&
               near_f(gyro_out.Data[1], 0.0f, 1.0e-6f) &&
               near_f(gyro_out.Data[2], 0.0f, 1.0e-6f),
           "calibrated gyro mismatch");

    // Invalid gyro frame must not receive zero offset addition.
    Step(&imu, 1500, Vec3_Create(40.0f, 0.0f, 0.0f), raw_accel, false, false);
    expect(near_f(BMI088_Get_Fixed_Corrected_Gyro(&imu).Data[0], 40.0f, 1.0e-5f),
           "invalid gyro frame should not add offset");
}

static void test_mount_rotation_upside_down(void)
{
    Struct_BMI088 imu = {0};
    const Struct_Mat3_f32 flip_x_180 = {{1.0f, 0.0f, 0.0f,
                                         0.0f, -1.0f, 0.0f,
                                         0.0f, 0.0f, -1.0f}};
    expect(BMI088_Set_Mount_Rotation(&imu, &flip_x_180),
           "180-deg X mount rotation should be accepted");

    Struct_BMI088_VQF_Config vqf_cfg;
    BMI088_VQF_Config_Default(&vqf_cfg);
    vqf_cfg.Parameter.Motion_Bias_Estimation_Enable = false;
    vqf_cfg.Parameter.Rest_Bias_Estimation_Enable = false;
    BMI088_Set_VQF_Config(&imu, &vqf_cfg);
    Start_For_Test(&imu, false);

    // Physical board is mounted upside down: level robot measures (0, 0, -g) in sensor frame.
    // Slightly tilted sensor residual (-0.1, +0.2, -9.8) would cause non-zero yaw without R_mount;
    // with R_mount, body gravity is (-0.1, -0.2, +9.8) -> near-zero yaw!
    const Struct_Vec3_f32 sensor_accel = Vec3_Create(0.0f, 0.0f, -GRAVITY_ACCELERATION);
    Step(&imu, 1000, Vec3_Create(0.0f, 0.0f, 0.0f), sensor_accel, true, true);
    Struct_Vec3_f32 euler = BMI088_Get_Euler_Angle(&imu);
    expect(near_f(euler.Data[0], 0.0f, 1.0e-4f), "mounted upside-down reset yaw must be 0");
    expect(near_f(euler.Data[1], 0.0f, 1.0e-4f), "mounted upside-down pitch must be 0");
    expect(near_f(euler.Data[2], 0.0f, 1.0e-4f), "mounted upside-down roll must be 0");

    // Robot rotates CCW around body +Z at +0.5 rad/s -> upside-down sensor sees -0.5 rad/s on sensor Z.
    uint64_t t_us = 1000;
    for (uint32_t i = 0; i < 100; i++)
    {
        t_us += 500;
        Step(&imu, t_us, Vec3_Create(0.0f, 0.0f, -0.5f), sensor_accel, (i % 8) == 7, true);
    }
    euler = BMI088_Get_Euler_Angle(&imu);
    expect(near_f(euler.Data[0], 0.025f, 1.0e-3f), "mounted upside-down yaw integration sign/magnitude wrong");
    expect(near_f(euler.Data[1], 0.0f, 1.0e-4f), "mounted upside-down pitch drifted during pure yaw");
    expect(near_f(euler.Data[2], 0.0f, 1.0e-4f), "mounted upside-down roll drifted during pure yaw");
}

static void test_mount_rotation_tilted_dynamic(void)
{
    // Arbitrary 3D mounting rotation R_mount (sensor -> body) plus sensor-frame calibration.
    const Struct_Mat3_f32 r_mount =
        euler_matrix(0.52f, -0.35f, 0.26f);
    const Struct_Mat3_f32 r_mount_t = transpose(r_mount);

    Struct_BMI088_Calibration cal;
    BMI088_Calibration_Default(&cal);
    cal.Accel_Affine[0] = 1.01f;
    cal.Accel_Affine[4] = 0.99f;
    cal.Accel_Affine[8] = 1.02f;
    cal.Accel_Bias_G[0] = 0.015f;
    cal.Accel_Bias_G[1] = -0.01f;
    cal.Accel_Bias_G[2] = 0.005f;
    cal.Gyro_Zero_Offset[0] = -0.02f;
    cal.Gyro_Zero_Offset[1] = 0.01f;
    cal.Gyro_Zero_Offset[2] = 0.015f;

    Struct_BMI088_VQF_Config vqf_cfg;
    BMI088_VQF_Config_Default(&vqf_cfg);
    vqf_cfg.Parameter.Motion_Bias_Estimation_Enable = false;
    vqf_cfg.Parameter.Rest_Bias_Estimation_Enable = false;

    // Verify both configuration orders (Calibration then Mount, Mount then Calibration) match.
    Struct_BMI088 imu_a = {0};
    Struct_BMI088 imu_b = {0};
    BMI088_Set_VQF_Config(&imu_a, &vqf_cfg);
    BMI088_Set_VQF_Config(&imu_b, &vqf_cfg);
    expect(BMI088_Set_Calibration(&imu_a, &cal), "imu_a Set_Calibration failed");
    expect(BMI088_Set_Mount_Rotation(&imu_a, &r_mount), "imu_a Set_Mount_Rotation failed");
    expect(BMI088_Set_Mount_Rotation(&imu_b, &r_mount), "imu_b Set_Mount_Rotation failed");
    expect(BMI088_Set_Calibration(&imu_b, &cal), "imu_b Set_Calibration failed");
    Start_For_Test(&imu_a, false);
    Start_For_Test(&imu_b, false);

    // Pure body-frame pitch rotation at +0.5 rad/s for 0.5 s (final pitch = +0.25 rad, roll = 0, yaw = 0).
    const Struct_Vec3_f32 omega_body = Vec3_Create(0.0f, 0.5f, 0.0f);
    const Struct_Vec3_f32 omega_sensor_true = Mat3_Mul_Vector(r_mount_t, omega_body);
    const Struct_Vec3_f32 raw_gyro =
        subtract_offset(omega_sensor_true, cal.Gyro_Zero_Offset);

    uint64_t t_us = 1000;
    for (uint32_t step = 0; step <= 1000; step++)
    {
        const float pitch = 0.5f * ((float) step * 0.0005f);
        const Struct_Mat3_f32 r_wb =
            euler_matrix(0.0f, pitch, 0.0f);
        const Struct_Vec3_f32 g_body =
            Mat3_Mul_Vector(transpose(r_wb), Vec3_Create(0.0f, 0.0f, GRAVITY_ACCELERATION));
        const Struct_Vec3_f32 g_sensor_cal = Mat3_Mul_Vector(r_mount_t, g_body);
        const Struct_Vec3_f32 raw_accel = Vec3_Create(
            (g_sensor_cal.Data[0] - cal.Accel_Bias_G[0] * GRAVITY_ACCELERATION) / cal.Accel_Affine[0],
            (g_sensor_cal.Data[1] - cal.Accel_Bias_G[1] * GRAVITY_ACCELERATION) / cal.Accel_Affine[4],
            (g_sensor_cal.Data[2] - cal.Accel_Bias_G[2] * GRAVITY_ACCELERATION) / cal.Accel_Affine[8]);

        const bool fuse_accel = (step % 8) == 0;
        const Struct_Vec3_f32 step_gyro = step == 0 ? (subtract_offset(Vec3_Create(0.0f, 0.0f, 0.0f), cal.Gyro_Zero_Offset)) : raw_gyro;
        Step(&imu_a, t_us, step_gyro, raw_accel, fuse_accel, true);
        Step(&imu_b, t_us, step_gyro, raw_accel, fuse_accel, true);
        t_us += 500;
    }

    const Struct_Vec3_f32 euler_a = BMI088_Get_Euler_Angle(&imu_a);
    const Struct_Vec3_f32 euler_b = BMI088_Get_Euler_Angle(&imu_b);
    const Struct_Vec3_f32 accel_body = BMI088_Get_Accel_Body(&imu_a);
    expect(near_f(euler_a.Data[0], 0.0f, 2.0e-3f), "tilted mount caused yaw coupling");
    expect(near_f(euler_a.Data[1], 0.25f, 2.0e-3f), "tilted mount pitch tracking wrong");
    expect(near_f(euler_a.Data[2], 0.0f, 2.0e-3f), "tilted mount caused roll coupling");
    expect(near_f(euler_a.Data[0], euler_b.Data[0], 1.0e-6f) &&
               near_f(euler_a.Data[1], euler_b.Data[1], 1.0e-6f) &&
               near_f(euler_a.Data[2], euler_b.Data[2], 1.0e-6f),
           "configuration order must not affect attitude output");
    expect(near_f(accel_body.Data[0], 0.0f, 2.0e-2f) &&
               near_f(accel_body.Data[1], 0.0f, 2.0e-2f) &&
               near_f(accel_body.Data[2], 0.0f, 2.0e-2f),
           "body linear acceleration residual should be near zero");
}

static void test_api_validation(void)
{
    Struct_BMI088 imu = {0};

    // Reject reflection (det = -1, left-handed single-axis flip).
    const Struct_Mat3_f32 reflection = {{1.0f, 0.0f, 0.0f,
                                         0.0f, 1.0f, 0.0f,
                                         0.0f, 0.0f, -1.0f}};
    expect(!BMI088_Set_Mount_Rotation(&imu, &reflection),
           "reflection matrix must be rejected");

    // Reject non-orthogonal / scaled matrix (including legacy 0.9845 det matrix).
    const Struct_Mat3_f32 non_ortho = {{2.0f, 0.0f, 0.0f,
                                        0.0f, 1.0f, 0.0f,
                                        0.0f, 0.0f, 1.0f}};
    expect(!BMI088_Set_Mount_Rotation(&imu, &non_ortho),
           "scaled matrix must be rejected");

    const Struct_Mat3_f32 sheared = {{1.0f, 0.1f, 0.0f,
                                      0.0f, 1.0f, 0.0f,
                                      0.0f, 0.0f, 1.0f}};
    expect(!BMI088_Set_Mount_Rotation(&imu, &sheared),
           "sheared matrix with det=1 must be rejected");

    Struct_Mat3_f32 nan_mat = {{NAN, 0.0f, 0.0f,
                                0.0f, 1.0f, 0.0f,
                                0.0f, 0.0f, 1.0f}};
    expect(!BMI088_Set_Mount_Rotation(&imu, &nan_mat),
           "NaN mount rotation must be rejected");

    // Reject singular, reflected, or NaN calibration.
    Struct_BMI088_Calibration bad_cal;
    BMI088_Calibration_Default(&bad_cal);
    bad_cal.Accel_Affine[0] = 0.0f;
    expect(!BMI088_Set_Calibration(&imu, &bad_cal), "singular accel affine must be rejected");

    BMI088_Calibration_Default(&bad_cal);
    bad_cal.Accel_Affine[8] = -1.0f;
    expect(!BMI088_Set_Calibration(&imu, &bad_cal), "reflected accel affine must be rejected");

    BMI088_Calibration_Default(&bad_cal);
    bad_cal.Gyro_Zero_Offset[2] = INFINITY;
    expect(!BMI088_Set_Calibration(&imu, &bad_cal), "Inf gyro offset must be rejected");

    // Valid setting followed by post-Init rejection must preserve previous valid state.
    const Struct_Mat3_f32 rot_z_90 = {{0.0f, -1.0f, 0.0f,
                                       1.0f, 0.0f, 0.0f,
                                       0.0f, 0.0f, 1.0f}};
    expect(BMI088_Set_Mount_Rotation(&imu, &rot_z_90),
           "valid Z 90-deg mount rotation should be accepted");

    Struct_BMI088_Calibration good_cal;
    BMI088_Calibration_Default(&good_cal);
    good_cal.Gyro_Zero_Offset[0] = 0.005f;
    expect(BMI088_Set_Calibration(&imu, &good_cal), "valid calibration should be accepted");

    Start_For_Test(&imu, false);
    const Struct_Mat3_f32 identity = Mat3_Identity();
    expect(!BMI088_Set_Mount_Rotation(&imu, &identity),
           "Set_Mount_Rotation after Init must be rejected");
    BMI088_Calibration_Default(&good_cal);
    expect(!BMI088_Set_Calibration(&imu, &good_cal),
           "Set_Calibration after Init must be rejected");
    expect(near_f(BMI088_Get_Mount_Rotation(&imu).Data[3], 1.0f, 1.0e-6f),
           "rejected Set_Mount_Rotation overwrote previous matrix");
    expect(near_f(BMI088_Get_Fixed_Gyro_Offset(&imu).Data[0], 0.005f, 1.0e-6f),
           "rejected Set_Calibration overwrote previous calibration");
}

static Struct_Vec3_f32 inverted_tilted_accel(void)
{
    const float tilt = 2.0f * PI / 180.0f;
    const float diagonal = sinf(tilt) * cosf(0.25f * PI) * GRAVITY_ACCELERATION;
    return Vec3_Create(diagonal, diagonal, -cosf(tilt) * GRAVITY_ACCELERATION);
}

static void test_raw_yaw_after_init(void)
{
    Struct_BMI088 imu = {0};
    Start_For_Test(&imu, false);
    Step(&imu, 1000, Vec3_Create(0.0f, 0.0f, 0.0f), inverted_tilted_accel(), true, true);
    const float yaw = BMI088_Get_Euler_Angle(&imu).Data[0];
    expect(near_f(yaw, -0.5f * PI, 1.0e-2f), "tilted inverted startup heading must be near -90 degrees");
    expect(near_f(yaw, Raw_VQF_Yaw(&imu), 1.0e-6f), "initial heading differs from raw VQF");
    expect(near_f(Vec3_Norm(BMI088_Get_Accel_Body(&imu)), 0.0f, 1.0e-3f), "stationary gravity must cancel");
    printf("initial yaw %.6f deg\n", yaw * 180.0f / PI);

    Struct_BMI088 gimbal = {0};
    Start_For_Test(&gimbal, false);
    Step(&gimbal, 1000, Vec3_Create(0.0f, 0.0f, 0.0f), Vec3_Create(-GRAVITY_ACCELERATION, 0.0f, 0.0f), true, true);
    expect(isfinite(Quaternion_Norm(BMI088_Get_Quaternion(&gimbal))) && Vec3_Is_Finite(BMI088_Get_Euler_Angle(&gimbal)),
           "gimbal-lock startup produced non-finite attitude");
}

static void test_raw_yaw_after_timeout_reset(void)
{
    Struct_BMI088 imu = {0};
    Start_For_Test(&imu, false);
    const Struct_Vec3_f32 accel = inverted_tilted_accel();
    const Struct_Vec3_f32 still = Vec3_Create(0.0f, 0.0f, 0.0f);
    uint64_t t_us = 1000;
    Step(&imu, t_us, still, accel, true, true);
    const float initial_yaw = BMI088_Get_Euler_Angle(&imu).Data[0];
    for (uint32_t i = 0; i < 100; i++)
    {
        t_us += 500;
        Step(&imu, t_us, Vec3_Create(0.0f, 0.0f, -0.5f), accel, false, true);
    }
    const float moving_yaw = BMI088_Get_Euler_Angle(&imu).Data[0];
    expect(near_f(moving_yaw - initial_yaw, 0.025f, 1.0e-3f), "expected gyro integration before reset");
    expect(BMI088_Get_VQF_Reset_Counter(&imu) == 0, "unexpected reset before the gap");

    Step(&imu, t_us + 200000, still, accel, true, true);
    const float reset_yaw = BMI088_Get_Euler_Angle(&imu).Data[0];
    expect(BMI088_Get_VQF_Reset_Counter(&imu) == 1, "200 ms gap must trigger one VQF reset");
    expect(near_f(reset_yaw, -0.5f * PI, 1.0e-2f), "tilted inverted reset heading must be near -90 degrees");
    expect(near_f(reset_yaw, initial_yaw, 1.0e-6f), "VQF reset must discard the integrated rotation");
    expect(near_f(reset_yaw, Raw_VQF_Yaw(&imu), 1.0e-6f), "heading after timeout differs from raw VQF");
    printf("yaw before gap %.6f deg, after reset %.6f deg\n", moving_yaw * 180.0f / PI, reset_yaw * 180.0f / PI);
}

int main(int argc, char **argv)
{
    expect(argc == 2, "expected test scenario name");
    if (strcmp(argv[1], "default_identity") == 0)
    {
        test_default_identity();
    }
    else if (strcmp(argv[1], "calibration_independent_of_heater") == 0)
    {
        test_calibration_independent_of_heater();
    }
    else if (strcmp(argv[1], "mount_rotation_upside_down") == 0)
    {
        test_mount_rotation_upside_down();
    }
    else if (strcmp(argv[1], "mount_rotation_tilted_dynamic") == 0)
    {
        test_mount_rotation_tilted_dynamic();
    }
    else if (strcmp(argv[1], "api_validation") == 0)
    {
        test_api_validation();
    }
    else if (strcmp(argv[1], "raw_yaw_after_init") == 0)
    {
        test_raw_yaw_after_init();
    }
    else if (strcmp(argv[1], "raw_yaw_after_timeout_reset") == 0)
    {
        test_raw_yaw_after_timeout_reset();
    }
    else
    {
        fprintf(stderr, "unknown scenario: %s\n", argv[1]);
        return 1;
    }
    return 0;
}
