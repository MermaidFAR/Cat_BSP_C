#include "checks.h"
#include "alg_filter_vqf.h"

typedef Struct_Vec3_f32 Vector;

static Vector vector(float x, float y, float z)
{
    return Vec3_Create(x, y, z);
}

static void stationary()
{
    Struct_Filter_VQF filter;
    Struct_VQF_Parameter parameter;
    VQF_Parameter_Default(&parameter);
    Filter_VQF_Init(&filter, &parameter, 0.01f, 0.01f);
    const Vector bias = vector(0.003f, -0.006f, 0.009f);
    const Vector gravity = vector(0.0f, 0.0f, 9.81f);
    float worst_norm_error = 0.0f;
    for (int i = 0; i < 4000; i++)
    {
        Filter_VQF_Update_Gyro(&filter, bias);
        Filter_VQF_Update_Accel(&filter, gravity);
        const float error = fabsf(Quaternion_Norm(Filter_VQF_Get_Quaternion_6D(&filter)) - 1.0f);
        check(isfinite(error), "finite quaternion");
        worst_norm_error = fmaxf(worst_norm_error, error);
        if (i == 99)
        {
            check(!Filter_VQF_Get_Rest_Detected(&filter), "rest dwell time");
        }
    }
    check(Filter_VQF_Get_Rest_Detected(&filter), "rest detected after sufficient time");
    const Vector estimate = Filter_VQF_Get_Bias_Estimate(&filter);
    for (int i = 0; i < 3; i++)
    {
        close_to(estimate.Data[i], bias.Data[i], 0.0002f, "static bias convergence");
    }
    close_to(worst_norm_error, 0.0f, 2.0e-6f, "unit quaternion invariant");
    printf("40 s static bias [%.7f, %.7f, %.7f] rad/s, max norm error %.3g\n",
           estimate.Data[0], estimate.Data[1], estimate.Data[2], worst_norm_error);
    Filter_VQF_Update_Gyro(&filter, vector(2.0f, 0.0f, 0.0f));
    check(!Filter_VQF_Get_Rest_Detected(&filter), "angular step clears rest");
    Filter_VQF_Reset(&filter);
    check(!Filter_VQF_Get_Rest_Detected(&filter), "reset clears stationary flag");
    close_to(Vec3_Norm(Filter_VQF_Get_Bias_Estimate(&filter)), 0.0f, 0.0f, "reset clears bias");
    close_to(Filter_VQF_Get_Quaternion_6D(&filter).Data[0], 1.0f, 0.0f, "reset begins upright");
}

static void tilt()
{
    Struct_Filter_VQF filter;
    Struct_VQF_Parameter parameter;
    VQF_Parameter_Default(&parameter);
    parameter.Tau_Accel = 0.3f;
    parameter.Rest_Bias_Estimation_Enable = false;
    parameter.Motion_Bias_Estimation_Enable = false;
    Filter_VQF_Init(&filter, &parameter, 0.01f, 0.01f);
    const Vector gravity = vector(0.0f, 0.0f, 9.81f);
    const float angle = PI / 6.0f;
    const Vector tilted = vector(0.0f, 9.81f * sinf(angle), 9.81f * cosf(angle));
    for (int i = 0; i < 100; i++)
    {
        Filter_VQF_Update_Accel(&filter, gravity);
    }
    Filter_VQF_Update_Accel(&filter, tilted);
    check(fabsf(Filter_VQF_Get_Quaternion_6D(&filter).Data[1]) < 0.01f, "low pass attenuates first tilt sample");
    for (int i = 0; i < 400; i++)
    {
        Filter_VQF_Update_Accel(&filter, tilted);
    }
    const Struct_Quaternion_f32 before = Filter_VQF_Get_Quaternion_6D(&filter);
    const Vector earth = Quaternion_Rotate_Vector(before, tilted);
    close_to(earth.Data[1], 0.0f, 0.005f, "tilt tracking removes lateral gravity");
    close_to(earth.Data[2], 9.81f, 0.005f, "tilt tracking aligns with earth vertical");
    close_to(before.Data[1], sinf(angle / 2.0f), 0.001f, "steady 30 degree roll");
    Filter_VQF_Update_Accel(&filter, vector(0.0f, 0.0f, 0.0f));
    Filter_VQF_Update_Accel(&filter, vector(NAN, 0.0f, 1.0f));
    Filter_VQF_Update_Gyro(&filter, vector(0.0f, INFINITY, 0.0f));
    const Struct_Quaternion_f32 after = Filter_VQF_Get_Quaternion_6D(&filter);
    for (int i = 0; i < 4; i++)
    {
        close_to(after.Data[i], before.Data[i], 0.0f, "zero acceleration and invalid samples leave orientation unchanged");
    }
    printf("30 degree tilt: qx %.7f, earth lateral acceleration %.7f m/s2\n", before.Data[1], earth.Data[1]);

    Filter_VQF_Init(&filter, &parameter, -1.0f, 0.0f);
    Filter_VQF_Update_Gyro(&filter, vector(1.0f, 0.0f, 0.0f));
    close_to(Filter_VQF_Get_Quaternion_3D(&filter).Data[1], sinf(0.00025f), 1.0e-8f, "nonpositive interval fallback");
}

static void small_filtered_gravity()
{
    Struct_Filter_VQF filter;
    Struct_VQF_Parameter parameter;
    VQF_Parameter_Default(&parameter);
    parameter.Motion_Bias_Estimation_Enable = false;
    parameter.Rest_Bias_Estimation_Enable = false;
    Filter_VQF_Init(&filter, &parameter, 0.01f, 0.01f);
    Filter_VQF_Update_Accel(&filter, vector(0.0f, 0.000001f, 9.81f));
    Filter_VQF_Update_Accel(&filter, vector(0.0f, 0.0f, -9.81f));
    close_to(Filter_VQF_Get_Quaternion_6D(&filter).Data[1], sqrtf(0.5f), 1.0e-5f,
             "mean norm 5e-7 still has a valid unit direction");
}

static void cancelled_gravity()
{
    Struct_Filter_VQF filter;
    Struct_VQF_Parameter parameter;
    VQF_Parameter_Default(&parameter);
    Filter_VQF_Init(&filter, &parameter, 0.01f, 0.01f);
    Filter_VQF_Update_Accel(&filter, vector(0.0f, 0.0f, 9.81f));
    Filter_VQF_Update_Accel(&filter, vector(0.0f, 0.0f, -9.81f));
    const Struct_Quaternion_f32 q = Filter_VQF_Get_Quaternion_6D(&filter);
    close_to(fabsf(q.Data[0]), 1.0f, 0.0f, "zero mean has no direction for tilt correction");
    check(Vec3_Is_Finite(Filter_VQF_Get_Bias_Estimate(&filter)), "zero-mean observation must preserve finite gyro bias");
    check(isfinite(Filter_VQF_Get_Last_Accel_Correction_Rate(&filter)), "no nonfinite correction rate");
    Filter_VQF_Update_Accel(&filter, vector(0.0f, 0.0f, 9.81f));
    close_to(fabsf(Filter_VQF_Get_Quaternion_6D(&filter).Data[0]), 1.0f, 1.0e-5f, "next observation recovers");
}

static void quaternion_division()
{
    const Struct_Quaternion_f32 zero = Quaternion_Create(0.0f, 0.0f, 0.0f, 0.0f);
    const Struct_Quaternion_f32 one = Quaternion_Identity();
    const Struct_Quaternion_f32 small = Quaternion_Create(0.0001f, 0.0f, 0.0f, 0.0f);
    const Struct_Quaternion_f32 quotient = Quaternion_Div(one, zero);
    Struct_Quaternion_f32 inplace = one;
    inplace = Quaternion_Div(inplace, zero);
    check(isnan(quotient.Data[0]) && isnan(inplace.Data[0]) && isnan(Quaternion_Inverse(zero).Data[0]),
          "zero quaternion inverse and quotients must expose invalid result");
    close_to(Quaternion_Div(one, small).Data[0], 10000.0f, 0.01f, "small nonzero quaternion is invertible");
}

int main(int argc, char **argv)
{
    if (argc == 1)
    {
        Struct_Filter_VQF defaults{};
        const Struct_VQF_Parameter zero{};
        Filter_VQF_Init(&defaults, &zero, 0.0005f, 0.004f);
        check(defaults.Parameter.Motion_Bias_Estimation_Enable && defaults.Parameter.Rest_Bias_Estimation_Enable,
              "zero parameter object loads default bias estimation modes");
        close_to(defaults.Parameter.Bias_Clip_Deg_S, 2.0f, 0.0f, "zero parameter object loads default clipping");
        stationary();
        tilt();
        small_filtered_gravity();
    }
    else if (argc == 2 && strcmp(argv[1], "303") == 0)
    {
        cancelled_gravity();
    }
    else if (argc == 2 && strcmp(argv[1], "304") == 0)
    {
        quaternion_division();
    }
    else if (argc == 2 && strcmp(argv[1], "308") == 0)
    {
        const Struct_Quaternion_f32 x = Quaternion_Unit_Imaginary_X();
        const Struct_Quaternion_f32 y = Quaternion_Unit_Imaginary_Y();
        const Struct_Quaternion_f32 z = Quaternion_Unit_Imaginary_Z();
        const Struct_Quaternion_f32 axes[3] = {x, y, z};
        for (int axis = 0; axis < 3; axis++)
        {
            for (int component = 0; component < 4; component++)
            {
                const float expected = component == axis + 1 ? 1.0f : 0.0f;
                close_to(axes[axis].Data[component], expected, 0.0f, "Cartesian imaginary basis component");
            }
        }
        const Struct_Quaternion_f32 product = Quaternion_Mul(x, y);
        for (int component = 0; component < 4; component++)
        {
            close_to(product.Data[component], z.Data[component], 0.0f, "Hamilton identity i*j=k");
        }
    }
    else if (argc == 2 && strcmp(argv[1], "306") == 0)
    {
        Struct_Filter_VQF filter;
        Struct_VQF_Parameter parameter;
        VQF_Parameter_Default(&parameter);
        Filter_VQF_Init(&filter, &parameter, NAN, INFINITY);
        Filter_VQF_Update_Gyro(&filter, vector(1.0f, 0.0f, 0.0f));
        close_to(Filter_VQF_Get_Quaternion_3D(&filter).Data[1], sinf(0.00025f), 1.0e-8f,
                 "invalid periods use the existing fallback");
        Filter_VQF_Update_Accel(&filter, vector(0.0f, 0.0f, 9.81f));
        check(isfinite(Filter_VQF_Get_Last_Accel_Correction_Rate(&filter)), "finite acceleration correction");
    }
    else
    {
        return 2;
    }
    return failures != 0;
}
