#include "checks.h"
#include "alg_pid.h"
#include "alg_filter_polynomial.h"

static void controller()
{
    Struct_PID pid{};
    PID_InitTypeDef pid_cfg;
    PID_Default_Config(&pid_cfg);
    close_to(pid_cfg.D_T, 0.001f, 0.0f, "default configuration uses 1 ms");
    close_to(PID_Get_D_T(&pid), 0.001f, 0.0f, "zero instance uses 1 ms");
    pid_cfg.K_I = 2.0f;
    pid_cfg.I_Out_Max = 3.0f;
    pid_cfg.Out_Max = 2.0f;
    pid_cfg.D_T = 0.5f;
    PID_Init(&pid, &pid_cfg);
    PID_Set_Target(&pid, 10.0f);
    for (int i = 0; i < 30; i++)
    {
        PID_TIM_Calculate_PeriodElapsedCallback(&pid);
    }
    close_to(PID_Get_Integral_Error(&pid), 1.5f, 0.0f, "anti-windup");
    close_to(PID_Get_Out(&pid), 2.0f, 0.0f, "clamped output");
    PID_Init(&pid, &pid_cfg);
    close_to(PID_Get_Integral_Error(&pid), 1.5f, 0.0f, "reconfigure retains integral");
    close_to(PID_Get_Out(&pid), 2.0f, 0.0f, "reconfigure retains output");
    PID_Set_Now(&pid, NAN);
    PID_TIM_Calculate_PeriodElapsedCallback(&pid);
    close_to(PID_Get_Out(&pid), 2.0f, 0.0f, "invalid sample holds last output");
    close_to(PID_Get_Integral_Error(&pid), 1.5f, 0.0f, "invalid sample holds integral");
    PID_Set_Now(&pid, 0.0f);
    PID_Set_K_I(&pid, 0.0f);
    PID_TIM_Calculate_PeriodElapsedCallback(&pid);
    close_to(PID_Get_Integral_Error(&pid), 0.0f, 0.0f, "disabled integral clears history");
    close_to(PID_Get_Out(&pid), 0.0f, 0.0f, "all gains zero");

    Struct_PID derivative{};
    PID_InitTypeDef derivative_cfg;
    PID_Default_Config(&derivative_cfg);
    derivative_cfg.K_D = 2.0f;
    derivative_cfg.D_T = 0.1f;
    derivative_cfg.D_First = PID_D_FIRST_ENABLE;
    derivative_cfg.D_Filter_Cutoff = 1.0f;
    PID_Init(&derivative, &derivative_cfg);
    PID_Set_Target(&derivative, 5.0f);
    PID_TIM_Calculate_PeriodElapsedCallback(&derivative);
    close_to(PID_Get_Out(&derivative), 0.0f, 0.0f, "no derivative kick on setpoint step");
    PID_Set_Now(&derivative, 1.0f);
    PID_TIM_Calculate_PeriodElapsedCallback(&derivative);
    close_to(PID_Get_Out(&derivative), -20.0f * (1.0f - expf(-2.0f * PI * 0.1f)),
             1.0e-5f, "filtered derivative of measurement");

    Struct_PID zero_dt{};
    PID_InitTypeDef zero_dt_cfg;
    PID_Default_Config(&zero_dt_cfg);
    zero_dt_cfg.K_I = 1.0f;
    zero_dt_cfg.D_T = 0.0f;
    PID_Init(&zero_dt, &zero_dt_cfg);
    PID_Set_Target(&zero_dt, 1.0f);
    PID_TIM_Calculate_PeriodElapsedCallback(&zero_dt);
    close_to(PID_Get_Out(&zero_dt), 0.0f, 0.0f, "no output from invalid zero interval");
}

static void polynomial()
{
    Struct_Filter_Polynomial filter{};
    check(Filter_Polynomial_Init(&filter, 5, 0.1f, 2), "quadratic initialization");
    for (int i = 0; i < 5; i++)
    {
        const float t = (float) i * 0.1f;
        Filter_Polynomial_Set_Now(&filter, t * t);
        Filter_Polynomial_TIM_Calculate_PeriodElapsedCallback(&filter);
    }
    check(Filter_Polynomial_Get_Ready_Flag(&filter), "full window");
    close_to(Filter_Polynomial_Get_First_Derivative(&filter), 0.8f, 1.0e-5f, "quadratic endpoint slope");
    close_to(Filter_Polynomial_Get_Second_Derivative(&filter), 2.0f, 1.0e-4f, "quadratic curvature");
    check(!Filter_Polynomial_Init(&filter, 5, NAN, 2) && Filter_Polynomial_Get_Ready_Flag(&filter), "invalid period preserves window");
    Filter_Polynomial_Set_Now(&filter, NAN);
    Filter_Polynomial_TIM_Calculate_PeriodElapsedCallback(&filter);
    check(isnan(Filter_Polynomial_Get_Out(&filter)), "invalid sample propagates");
    Filter_Polynomial_Reset(&filter, 2.0f);
    check(!Filter_Polynomial_Get_Ready_Flag(&filter), "reset clears sample count");
    close_to(Filter_Polynomial_Get_Out(&filter), 2.0f, 0.0f, "reset aligns value");
}

int main(int argc, char **argv)
{
    if (argc == 1)
    {
        controller();
        polynomial();
    }
    else if (argc == 2 && strcmp(argv[1], "301") == 0)
    {
        Struct_PID pid{};
        PID_InitTypeDef pid_cfg;
        PID_Default_Config(&pid_cfg);
        pid_cfg.K_I = 1.0f;
        pid_cfg.D_T = -0.5f;
        PID_Init(&pid, &pid_cfg);
        PID_Set_Target(&pid, 1.0f);
        PID_TIM_Calculate_PeriodElapsedCallback(&pid);
        close_to(PID_Get_Out(&pid), 0.0f, 0.0f, "invalid negative interval must not reverse integral");
    }
    else if (argc == 2 && strcmp(argv[1], "305") == 0)
    {
        Struct_Filter_IIR_First_Order filter{};
        Filter_IIR_First_Order_Init(&filter, NAN, 100.0f);
        Filter_IIR_First_Order_Set_Now(&filter, 1.0f);
        Filter_IIR_First_Order_TIM_Calculate_PeriodElapsedCallback(&filter);
        close_to(Filter_IIR_First_Order_Get_Out(&filter), 1.0f, 0.0f, "invalid cutoff should bypass first-order filter");
        Filter_IIR_First_Order_Init(&filter, 1.0f, INFINITY);
        Filter_IIR_First_Order_Set_Now(&filter, 1.0f);
        Filter_IIR_First_Order_TIM_Calculate_PeriodElapsedCallback(&filter);
        Filter_IIR_First_Order_Set_Now(&filter, 2.0f);
        Filter_IIR_First_Order_TIM_Calculate_PeriodElapsedCallback(&filter);
        close_to(Filter_IIR_First_Order_Get_Out(&filter), 2.0f, 0.0f, "invalid sample frequency should bypass");
    }
    else
    {
        return 2;
    }
    return failures != 0;
}
