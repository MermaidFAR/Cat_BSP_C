#include "alg_adrc.h"
#include "alg_dob.h"
#include "alg_eso.h"

#include <math.h>
#include <stdio.h>

static int failures;

static void check(bool value, const char *message)
{
    if (!value)
    {
        fprintf(stderr, "FAIL %s\n", message);
        ++failures;
    }
}

static void test_dob(void)
{
    Struct_DOB_First_Order observer = {0};
    const float dt = 0.001f;
    const float beta = -expm1f(-dt / 0.1f);
    check(!DOB_First_Order_Init(&observer, 0.0f, 0.1f, 12.0f, dt) &&
          !DOB_First_Order_Init(&observer, 2.0f, 0.1f, 500.0f, dt) &&
          !DOB_First_Order_Init(&observer, 2.0f, 0.1f, 12.0f, -dt), "DOB rejects zero gain, Nyquist frequency and a negative sample period");
    check(DOB_First_Order_Init(&observer, 2.0f, 0.1f, 12.0f, dt), "valid DOB initializes");
    float y = 0.0f;
    float open_loop = 0.0f;
    for (int i = 0; i < 1000; ++i)
    {
        const float disturbance = i < 50 ? 0.0f : 0.6f;
        const float input = -DOB_First_Order_Get_Out(&observer);
        y += beta * (2.0f * (input + disturbance) - y);
        open_loop += beta * (2.0f * disturbance - open_loop);
        DOB_First_Order_Set_Now(&observer, y);
        DOB_First_Order_Set_Input(&observer, input);
        DOB_First_Order_TIM_Calculate_PeriodElapsedCallback(&observer);
    }
    printf("DOB step=0.6 estimate=%.7f residual_y=%.7f open_loop=%.7f\n", DOB_First_Order_Get_Out(&observer), y, open_loop);
    check(fabsf(DOB_First_Order_Get_Out(&observer) - 0.6f) < 0.002f && fabsf(y) < 0.002f && open_loop > 1.19f,
          "DOB cancels a constant input disturbance in its nominal plant");
    const float before = DOB_First_Order_Get_Out(&observer);
    check(!DOB_First_Order_Init(&observer, 2.0f, NAN, 12.0f, dt) && DOB_First_Order_Get_Out(&observer) == before, "invalid DOB reconfiguration preserves its state");
    const float before_nan = DOB_First_Order_Get_Out(&observer);
    DOB_First_Order_Set_Now(&observer, NAN);
    DOB_First_Order_TIM_Calculate_PeriodElapsedCallback(&observer);
    check(DOB_First_Order_Get_Out(&observer) == before_nan && isfinite(DOB_First_Order_Get_Out(&observer)),
          "DOB preserves its finite state when given invalid feedback");
    DOB_First_Order_Set_Now(&observer, 0.0f);
    DOB_First_Order_TIM_Calculate_PeriodElapsedCallback(&observer);
    check(isfinite(DOB_First_Order_Get_Out(&observer)), "DOB continues updating cleanly after an invalid sample");
    DOB_First_Order_Reset(&observer, 0.0f);
    DOB_First_Order_TIM_Calculate_PeriodElapsedCallback(&observer);
    check(DOB_First_Order_Get_Out(&observer) == 0.0f, "a finite DOB reset clears the observer estimate");
}

static void test_eso(void)
{
    Struct_ESO_First_Order first = {0};
    Struct_ESO_Second_Order second = {0};
    check(!ESO_First_Order_Init(&first, 0.0f, 40.0f, 0.001f) && !ESO_Second_Order_Init(&second, 1.0f, 0.0f, 0.001f) &&
          !ESO_Second_Order_Init(&second, 1.0f, 30.0f, 0.0f), "ESO validates gain, bandwidth and sample period");
    check(ESO_First_Order_Init(&first, -2.0f, 40.0f, 0.001f) && ESO_Second_Order_Init(&second, 2.0f, 40.0f, 0.001f), "both ESO orders accept valid signed gains");
    float speed = 0.0f;
    float position = 0.0f;
    float velocity = 0.0f;
    for (int i = 0; i < 800; ++i)
    {
        const float acceleration = i < 50 ? 0.0f : 1.5f;
        speed += 0.001f * acceleration;
        ESO_First_Order_Set_Now(&first, speed);
        ESO_First_Order_Set_Input(&first, 0.0f);
        ESO_First_Order_TIM_Calculate_PeriodElapsedCallback(&first);
        position += 0.001f * (velocity + 0.0005f * acceleration);
        velocity += 0.001f * acceleration;
        check(ESO_Second_Order_Update(&second, position, 0.0f), "finite second-order measurement updates");
    }
    printf("ESO step=1.5 first=%.6f second=%.6f\n", ESO_First_Order_Get_Disturbance(&first), ESO_Second_Order_Get_Disturbance(&second));
    check(fabsf(ESO_First_Order_Get_Disturbance(&first) - 1.5f) < 0.005f && fabsf(ESO_First_Order_Get_Compensation(&first) + 0.75f) < 0.005f &&
          fabsf(ESO_Second_Order_Get_Disturbance(&second) - 1.5f) < 0.02f && fabsf(ESO_Second_Order_Get_Velocity(&second) - velocity) < 0.01f,
          "ESO recovers injected acceleration and the correct compensation sign");
    const float previous = ESO_Second_Order_Get_Disturbance(&second);
    check(!ESO_Second_Order_Update(&second, INFINITY, 0.0f) && !ESO_Second_Order_Try_Reset(&second, 0.0f, NAN) && ESO_Second_Order_Get_Disturbance(&second) == previous,
          "invalid second-order inputs preserve the last estimate");
    const float first_before = ESO_First_Order_Get_State(&first);
    ESO_First_Order_Set_Now(&first, NAN);
    ESO_First_Order_TIM_Calculate_PeriodElapsedCallback(&first);
    check(ESO_First_Order_Get_State(&first) == first_before, "invalid first-order input preserves the previous estimate");
    ESO_First_Order_Reset(&first, 3.0f);
    check(ESO_Second_Order_Try_Reset(&second, 2.0f, -1.0f) && ESO_Second_Order_Get_Disturbance(&second) == 0.0f && ESO_Second_Order_Get_Velocity(&second) == -1.0f &&
          ESO_First_Order_Get_State(&first) == 3.0f && ESO_First_Order_Get_Compensation(&first) == 0.0f, "ESO resets align known state and remove the disturbance estimate");
}

static void test_adrc(void)
{
    Struct_TD td = {0};
    Struct_LADRC_Second_Order controller = {0};
    check(!TD_Init(&td, 0.0f, 0.001f) && !LADRC_Second_Order_Init(&controller, 1.0f, 40.0f, 10.0f, 0.0f, 0.001f) &&
          !LADRC_Second_Order_Init(&controller, 1.0f, 40.0f, 10.0f, 5.0f, NAN), "ADRC rejects invalid bandwidth, limit or sample period");
    check(TD_Init(&td, 20.0f, 0.001f) && LADRC_Second_Order_Init(&controller, 2.0f, 50.0f, 12.0f, 5.0f, 0.001f),
          "tracking differentiator and controller initialize");
    check(LADRC_Second_Order_Reset(&controller, 0.0f, 0.0f) && TD_Reset(&td, 0.0f), "ADRC resets to the plant position");
    float position = 0.0f;
    float velocity = 0.0f;
    float peak = 0.0f;
    for (int i = 0; i < 1500; ++i)
    {
        check(TD_Update(&td, 0.25f), "finite tracking target accepted");
        LADRC_Second_Order_Set_Ref(&controller, TD_Get_Position(&td), TD_Get_Velocity(&td));
        const float applied = LADRC_Second_Order_Get_Out(&controller);
        const float acceleration = 2.0f * applied + (i < 400 ? 0.0f : 1.5f);
        position += 0.001f * (velocity + 0.0005f * acceleration);
        velocity += 0.001f * acceleration;
        check(LADRC_Second_Order_TIM_Calculate_PeriodElapsedCallback_With_Input(&controller, position, applied), "closed-loop measurement update accepted");
        peak = fmaxf(peak, fabsf(LADRC_Second_Order_Get_Out(&controller)));
    }
    printf("LADRC reference=0.25 position=%.7f command=%.6f peak=%.6f\n", position, LADRC_Second_Order_Get_Out(&controller), peak);
    check(fabsf(position - 0.25f) < 0.001f && fabsf(LADRC_Second_Order_Get_Out(&controller) + 0.75f) < 0.01f &&
          peak <= 5.0f && peak > 0.75f, "ADRC tracks a position step and rejects a later acceleration step within the output limit");
    const float last_td = TD_Get_Position(&td);
    check(!TD_Update(&td, INFINITY) && TD_Get_Position(&td) == last_td, "TD retains finite state after invalid input");
    check(!LADRC_Second_Order_TIM_Calculate_PeriodElapsedCallback(&controller, NAN) && LADRC_Second_Order_Get_Out(&controller) == 0.0f,
          "ADRC produces zero on invalid measurement");
    LADRC_Second_Order_Set_Ref(&controller, NAN, 0.0f);
    check(!LADRC_Second_Order_TIM_Calculate_PeriodElapsedCallback(&controller, position) && LADRC_Second_Order_Get_Out(&controller) == 0.0f,
          "ADRC produces zero on invalid reference");
    check(LADRC_Second_Order_Reset(&controller, 1.0f, 0.0f) && LESO_Second_Order_Get_Z1(LADRC_Second_Order_Get_Observer(&controller)) == 1.0f &&
          LESO_Second_Order_Get_Z3(LADRC_Second_Order_Get_Observer(&controller)) == 0.0f && LADRC_Second_Order_Get_Out(&controller) == 0.0f,
          "ADRC reset aligns reference and observer while clearing output");
}

int main(void)
{
    test_dob();
    test_eso();
    test_adrc();
    return failures == 0 ? 0 : 1;
}
