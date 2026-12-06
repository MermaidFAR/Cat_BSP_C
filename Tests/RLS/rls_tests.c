#include "alg_rls.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int checks = 0;

static void Check(bool condition, const char *message)
{
    checks++;
    if (!condition)
    {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(1);
    }
}


static void Contract(void)
{
    Struct_RLS rls = {0};
    float out[6] = {0};
    float feature[2] = {1.0f, 2.0f};
    Check(!RLS_Get_Initialized_Flag(&rls) && RLS_Get_Dimension(&rls) == 0, "initial state");
    Check(!RLS_Update(&rls, feature, 1.0f) && !RLS_Get_Parameters(&rls, out, 6), "uninitialized operations");
    RLS_Reset(&rls);

    RLS_Default(&rls);
    Check(!rls.Initialized_Flag && rls.Forgetting_Factor == 1.0,
          "original default forgetting factor");
    float initial[2] = {2.0f, -3.0f};
    Check(RLS_Init(&rls, 2, 0.98f, 100.0f, initial), "valid initialization");
    Check(RLS_Get_Parameters(&rls, out, 2) && out[0] == 2.0f && out[1] == -3.0f,
          "initial parameter copy");
    Check(!RLS_Get_Parameters(&rls, out, 1) && !RLS_Get_Parameters(&rls, NULL, 2), "output buffer bounds");
    Check(RLS_Get_Parameter(&rls, 2) == 0.0f, "invalid index");

    double covariance = rls.Covariance[0][0];
    float bad_initial[2] = {1.0f, NAN};
    Check(!RLS_Init(&rls, 0, 1.0f, 1.0f, NULL), "zero dimension");
    Check(!RLS_Init(&rls, 7, 1.0f, 1.0f, NULL), "excess dimension");
    Check(!RLS_Init(&rls, 2, 0.0f, 1.0f, NULL) && !RLS_Init(&rls, 2, 1.01f, 1.0f, NULL), "forgetting range");
    Check(!RLS_Init(&rls, 2, 1.0f, 0.0f, NULL) && !RLS_Init(&rls, 2, 1.0f, INFINITY, NULL), "covariance range");
    Check(!RLS_Init(&rls, 2, 1.0f, 1.0f, bad_initial), "initial parameter finite");
    Check(RLS_Get_Dimension(&rls) == 2 && RLS_Get_Parameter(&rls, 0) == 2.0f &&
          rls.Covariance[0][0] == covariance, "failed Init keeps configuration and state");

    feature[1] = NAN;
    Check(!RLS_Update(&rls, feature, 1.0f), "NaN feature");
    feature[1] = INFINITY;
    Check(!RLS_Update(&rls, feature, 1.0f), "infinite feature");
    feature[1] = 2.0f;
    Check(!RLS_Update(&rls, NULL, 1.0f) && !RLS_Update(&rls, feature, NAN) &&
          !RLS_Update(&rls, feature, INFINITY), "invalid measurement and pointer");
    Check(RLS_Get_Parameter(&rls, 0) == 2.0f && RLS_Get_Parameter(&rls, 1) == -3.0f &&
          rls.Covariance[0][0] == covariance, "invalid Update keeps state");

    Check(RLS_Update(&rls, feature, 4.0f), "valid update");
    Check(RLS_Get_Parameter(&rls, 0) != 2.0f, "estimate changed");
    RLS_Reset(&rls);
    Check(RLS_Get_Parameter(&rls, 0) == 2.0f && RLS_Get_Parameter(&rls, 1) == -3.0f &&
          rls.Covariance[0][0] == covariance &&
          rls.Covariance[0][1] == 0.0, "Reset restores initial parameters and covariance");
}

static void Convergence(void)
{
    Struct_RLS rls = {0};
    const float truth[6] = {1.25f, -2.5f, 0.125f, 4.0f, -0.75f, 3.25f};
    Check(RLS_Init(&rls, 6, 1.0f, 1000.0f, NULL), "six-dimensional Init");
    for (int cycle = 0; cycle < 30; cycle++)
    {
        for (int index = 0; index < 6; index++)
        {
            float feature[6] = {0};
            feature[index] = 1.0f;
            Check(RLS_Update(&rls, feature, truth[index]), "basis observation");
        }
    }
    float estimate[6] = {0};
    Check(RLS_Get_Parameters(&rls, estimate, 6), "Get_Parameters");
    for (int i = 0; i < 6; i++)
    {
        Check(fabsf(estimate[i] - truth[i]) < 0.0002f, "known model convergence");
        for (int j = 0; j < 6; j++)
        {
            Check(rls.Covariance[i][j] == rls.Covariance[j][i], "covariance symmetry");
        }
    }
}

static void Analytic(void)
{
    Struct_RLS rls = {0};
    float feature[2] = {1.0f, 2.0f};
    Check(RLS_Init(&rls, 2, 1.0f, 10.0f, NULL), "analytic Init");
    Check(RLS_Update(&rls, feature, 3.0f), "analytic update");
    Check(fabs(RLS_Get_Parameter(&rls, 0) - 30.0 / 51.0) < 1e-7, "analytic parameter 0");
    Check(fabs(RLS_Get_Parameter(&rls, 1) - 60.0 / 51.0) < 1e-7, "analytic parameter 1");
    Check(fabs(rls.Covariance[0][0] - (10.0 - 100.0 / 51.0)) < 1e-12,
          "analytic covariance 00");
    Check(fabs(rls.Covariance[0][1] + 200.0 / 51.0) < 1e-12 &&
          rls.Covariance[0][1] == rls.Covariance[1][0],
          "analytic covariance symmetry");
    Check(fabs(rls.Covariance[1][1] - (10.0 - 400.0 / 51.0)) < 1e-12,
          "analytic covariance 11");
}

static void Forgetting(void)
{
    Struct_RLS fixed = {0};
    Struct_RLS adaptive = {0};
    float feature = 1.0f;
    Check(RLS_Init(&fixed, 1, 1.0f, 10.0f, NULL) && RLS_Init(&adaptive, 1, 0.95f, 10.0f, NULL),
          "comparison Init");
    for (int i = 0; i < 200; i++)
    {
        Check(RLS_Update(&fixed, &feature, 2.0f) && RLS_Update(&adaptive, &feature, 2.0f),
              "first regime observation");
    }
    Check(fabsf(RLS_Get_Parameter(&fixed, 0) - 2.0f) < 0.01f &&
          fabsf(RLS_Get_Parameter(&adaptive, 0) - 2.0f) < 0.01f, "first regime learned");
    for (int i = 0; i < 25; i++)
    {
        Check(RLS_Update(&fixed, &feature, 5.0f) && RLS_Update(&adaptive, &feature, 5.0f),
              "second regime observation");
    }
    Check(fabsf(RLS_Get_Parameter(&adaptive, 0) - 5.0f) <
          fabsf(RLS_Get_Parameter(&fixed, 0) - 5.0f) * 0.6f,
          "forgetting follows changed model faster");

    // Only the observed direction forgets. With P0=2 and lambda=1/2,
    // the prior in that direction is 4 and the posterior is 4/(1+4).
    Struct_RLS directional = {0};
    const float axis[2] = {1.0f, 0.0f};
    Check(RLS_Init(&directional, 2, 0.5f, 2.0f, NULL), "directional init");
    Check(RLS_Update_Directional(&directional, axis, 1.0f), "directional update");
    Check(fabs(directional.Covariance[0][0] - 0.8) < 1e-12 &&
          directional.Covariance[1][1] == 2.0 &&
          fabsf(RLS_Get_Parameter(&directional, 0) - 0.8f) < 1e-6f,
          "forgetting along feature, orthogonal covariance preserved");

}

static void Numerical_Failure(void)
{
    Struct_RLS rls = {0};
    float feature = 0.0f;
    Check(RLS_Init(&rls, 1, 1.0e-30f, 1.0e30f, NULL), "extreme finite Init");
    bool failed = false;
    for (int i = 0; i < 20; i++)
    {
        double before_parameter = RLS_Get_Parameter(&rls, 0);
        double before_covariance = rls.Covariance[0][0];
        if (!RLS_Update(&rls, &feature, 0.0f))
        {
            Check(RLS_Get_Parameter(&rls, 0) == before_parameter &&
                  rls.Covariance[0][0] == before_covariance,
                  "numerical failure keeps state");
            failed = true;
            break;
        }
    }
    Check(failed, "non-finite covariance detected");
    RLS_Reset(&rls);
    Check(rls.Covariance[0][0] == (double)1.0e30f, "Reset after numerical failure");
}

static void Positive_Definite(void)
{
    Struct_RLS rls = {0};
    const float feature[2] = {1.0e20f, 1.0e20f};
    Check(RLS_Init(&rls, 2, 1.0f, 1.0e20f, NULL), "ill-conditioned but legal Init");
    double previous_covariance = rls.Covariance[0][0];
    Check(!RLS_Update(&rls, feature, 1.0f), "singular rounded candidate rejected");
    Check(RLS_Get_Parameter(&rls, 0) == 0.0f && RLS_Get_Parameter(&rls, 1) == 0.0f &&
          rls.Covariance[0][0] == previous_covariance &&
          rls.Covariance[1][1] == previous_covariance &&
          rls.Covariance[0][1] == 0.0 &&
          rls.Covariance[1][0] == 0.0,
          "non-positive-definite candidate keeps entire old state");

    const float ordinary_feature[2] = {1.0e-10f, 0.0f};
    Check(RLS_Update(&rls, ordinary_feature, 2.0f), "valid update after rejected candidate");
    Check(rls.Covariance[0][0] > 0.0 && rls.Covariance[1][1] > 0.0,
          "positive covariance after recovery");
}

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        fprintf(stderr, "usage: rls_tests contract|analytic|convergence|forgetting|numerical_failure|positive_definite\n");
        return (1);
    }
    if (strcmp(argv[1], "contract") == 0) Contract();
    else if (strcmp(argv[1], "analytic") == 0) Analytic();
    else if (strcmp(argv[1], "convergence") == 0) Convergence();
    else if (strcmp(argv[1], "forgetting") == 0) Forgetting();
    else if (strcmp(argv[1], "numerical_failure") == 0) Numerical_Failure();
    else if (strcmp(argv[1], "positive_definite") == 0) Positive_Definite();
    else return (1);
    printf("PASS %s: %d checks\n", argv[1], checks);
    return (0);
}
