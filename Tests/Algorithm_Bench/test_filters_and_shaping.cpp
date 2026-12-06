#include "bench_common.h"
#include "alg_filter_alpha_beta.h"
#include "alg_filter_frequency.h"
#include "alg_filter_iir.h"
#include "alg_filter_one_euro.h"
#include "alg_filter_polynomial.h"
#include "alg_slope.h"
#include "alg_trajectory.h"

#include <algorithm>
#include <array>

namespace {
constexpr double pi = 3.14159265358979323846;
constexpr int repetitions = 50000;

// Each measured filter step includes the setter, update and scalar observation.
float apply(Struct_Filter_Alpha_Beta &filter, float sample)
{
    Filter_Alpha_Beta_Set_Now(&filter, sample);
    Filter_Alpha_Beta_TIM_Calculate_PeriodElapsedCallback(&filter);
    return Filter_Alpha_Beta_Get_Out(&filter);
}

float apply(Struct_Filter_Frequency &filter, float sample)
{
    Filter_Frequency_Set_Now(&filter, sample);
    Filter_Frequency_Calculate(&filter);
    return Filter_Frequency_Get_Out(&filter);
}

float apply(Struct_Filter_IIR_First_Order &filter, float sample)
{
    Filter_IIR_First_Order_Set_Now(&filter, sample);
    Filter_IIR_First_Order_TIM_Calculate_PeriodElapsedCallback(&filter);
    return Filter_IIR_First_Order_Get_Out(&filter);
}

float apply(Struct_Filter_IIR_Second_Order_Low_Pass &filter, float sample)
{
    Filter_IIR_Second_Order_Low_Pass_Set_Now(&filter, sample);
    Filter_IIR_Second_Order_Low_Pass_TIM_Calculate_PeriodElapsedCallback(&filter);
    return Filter_IIR_Second_Order_Low_Pass_Get_Out(&filter);
}

float apply(Struct_Filter_IIR_Second_Order_Notch &filter, float sample)
{
    Filter_IIR_Second_Order_Notch_Set_Now(&filter, sample);
    Filter_IIR_Second_Order_Notch_TIM_Calculate_PeriodElapsedCallback(&filter);
    return Filter_IIR_Second_Order_Notch_Get_Out(&filter);
}

float apply(Struct_Filter_One_Euro &filter, float sample)
{
    Filter_One_Euro_Set_Now(&filter, sample);
    Filter_One_Euro_TIM_Calculate_PeriodElapsedCallback(&filter);
    return Filter_One_Euro_Get_Out(&filter);
}

float apply(Struct_Filter_Polynomial &filter, float sample)
{
    Filter_Polynomial_Set_Now(&filter, sample);
    Filter_Polynomial_TIM_Calculate_PeriodElapsedCallback(&filter);
    return Filter_Polynomial_Get_Out(&filter);
}

void alpha_beta(bench::Suite &s)
{
    s.run("AlphaBeta", "step_and_variable_period_ramp", [&] {
        Struct_Filter_Alpha_Beta f{};
        s.check(Filter_Alpha_Beta_Init(&f, 0.05f, 0.004f), "time constant configuration");
        Filter_Alpha_Beta_Reset_State(&f, 0, 0);
        double tail = 0.0;
        for (int i = 1; i <= 500; ++i) {
            const double out = apply(f, 3.0f);
            s.check(std::isfinite(out), "finite step response");
            if (i > 250) tail = std::max(tail, std::abs(out - 3));
        }
        s.metric("step_tail_max_error", tail, "position");
        s.check(tail < 1e-5, "constant input settles");
        Filter_Alpha_Beta_Reset(&f);
        double t = 0.0, position_error = 0.0, velocity_error = 0.0, prediction_error = 0.0;
        for (int i = 0; i < 600; ++i) {
            const float dt = i % 2 ? 0.003f : 0.005f;
            t += dt;
            s.check(Filter_Alpha_Beta_Update(&f, 2.0 - 1.25*t, dt), "accept asynchronous sample");
            s.check(std::isfinite(Filter_Alpha_Beta_Get_Position(&f)) && std::isfinite(Filter_Alpha_Beta_Get_Velocity(&f)) &&
                    std::isfinite(Filter_Alpha_Beta_Predict_Position(&f, 0.1f)), "finite ramp estimate and prediction");
            if (i < 250) continue;
            position_error = std::max(position_error, std::abs(Filter_Alpha_Beta_Get_Position(&f) - (2.0 - 1.25*t)));
            velocity_error = std::max(velocity_error, std::abs(Filter_Alpha_Beta_Get_Velocity(&f) + 1.25));
            prediction_error = std::max(prediction_error, std::abs(Filter_Alpha_Beta_Predict_Position(&f, 0.1f) - (2.0 - 1.25*(t+0.1))));
        }
        s.metric("ramp_tail_max_position_error", position_error, "position");
        s.metric("ramp_tail_max_velocity_error", velocity_error, "position/s");
        s.metric("prediction_max_error", prediction_error, "position");
        s.check(position_error < 2e-5 && velocity_error < 2e-4 && prediction_error < 5e-5, "track analytic ramp");
    });
    s.run("AlphaBeta", "rejected_updates_preserve_state", [&] {
        Struct_Filter_Alpha_Beta f{};
        Struct_Filter_Alpha_Beta_Config cfg;
        Filter_Alpha_Beta_Default_Config(&cfg);
        s.check(cfg.D_T == 0.001f, "default period is one millisecond");
        s.check(!Filter_Alpha_Beta_Update(&f, 1, 0.1f) && !Filter_Alpha_Beta_Init(&f, 0, 1) && Filter_Alpha_Beta_Init_Gain(&f, 0.4f, 0.1f, 0.1f), "initialization bounds");
        Filter_Alpha_Beta_Reset_State(&f, 2, -0.5f);
        s.check(!Filter_Alpha_Beta_Update(&f, NAN, 1) && !Filter_Alpha_Beta_Update(&f, 1, 0) && !Filter_Alpha_Beta_Update(&f, 1, INFINITY), "reject invalid inputs");
        s.check(Filter_Alpha_Beta_Get_Position(&f) == 2 && Filter_Alpha_Beta_Get_Velocity(&f) == -0.5f, "last valid estimate retained");
    });
    Struct_Filter_Alpha_Beta f{};
    Filter_Alpha_Beta_Init(&f, 0.05f, 0.004f);
    s.timing("AlphaBeta", "fixed_period_update", repetitions, [&](int i){ return apply(f, i % 32); });
}

void iir(bench::Suite &s)
{
    s.run("IIR", "ten_thousand_step_dc_gain", [&] {
        Struct_Filter_IIR_First_Order first{};
        Struct_Filter_IIR_Second_Order_Notch notch{};
        Struct_Filter_IIR_Second_Order_Low_Pass low{};
        Filter_IIR_First_Order_Init(&first, 20, 1000);
        Filter_IIR_Second_Order_Notch_Init(&notch, 90, 1000, 3);
        Filter_IIR_Second_Order_Low_Pass_Init(&low, 40, 1000, 0.70710678f);
        Filter_IIR_First_Order_Reset(&first, 0);
        Filter_IIR_Second_Order_Notch_Reset(&notch, 0);
        Filter_IIR_Second_Order_Low_Pass_Reset(&low, 0);
        double first_error = 0.0, dc = 0.0;
        for (int k = 1; k <= 10000; ++k) {
            const double y = apply(first, 1);
            const double n = apply(notch, 1);
            const double l = apply(low, 1);
            s.check(std::isfinite(y) && std::isfinite(n) && std::isfinite(l), "finite at every step");
            first_error = std::max(first_error, std::abs(y + std::expm1(-2*pi*20*k/1000)));
            if (k > 500) dc = std::max({dc, std::abs(y-1), std::abs(n-1), std::abs(l-1)});
        }
        s.metric("first_order_max_analytic_error", first_error, "amplitude");
        s.metric("three_filters_max_dc_gain_error", dc, "ratio");
        s.check(first_error < 1e-6 && dc < 3e-5, "unit DC gain and matched-pole step");
    });
    s.run("IIR", "first_order_invalid_configuration", [&] {
        Struct_Filter_IIR_First_Order f{};
        s.check(Filter_IIR_First_Order_Get_Alpha(&f) == 1.0f && apply(f, 2) == 2 && apply(f, 4) == 4,
                "zero-initialized filter starts in unity bypass");
        Filter_IIR_First_Order_Init(&f, NAN, 1000);
        Filter_IIR_First_Order_Reset(&f, 0);
        const float out = apply(f, 1);
        s.expect(std::isfinite(out) && out == 1, "IIR-NAN-CUTOFF",
            "User_File/Middleware/Algorithm/Filter/IIR/alg_filter_iir.c",
            "First_Order.Init(NaN,1000); Reset(0); Set_Now(1); tick",
            "Invalid cutoff selects finite unity bypass as documented in Init.", "unit step output=" + std::to_string(out));
    });
    s.run("IIR", "low_cutoff_biquad_resolution", [&] {
        Struct_Filter_IIR_Second_Order_Low_Pass f{};
        Filter_IIR_Second_Order_Low_Pass_Init(&f, 0.03125f, 1000, 0.70710678f);
        Filter_IIR_Second_Order_Low_Pass_Reset(&f, 0);
        const double y = apply(f, 1);
        const double w = 2*pi*0.03125/1000;
        const double expected = std::pow(std::sin(w/2), 2) / (1 + std::sin(w)/(2*0.70710678));
        const double gain_error = std::abs(y/expected - 1);
        s.metric("low_cutoff_first_sample_relative_error", gain_error, "ratio");
        s.expect(gain_error < 1e-5, "IIR-ZERO-NUMERATOR",
            "User_File/Middleware/Algorithm/Filter/IIR/alg_filter_iir.c",
            "Second_Order_Low_Pass.Init(0.03125,1000,0.70710678); Reset(0); unit step",
            "Positive b0 close to sin(w/2)^2/(1+sin(w)/(2Q)).",
            "First-sample output=" + bench::number(y) + ", expected=" + bench::number(expected));
    });
    Struct_Filter_IIR_Second_Order_Low_Pass f{};
    Filter_IIR_Second_Order_Low_Pass_Init(&f, 40, 1000, 0.70710678f);
    s.timing("IIR", "second_order_low_pass", repetitions, [&](int i){ return apply(f, i % 32); });
}

void frequency(bench::Suite &s)
{
    s.run("Frequency", "four_multitone_responses", [&] {
        constexpr int fs = 1000;
        const std::array<int,3> tones = {20, 130, 350};
        const int pass[4][3] = {{1,0,0},{0,0,1},{0,1,0},{1,0,1}};
        double max_error = 0.0;
        for (int type = 0; type < 4; ++type) {
            ALG_FILTER_FREQUENCY_DEFINE(f, 100);
            s.check(Filter_Frequency_Init(&f, 0, 0, (Enum_Filter_Frequency_Type)type, 75, 200, fs, FILTER_FREQUENCY_WINDOW_BLACKMAN),
                    "configure FIR");
            std::array<double,3> re{}, im{};
            // A full second after 100 warm-up samples gives integer cycles for all tones.
            for (int i = 0; i < 100 + fs; ++i) {
                double input = 0.0;
                for (int hz : tones) input += std::sin(2*pi*hz*i/fs);
                const double y = apply(f, input);
                s.check(std::isfinite(y), "finite FIR output");
                if (i < 100) continue;
                for (int k = 0; k < 3; ++k) {
                    const double phase = 2*pi*tones[k]*i/fs;
                    re[k] += y*std::cos(phase);
                    im[k] += y*std::sin(phase);
                }
            }
            for (int k = 0; k < 3; ++k) {
                const double gain = 2*std::hypot(re[k], im[k])/fs;
                max_error = std::max(max_error, std::abs(gain - pass[type][k]));
            }
        }
        s.metric("multitone_max_gain_error", max_error, "ratio");
        s.check(max_error < 0.003, "passband and stopband amplitudes");
    });
    s.run("Frequency", "invalid_passband_and_order", [&] {
        ALG_FILTER_FREQUENCY_DEFINE(f, 11);
        s.check(!Filter_Frequency_Init(&f, 0,0,FILTER_FREQUENCY_TYPE_HIGHPASS,0,20,100,FILTER_FREQUENCY_WINDOW_RECTANGULAR), "odd-order highpass rejected");
        s.check(!Filter_Frequency_Init(&f, 0,0,FILTER_FREQUENCY_TYPE_BANDPASS,30,20,100,FILTER_FREQUENCY_WINDOW_RECTANGULAR), "inverted band rejected");
    });
    ALG_FILTER_FREQUENCY_DEFINE(f, 100);
    Filter_Frequency_Init(&f, 0,0,FILTER_FREQUENCY_TYPE_LOWPASS,75,0,1000,FILTER_FREQUENCY_WINDOW_BLACKMAN);
    s.timing("Frequency", "101_tap_low_pass", repetitions, [&](int i){ return apply(f, i % 32); });
}

void one_euro(bench::Suite &s)
{
    s.run("OneEuro", "noise_at_rest_and_fast_ramp", [&] {
        Struct_Filter_One_Euro adaptive{}, fixed{};
        s.check(Filter_One_Euro_Init(&adaptive, 1, 0.4f, 1, 0.005f) && Filter_One_Euro_Init(&fixed, 1, 0, 1, 0.005f), "initialize both filters");
        Filter_One_Euro_Reset(&adaptive, 0);
        double noise_energy = 0;
        for (int i = 0; i < 1200; ++i) {
            const double out = apply(adaptive, i%2 ? 0.05f : -0.05f);
            if (i >= 200) noise_energy += out*out;
        }
        const double noise_ratio = std::sqrt(noise_energy/1000)/0.05;
        Filter_One_Euro_Reset(&adaptive, 0);
        Filter_One_Euro_Reset(&fixed, 0);
        double fast = 0, baseline = 0;
        for (int i = 1; i <= 600; ++i) {
            const float x = i * 0.05f;  // 10 units/s
            const double ya = apply(adaptive, x), yf = apply(fixed, x);
            s.check(std::isfinite(ya) && std::isfinite(yf), "finite ramp samples");
            if (i > 200) {
                fast = std::max(fast, std::abs(x - ya));
                baseline = std::max(baseline, std::abs(x - yf));
            }
        }
        s.metric("rest_noise_rms_ratio", noise_ratio, "ratio");
        s.metric("fast_ramp_max_error", fast, "position");
        s.metric("fixed_cutoff_fast_ramp_max_error", baseline, "position");
        s.check(noise_ratio < 0.1 && fast < 0.3*baseline && fast > 0, "attenuate jitter and reduce fast tracking lag");
    });
    s.run("OneEuro", "invalid_readings_and_reconfiguration", [&] {
        Struct_Filter_One_Euro f{};
        Struct_Filter_One_Euro_Config cfg;
        Filter_One_Euro_Default_Config(&cfg);
        s.check(cfg.Min_Cutoff_Frequency == 1 && cfg.Beta == 0 && cfg.Derivative_Cutoff_Frequency == 1 &&
                cfg.D_T == 0.001f, "default cutoff frequencies, adaptation and sampling period");
        s.check(Filter_One_Euro_Init(&f, cfg.Min_Cutoff_Frequency, cfg.Beta, cfg.Derivative_Cutoff_Frequency,
                                     cfg.D_T) && apply(f, 2) == 2, "first sample");
        s.check(!Filter_One_Euro_Init(&f, 1,-1,1,0.001f) && !Filter_One_Euro_Init(&f, 1,0,1,0), "reject bad config");
        s.check(apply(f, NAN) == 2 && apply(f, INFINITY) == 2, "retain steady sample");
    });
    Struct_Filter_One_Euro f{};
    Filter_One_Euro_Init(&f, 1,0.4f,1,0.005f);
    s.timing("OneEuro", "adaptive_update", repetitions, [&](int i){ return apply(f, i % 32); });
}

void polynomial(bench::Suite &s)
{
    s.run("Polynomial", "cubic_endpoint_and_derivatives", [&] {
        Struct_Filter_Polynomial f{};
        constexpr double dt = 0.125;
        s.check(Filter_Polynomial_Init(&f, 9,dt,3), "cubic configuration");
        double errors[4]{};
        for (int i = 0; i < 65; ++i) {
            const double t = i*dt - 4;
            const double x = 2 - t + 0.5*t*t - 0.125*t*t*t;
            const double y = apply(f, x);
            s.check(Filter_Polynomial_Get_Ready_Flag(&f) == (i >= 8), "window readiness");
            if (i < 8) {
                s.check(y == x && Filter_Polynomial_Get_First_Derivative(&f) == 0, "warm-up passthrough");
                continue;
            }
            const double residuals[] = {y-x, Filter_Polynomial_Get_First_Derivative(&f)-(-1+t-0.375*t*t),
                Filter_Polynomial_Get_Second_Derivative(&f)-(1-0.75*t), Filter_Polynomial_Get_Third_Derivative(&f)+0.75};
            for (int k = 0; k < 4; ++k) {
                s.check(std::isfinite(residuals[k]), "finite fitted value and derivatives");
                errors[k] = std::max(errors[k], std::abs(residuals[k]));
            }
        }
        const char *units[] = {"U","U/s","U/s^2","U/s^3"};
        for (int k=0; k<4; ++k) {
            s.metric("max_error_derivative_"+std::to_string(k), errors[k], units[k]);
            s.check(errors[k] < 0.0003, "cubic order " + std::to_string(k));
        }
    });
    s.run("Polynomial", "invalid_window_and_reset", [&] {
        Struct_Filter_Polynomial f{};
        Struct_Filter_Polynomial_Config cfg;
        Filter_Polynomial_Default_Config(&cfg);
        s.check(cfg.D_T == 0.001f && cfg.Polynomial_Order == 2, "default quadratic fit at one kHz");
        s.check(!Filter_Polynomial_Init(&f, 2,1,2) && !Filter_Polynomial_Init(&f, 34,1,2) && !Filter_Polynomial_Init(&f, 9,0,3) && Filter_Polynomial_Init(&f, 1,1,0), "window and order bounds");
        s.check(apply(f, 4) == 4 && Filter_Polynomial_Get_Third_Derivative(&f) == 0, "one-sample constant fit");
        Filter_Polynomial_Reset(&f, 7);
        s.check(!Filter_Polynomial_Get_Ready_Flag(&f) && Filter_Polynomial_Get_Out(&f) == 7, "reset clears history");
    });
    Struct_Filter_Polynomial f{};
    Filter_Polynomial_Init(&f, 9,0.125f,3);
    s.timing("Polynomial", "nine_sample_cubic", repetitions, [&](int i){ return apply(f, i % 32); });
}

void trajectory(bench::Suite &s)
{
    s.run("Trajectory", "signed_rest_to_rest_bounded_motion", [&] {
        double max_v = 0, max_a = 0, max_j = 0, endpoint = 0;
        for (int sign : {-1, 1}) {
            Struct_Trajectory t{};
            constexpr float dt = 0.002f;
            s.check(Trajectory_Init(&t, 1.25f,2,10,dt) && Trajectory_Set_Target_Position(&t, sign*3), "configure rest-to-rest move");
            double a = 0;
            bool finished = false;
            for (int i = 1; i <= 3000; ++i) {
                const auto status = Trajectory_TIM_Calculate_PeriodElapsedCallback(&t);
                const double p = Trajectory_Get_Position(&t), v = Trajectory_Get_Velocity(&t), next_a = Trajectory_Get_Acceleration(&t);
                s.check(status != TRAJECTORY_ERROR && std::isfinite(p+v+next_a), "valid planned state");
                max_v = std::max(max_v,std::abs(v));
                max_a = std::max(max_a,std::abs(next_a));
                max_j = std::max(max_j,std::abs(next_a-a)/dt);
                a = next_a;
                if (i == 1) s.check(std::abs(p - sign*10.0*dt*dt*dt/6) < 1e-11, "initial jerk integration");
                if (status == TRAJECTORY_FINISHED) {
                    endpoint = std::max(endpoint,std::abs(p-sign*3));
                    s.check(v == 0 && a == 0, "rest at end");
                    finished = true;
                    break;
                }
            }
            s.check(finished, "finished within six seconds");
        }
        s.metric("peak_speed",max_v,"position/s");
        s.metric("peak_acceleration",max_a,"position/s^2");
        s.metric("peak_discrete_jerk",max_j,"position/s^3");
        s.metric("max_endpoint_error",endpoint,"position");
        s.check(max_v <= 1.250001 && max_a <= 2.000001 && max_j <= 10.001 && endpoint < 1e-6, "profile limits");
    });
    s.run("Trajectory", "degenerate_and_velocity_targets", [&] {
        Struct_Trajectory t{};
        Struct_Trajectory_Config cfg;
        Trajectory_Default_Config(&cfg);
        s.check(cfg.D_T == 0.001f, "default planning period is one millisecond");
        s.check(Trajectory_TIM_Calculate_PeriodElapsedCallback(&t) == TRAJECTORY_UNINITIALIZED &&
                !Trajectory_Init(&t, 1,1,0,cfg.D_T), "zero jerk");
        s.check(Trajectory_Init(&t, 1,2,10,0.005f) && !Trajectory_Reset(&t, 0,1,1) && !Trajectory_Set_Target_Position(&t, NAN), "unreachable reset and NaN target");
        s.check(!Trajectory_Set_Target_Velocity(&t, 1.1f) && Trajectory_Set_Target_Velocity(&t, -0.5f), "velocity bound");
        for (int i=0; i<500; ++i) Trajectory_TIM_Calculate_PeriodElapsedCallback(&t);
        s.check(Trajectory_Get_Status(&t) == TRAJECTORY_FINISHED && Trajectory_Get_Velocity(&t) == -0.5f, "cruise reached");
        const double p = Trajectory_Get_Position(&t);
        Trajectory_TIM_Calculate_PeriodElapsedCallback(&t);
        s.check(std::abs(Trajectory_Get_Position(&t)-p+0.0025)<2e-7, "finished velocity target keeps moving");
    });
    Struct_Trajectory t{};
    Trajectory_Init(&t, 1,2,10,0.001f);
    s.timing("Trajectory", "profile_tick_with_retarget_every_1000", repetitions, [&](int i){
        if (i % 1000 == 0) Trajectory_Set_Target_Position(&t, i%2000 == 0 ? 2 : -2);
        Trajectory_TIM_Calculate_PeriodElapsedCallback(&t);
        return Trajectory_Get_Position(&t);
    });
}

void slope(bench::Suite &s)
{
    s.run("Slope", "rise_fall_and_reverse", [&] {
        Struct_Slope f{};
        Slope_Init(&f, 0.25f,0.5f,SLOPE_FIRST_TARGET);
        const float expected[] = {0.25f,0.5f,0.75f,1,0.5f,0,-0.25f,-0.5f,-0.75f,-1,-1};
        double error = 0;
        for (int i=0; i<11; ++i) {
            Slope_Set_Target(&f, i < 4 ? 1 : -1);
            Slope_TIM_Calculate_PeriodElapsedCallback(&f);
            s.check(std::isfinite(Slope_Get_Out(&f)), "finite slew output");
            error = std::max(error,std::abs(double(Slope_Get_Out(&f)-expected[i])));
        }
        s.metric("max_schedule_error", error, "position");
        s.check(error == 0, "signed per-tick slew and exact endpoint");
        Slope_Set_Target(&f, NAN);
        Slope_TIM_Calculate_PeriodElapsedCallback(&f);
        s.check(Slope_Get_Out(&f) == -1, "nonfinite target holds last output");
    });
    s.run("Slope", "feedback_priority_and_zero_step", [&] {
        Struct_Slope f{};
        Slope_Init(&f, 0.25f,0.5f,SLOPE_FIRST_REAL);
        Slope_Set_Now_Real(&f, 1);
        Slope_Set_Target(&f, 2);
        Slope_TIM_Calculate_PeriodElapsedCallback(&f);
        s.check(Slope_Get_Out(&f) == 1.25f, "advance from measured point inside planning interval");
        Slope_Set_Increase_Value(&f, 0);
        Slope_Set_Now_Real(&f, -2);
        Slope_TIM_Calculate_PeriodElapsedCallback(&f);
        s.check(Slope_Get_Out(&f) == 1.25f, "zero step holds plan, outside feedback ignored");
    });
    Struct_Slope f{};
    Slope_Init(&f, 0.1f,0.2f,SLOPE_FIRST_TARGET);
    s.timing("Slope", "target_priority_tick", repetitions, [&](int i){
        Slope_Set_Target(&f, i%64 < 32 ? 1 : -1);
        Slope_TIM_Calculate_PeriodElapsedCallback(&f);
        return Slope_Get_Out(&f);
    });
}
} // namespace

int main(int argc, char **argv)
{
    bench::Suite suite("test_filters_and_shaping");
    alpha_beta(suite);
    iir(suite);
    frequency(suite);
    one_euro(suite);
    polynomial(suite);
    trajectory(suite);
    slope(suite);
    return suite.finish(argc,argv);
}
