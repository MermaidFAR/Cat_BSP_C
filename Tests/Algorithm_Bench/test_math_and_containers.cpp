#include "bench_common.h"
#include "alg_basic.h"
#include "alg_complex.h"
#include "alg_fsm.h"
#include "alg_matrix.hpp"
#include "alg_pulse.h"
#include "alg_quaternion.h"
#include "alg_queue.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using Q = Struct_Quaternion_f32;
using V3 = Struct_Vec3_f32;
using M3 = Class_Matrix_f32<3, 3>;
using DQuat = std::array<double, 4>;
namespace matrix = Namespace_ALG_Matrix;

constexpr double pi = 3.14159265358979323846;

void peak(double &maximum, double value)
{
    if (!std::isfinite(value))
        throw std::runtime_error("non-finite error in numerical comparison");
    maximum = std::max(maximum, std::abs(value));
}

DQuat components(const Q &q)
{
    return {q.Data[0], q.Data[1], q.Data[2], q.Data[3]};
}

double norm(const DQuat &q)
{
    return std::hypot(std::hypot(q[0], q[1]), std::hypot(q[2], q[3]));
}

// Chord lengths on S^3 retain resolution near zero; q and -q denote the same rotation.
double angle_error(const Q &actual, const DQuat &target)
{
    DQuat a = components(actual);
    double a_norm = norm(a), t_norm = norm(target);
    DQuat sum, diff;
    for (int i = 0; i < 4; ++i) {
        sum[i] = a[i] / a_norm + target[i] / t_norm;
        diff[i] = a[i] / a_norm - target[i] / t_norm;
    }
    double d = norm(diff), u = norm(sum);
    return 4 * std::atan2(std::min(d, u), std::max(d, u));
}

Q euler_via_matrix(const V3 &angles)
{
    const M3 rotation = matrix::From_Euler_Angle(angles.Data[0], angles.Data[1], angles.Data[2]);
    Struct_Mat3_f32 input;
    std::copy_n(rotation.Data, 9, input.Data);
    return Quaternion_From_Rotation_Matrix(input);
}

void test_matrix(bench::Suite &s)
{
    s.run("Matrix", "rectangular_product_and_transpose", [&] {
        const float a[] = {2, -1, 3, 0.5f, 4, -2};
        const float b[] = {-1, 4, 2, 0, 3, 1};
        const Class_Matrix_f32<2, 3> left(a);
        const Class_Matrix_f32<3, 2> right(b);
        const auto product = left * right;
        const auto transposed = left.Get_Transpose();
        const double expected[] = {5, 11, 1.5, 0};
        double worst = 0;
        for (int i = 0; i < 4; ++i) peak(worst, product.Data[i] - expected[i]);
        for (int i = 0; i < 2; ++i)
            for (int j = 0; j < 3; ++j)
                peak(worst, transposed[j][i] - a[i * 3 + j]);
        s.metric("rectangular_max_abs_error", worst, "absolute");
        s.check(worst == 0, "products of the binary-exact inputs and transpose");
    });
    s.run("Matrix", "pivoted_inverse_residual", [&] {
        double worst = 0;
        for (int sample = 0; sample < 64; ++sample) {
            // A zero leading diagonal forces an exchange. Scalar powers of two
            // exercise scale invariance while preserving the input condition number.
            const float t = sample / 64.0f;
            const float values[] = {0, 2+t, 1, 3, -1, 0.125f+t, 1, 1, 4};
            const M3 a = M3(values) * std::ldexp(1.0f, (sample % 41) - 20);
            bool valid = false;
            const M3 inverse = a.Get_Inverse(&valid);
            s.check(valid && inverse.Is_Finite(), "invertible matrix accepted");
            for (int i = 0; i < 3; ++i) {
                double row_sum = 0;
                for (int j = 0; j < 3; ++j) {
                    double entry = 0;
                    for (int k = 0; k < 3; ++k) entry += (double)a[i][k] * inverse[k][j];
                    row_sum += std::abs(entry - (i == j ? 1.0 : 0.0));
                }
                peak(worst, row_sum);
            }
        }
        s.metric("inverse_max_residual_inf_norm", worst, "absolute");
        s.check(worst < 1e-5, "maximum absolute row sum of A times inverse minus identity");
    });
    s.run("Matrix", "singular_and_nonfinite_inverse", [&] {
        const float cases[][4] = {{1, 2, 2, 4}, {0, 0, 1, 4}, {1, NAN, 0, 1},
                                  {1, 0, INFINITY, 1}};
        for (const auto &data : cases) {
            bool valid = true;
            const auto inverse = Class_Matrix_f32<2, 2>(data).Get_Inverse(&valid);
            s.check(!valid, "explicit failure flag");
            for (float x : inverse.Data) s.check(x == 0, "finite zero placeholder");
        }
    });
    s.run("Matrix", "nan_matrix_equality", [&] {
        const float bad[] = {NAN}, good[] = {1};
        bool equal = Class_Matrix_f32<1, 1>(bad) == Class_Matrix_f32<1, 1>(good);
        s.expect(!equal, "MATRIX_NAN_EQUALS_FINITE",
                 "User_File/Middleware/Algorithm_Cpp/alg_matrix.hpp:269",
                 "Compare 1x1 matrices [NaN] and [1] with operator==.",
                 "The matrices compare unequal.", "The matrices compare equal.");
    });
    const float base[] = {0, 2, 1, 3, -1, 0.125f, 1, 1, 4};
    M3 a(base);
    s.timing("Matrix", "inverse_3x3", 40000, [&](int i) {
        a[0][2] = 1.0f + (i % 17) / 32.0f;
        return a.Get_Inverse().Data[i % 9];
    });
}

void test_quaternion(bench::Suite &s)
{
    s.run("Quaternion", "normalized_composition_10000", [&] {
        const V3 axis = {0, 0.6f, 0.8f};
        const float step_angle = 0.002f;
        const Q step = Quaternion_From_Axis_Angle(axis, step_angle);
        Q state;
        Quaternion_Default(&state);
        s.check(state.Data[0] == 1.0f && state.Data[1] == 0.0f &&
                state.Data[2] == 0.0f && state.Data[3] == 0.0f, "default quaternion is the identity");
        double norm_drift = 0, worst = 0;
        for (int i = 1; i <= 10000; ++i) {
            state = Quaternion_Normalize(Quaternion_Mul(state, step));
            const double half = 0.5 * (double)step_angle * i;
            const DQuat truth = {std::cos(half), 0, 0.6 * std::sin(half), 0.8 * std::sin(half)};
            peak(norm_drift, norm(components(state)) - 1);
            peak(worst, angle_error(state, truth));
        }
        s.metric("composition_max_unit_norm_error", norm_drift, "absolute");
        s.metric("composition_max_geodesic_error", worst * 180 / pi, "deg");
        s.check(norm_drift < 2e-7 && worst < 2e-4, "normalized rotations track analytic angles");
    });
    s.run("Quaternion", "regular_round_trips", [&] {
        double worst = 0;
        const V3 angles = {-0.7f, 0.4f, 1.1f};
        peak(worst, angle_error(Quaternion_From_Euler(angles), components(euler_via_matrix(angles))));
        const V3 axis = {0.6f, 0, -0.8f};
        for (float theta : {0.25f, 1.4f, 2.6f}) {
            const Q initial = Quaternion_From_Axis_Angle(axis, theta);
            const double half = theta * 0.5;
            const DQuat truth = {std::cos(half), 0.6 * std::sin(half), 0, -0.8 * std::sin(half)};
            peak(worst, angle_error(initial, truth));
            peak(worst, angle_error(Quaternion_From_Rotation_Matrix(Quaternion_To_Rotation_Matrix(initial)), truth));
            peak(worst, angle_error(euler_via_matrix(Quaternion_To_Euler(initial)), truth));
            peak(worst, angle_error(Quaternion_From_Euler(Quaternion_To_Euler(initial)), truth));
            const auto aa = Quaternion_To_Axis_Angle(initial);
            peak(worst, angle_error(Quaternion_From_Axis_Angle(Vec3_Create(aa.Data[0], aa.Data[1], aa.Data[2]), aa.Data[3]), truth));
        }
        for (const auto &axis : {Vec3_Create(1, 0, 0), Vec3_Create(0, 1, 0), Vec3_Create(0, 0, 1)}) {
            const Q q = Quaternion_From_Axis_Angle(axis, (float)pi);
            peak(worst, angle_error(Quaternion_From_Rotation_Matrix(Quaternion_To_Rotation_Matrix(q)), components(q)));
        }
        s.metric("regular_roundtrip_max_error", worst * 180 / pi, "deg");
        s.check(worst < 5e-6, "rotation equivalence through all nonsingular conversions");
    });
    s.run("Quaternion", "axis_angle_negative_x", [&] {
        const Q q = Quaternion_From_Axis_Angle(Vec3_Create(-1, 0, 0), (float)(pi / 2));
        double error = 0;
        for (const Q &rotation : {q, Quaternion_Scale(q, -1.0f)}) {
            const auto aa = Quaternion_To_Axis_Angle(rotation);
            s.check(aa.Data[0] >= 0 && std::abs(aa.Data[3]) <= pi,
                    "canonical axis and signed principal angle for both quaternion signs");
            peak(error, angle_error(Quaternion_From_Axis_Angle(Vec3_Create(aa.Data[0], aa.Data[1], aa.Data[2]), aa.Data[3]), components(q)));
        }
        s.metric("negative_axis_roundtrip_error", error * 180 / pi, "deg");
        s.expect(error < 5e-6, "QUAT_AXIS_ANGLE_SIGN",
                 "User_File/Middleware/Algorithm/Quaternion/alg_quaternion.c:335",
                 "Convert a +90 degree rotation about (-1,0,0) to axis-angle and back.",
                 "Both representations describe the same rotation.",
                 "Axis-angle round-trip error (deg) = " + std::to_string(error * 180 / pi));
    });
    s.run("Quaternion", "gimbal_lock_pitch_finite", [&] {
        for (int sign : {-1, 1}) {
            const Q q = Quaternion_Create(0.5f, 0.5f, sign * 0.5f, -sign * 0.5f);
            const auto e = Quaternion_To_Euler(q);
            s.check(Vec3_Is_Finite(e) && std::abs(e.Data[1] - sign * pi / 2) < 1e-6,
                    "yaw, pitch and roll stay finite at exact gimbal lock");
        }
    });
    s.run("Quaternion", "gimbal_lock_rotation_roundtrip", [&] {
        double error = 0;
        for (int sign : {-1, 1}) {
            const Q q = Quaternion_Create(0.5f, 0.5f, sign * 0.5f, -sign * 0.5f);
            const auto angles = Quaternion_To_Euler(q);
            s.check(angles.Data[2] == 0, "canonical zero roll at either pitch pole");
            peak(error, angle_error(euler_via_matrix(angles), components(q)));
            peak(error, angle_error(Quaternion_From_Euler(angles), components(q)));
        }
        s.metric("gimbal_lock_roundtrip_error", error * 180 / pi, "deg");
        s.expect(error < 5e-6, "QUAT_GIMBAL_ROTATION_LOSS",
                 "User_File/Middleware/Algorithm/Quaternion/alg_quaternion.c:306",
                 "Get_Euler_Angle() of (w,x,y,z)=(0.5,0.5,0.5,-0.5), rebuild ZYX rotation.",
                 "Euler angles can be nonunique, but must represent the input orientation.",
                 "Gimbal-lock round-trip error (deg) = " + std::to_string(error * 180 / pi));
    });
    s.run("Quaternion", "imaginary_basis_x", [&] {
        const Q x = Quaternion_Unit_Imaginary_X();
        s.expect(x.Data[0] == 0 && x.Data[1] == 1 && x.Data[2] == 0 && x.Data[3] == 0,
                 "QUAT_UNIT_I_IS_REAL", "User_File/Middleware/Algorithm/Quaternion/alg_quaternion.c:127",
                 "Call Unit_Imaginary_X().", "Expected (w,x,y,z)=(0,1,0,0).",
                 "Returned (w,x,y,z)=(1,0,0,0).");
    });
    const Q step = Quaternion_From_Axis_Angle(Vec3_Create(0, 1, 0), 0.003f);
    Q state = Quaternion_Identity();
    s.timing("Quaternion", "multiply_and_normalize", 250000, [&](int) {
        state = Quaternion_Normalize(Quaternion_Mul(state, step));
        return state.Data[0];
    });
}

void test_complex_basic(bench::Suite &s)
{
    s.run("Complex", "shared_geometric_epsilon", [&] {
        const float previous = Matrix_Compare_Epsilon;
        Matrix_Compare_Epsilon = 0.5f;
        const auto z = Complex_Inverse(Complex_Create(0.25f, 0));
        const auto rotation = Quaternion_To_Rotation_Matrix(Quaternion_Create(0, 0.25f, 0, 0));
        const float zero[] = {0}, small[] = {0.25f};
        const bool equal = Class_Matrix_f32<1, 1>(zero) == Class_Matrix_f32<1, 1>(small);
        Matrix_Compare_Epsilon = previous;
        s.check(equal && z.Real == 1 && z.Imaginary == 0 && rotation.Data[4] == 1,
                "C geometry and C++ matrix comparisons share the configured tolerance");
    });
    s.run("Complex", "arithmetic_and_polar", [&] {
        Struct_Complex_f32 unit;
        Complex_Default(&unit);
        s.check(unit.Real == 1.0f && unit.Imaginary == 0.0f, "default complex is the real unit");
        double worst = 0;
        for (int i = -25; i <= 25; ++i) {
            const Struct_Complex_f32 a = Complex_Create(i / 8.0f, -2.25f), b = Complex_Create(0.5f, i / 16.0f);
            const std::complex<double> x(a.Real, a.Imaginary), y(b.Real, b.Imaginary);
            const auto compare = [&](const Struct_Complex_f32 &z, std::complex<double> truth) {
                peak(worst, std::abs(std::complex<double>(z.Real, z.Imaginary) - truth));
            };
            compare(Complex_Mul(a, b), x * y);
            compare(Complex_Div(a, b), x / y);
            compare(Complex_Inverse(a), 1.0 / x);
            compare(Complex_Conjugate(a), std::conj(x));
            compare(Complex_Polar(2, i / 8.0f), std::polar(2.0, i / 8.0));
        }
        s.metric("complex_max_abs_error", worst, "absolute");
        s.check(worst < 2e-6, "agreement with standard double complex arithmetic");
    });
    const Struct_Complex_f32 divisor = Complex_Create(0.7f, -0.4f);
    s.timing("Complex", "complex_division", 200000, [&](int i) {
        const Struct_Complex_f32 z = Complex_Create(2, i % 37);
        const auto out = Complex_Div(z, divisor);
        return out.Imaginary + out.Real;
    });
    s.run("Basic", "mapping_and_nonfinite", [&] {
        s.check(Basic_Math_Float_To_Int(-5, -1, 1, 10, 30) == 10, "low limit");
        s.check(Basic_Math_Float_To_Int(-0.5f, 1, -1, 10, 30) == 25, "descending input");
        s.check(Basic_Math_Float_To_Int(1, -1, 1, INT32_MIN, INT32_MAX) == INT32_MAX, "int32 endpoint");
        s.check(Basic_Math_Int_To_Float(2, 0, 1, 1, 4) == 7, "extrapolating integer mapping");
        s.check(Basic_Math_Float_To_Int(NAN, 0, 1, 1, 2) == 0, "invalid source sample");
        s.check(Basic_Math_Int_To_Float(2, 1, 1, 0, 1) == 0, "degenerate mapping domain");
        s.check(Basic_Math_Is_Invalid_Float(INFINITY) && Basic_Math_Is_Invalid_Float(NAN)
                && !Basic_Math_Is_Invalid_Float(std::numeric_limits<float>::denorm_min())
                && !Basic_Math_Is_Invalid_Float(-0.0f), "library float validity policy");
        uint32_t raw32 = 0x80010203U;
        Basic_Math_Endian_Reverse_32(&raw32);
        s.check(raw32 == 0x03020180U, "in-place 32-bit endian reverse handles high-bit MSB");
        uint32_t overlap32 = 0x80010203U;
        s.check(Basic_Math_Endian_Reverse_32_Copy(&overlap32, &overlap32) == 0x03020180U && overlap32 == 0x03020180U,
                "overlapping 32-bit endian reverse swaps bytes safely");
    });
    s.run("Basic", "sinc_and_angle_wrap", [&] {
        double worst = 0;
        for (int i = -160; i <= 160; ++i) {
            const double x = i / 8.0;
            peak(worst, Basic_Math_Sinc((float)x) - (i == 0 ? 1 : std::sin(x) / x));
            const double wrapped = x - 8.0 * std::floor((x + 4.0) / 8.0);
            s.check(Basic_Math_Modulus_Normalization((float)x, 8) == wrapped,
                    "half-open wrap interval");
        }
        s.metric("sinc_max_abs_error", worst, "absolute");
        s.check(worst < 1e-7, "sinc agrees with double and its removable limit");
    });
    s.timing("Basic", "sinc", 200000, [](int i) { return Basic_Math_Sinc((i % 513) * 0.125f); });
}

unsigned pulse_a, pulse_b;
void count_a() { ++pulse_a; }
void count_b() { ++pulse_b; }

void test_containers(bench::Suite &s)
{
    s.run("FSM", "transition_and_residence", [&] {
        ALG_FSM_DEFINE(fsm, 3);
        FSM_Init(&fsm, fsm.Status, fsm.Status_Max, 2);
        double worst_count_error = 0;
        const unsigned sequence[] = {2, 1, 0, 2, 2};
        for (unsigned next : sequence) {
            FSM_Set_Status(&fsm, next);
            s.check(FSM_Get_Now_Status_Serial(&fsm) == next, "state select");
            for (unsigned idx = 0; idx < 3; ++idx) {
                s.check((fsm.Status[idx].Status_Stage == FSM_STATUS_STAGE_ENABLE) == (idx == next)
                        && fsm.Status[idx].Count_Time == 0, "exclusive active state and counter reset");
            }
            for (unsigned tick = 1; tick <= 5; ++tick) {
                FSM_TIM_Calculate_PeriodElapsedCallback(&fsm);
                peak(worst_count_error, (double)fsm.Status[next].Count_Time - tick);
            }
        }
        s.metric("residence_max_counter_error", worst_count_error, "ticks");
        s.check(worst_count_error == 0, "residence time advances");
    });
    ALG_FSM_DEFINE(fsm, 3);
    FSM_Init(&fsm, fsm.Status, fsm.Status_Max, 0);
    s.timing("FSM", "transition_and_tick", 200000, [&](int i) {
        FSM_Set_Status(&fsm, i % 3);
        FSM_TIM_Calculate_PeriodElapsedCallback(&fsm);
        return fsm.Status[(i + 1) % 3].Count_Time + FSM_Get_Now_Status_Serial(&fsm);
    });
    s.run("Queue", "full_fifo_wraparound_and_clear", [&] {
        ALG_QUEUE_DEFINE(q, int, 3);
        Queue_Init(&q, q.Buffer, q.Elem_Size, q.Max_Size);
        s.check(Queue_Get_Length(&q) == 0, "empty initial state");
        for (int i = 0; i < 3; ++i) s.check(Queue_Push(&q, &i), "fill queue");
        double worst_payload_error = 0;
        for (int i = 0; i < 30; ++i) {
            const int overflow = 999, next = i + 3;
            int front, rear, popped;
            s.check(!Queue_Push(&q, &overflow), "full queue rejects push");
            s.check(Queue_Get_Length(&q) == 3 && Queue_Get_Front(&q, &front) && front == i
                    && Queue_Get_Rear(&q, &rear) && rear == i + 2, "overflow preserves both endpoints");
            s.check(Queue_Pop(&q, &popped), "nonempty pop");
            peak(worst_payload_error, (double)popped - i);
            s.check(Queue_Push(&q, &next), "wraparound push");
        }
        s.metric("fifo_max_payload_error", worst_payload_error, "integer");
        s.check(worst_payload_error == 0, "oldest entry removed");
        int out;
        for (int expected = 30; expected <= 32; ++expected)
            s.check(Queue_Pop(&q, &out) && out == expected, "drain after repeated wraparound");
        s.check(Queue_Get_Length(&q) == 0, "queue drained");
        const int seven = 7, eight = 8;
        s.check(Queue_Push(&q, &seven), "reuse empty queue");
        Queue_Clear(&q);
        s.check(Queue_Push(&q, &eight) && Queue_Get_Length(&q) == 1
                && Queue_Pop(&q, &out) && out == eight && Queue_Get_Length(&q) == 0, "clear and reuse");
    });
    s.run("Queue", "empty_pop_stale_value", [&] {
        ALG_QUEUE_DEFINE(q, int, 1);
        Queue_Init(&q, q.Buffer, q.Elem_Size, q.Max_Size);
        const int input = 7;
        int out = 0;
        s.check(Queue_Push(&q, &input) && Queue_Pop(&q, &out) && out == input
                && Queue_Get_Length(&q) == 0, "single item consumed");
        out = -1;
        s.expect(!Queue_Pop(&q, &out) && out == -1, "QUEUE_EMPTY_POP_REPEATS_PAYLOAD",
                 "User_File/Middleware/Algorithm/Queue/alg_queue.c",
                 "Capacity 1: push one item, pop twice.",
                 "Empty pop reports failure and preserves destination.", "Empty pop delivered a consumed payload.");
    });
    ALG_QUEUE_DEFINE(queue, int, 3);
    Queue_Init(&queue, queue.Buffer, queue.Elem_Size, queue.Max_Size);
    const int first = 3, second = 4;
    Queue_Push(&queue, &first);
    Queue_Push(&queue, &second);
    s.timing("Queue", "fifo_push_pop", 200000, [&](int i) {
        int out = 0;
        Queue_Push(&queue, &i);
        Queue_Pop(&queue, &out);
        return out;
    });
    const PulseEntry_t entries[] = {{3, count_a}, {5, count_b}};
    s.run("Pulse", "periodic_dispatch_boundaries", [&] {
        pulse_a = pulse_b = 0;
        Pulse_Dispatch(nullptr, 0, 0);
        double worst_dispatch_error = 0;
        for (uint32_t tick = 0; tick <= 30; ++tick) {
            Pulse_Dispatch(entries, 2, tick);
            peak(worst_dispatch_error, (double)pulse_a - (1 + tick / 3));
            peak(worst_dispatch_error, (double)pulse_b - (1 + tick / 5));
        }
        s.metric("dispatch_max_event_count_error", worst_dispatch_error, "callbacks");
        s.check(worst_dispatch_error == 0, "all due callbacks fire at the expected ticks");
        // Each call dispatches the supplied tick; repetition does not implement edge debouncing.
        Pulse_Dispatch(entries, 2, 30);
        s.check(pulse_a == 12 && pulse_b == 8, "repeat call on a due tick");
        Pulse_Dispatch(entries, 2, UINT32_MAX);
        s.check(pulse_a == 13 && pulse_b == 9, "largest uint32 tick");
    });
    s.timing("Pulse", "dispatch_two_periods", 200000, [&](int i) {
        Pulse_Dispatch(entries, 2, (uint32_t)i);
        return pulse_a + pulse_b;
    });
}
} // namespace

int main(int argc, char **argv)
{
    bench::Suite suite("test_math_and_containers");
    test_matrix(suite);
    test_quaternion(suite);
    test_complex_basic(suite);
    test_containers(suite);
    return suite.finish(argc, argv);
}
