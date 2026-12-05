#include "../../include/components/pid.hpp"

static constexpr float TWO_PI = 6.28318531f;

PID::PID(const PIDconstants& kpid_, float ticks_per_rev_, float out_limit_)
            : kpid(kpid_),
              ticks_per_rev(ticks_per_rev_),
              out_limit(out_limit_) {}

// float PID::ticksToRad(int ticks)
// {

//     return 0.0f;
// }

float PID::compute(float target_rads, int ticks, float dt) {

    if (dt <= 0.0f || ticks_per_rev <= 0.0f) return 0.0f;

    // primeira chamada: só guarda a referência de ticks (evita pico de velocidade)
    if (first_run) {

        last_ticks = ticks;
        first_run = false;
        return 0.0f;
    }

    // ticks -> rad/s
    float prev_measured = measured_rads;

    const uint32_t wrapped_delta = static_cast<uint32_t>(ticks) - static_cast<uint32_t>(last_ticks);
    int32_t delta;
    std::memcpy(&delta, &wrapped_delta, sizeof(delta));
    measured_rads = delta * (TWO_PI / ticks_per_rev) / dt;
    last_ticks = ticks;

    float error = target_rads - measured_rads;

    // anti-windup: a parcela integral nunca passa do limite de saída
    integral += error * dt;

    if (kpid.ki > 0.0f) {

        float i_limit = out_limit / kpid.ki;
        integral = std::clamp(integral, -i_limit, i_limit);
    }

    // derivada sobre a medida (evita pico quando o alvo muda de repente)
    float derivative = 0.0f;

    if (has_measure)
        derivative = -(measured_rads - prev_measured) / dt;

    has_measure = true;

    float out = kpid.kp * error + kpid.ki * integral + kpid.kd * derivative;

    return std::clamp(out, -out_limit, out_limit);
}

void PID::reset() {

    integral = 0.0f;
    measured_rads = 0.0f;
    first_run = true;
    has_measure = false;
}
