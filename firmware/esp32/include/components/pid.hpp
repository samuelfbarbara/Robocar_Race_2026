#pragma once

#include "../define.hpp"

struct PIDconstants
{
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
};

class PID {

    private:

        PIDconstants kpid;
        float ticks_per_rev; // ticks_per_rev: ticks do encoder por volta da roda
        float out_limit; // out_limit: saída máxima em duty (positiva ou negativa)

        int last_ticks = 0;
        float measured_rads = 0.0f;
        float integral = 0.0f;

        bool first_run = true;     // ainda sem referência de ticks
        bool has_measure = false;  // ainda sem velocidade medida (derivada)


    public:

        PID(const PIDconstants& kpid, float ticks_per_rev, float out_limit);


        // ticks: posição acumulada do encoder, dt em segundos. Retorna a correção em duty
        float compute(float target_rads, int ticks, float dt);

        float ticksToRads();

        void reset();

        float get_measured_rads() const {
            return measured_rads;
        }

};
