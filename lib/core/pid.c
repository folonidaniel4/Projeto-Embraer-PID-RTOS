#include "pid.h"

void pid_init(Pid *p, float kp, float ki, float kd, float dt){
    p->kp = kp; p->ki = ki; p->kd = kd; p->dt = dt;
    p->integral = 0.0f; p->prev_err = 0.0f;
    p->out_min = -1e30f; p->out_max = 1e30f;
}

void pid_set_limits(Pid *p, float out_min, float out_max){
    p->out_min = out_min; p->out_max = out_max;
}

float pid_update(Pid *p, float err){
    float d = (err - p->prev_err) / p->dt;
    float integral = p->integral + err * p->dt;
    float u = p->kp * err + p->ki * integral + p->kd * d;

    if(u > p->out_max) u = p->out_max;
    else if(u < p->out_min) u = p->out_min;
    else p->integral = integral; // Só integra se não saturou

    p->prev_err = err;
    return u;
}