#ifndef PID_H
#define PID_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct{
    float kp, ki, kd;
    float integral, prev_err;
    float out_min, out_max;
}Pid;

void pid_init(Pid *p, float kp, float ki, float kd, float dt);
void pid_set_limits(Pid *p, float out_min, float out_max);
float pid_update(Pid *p, float err);

#ifdef __cplusplus
}
#endif

#endif