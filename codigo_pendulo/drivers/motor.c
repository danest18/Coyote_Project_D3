#include "config.h"
#include "drivers/motor.h"
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#ifndef MOTOR_PID_DIRECT
#define MOTOR_PID_DIRECT 0
#endif
static int target, applied, direction;
static bool armed, waiting;
static uint64_t last_command, stopped_at;
#if !MOTOR_PID_DIRECT
static uint64_t last_step;
#endif
static uint16_t top;
static void output(unsigned duty) {
    pwm_set_gpio_level(MOTOR_GPIO_PWM, (uint16_t)(((uint32_t)(top+1u)*duty)/100u));
}
static void disable_output(void) {
    output(0); gpio_put(MOTOR_GPIO_EN,MOTOR_EN_STOP_LEVEL); applied=0;
}
void motor_init(void) {
    const uint pins[]={MOTOR_GPIO_EN,MOTOR_GPIO_DIR,MOTOR_GPIO_PWM};
    for(unsigned i=0;i<3;i++){gpio_init(pins[i]);gpio_put(pins[i],i==0 ? MOTOR_EN_STOP_LEVEL : i==1 ? MOTOR_DIR_FORWARD_LEVEL : 0);gpio_set_dir(pins[i],GPIO_OUT);}
    uint slice=pwm_gpio_to_slice_num(MOTOR_GPIO_PWM);
    pwm_config c=pwm_get_default_config();
    pwm_config_set_clkdiv(&c, 4.0f);
    top=(uint16_t)(clock_get_hz(clk_sys)/(4u*MOTOR_PWM_HZ)-1u);
    pwm_config_set_wrap(&c,top); pwm_init(slice,&c,false); output(0);
    gpio_set_function(MOTOR_GPIO_PWM,GPIO_FUNC_PWM); pwm_set_enabled(slice,true);
    direction=1; stopped_at=time_us_64(); disable_output();
}
void motor_stop(void) {
    if(armed || applied || waiting) stopped_at=time_us_64();
    armed=false; waiting=false; target=0; disable_output();
}
void motor_arm(void) { if(!armed){armed=true;target=0;last_command=time_us_64();} }
void motor_set_command(int duty) {
    if(!armed)return;
    if(duty>(int)MOTOR_MAX_DUTY)duty=MOTOR_MAX_DUTY;
    if(duty<-(int)MOTOR_MAX_DUTY)duty=-(int)MOTOR_MAX_DUTY;
    target=duty;last_command=time_us_64();
}
void motor_poll(void) {
    uint64_t now=time_us_64();
    if(!armed)return;
#if MOTOR_COMMAND_TIMEOUT_US > 0u
    if(now-last_command>=MOTOR_COMMAND_TIMEOUT_US){motor_stop();return;}
#endif
    if(!target){if(applied){disable_output();stopped_at=now;}waiting=false;return;}
    int desired=target<0?-1:1;
#if MOTOR_PID_DIRECT
    // Solo main_pid: sin rampa de software de 1 % cada 50 ms.
    // Al invertir, quitar PWM y EN; esperar sin bloquear antes de F/R.
    if(desired!=direction){
        if(applied){disable_output();stopped_at=now;}
        if(now-stopped_at<PID_MOTOR_REVERSE_US){waiting=true;return;}
        direction=desired;
        gpio_put(MOTOR_GPIO_DIR,direction<0 ? MOTOR_DIR_REVERSE_LEVEL : MOTOR_DIR_FORWARD_LEVEL);
    }
    waiting=false;
    output((unsigned)(target<0?-target:target));
    gpio_put(MOTOR_GPIO_EN,MOTOR_EN_RUN_LEVEL);
    applied=target;
    return;
#else
    if(desired!=direction){
        if(applied)disable_output();
        direction=desired;
        gpio_put(MOTOR_GPIO_DIR,direction<0 ? MOTOR_DIR_REVERSE_LEVEL : MOTOR_DIR_FORWARD_LEVEL);
        waiting=false;
        stopped_at=now;
        last_step=now;
        int goal=target<0?-target:target;
        gpio_put(MOTOR_GPIO_EN,MOTOR_EN_RUN_LEVEL);
        output((unsigned)goal);
        applied=direction*goal;
        return;
    }
    waiting=false;
#if MOTOR_REVERSE_WAIT_US > 0
    if(now-stopped_at<MOTOR_REVERSE_WAIT_US)return;
#endif
    if(now-last_step<MOTOR_RAMP_PERIOD_US)return;
    last_step=now;
    int mag=applied<0?-applied:applied, goal=target<0?-target:target;
    if(mag<goal){mag+=MOTOR_RAMP_STEP;if(mag>goal)mag=goal;}
    else if(mag>goal){mag-=MOTOR_RAMP_STEP;if(mag<goal)mag=goal;}
    gpio_put(MOTOR_GPIO_EN,MOTOR_EN_RUN_LEVEL);output((unsigned)mag);applied=direction*mag;
#endif
}
motor_sample_t motor_get_sample(void){return (motor_sample_t){target,applied,armed,waiting};}
