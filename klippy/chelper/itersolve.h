#ifndef ITERSOLVE_H
#define ITERSOLVE_H

#include <pthread.h> // pthread_mutex_t
#include <stdint.h> // int32_t

enum {
    AF_X = 1 << 0, AF_Y = 1 << 1, AF_Z = 1 << 2,
};

struct stepper_kinematics;
struct move;
typedef double (*sk_calc_callback)(struct stepper_kinematics *sk, struct move *m
                                   , double move_time);
typedef void (*sk_post_callback)(struct stepper_kinematics *sk);
// The lock protects all fields, a wrapped orig_sk is only changed after
// a full step generation flush
struct stepper_kinematics {
    pthread_mutex_t lock;
    double step_dist, commanded_pos;

    double last_flush_time, last_move_time;
    int active_flags;
    double gen_steps_pre_active, gen_steps_post_active;

    sk_calc_callback calc_position_cb;
    sk_post_callback post_cb;
};

void itersolve_init(struct stepper_kinematics *sk);
struct stepcompress;
struct list_head;
int32_t itersolve_generate_steps(struct stepper_kinematics *sk
                                 , struct stepcompress *sc
                                 , struct list_head *moves, double flush_time);
double itersolve_check_active(struct stepper_kinematics *sk
                              , struct list_head *moves, double flush_time);
int32_t itersolve_is_active_axis(struct stepper_kinematics *sk, char axis);
void itersolve_set_step_dist(struct stepper_kinematics *sk, double step_dist);
double itersolve_calc_position_from_coord(struct stepper_kinematics *sk
                                          , double x, double y, double z);
void itersolve_set_position(struct stepper_kinematics *sk
                            , double x, double y, double z);
double itersolve_get_commanded_pos(struct stepper_kinematics *sk);
double itersolve_get_gen_steps_pre_active(struct stepper_kinematics *sk);
double itersolve_get_gen_steps_post_active(struct stepper_kinematics *sk);

#endif // itersolve.h
