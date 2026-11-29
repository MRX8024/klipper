#ifndef STEPPERSYNC_H
#define STEPPERSYNC_H

#include <stdint.h> // uint64_t

struct pull_history_steps {
    uint64_t first_clock, last_clock;
    int64_t start_position;
    uint64_t interval;
    int step_count, add;
};

struct syncemitter;
void syncemitter_step_fill(struct syncemitter *se, uint32_t oid
                           , uint32_t max_error, int32_t queue_step_msgtag
                           , int32_t set_next_step_dir_msgtag);
void syncemitter_step_set_invert_sdir(struct syncemitter *se
                                      , uint32_t invert_sdir);
int syncemitter_step_reset(struct syncemitter *se, uint64_t last_step_clock);
int syncemitter_step_set_last_position(struct syncemitter *se, uint64_t clock
                                       , int64_t last_position);
int64_t syncemitter_step_find_past_position(struct syncemitter *se
                                            , uint64_t clock);
int syncemitter_step_extract_old(struct syncemitter *se
                                 , struct pull_history_steps *p, int max
                                 , uint64_t start_clock, uint64_t end_clock);
void syncemitter_set_stepper_kinematics(struct syncemitter *se
                                        , struct stepper_kinematics *sk);
struct stepper_kinematics *syncemitter_get_stepper_kinematics(
    struct syncemitter *se);
struct trapq;
void syncemitter_set_trapq(struct syncemitter *se, struct trapq *tq
                           , double step_dist);
struct trapq *syncemitter_get_trapq(struct syncemitter *se);
double syncemitter_check_active(struct syncemitter *se, double flush_time);
void syncemitter_set_position(struct syncemitter *se
                              , double x, double y, double z);
double syncemitter_get_last_commanded_pos(struct syncemitter *se);
void syncemitter_queue_msg(struct syncemitter *se, uint64_t req_clock
                           , uint32_t *data, int len);

struct steppersync;
struct syncemitter *steppersync_alloc_syncemitter(
    struct steppersync *ss, char name[16], int alloc_stepcompress);
void steppersync_setup_movequeue(struct steppersync *ss, struct serialqueue *sq
                                 , int move_num);
void steppersync_set_time(struct steppersync *ss, double time_offset
                          , double mcu_freq);

struct steppersyncmgr *steppersyncmgr_alloc(void);
void steppersyncmgr_free(struct steppersyncmgr *ssm);
struct serialqueue;
struct steppersync *steppersyncmgr_alloc_steppersync(
    struct steppersyncmgr *ssm);
void steppersyncmgr_start_gen_steps(struct steppersyncmgr *ssm
                                    , double flush_time
                                    , double gen_steps_time
                                    , double clear_history_time);
int steppersyncmgr_is_busy(struct steppersyncmgr *ssm);
struct syncemitter *steppersyncmgr_finalize(struct steppersyncmgr *ssm);

#endif // steppersync.h
