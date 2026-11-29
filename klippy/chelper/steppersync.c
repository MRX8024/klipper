// Stepper step transmit synchronization
//
// Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

// The steppersync object is used to synchronize the output of mcu
// step commands.  The mcu can only queue a limited number of step
// commands - this code tracks when items on the mcu step queue become
// free so that new commands can be transmitted.  It also ensures the
// mcu step queue is ordered between steppers so that no stepper
// starves the other steppers of space in the mcu step queue.

#include <math.h> // sqrt
#include <pthread.h> // pthread_mutex_lock
#include <stddef.h> // offsetof
#include <stdlib.h> // malloc
#include <string.h> // memset
#include "compiler.h" // __visible
#include "pyhelper.h" // set_thread_name
#include "itersolve.h" // itersolve_generate_steps
#include "serialqueue.h" // struct queue_message
#include "stepcompress.h" // stepcompress_flush
#include "steppersync.h" // steppersync_alloc
#include "trapq.h" // trapq_check_sentinels


/****************************************************************
 * SyncEmitter - message generation for each stepper
 ****************************************************************/

struct steppersync;
static void steppersync_note_done(struct steppersync *ss
                                  , struct syncemitter *failed_se);

struct syncemitter {
    // List node for storage in steppersync list
    struct list_node ss_node;
    struct steppersync *ss;
    // Transmit message queue
    struct list_head msg_queue;
    // Thread for step generation
    struct stepcompress *sc;
    struct stepper_kinematics *sk;
    struct trapq *tq;
    char name[16];
    pthread_t tid;
    // The lock is not held while the background thread generates steps
    pthread_mutex_t lock; // protects variables below
    pthread_cond_t cond;
    int have_work;
    double bg_gen_steps_time;
    uint64_t bg_flush_clock, bg_clear_history_clock;
    double last_commanded_pos;
    // Step message generation
    struct list_head steps_list;
    uint32_t oid;
    int32_t queue_step_msgtag, set_next_step_dir_msgtag;
    int invert_sdir, mcu_sdir;
    // Step history tracking
    int64_t last_position;
    struct list_head history_list;
};

// Wait for the background thread to finish step generation
static void
se_wait_idle(struct syncemitter *se)
{
    while (se->have_work > 0)
        pthread_cond_wait(&se->cond, &se->lock);
}

// Store a reference to stepper_kinematics
void __visible
syncemitter_set_stepper_kinematics(struct syncemitter *se
                                   , struct stepper_kinematics *sk)
{
    double pos = sk ? itersolve_get_commanded_pos(sk) : 0.;
    pthread_mutex_lock(&se->lock);
    se_wait_idle(se);
    se->sk = sk;
    se->last_commanded_pos = pos;
    pthread_mutex_unlock(&se->lock);
}

// Report current stepper_kinematics
struct stepper_kinematics * __visible
syncemitter_get_stepper_kinematics(struct syncemitter *se)
{
    return se->sk;
}

// Set the trapq used for step generation
void __visible
syncemitter_set_trapq(struct syncemitter *se, struct trapq *tq
                      , double step_dist)
{
    pthread_mutex_lock(&se->lock);
    se_wait_idle(se);
    se->tq = tq;
    struct stepper_kinematics *sk = se->sk;
    pthread_mutex_unlock(&se->lock);
    if (sk)
        itersolve_set_step_dist(sk, step_dist);
}

// Report current trapq
struct trapq * __visible
syncemitter_get_trapq(struct syncemitter *se)
{
    return se->tq;
}

// Check if the stepper is likely to be active before the given time
double __visible
syncemitter_check_active(struct syncemitter *se, double flush_time)
{
    if (!se->sk || !se->tq)
        return 0.;
    trapq_check_sentinels(se->tq);
    return itersolve_check_active(se->sk, &se->tq->moves, flush_time);
}

// Set the stepper position from a cartesian coordinate
void __visible
syncemitter_set_position(struct syncemitter *se, double x, double y, double z)
{
    itersolve_set_position(se->sk, x, y, z);
    double pos = itersolve_get_commanded_pos(se->sk);
    pthread_mutex_lock(&se->lock);
    se->last_commanded_pos = pos;
    pthread_mutex_unlock(&se->lock);
}

// Report the stepper position after the last step generation
double __visible
syncemitter_get_last_commanded_pos(struct syncemitter *se)
{
    pthread_mutex_lock(&se->lock);
    double pos = se->last_commanded_pos;
    pthread_mutex_unlock(&se->lock);
    return pos;
}

// Queue an mcu command that will consume space in the mcu move queue
void __visible
syncemitter_queue_msg(struct syncemitter *se, uint64_t req_clock
                      , uint32_t *data, int len)
{
    struct queue_message *qm = message_alloc_and_encode(data, len);
    qm->min_clock = qm->req_clock = req_clock;
    pthread_mutex_lock(&se->lock);
    list_add_tail(&qm->node, &se->msg_queue);
    pthread_mutex_unlock(&se->lock);
}

// Create mcu commands for new steps and move them to the history list
static void
se_queue_steps(struct syncemitter *se)
{
    while (!list_empty(&se->steps_list)) {
        struct steps *s = list_first_entry(&se->steps_list, struct steps
                                           , node);
        list_del(&s->node);
        uint64_t last_step_clock = s->first_clock - s->interval;
        int count = s->step_count < 0 ? -s->step_count : s->step_count;
        int mcu_sdir = (s->step_count > 0) ^ se->invert_sdir;
        if (mcu_sdir != se->mcu_sdir) {
            // Queue a set_next_step_dir command
            se->mcu_sdir = mcu_sdir;
            uint32_t msg[3] = {
                se->set_next_step_dir_msgtag, se->oid, mcu_sdir
            };
            struct queue_message *qm = message_alloc_and_encode(msg, 3);
            qm->req_clock = last_step_clock;
            list_add_tail(&qm->node, &se->msg_queue);
        }
        // Queue a queue_step command
        uint32_t msg[5] = {
            se->queue_step_msgtag, se->oid, s->interval, count, s->add
        };
        struct queue_message *qm = message_alloc_and_encode(msg, 5);
        qm->min_clock = qm->req_clock = last_step_clock;
        if (count == 1 && s->first_clock >= last_step_clock + CLOCK_DIFF_MAX)
            qm->req_clock = s->first_clock;
        list_add_tail(&qm->node, &se->msg_queue);
        // Store in history
        s->start_position = se->last_position;
        se->last_position += s->step_count;
        list_add_head(&s->node, &se->history_list);
    }
}

// Expire the step history older than the given clock
static void
se_history_expire(struct syncemitter *se, uint64_t end_clock)
{
    while (!list_empty(&se->history_list)) {
        struct steps *s = list_last_entry(&se->history_list, struct steps
                                          , node);
        if (s->last_clock > end_clock)
            break;
        list_del(&s->node);
        free(s);
    }
}

// Fill stepper message id information
void __visible
syncemitter_step_fill(struct syncemitter *se, uint32_t oid, uint32_t max_error
                      , int32_t queue_step_msgtag
                      , int32_t set_next_step_dir_msgtag)
{
    pthread_mutex_lock(&se->lock);
    se_wait_idle(se);
    stepcompress_fill(se->sc, oid, max_error);
    se->oid = oid;
    se->queue_step_msgtag = queue_step_msgtag;
    se->set_next_step_dir_msgtag = set_next_step_dir_msgtag;
    pthread_mutex_unlock(&se->lock);
}

// Set the inverted stepper direction flag
void __visible
syncemitter_step_set_invert_sdir(struct syncemitter *se, uint32_t invert_sdir)
{
    pthread_mutex_lock(&se->lock);
    se->invert_sdir = !!invert_sdir;
    pthread_mutex_unlock(&se->lock);
}

// Flush pending steps and reset the step clock
int __visible
syncemitter_step_reset(struct syncemitter *se, uint64_t last_step_clock)
{
    pthread_mutex_lock(&se->lock);
    se_wait_idle(se);
    int ret = stepcompress_reset(se->sc, last_step_clock);
    se_queue_steps(se);
    se->mcu_sdir = -1;
    pthread_mutex_unlock(&se->lock);
    return ret;
}

// Flush pending steps and set the last stepper position
int __visible
syncemitter_step_set_last_position(struct syncemitter *se, uint64_t clock
                                   , int64_t last_position)
{
    pthread_mutex_lock(&se->lock);
    se_wait_idle(se);
    int ret = stepcompress_flush(se->sc, UINT64_MAX);
    se_queue_steps(se);
    if (!ret) {
        se->last_position = last_position;
        // Add a marker to the history list
        struct steps *s = malloc(sizeof(*s));
        memset(s, 0, sizeof(*s));
        s->first_clock = s->last_clock = clock;
        s->start_position = last_position;
        list_add_head(&s->node, &se->history_list);
    }
    pthread_mutex_unlock(&se->lock);
    return ret;
}

// Search history of moves to find a past position at a given clock
int64_t __visible
syncemitter_step_find_past_position(struct syncemitter *se, uint64_t clock)
{
    pthread_mutex_lock(&se->lock);
    int64_t res = se->last_position;
    struct steps *s;
    list_for_each_entry(s, &se->history_list, node) {
        if (clock < s->first_clock) {
            res = s->start_position;
            continue;
        }
        if (clock >= s->last_clock) {
            res = s->start_position + s->step_count;
            break;
        }
        int32_t interval = s->interval, add = s->add;
        int32_t ticks = (int32_t)(clock - s->first_clock) + interval, offset;
        if (!add) {
            offset = ticks / interval;
        } else {
            // Solve for "count" using quadratic formula
            double a = .5 * add, b = interval - .5 * add, c = -ticks;
            offset = (sqrt(b*b - 4*a*c) - b) / (2. * a);
        }
        if (s->step_count < 0)
            res = s->start_position - offset;
        else
            res = s->start_position + offset;
        break;
    }
    pthread_mutex_unlock(&se->lock);
    return res;
}

// Return history of queue_step commands
int __visible
syncemitter_step_extract_old(struct syncemitter *se
                             , struct pull_history_steps *p, int max
                             , uint64_t start_clock, uint64_t end_clock)
{
    pthread_mutex_lock(&se->lock);
    int res = 0;
    struct steps *s;
    list_for_each_entry(s, &se->history_list, node) {
        if (start_clock >= s->last_clock || res >= max)
            break;
        if (end_clock <= s->first_clock)
            continue;
        p->first_clock = s->first_clock;
        p->last_clock = s->last_clock;
        p->start_position = s->start_position;
        p->step_count = s->step_count;
        p->interval = s->interval;
        p->add = s->add;
        p++;
        res++;
    }
    pthread_mutex_unlock(&se->lock);
    return res;
}

// Generate steps (via itersolve) and flush
static int32_t
se_generate_steps(struct syncemitter *se, double gen_steps_time
                  , uint64_t flush_clock)
{
    // Generate steps
    struct list_head *moves = se->tq ? &se->tq->moves : NULL;
    int32_t ret = itersolve_generate_steps(se->sk, se->sc, moves
                                           , gen_steps_time);
    if (ret)
        return ret;
    // Flush steps
    return stepcompress_flush(se->sc, flush_clock);
}

// Main background thread for generating steps
static void *
se_background_thread(void *data)
{
    struct syncemitter *se = data;
    set_thread_name(se->name);

    pthread_mutex_lock(&se->lock);
    for (;;) {
        if (!se->have_work) {
            pthread_cond_wait(&se->cond, &se->lock);
            continue;
        }
        if (se->have_work < 0)
            // Exit request
            break;

        // Request to generate steps
        double gen_steps_time = se->bg_gen_steps_time;
        uint64_t flush_clock = se->bg_flush_clock;
        pthread_mutex_unlock(&se->lock);
        int32_t ret = se_generate_steps(se, gen_steps_time, flush_clock);
        double pos = itersolve_get_commanded_pos(se->sk);
        pthread_mutex_lock(&se->lock);

        // Queue mcu commands and update history
        se_queue_steps(se);
        if (!ret)
            se_history_expire(se, se->bg_clear_history_clock);
        se->last_commanded_pos = pos;
        if (ret)
            errorf("Error in syncemitter '%s' step generation", se->name);
        se->have_work = 0;
        pthread_cond_signal(&se->cond);
        pthread_mutex_unlock(&se->lock);

        // Transmit messages if this is the last emitter on the mcu
        steppersync_note_done(se->ss, ret ? se : NULL);
        pthread_mutex_lock(&se->lock);
    }
    pthread_mutex_unlock(&se->lock);

    return NULL;
}

// Signal background thread to start step generation
static void
se_start_gen_steps(struct syncemitter *se, double gen_steps_time
                   , uint64_t flush_clock, uint64_t clear_history_clock)
{
    if (!se->sc || !se->sk)
        return;
    pthread_mutex_lock(&se->lock);
    while (se->have_work)
        pthread_cond_wait(&se->cond, &se->lock);
    se->bg_gen_steps_time = gen_steps_time;
    se->bg_flush_clock = flush_clock;
    se->bg_clear_history_clock = clear_history_clock;
    se->have_work = 1;
    pthread_mutex_unlock(&se->lock);
    pthread_cond_signal(&se->cond);
}

// Allocate syncemitter and start thread
static struct syncemitter *
syncemitter_alloc(char name[16], int alloc_stepcompress)
{
    struct syncemitter *se = malloc(sizeof(*se));
    memset(se, 0, sizeof(*se));
    list_init(&se->msg_queue);
    list_init(&se->steps_list);
    list_init(&se->history_list);
    se->mcu_sdir = -1;
    strncpy(se->name, name, sizeof(se->name));
    se->name[sizeof(se->name)-1] = '\0';
    int ret = pthread_mutex_init(&se->lock, NULL);
    if (ret)
        goto fail;
    if (!alloc_stepcompress)
        return se;
    se->sc = stepcompress_alloc(&se->steps_list);
    ret = pthread_cond_init(&se->cond, NULL);
    if (ret)
        goto fail;
    ret = pthread_create(&se->tid, NULL, se_background_thread, se);
    if (ret)
        goto fail;
    return se;
fail:
    report_errno("se alloc", ret);
    return NULL;
}

// Free syncemitter and exit background thread
static void
syncemitter_free(struct syncemitter *se)
{
    if (!se)
        return;
    if (se->sc) {
        pthread_mutex_lock(&se->lock);
        while (se->have_work)
            pthread_cond_wait(&se->cond, &se->lock);
        se->have_work = -1;
        pthread_cond_signal(&se->cond);
        pthread_mutex_unlock(&se->lock);
        int ret = pthread_join(se->tid, NULL);
        if (ret)
            report_errno("se pthread_join", ret);
        stepcompress_free(se->sc);
    }
    se_history_expire(se, UINT64_MAX);
    message_queue_free(&se->msg_queue);
    free(se);
}


/****************************************************************
 * StepperSync - sort move queue for a micro-controller
 ****************************************************************/

struct steppersync {
    // List node for storage in steppersyncmgr list
    struct list_node ssm_node;
    struct steppersyncmgr *ssm;
    // Serial port
    struct serialqueue *sq;
    struct command_queue *cq;
    // The syncemitters that generate messages on this mcu
    struct list_head se_list;
    // Convert from time to clock
    struct clock_estimate ce;
    // Storage for list of pending move clocks
    uint64_t *move_clocks;
    int num_move_clocks;
    // Step generation pass tracking, protected by the ssm lock
    uint64_t flush_clock;
    int pending_count, have_error;
};

// Allocate a new syncemitter instance
struct syncemitter * __visible
steppersync_alloc_syncemitter(struct steppersync *ss, char name[16]
                              , int alloc_stepcompress)
{
    struct syncemitter *se = syncemitter_alloc(name, alloc_stepcompress);
    if (se) {
        se->ss = ss;
        list_add_tail(&se->ss_node, &ss->se_list);
    }
    return se;
}

// Fill information on mcu move queue
void __visible
steppersync_setup_movequeue(struct steppersync *ss, struct serialqueue *sq
                            , int move_num)
{
    serialqueue_free_commandqueue(ss->cq);
    free(ss->move_clocks);

    ss->sq = sq;
    ss->cq = serialqueue_alloc_commandqueue();

    ss->move_clocks = malloc(sizeof(*ss->move_clocks)*move_num);
    memset(ss->move_clocks, 0, sizeof(*ss->move_clocks)*move_num);
    ss->num_move_clocks = move_num;
}

// Set the conversion rate of 'print_time' to mcu clock
void __visible
steppersync_set_time(struct steppersync *ss, double time_offset
                     , double mcu_freq)
{
    clock_fill(&ss->ce, mcu_freq, time_offset, 0);
    struct syncemitter *se;
    list_for_each_entry(se, &ss->se_list, ss_node) {
        if (se->sc)
            stepcompress_set_time(se->sc, time_offset, mcu_freq);
    }
}

// Implement a binary heap algorithm to track when the next available
// 'struct move' in the mcu will be available
static void
heap_replace(struct steppersync *ss, uint64_t req_clock)
{
    uint64_t *mc = ss->move_clocks;
    int nmc = ss->num_move_clocks, pos = 0;
    for (;;) {
        int child1_pos = 2*pos+1, child2_pos = 2*pos+2;
        uint64_t child2_clock = child2_pos < nmc ? mc[child2_pos] : UINT64_MAX;
        uint64_t child1_clock = child1_pos < nmc ? mc[child1_pos] : UINT64_MAX;
        if (req_clock <= child1_clock && req_clock <= child2_clock) {
            mc[pos] = req_clock;
            break;
        }
        if (child1_clock < child2_clock) {
            mc[pos] = child1_clock;
            pos = child1_pos;
        } else {
            mc[pos] = child2_clock;
            pos = child2_pos;
        }
    }
}

// Find and transmit any scheduled steps prior to the given 'move_clock'
static void
steppersync_flush(struct steppersync *ss, uint64_t move_clock)
{
    struct syncemitter *se;
    list_for_each_entry(se, &ss->se_list, ss_node) {
        pthread_mutex_lock(&se->lock);
    }

    // Order commands by the reqclock of each pending command
    struct list_head msgs;
    list_init(&msgs);
    for (;;) {
        // Find message with lowest reqclock
        uint64_t req_clock = MAX_CLOCK;
        struct queue_message *qm = NULL;
        struct syncemitter *se;
        list_for_each_entry(se, &ss->se_list, ss_node) {
            if (!list_empty(&se->msg_queue)) {
                struct queue_message *m = list_first_entry(
                    &se->msg_queue, struct queue_message, node);
                if (m->req_clock < req_clock) {
                    qm = m;
                    req_clock = m->req_clock;
                }
            }
        }
        if (!qm || (qm->min_clock && req_clock > move_clock))
            break;

        uint64_t next_avail = ss->move_clocks[0];
        if (qm->min_clock)
            // The qm->min_clock field is overloaded to indicate that
            // the command uses the 'move queue' and to store the time
            // that move queue item becomes available.
            heap_replace(ss, qm->min_clock);
        // Reset the min_clock to its normal meaning (minimum transmit time)
        qm->min_clock = next_avail;

        // Batch this command
        list_del(&qm->node);
        list_add_tail(&qm->node, &msgs);
    }

    list_for_each_entry(se, &ss->se_list, ss_node) {
        pthread_mutex_unlock(&se->lock);
    }

    // Transmit commands
    if (!list_empty(&msgs))
        serialqueue_send_batch(ss->sq, ss->cq, &msgs);
}


/****************************************************************
 * StepperSyncMgr - manage a list of steppersync
 ****************************************************************/

struct steppersyncmgr {
    struct list_head ss_list;
    pthread_mutex_t lock; // protects variables below
    pthread_cond_t cond;
    int pending_count;
    struct syncemitter *failed_se;
};

// The last syncemitter to finish on an mcu transmits its messages
static void
steppersync_note_done(struct steppersync *ss, struct syncemitter *failed_se)
{
    struct steppersyncmgr *ssm = ss->ssm;
    pthread_mutex_lock(&ssm->lock);
    if (failed_se) {
        ss->have_error = 1;
        ssm->failed_se = failed_se;
    }
    int is_last = !--ss->pending_count;
    int have_error = ss->have_error;
    pthread_mutex_unlock(&ssm->lock);
    if (!is_last)
        return;
    if (!have_error)
        steppersync_flush(ss, ss->flush_clock);
    pthread_mutex_lock(&ssm->lock);
    if (!--ssm->pending_count)
        pthread_cond_broadcast(&ssm->cond);
    pthread_mutex_unlock(&ssm->lock);
}

// Wait for the step generation pass to complete
static void
ssm_wait_idle(struct steppersyncmgr *ssm)
{
    while (ssm->pending_count)
        pthread_cond_wait(&ssm->cond, &ssm->lock);
}

// Allocate a new 'steppersyncmgr' object
struct steppersyncmgr * __visible
steppersyncmgr_alloc(void)
{
    struct steppersyncmgr *ssm = malloc(sizeof(*ssm));
    memset(ssm, 0, sizeof(*ssm));
    list_init(&ssm->ss_list);
    int ret = pthread_mutex_init(&ssm->lock, NULL);
    if (!ret)
        ret = pthread_cond_init(&ssm->cond, NULL);
    if (ret) {
        report_errno("ssm alloc", ret);
        free(ssm);
        return NULL;
    }
    return ssm;
}

// Free memory associated with a 'steppersync' object
void __visible
steppersyncmgr_free(struct steppersyncmgr *ssm)
{
    if (!ssm)
        return;
    pthread_mutex_lock(&ssm->lock);
    ssm_wait_idle(ssm);
    pthread_mutex_unlock(&ssm->lock);
    while (!list_empty(&ssm->ss_list)) {
        struct steppersync *ss = list_first_entry(
            &ssm->ss_list, struct steppersync, ssm_node);
        list_del(&ss->ssm_node);
        free(ss->move_clocks);
        serialqueue_free_commandqueue(ss->cq);
        while (!list_empty(&ss->se_list)) {
            struct syncemitter *se = list_first_entry(
                &ss->se_list, struct syncemitter, ss_node);
            list_del(&se->ss_node);
            syncemitter_free(se);
        }
        free(ss);
    }
    pthread_cond_destroy(&ssm->cond);
    pthread_mutex_destroy(&ssm->lock);
    free(ssm);
}

// Allocate a new 'steppersync' object
struct steppersync * __visible
steppersyncmgr_alloc_steppersync(struct steppersyncmgr *ssm)
{
    struct steppersync *ss = malloc(sizeof(*ss));
    memset(ss, 0, sizeof(*ss));
    ss->ssm = ssm;
    list_init(&ss->se_list);
    list_add_tail(&ss->ssm_node, &ssm->ss_list);
    return ss;
}

// Start generating and transmitting steps in the background
void __visible
steppersyncmgr_start_gen_steps(struct steppersyncmgr *ssm, double flush_time
                               , double gen_steps_time
                               , double clear_history_time)
{
    pthread_mutex_lock(&ssm->lock);
    ssm_wait_idle(ssm);
    ssm->failed_se = NULL;
    pthread_mutex_unlock(&ssm->lock);
    struct steppersync *ss;
    // Prepare trapqs for step generation
    list_for_each_entry(ss, &ssm->ss_list, ssm_node) {
        struct syncemitter *se;
        list_for_each_entry(se, &ss->se_list, ss_node) {
            if (se->sc && se->sk && se->tq)
                trapq_check_sentinels(se->tq);
        }
    }
    // Setup pass tracking
    pthread_mutex_lock(&ssm->lock);
    list_for_each_entry(ss, &ssm->ss_list, ssm_node) {
        ss->flush_clock = clock_from_time(&ss->ce, flush_time);
        ss->have_error = 0;
        ss->pending_count = 0;
        struct syncemitter *se;
        list_for_each_entry(se, &ss->se_list, ss_node) {
            if (se->sc && se->sk)
                ss->pending_count++;
        }
        if (ss->pending_count)
            ssm->pending_count++;
    }
    pthread_mutex_unlock(&ssm->lock);
    // Transmit messages on mcus without step generation
    list_for_each_entry(ss, &ssm->ss_list, ssm_node) {
        if (!ss->pending_count)
            steppersync_flush(ss, ss->flush_clock);
    }
    // Start step generation threads
    list_for_each_entry(ss, &ssm->ss_list, ssm_node) {
        uint64_t clear_clock = clock_from_time(&ss->ce, clear_history_time);
        struct syncemitter *se;
        list_for_each_entry(se, &ss->se_list, ss_node) {
            se_start_gen_steps(se, gen_steps_time, ss->flush_clock
                               , clear_clock);
        }
    }
}

// Report if a background step generation pass is still in progress
int __visible
steppersyncmgr_is_busy(struct steppersyncmgr *ssm)
{
    pthread_mutex_lock(&ssm->lock);
    int busy = ssm->pending_count > 0;
    pthread_mutex_unlock(&ssm->lock);
    return busy;
}

// Wait for the step generation pass and report any failed syncemitter
struct syncemitter * __visible
steppersyncmgr_finalize(struct steppersyncmgr *ssm)
{
    pthread_mutex_lock(&ssm->lock);
    ssm_wait_idle(ssm);
    struct syncemitter *failed_se = ssm->failed_se;
    pthread_mutex_unlock(&ssm->lock);
    return failed_se;
}
