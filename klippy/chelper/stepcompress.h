#ifndef STEPCOMPRESS_H
#define STEPCOMPRESS_H

#include <stdint.h> // uint32_t
#include "list.h" // struct list_node

#define ERROR_RET -989898989

// Maximium clock delta between messages in the queue
#define CLOCK_DIFF_MAX (3<<28)

// A sequence of steps that maps to a single queue_step command
struct steps {
    struct list_node node;
    uint64_t first_clock, last_clock;
    int64_t start_position;
    uint64_t interval;
    int step_count, add;
};

struct stepcompress *stepcompress_alloc(struct list_head *steps_list);
void stepcompress_fill(struct stepcompress *sc, uint32_t oid, uint32_t max_error);
void stepcompress_free(struct stepcompress *sc);
int stepcompress_get_step_dir(struct stepcompress *sc);
void stepcompress_set_time(struct stepcompress *sc
                           , double time_offset, double mcu_freq);
int stepcompress_append(struct stepcompress *sc, int sdir
                        , double print_time, double step_time);
int stepcompress_commit(struct stepcompress *sc);
int stepcompress_flush(struct stepcompress *sc, uint64_t move_clock);
int stepcompress_reset(struct stepcompress *sc, uint64_t last_step_clock);

#endif // stepcompress.h
