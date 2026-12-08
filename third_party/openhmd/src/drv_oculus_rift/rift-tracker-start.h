// SPDX-License-Identifier: BSL-1.0
/* Oculus Rift driver - concurrent sensor start and exposure association helpers */

#ifndef __RIFT_TRACKER_START_H__
#define __RIFT_TRACKER_START_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "../platform.h"

/* retry is true on the serial second attempt after a failed first one. */
typedef bool (*rift_start_fn)(void *item, bool retry);

typedef struct {
	rift_start_fn fn;
	void *item;
	bool ok;
	bool retry;
} rift_start_job;

static unsigned int rift_start_job_run(void *arg)
{
	rift_start_job *job = arg;
	job->ok = job->fn(job->item, job->retry);
	return 0;
}

/* Runs fn on every jobs[i].item, which the caller sets, concurrently and stores each result in
 * ok[i]. Every call has returned when this does. An item whose thread cannot be created runs on
 * the calling thread instead. A failed fn must release what it acquired: once every concurrent
 * call has returned, each failed item is retried once, one at a time, so a start that lost USB
 * bandwidth to a peer that later failed and released it still succeeds. A retry may fail for a reason of its own, such as
 * resources the first attempt kept, so fn should keep the first attempt's error when its retry fails.
 * The caller must hold no
 * lock that fn takes. jobs and threads hold n entries each. */
static inline void rift_start_all(ohmd_context *ctx, bool *ok, size_t n, rift_start_fn fn,
	rift_start_job *jobs, ohmd_thread **threads)
{
	size_t i;
	for (i = 0; i < n; i++) {
		jobs[i].fn = fn;
		jobs[i].ok = false;
		jobs[i].retry = false;
		threads[i] = n > 1 ? ohmd_create_thread(ctx, rift_start_job_run, jobs + i) : NULL;
		if (!threads[i])
			rift_start_job_run(jobs + i);
	}
	for (i = 0; i < n; i++) {
		if (threads[i])
			ohmd_destroy_thread(threads[i]);
	}
	for (i = 0; i < n; i++) {
		if (n > 1 && !jobs[i].ok) {
			jobs[i].retry = true;
			rift_start_job_run(jobs + i);
		}
		ok[i] = jobs[i].ok;
	}
}

/* Index of the timestamp in ts[0..n) nearest to t within +/- window_ns, or -1 if none. */
static inline int rift_nearest_ts(const uint64_t *ts, int n, uint64_t t, uint64_t window_ns)
{
	int i, best = -1;
	uint64_t best_d = 0;
	for (i = 0; i < n; i++) {
		uint64_t d = t > ts[i] ? t - ts[i] : ts[i] - t;
		if (d < window_ns && (best < 0 || d < best_d)) {
			best = i;
			best_d = d;
		}
	}
	return best;
}

#endif
