// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

/* Sensors start concurrently, each result reaches its own slot, a sensor whose thread cannot be
 * created still starts, a start that failed while peers held bandwidth is retried once after
 * they finish, and a frame is matched to the nearest exposure within 10 ms. */
#include <stdlib.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <pthread.h>
#include <unistd.h>
#endif

#include "rift-tracker-start.h"
#include "test_util.h"

static int fail_create_at = -1, creates;

#ifdef _WIN32
struct ohmd_thread { HANDLE h; unsigned int (*fn)(void *); void *arg; };
static DWORD WINAPI trampoline(LPVOID p) { struct ohmd_thread *t = p; return t->fn(t->arg); }
ohmd_thread *ohmd_create_thread(ohmd_context *ctx, unsigned int (*fn)(void *), void *arg)
{
	(void)ctx;
	if (creates++ == fail_create_at) return NULL;
	struct ohmd_thread *t = calloc(1, sizeof *t);
	t->fn = fn; t->arg = arg;
	t->h = CreateThread(NULL, 0, trampoline, t, 0, NULL);
	return t;
}
void ohmd_destroy_thread(ohmd_thread *t) { WaitForSingleObject(t->h, INFINITE); CloseHandle(t->h); free(t); }
static void nap(void) { Sleep(1); }
#else
struct ohmd_thread { pthread_t t; unsigned int (*fn)(void *); void *arg; };
static void *trampoline(void *p) { struct ohmd_thread *t = p; t->fn(t->arg); return NULL; }
ohmd_thread *ohmd_create_thread(ohmd_context *ctx, unsigned int (*fn)(void *), void *arg)
{
	(void)ctx;
	if (creates++ == fail_create_at) return NULL;
	struct ohmd_thread *t = calloc(1, sizeof *t);
	t->fn = fn; t->arg = arg;
	pthread_create(&t->t, NULL, trampoline, t);
	return t;
}
void ohmd_destroy_thread(ohmd_thread *t) { pthread_join(t->t, NULL); free(t); }
static void nap(void) { usleep(1000); }
#endif

#define N 5
static volatile int arrived;
static int threaded_n;

/* Succeeds for even ids. With threads, each waits until every threaded start has begun, which
 * only happens if they run at once. */
static bool fake_start(void *item, bool retry)
{
	int id = *(int *)item;
	(void)retry;
	__atomic_add_fetch(&arrived, 1, __ATOMIC_SEQ_CST);
	for (int w = 0; w < 5000 && __atomic_load_n(&arrived, __ATOMIC_SEQ_CST) < threaded_n; w++)
		nap();
	return id % 2 == 0;
}

static void run(int fail_at, int expect_arrived_before_wait)
{
	int ids[N]; bool ok[N];
	rift_start_job jobs[N]; ohmd_thread *threads[N];
	for (int i = 0; i < N; i++) { ids[i] = i; jobs[i].item = ids + i; }
	arrived = 0; creates = 0; fail_create_at = fail_at;
	threaded_n = expect_arrived_before_wait;
	time_t t0 = time(NULL);
	rift_start_all(NULL, ok, N, fake_start, jobs, threads);
	CHECK(time(NULL) - t0 < 3);
	/* Each odd id fails twice: once concurrently, once on its serial retry. */
	CHECK(arrived == N + N / 2);
	for (int i = 0; i < N; i++)
		CHECK(ok[i] == (i % 2 == 0));
}

/* A bus with bandwidth for one stream. Item 0 reserves it, then fails setup and releases it
 * only after item 1 has seen the reservation; item 1 fails while overlapped, but succeeds once
 * retried alone. Each call's retry flag is
 * recorded so the caller can keep a first error that its retry would overwrite. */
static volatile int bus_users, calls[2], observed;
static bool retried[2][2];
static bool contended_start(void *item, bool retry)
{
	int id = *(int *)item;
	int call = __atomic_add_fetch(&calls[id], 1, __ATOMIC_SEQ_CST);
	bool ok;
	if (call <= 2)
		retried[id][call - 1] = retry;
	if (id == 0) {
		__atomic_add_fetch(&bus_users, 1, __ATOMIC_SEQ_CST);
		for (int w = 0; !retry && w < 5000 && !__atomic_load_n(&observed, __ATOMIC_SEQ_CST); w++)
			nap();
		__atomic_sub_fetch(&bus_users, 1, __ATOMIC_SEQ_CST);
		ok = false;
	} else if (!retry) {
		for (int w = 0; w < 5000 && __atomic_load_n(&bus_users, __ATOMIC_SEQ_CST) == 0; w++)
			nap();
		ok = __atomic_load_n(&bus_users, __ATOMIC_SEQ_CST) == 0;
		__atomic_store_n(&observed, 1, __ATOMIC_SEQ_CST);
	} else {
		ok = __atomic_load_n(&bus_users, __ATOMIC_SEQ_CST) == 0;
	}
	return ok;
}

int main(void)
{
	run(-1, N);
	/* The third thread fails to start: its sensor starts inline and the rest still overlap. */
	run(2, 3);

	int ids[2] = { 0, 1 }; bool ok[2];
	rift_start_job jobs[2] = { { .item = ids }, { .item = ids + 1 } }; ohmd_thread *threads[2];
	creates = 0; fail_create_at = -1;
	rift_start_all(NULL, ok, 2, contended_start, jobs, threads);
	CHECK(!ok[0] && ok[1]);
	CHECK(calls[0] == 2 && calls[1] == 2);
	CHECK(!retried[0][0] && retried[0][1] && !retried[1][0] && retried[1][1]);

	uint64_t ts[4] = { 100000000, 108000000, 112000000, 130000000 };
	CHECK(rift_nearest_ts(ts, 4, 111000000, 10000000) == 2);
	CHECK(rift_nearest_ts(ts, 4, 107000000, 10000000) == 1);
	CHECK(rift_nearest_ts(ts, 4, 95000000, 10000000) == 0);
	CHECK(rift_nearest_ts(ts, 4, 121000000, 10000000) == 2);
	CHECK(rift_nearest_ts(ts, 4, 150000000, 10000000) == -1);
	CHECK(rift_nearest_ts(ts, 4, 140000000, 10000000) == -1);
	CHECK(rift_nearest_ts(ts, 0, 100000000, 10000000) == -1);
	return 0;
}
