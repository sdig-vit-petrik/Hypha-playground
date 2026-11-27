// LD_PRELOAD shim: logs every epoll_wait of the process (monotonic time at the call, the timeout it
// asked for, monotonic time at the return, the number of events) to $EPOLL_TRACE_OUT at exit.
// Built with: gcc -O2 -shared -fPIC epoll_trace.c -o epoll_trace.so -ldl
#define _GNU_SOURCE
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/epoll.h>
#include <time.h>

typedef struct { long long enter, exit; int timeout, ret; } Row;
static Row rows[4000000];
static volatile long count;

static long long mono(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

int epoll_wait(int epfd, struct epoll_event* events, int maxevents, int timeout)
{
    static int (*real)(int, struct epoll_event*, int, int);
    if (!real) real = dlsym(RTLD_NEXT, "epoll_wait");
    long i = __sync_fetch_and_add(&count, 1);
    long long t0 = mono();
    int ret = real(epfd, events, maxevents, timeout);
    if (i < 4000000) rows[i] = (Row){t0, mono(), timeout, ret};
    return ret;
}

__attribute__((destructor)) static void dump(void)
{
    const char* path = getenv("EPOLL_TRACE_OUT");
    FILE* f = fopen(path ? path : "epoll_trace.csv", "w");
    if (!f) return;
    fprintf(f, "enter_ns,timeout_ms,exit_ns,ret\n");
    for (long i = 0; i < count && i < 4000000; i++)
        fprintf(f, "%lld,%d,%lld,%d\n", rows[i].enter, rows[i].timeout, rows[i].exit, rows[i].ret);
    fclose(f);
}
