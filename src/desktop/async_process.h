#ifndef SS_ASYNC_PROCESS_H
#define SS_ASYNC_PROCESS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
typedef struct SSAsyncProcess {pid_t pid,group;uint64_t cancel_ns,force_ns;int out_fd,err_fd,exit_code;char *out,*err;size_t out_size,err_size,out_capacity,err_capacity;bool active,worker_cancel,done,overflow,ready,cancel_pending,cancel_sent;} SSAsyncProcess;
bool ss_async_start(SSAsyncProcess *p,char *const argv[]);
void ss_async_shutdown(SSAsyncProcess *p,bool worker);
void ss_async_poll(SSAsyncProcess *p);
void ss_async_cancel(SSAsyncProcess *p,bool worker);
const char *ss_async_json(const SSAsyncProcess *p);
void ss_async_dispose(SSAsyncProcess *p);
#endif
