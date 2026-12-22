/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef _SYS_PONG_CPU_PERF_H_
#define _SYS_PONG_CPU_PERF_H_

#include <sys/cdefs.h>
#include <sys/types.h>

__BEGIN_DECLS

void pong_cpu_perf_init(void);
int pong_cpu_perf_status(char *out, size_t cap);
int pong_cpu_perf_set(const char *what, int value);
void pong_cpu_perf_input(void);

__END_DECLS

#endif /* _SYS_PONG_CPU_PERF_H_ */
