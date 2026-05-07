/*
 * process.h
 *
 * Nils Napp
 * Cornell University
 * All right reserved
 *
 * Jan 2024
 * Ithaca NY
 *
 * This file is part of the ECE3140/CS3420 offering for Spring 2024. If you are not part
 * of this class you should not have access to this file. Do not post, share, or otherwise
 * distribute this file. We will consider it an AI violation if you do.
 */

#ifndef PROCESS_H_
#define PROCESS_H_

#include "realtime.h"

struct process_state{
	unsigned int *sp;
	unsigned int *orig_sp;
	int n;
	struct process_state * next;
	/* used by Lab 4 lock_blocking (kept in integration for Step 2c state_lock) */
	int blocked;             // 0 = runnable, 1 = parked on lock wait queue
	/* Lab 5 additions */
	int is_realtime;         // 0 = non-RT, 1 = RT
	realtime_t arrival_time; // absolute time when task becomes eligible
	realtime_t deadline;     // absolute deadline (start + relative_deadline)
};

typedef struct process_state process_t;


#endif /* PROCESS_H_ */
