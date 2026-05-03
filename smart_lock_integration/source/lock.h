/* lock.h
 *
 * Nils Napp
 * Cornell University
 * All right reserved
 *
 * Jan 2024
 * Ithaca NY
 *
 * This file is part of the ECE3140/CS3420 offering for Spring 2024. If you
 * are not part of this class you should not have access to this file. Do not
 * post, share, or otherwise distribute this file. We will consider it an AI
 * violation if you do. If you somehow get this code and you are NOT enrolled
 * the Spring 2024 version of ECE3140 please contact the course staff
 * immediately and describe how you found it.
 */

#ifndef __LOCK_H_INCLUDED__
#define __LOCK_H_INCLUDED__

#include "3140_concur.h"

typedef struct lock_ {
	int flag;                   // 0 = free, 1 = acquired
	process_queue_t wait_queue; // dedicated wait queue for this lock
} lock_t;

/**
 * Initialises the lock structure
 *
 * @param l pointer to lock to be initialised
 */
void l_init(lock_t* l);

/**
 * Grab the lock or block the process until lock is available
 *
 * @param l pointer to lock to be grabbed
 */
void l_lock(lock_t* l);

/**
 * Release the lock along with the first process that may be waiting on
 * the lock. This ensures fairness wrt lock acquisition.
 *
 * @param l pointer to lock to be unlocked
 */
void l_unlock(lock_t* l);

/* ---------------------------------------------------------------------------
 * Condition variable for task-task event signalling.
 * Co-located with lock_t because cv_wait must atomically release/re-acquire
 * the associated mutex, and the implementation reuses l_unlock's transfer
 * logic inline.
 * ------------------------------------------------------------------------- */
typedef struct cv_ {
    process_queue_t wait_queue;
} cv_t;

void cv_init(cv_t* cv);

/* Atomically releases l, blocks the caller on cv, and re-acquires l on wake.
 * Caller MUST hold l before calling. Spurious wakes are possible — always
 * check the predicate in a while loop. */
void cv_wait(cv_t* cv, lock_t* l);

/* Wakes the head waiter (if any) by moving it from cv->wait_queue to the
 * main process_queue. No-op if no waiter. Should be called while holding
 * the mutex that guards the predicate to avoid lost wakeups. */
void cv_signal(cv_t* cv);

#endif /* __LOCK_H_INCLUDED */
