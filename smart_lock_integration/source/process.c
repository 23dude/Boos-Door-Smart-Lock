/* process.c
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


/************************************ NOTE *************************************
 *
 *  This is a reference solution so you can proceed with the lab even if you
 *  are uncertain of your Lab 3 solution. You can use this, as a starting point
 *  for your submission. Ideally you would use your own process.c from Lab 3
 *  and build your own multi-processing system from scratch!
 *
 *******************************************************************************/


#include <stdlib.h>
#include "3140_concur.h"
#include "realtime.h"

/* Global time and deadline counters (declared extern in realtime.h) */
volatile realtime_t current_time = {0, 0};
int process_deadline_met  = 0;
int process_deadline_miss = 0;

/* Three queues */
/* process_queue (non-RT ready) already declared in 3140_concur.h */
process_queue_t rt_ready_queue = {NULL};  /* RT ready, sorted by earliest deadline */
process_queue_t unready_queue  = {NULL};  /* RT not yet at start time, sorted by arrival */

/* ---- Helper functions ---- */

// Helper function: compare two realtime_t values
// Returns >0 if t1 is later, 0 if equal, <0 if t1 is earlier
int compare_time(realtime_t t1, realtime_t t2) {
    if (t1.sec != t2.sec) return (t1.sec > t2.sec) ? 1 : -1;
    if (t1.msec != t2.msec) return (t1.msec > t2.msec) ? 1 : -1;
    return 0;
}

// Helper function: insert a task into the RT Ready Queue sorted by absolute deadline (EDF core)
void enqueue_rt_ready(process_t *pcb) {
    process_t *curr = rt_ready_queue.head;
    process_t *prev = NULL;
    pcb->next = NULL;

    while (curr != NULL && compare_time(curr->deadline, pcb->deadline) <= 0) {
        prev = curr;
        curr = curr->next;
    }
    if (prev == NULL) {
        pcb->next = rt_ready_queue.head;
        rt_ready_queue.head = pcb;
    } else {
        pcb->next = curr;
        prev->next = pcb;
    }
}

// Helper function: insert a task into the Unready Queue sorted by arrival time
void enqueue_unready(process_t *pcb) {
    process_t *curr = unready_queue.head;
    process_t *prev = NULL;
    pcb->next = NULL;

    while (curr != NULL && compare_time(curr->arrival_time, pcb->arrival_time) <= 0) {
        prev = curr;
        curr = curr->next;
    }
    if (prev == NULL) {
        pcb->next = unready_queue.head;
        unready_queue.head = pcb;
    } else {
        pcb->next = curr;
        prev->next = pcb;
    }
}

/* ---- PIT Channel 1 service routine (1ms clock tick) ---- */
void PIT1_Service(void) {
    /* Clear Channel 1 interrupt flag (assembly does NOT clear it) */
    PIT->CHANNEL[1].TFLG = 1;

    /* Advance global clock by 1ms */
    current_time.msec++;
    if (current_time.msec >= 1000) {
        current_time.msec = 0;
        current_time.sec++;
    }
}

static void process_free(process_t *proc) {
	process_stack_free(proc->orig_sp, proc->n);
	free(proc);
}

/* Starts up the concurrent execution */
void process_start (void) {
	SIM->SCGC6 |= SIM_SCGC6_PIT_MASK;
	PIT->MCR = 0;
	PIT->CHANNEL[0].LDVAL = 240000; // 10ms @ 24MHz bus (BOARD_BootClockRUN)
	PIT->CHANNEL[1].LDVAL = 23999;  // 1ms  @ 24MHz bus (BOARD_BootClockRUN)
	PIT->CHANNEL[1].TCTRL = 3;      // TEN + TIE: enable timer + interrupt
	NVIC_EnableIRQ(PIT_IRQn);
	//Note: Channel 0 is still started by the stack frame restore (sp[n-18] = 0x3), not here.
	if (is_empty(&process_queue) && is_empty(&unready_queue)) return;

	process_begin();
}

/* Create a new non-real-time process */
int process_create (void (*f)(void), int n) {
	unsigned int *sp = process_stack_init(f, n);
	if (!sp) return -2;

	process_t *proc = (process_t*) malloc(sizeof(process_t));
	if (!proc) {
		process_stack_free(sp, n);
		return -1;
	}

	proc->sp = proc->orig_sp = sp;
	proc->n = n;
	proc->is_realtime = 0;
	proc->blocked = 0;   /* used by Lab 4 lock_blocking */

	enqueue(proc, &process_queue);

	return 0;
}

/* Create a new real-time process */
int process_rt_create(void (*f)(void), int n, realtime_t *start, realtime_t *deadline) {
	unsigned int *sp = process_stack_init(f, n);
	if (!sp) return -2;

	process_t *proc = (process_t *) malloc(sizeof(process_t));
	if (!proc) {
		process_stack_free(sp, n);
		return -1;
	}

	proc->sp = proc->orig_sp = sp;
	proc->n = n;
	proc->is_realtime = 1;
	proc->blocked = 0;   /* used by Lab 4 lock_blocking */
	proc->arrival_time = *start;

	/* Compute absolute deadline = start + relative_deadline */
	proc->deadline.msec = start->msec + deadline->msec;
	proc->deadline.sec  = start->sec  + deadline->sec + proc->deadline.msec / 1000;
	proc->deadline.msec %= 1000;

	enqueue_unready(proc);
	return 0;
}

/* Called by the runtime system to select another process.
   "cursp" = the stack pointer for the currently running process
*/
unsigned int * process_select (unsigned int * cursp) {

	/* A. Wake up RT tasks whose start time has arrived */
	while (!is_empty(&unready_queue) &&
	       compare_time(unready_queue.head->arrival_time, current_time) <= 0) {
		process_t *p = dequeue(&unready_queue);
		enqueue_rt_ready(p);
	}

	/* B. Handle the outgoing process */
	if (cursp) {
		/* Preempted OR voluntarily yielded (l_lock/cv_wait → process_blocked).
		 * Save SP unconditionally; only re-enqueue into ready queues if the
		 * task is NOT blocked. A blocked task has already enqueued itself on
		 * a lock or cv wait_queue inside the blocking primitive — re-adding
		 * it to process_queue/rt_ready_queue would cause it to run again
		 * immediately, defeating the block. */
		current_process_p->sp = cursp;
		if (current_process_p->blocked) {
			/* On a wait_queue elsewhere — do nothing here */
		} else if (current_process_p->is_realtime) {
			enqueue_rt_ready(current_process_p);
		} else {
			enqueue(current_process_p, &process_queue);
		}
	} else {
		/* Finished — check deadline, free resources */
		if (current_process_p) {
			if (current_process_p->is_realtime) {
				if (compare_time(current_time, current_process_p->deadline) <= 0)
					process_deadline_met++;
				else
					process_deadline_miss++;
			}
			process_free(current_process_p);
		}
	}

	/* C. Pick next process: RT first, then non-RT, else spin if future tasks remain */
	while (is_empty(&rt_ready_queue) && is_empty(&process_queue)) {
		if (is_empty(&unready_queue)) return NULL;  /* truly nothing left → exit */

		/* PIT Ch1 cannot fire here for two reasons:
		 * 1. 3140.s executes CPSID i before every call to process_select(),
		 *    masking all interrupts via PRIMASK.
		 * 2. When called from the PIT0 ISR, PIT0 and PIT1 share IRQ 22 —
		 *    the NVIC marks IRQ 22 "active", blocking re-entry even if
		 *    PRIMASK were cleared (e.g. via __enable_irq()).
		 * Poll TFLG1 directly to advance current_time instead. */
		if (PIT->CHANNEL[1].TFLG & 1) {
			PIT1_Service();  /* clears TFLG1, increments current_time */
		}

		while (!is_empty(&unready_queue) &&
		       compare_time(unready_queue.head->arrival_time, current_time) <= 0) {
			process_t *p = dequeue(&unready_queue);
			enqueue_rt_ready(p);
		}
	}

	if (!is_empty(&rt_ready_queue))
		current_process_p = dequeue(&rt_ready_queue);
	else
		current_process_p = dequeue(&process_queue);

	return current_process_p->sp;
}
