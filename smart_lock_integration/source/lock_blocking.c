#include "lock.h"        // Provides lock_t type definition and function declarations
#include "3140_concur.h" // Provides __disable_irq(), __enable_irq() etc. (via MKL46Z4.h)

void l_init(lock_t* l) {
    l->flag = 0;              // Initialize lock to free
    l->wait_queue.head = NULL; // Initialize the lock's dedicated wait queue to empty
}

void l_lock(lock_t* l) {
    __disable_irq(); // Disable interrupts to protect the critical section

    if (l->flag == 1) {
        // Lock unavailable: mark as blocked, enqueue into dedicated wait queue, trigger context switch
        current_process_p->blocked = 1;
        enqueue(current_process_p, &(l->wait_queue));
        process_blocked(); // Provided by runtime: yields CPU to the next ready task
    } else {
        // Lock available: acquire it
        l->flag = 1;
    }

    __enable_irq();
}

void l_unlock(lock_t* l) {
    __disable_irq();

    if (is_empty(&(l->wait_queue))) {
        // No tasks waiting: simply release the lock
        l->flag = 0;
    } else {
        // Tasks are waiting: dequeue the first task, unblock it, and move it to the ready queue
        // Note: flag stays 1 — lock ownership is directly transferred to the woken task
        process_t* p = dequeue(&(l->wait_queue));
        p->blocked = 0;
        enqueue(p, &process_queue);
    }

    __enable_irq();
}

/* ---------------------------------------------------------------------------
 * Condition variable implementation.
 * cv_wait reuses l_unlock's transfer logic inline (cannot call l_unlock
 * directly — its trailing __enable_irq would break the atomicity between
 * releasing the lock and enqueuing self on cv->wait_queue). After the
 * yielded process resumes, it re-acquires the lock via the regular l_lock
 * path so all standard mutex semantics still apply.
 * ------------------------------------------------------------------------- */

void cv_init(cv_t* cv) {
    cv->wait_queue.head = NULL;
}

void cv_wait(cv_t* cv, lock_t* l) {
    __disable_irq();

    /* Atomic-release the mutex (inlined l_unlock body, no __enable_irq tail) */
    if (is_empty(&(l->wait_queue))) {
        l->flag = 0;
    } else {
        process_t* p = dequeue(&(l->wait_queue));
        p->blocked = 0;
        enqueue(p, &process_queue);
    }

    /* Block self on the cv's wait queue and yield. process_blocked() does
     * CPSIE i + SVC #2; control returns here when cv_signal moves us back
     * to process_queue and the scheduler picks us up. */
    current_process_p->blocked = 1;
    enqueue(current_process_p, &(cv->wait_queue));
    process_blocked();

    /* IRQ is enabled by the resume path in 3140.s; re-disable defensively
     * is unnecessary. Reacquire the mutex via the standard path. */
    __enable_irq();
    l_lock(l);
}

void cv_signal(cv_t* cv) {
    __disable_irq();

    if (!is_empty(&(cv->wait_queue))) {
        process_t* p = dequeue(&(cv->wait_queue));
        p->blocked = 0;
        enqueue(p, &process_queue);
    }

    __enable_irq();
}
