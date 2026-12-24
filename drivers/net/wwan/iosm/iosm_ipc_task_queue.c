// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2020-21 Intel Corporation.
 */

#include "iosm_ipc_imem.h"
#include "iosm_ipc_task_queue.h"

/* Actual tasklet function, will be called whenever tasklet is scheduled.
 * Calls event handler involves callback for each element in the message queue
 */
static void ipc_task_queue_handler(unsigned long data)
{
	struct ipc_task_queue *ipc_task = (struct ipc_task_queue *)data;
	unsigned int q_rpos = ipc_task->q_rpos;

	/* Loop over the input queue contents. The acquire pairs with the
	 * release in ipc_task_queue_add_task() and makes sure that the element
	 * is read after the write position which covers it.
	 */
	while (!READ_ONCE(ipc_task->paused) &&
	       q_rpos != smp_load_acquire(&ipc_task->q_wpos)) {
		/* Get the current first queue element. */
		struct ipc_task_queue_args *args = &ipc_task->args[q_rpos];
		int response;

		/* Process the input message. */
		response = args->func(args->ipc_imem, args->arg, args->msg,
				      args->size);

		/* Hand over the result for synchronous calls. The caller owns
		 * the object again as soon as it is completed.
		 */
		if (args->result) {
			args->result->response = response;
			complete(&args->result->done);
		}

		/* Free message if copy was allocated. */
		if (args->is_copy)
			kfree(args->msg);

		q_rpos = (q_rpos + 1) % IPC_THREAD_QUEUE_SIZE;
		/* Release the element, it can be reused from here on. */
		smp_store_release(&ipc_task->q_rpos, q_rpos);
	}
}

/* Free memory alloc and trigger completions left in the queue during dealloc */
static void ipc_task_queue_cleanup(struct ipc_task_queue *ipc_task)
{
	unsigned int q_rpos = ipc_task->q_rpos;

	while (q_rpos != ipc_task->q_wpos) {
		struct ipc_task_queue_args *args = &ipc_task->args[q_rpos];

		if (args->result)
			complete(&args->result->done);

		if (args->is_copy)
			kfree(args->msg);

		q_rpos = (q_rpos + 1) % IPC_THREAD_QUEUE_SIZE;
		ipc_task->q_rpos = q_rpos;
	}
}

/* Add a message to the queue and trigger the ipc_task. */
static int
ipc_task_queue_add_task(struct iosm_imem *ipc_imem,
			int arg, void *msg,
			int (*func)(struct iosm_imem *ipc_imem, int arg,
				    void *msg, size_t size),
			size_t size, bool is_copy, bool wait)
{
	struct tasklet_struct *ipc_tasklet = ipc_imem->ipc_task->ipc_tasklet;
	struct ipc_task_queue *ipc_task = &ipc_imem->ipc_task->ipc_queue;
	struct ipc_task_queue_result result = { .response = -EIO };
	unsigned int pos, nextpos;
	unsigned long flags;
	bool queued = false;

	init_completion(&result.done);

	/* tasklet send may be called from both interrupt or thread
	 * context, therefore protect queue operation by spinlock
	 */
	spin_lock_irqsave(&ipc_task->q_lock, flags);

	pos = ipc_task->q_wpos;
	nextpos = (pos + 1) % IPC_THREAD_QUEUE_SIZE;

	/* Get next queue position. The acquire pairs with the release in
	 * ipc_task_queue_handler().
	 */
	if (nextpos != smp_load_acquire(&ipc_task->q_rpos)) {
		/* Get the reference to the queue element and save the passed
		 * values.
		 */
		ipc_task->args[pos].arg = arg;
		ipc_task->args[pos].msg = msg;
		ipc_task->args[pos].func = func;
		ipc_task->args[pos].ipc_imem = ipc_imem;
		ipc_task->args[pos].size = size;
		ipc_task->args[pos].is_copy = is_copy;
		ipc_task->args[pos].result = wait ? &result : NULL;

		/* Publish the element before the write position covers it. */
		smp_store_release(&ipc_task->q_wpos, nextpos);
		queued = true;

		if (!ipc_task->paused)
			tasklet_schedule(ipc_tasklet);
	}

	spin_unlock_irqrestore(&ipc_task->q_lock, flags);

	if (!queued) {
		dev_err(ipc_imem->ipc_task->dev, "queue is full");
		if (is_copy)
			kfree(msg);
		return -EIO;
	}

	if (!wait)
		return 0;

	wait_for_completion(&result.done);

	return result.response;
}

int ipc_task_queue_send_task(struct iosm_imem *imem,
			     int (*func)(struct iosm_imem *ipc_imem, int arg,
					 void *msg, size_t size),
			     int arg, void *msg, size_t size, bool wait)
{
	bool is_copy = false;
	void *copy = msg;
	int ret = -ENOMEM;

	if (size > 0) {
		copy = kmemdup(msg, size, GFP_ATOMIC);
		if (!copy)
			goto out;

		is_copy = true;
	}

	ret = ipc_task_queue_add_task(imem, arg, copy, func,
				      size, is_copy, wait);
	if (ret < 0)
		dev_err(imem->ipc_task->dev,
			"add task failed for %ps %d, %p, %zu, %d", func, arg,
			copy, size, is_copy);

out:
	return ret;
}

int ipc_task_init(struct ipc_task *ipc_task)
{
	struct ipc_task_queue *ipc_queue = &ipc_task->ipc_queue;

	ipc_task->ipc_tasklet = kzalloc_obj(*ipc_task->ipc_tasklet);

	if (!ipc_task->ipc_tasklet)
		return -ENOMEM;

	/* Initialize the spinlock needed to protect the message queue of the
	 * ipc_task
	 */
	spin_lock_init(&ipc_queue->q_lock);

	tasklet_init(ipc_task->ipc_tasklet, ipc_task_queue_handler,
		     (unsigned long)ipc_queue);
	return 0;
}

void ipc_task_sync(struct ipc_task *ipc_task)
{
	tasklet_disable(ipc_task->ipc_tasklet);
	tasklet_enable(ipc_task->ipc_tasklet);
}

void ipc_task_pause(struct ipc_task *ipc_task)
{
	struct ipc_task_queue *ipc_queue = &ipc_task->ipc_queue;

	spin_lock_irq(&ipc_queue->q_lock);
	WRITE_ONCE(ipc_queue->paused, ipc_queue->paused + 1);
	spin_unlock_irq(&ipc_queue->q_lock);

	tasklet_kill(ipc_task->ipc_tasklet);
}

void ipc_task_resume(struct ipc_task *ipc_task)
{
	struct ipc_task_queue *ipc_queue = &ipc_task->ipc_queue;

	spin_lock_irq(&ipc_queue->q_lock);
	WRITE_ONCE(ipc_queue->paused, ipc_queue->paused - 1);
	if (!ipc_queue->paused)
		tasklet_schedule(ipc_task->ipc_tasklet);
	spin_unlock_irq(&ipc_queue->q_lock);
}

void ipc_task_deinit(struct ipc_task *ipc_task)
{
	tasklet_kill(ipc_task->ipc_tasklet);

	kfree(ipc_task->ipc_tasklet);
	/* This will free/complete any outstanding messages,
	 * without calling the actual handler
	 */
	ipc_task_queue_cleanup(&ipc_task->ipc_queue);
}
