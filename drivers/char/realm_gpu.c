// SPDX-License-Identifier: GPL-2.0-only
/* Client-private GPU backing. No xshm offer, host sharing or Proxy allocation. */
#include <linux/anon_inodes.h>
#include <linux/arm-smccc.h>
#include <linux/capability.h>
#include <linux/atomic.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/highmem.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/realm_gpu.h>
#include <linux/refcount.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/shrinker.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <asm/cacheflush.h>
#include <asm/rsi_smc.h>
#include <asm/rsi.h>

#define PRIVATE_MAX_PAGES (512UL * 1024UL * 1024UL / PAGE_SIZE)
#define PRIVATE_GPU_VA_END 0x0000ffffff000000ULL
#define PRIVATE_HEAPS_PER_CONTEXT 128U
#define PRIVATE_STATUS_INPUT 1U
#define PRIVATE_STATUS_STATE 2U
#define PRIVATE_STATUS_FULL 3U
#define PRIVATE_STATUS_INCOMPLETE 4U

struct realm_gpu_bo_cache {
	refcount_t refs;
	struct list_head idle_lru, link;
	unsigned long idle_pages, max_pages, peak_pages;
	u32 idle_slots, max_slots;
	u64 channel;
	u64 hits, misses, rejected;
	u64 evicted, pressure, zero_bytes;
	u32 access;
	bool closing;
};

struct realm_gpu_bo {
	struct list_head link;
	struct list_head cache_link;
	void *clear_wc;
	struct page **pages;
	unsigned long nr_pages;
	u64 handle;
	struct realm_gpu_bo_cache *cache;
	refcount_t refs;
	bool control;
	bool resident;
	bool uncached;
	bool uncached_complete;
};

/* Also protects diagnostic calls against destroying kernel-owned handles. */
static DEFINE_MUTEX(gpu_lock);
static LIST_HEAD(private_bos);
static LIST_HEAD(private_bo_caches);
static atomic_long_t bo_cache_pages = ATOMIC_LONG_INIT(0);
/* Per file; snapshot the limits at DRM open. Zero disables new caching. */
static unsigned int bo_cache_slots = 16;
module_param(bo_cache_slots, uint, 0644);
MODULE_PARM_DESC(bo_cache_slots, "Per-file idle private BO slots (0..64)");
static unsigned int bo_cache_mib = 256;
module_param(bo_cache_mib, uint, 0644);
MODULE_PARM_DESC(bo_cache_mib, "Per-file idle private BO MiB (0..256), pressure reclaimable");
struct realm_gpu_context {
	struct list_head link;
	u64 handle, heap_start;
	u64 map_request_id;
	bool map_failed;
	bool retired;
	bool map_batch_checked, map_batch;
	u64 map_batch_calls, map_batch_pages, map_batch_extents, map_batch_auto;
};
static LIST_HEAD(private_contexts);

struct realm_gpu_group {
	struct list_head link;
	u64 handle, context;
	struct realm_gpu_heap *local_hint;
	u64 local_hint_task;
	bool retired;
};
static LIST_HEAD(private_groups);

struct realm_gpu_task {
	struct list_head link;
	u64 handle, channel, context;
	u64 mapping_version;
	/* Pending OOM continuation is fixed before the first trusted call. */
	u64 heap_event, heap_object, heap_va;
	u32 heap_queue, heap_pages, heap_total;
	u32 queue, count, queue_mask;
	struct realm_gpu_bo *hint_bo;
	u64 hint_group;
	bool abandoned;
};
static LIST_HEAD(private_tasks);

/* Heap data stays in an ordinary Client-owned BO. The reserved VA node also
 * survives a failed mapping/unmap, so a later heap cannot reuse uncertain VA.
 */
struct realm_gpu_heap_chunk {
	struct list_head link;
	struct realm_gpu_bo *bo;
	u64 base, bytes;
	u32 attempted_pages, unmap_cursor;
};

struct realm_gpu_heap {
	struct list_head link;
	struct list_head chunks;
	struct realm_gpu_bo *bo;
	u64 context, channel, base, bytes;
	u32 initial_chunks, chunk_size, max_chunks, target_in_flight;
	u32 attempted_pages, unmap_cursor;
	bool abandoned, allocating;
};
static LIST_HEAD(private_heaps);
static void reap_heaps(void);
static void task_drop_hint_locked(struct realm_gpu_task *task);
static void local_hint_commands(struct realm_gpu_task *task,
				struct realm_gpu_group *group,
				struct realm_gpu_call *call);

static bool heap_context_busy(u64 context)
{
	struct realm_gpu_heap *heap;

	list_for_each_entry(heap, &private_heaps, link)
		if (heap->context == context)
			return true;
	return false;
}

/* Block ordinary local callers from rewriting a kernel heap's VA reservation.
 * The trusted RMM still validates every real mapping and all hardware lifetime.
 */
static bool heap_range_busy(const struct realm_gpu_call *call)
{
	struct realm_gpu_heap *heap;
	struct realm_gpu_heap_chunk *chunk;
	u64 va, pages, bytes;

	switch (call->operation) {
	case REALM_GPU_MAP:
	case REALM_GPU_MAP_AUTHORIZE:
	case REALM_GPU_UNMAP_BO:
		va = call->args[2];
		pages = call->args[3];
		break;
	case REALM_GPU_UNMAP:
		va = call->args[0];
		pages = call->args[1];
		break;
	default:
		return false;
	}
	if (pages > U64_MAX / PAGE_SIZE || va > U64_MAX - pages * PAGE_SIZE)
		return true;
	bytes = pages * PAGE_SIZE;
	list_for_each_entry(heap, &private_heaps, link) {
		if (heap->context != call->handle || !bytes)
			continue;
		if (va < heap->base + heap->bytes && heap->base < va + bytes)
			return true;
		list_for_each_entry(chunk, &heap->chunks, link)
			if (va < chunk->base + chunk->bytes &&
			    chunk->base < va + bytes)
				return true;
	}
	return false;
}

static int private_status(u64 status)
{
	switch (status) {
	case 0:
		return 0;
	case PRIVATE_STATUS_INPUT:
		return -EINVAL;
	case PRIVATE_STATUS_STATE:
		return -EBUSY;
	case PRIVATE_STATUS_FULL:
		return -ENOSPC;
	case PRIVATE_STATUS_INCOMPLETE:
		return -EAGAIN;
	default:
		return -EIO;
	}
}

/* list is private kernel input: an IPA list or a firmware byte snapshot. */
static int gpu_call_locked(struct realm_gpu_call *call, struct page *list)
{
	struct arm_smccc_1_2_regs input = { 0 }, output;

	input.a0 = SMC_RSI_OPENCCA_GPU_PRIVATE;
	input.a1 = call->operation;
	input.a2 = call->handle;
	input.a3 = list ? page_to_phys(list) : call->args[0];
	input.a4 = call->args[1];
	input.a5 = call->args[2];
	input.a6 = call->args[3];
	input.a7 = call->args[4];
	if (list) {
		unsigned long start = (unsigned long)page_address(list);

		dcache_clean_poc(start, start + PAGE_SIZE);
	}
	arm_smccc_1_2_smc(&input, &output);
	if (output.a0 == (unsigned long)SMCCC_RET_NOT_SUPPORTED)
		return -EOPNOTSUPP;
	call->status = output.a0;
	call->result[0] = output.a1;
	call->result[1] = output.a2;
	call->result[2] = output.a3;
	call->result[3] = output.a4;
	return 0;
}

static bool managed_handle(u64 handle)
{
	struct realm_gpu_bo *bo;

	list_for_each_entry(bo, &private_bos, link)
		if (bo->handle == handle)
			return true;
	return false;
}

static bool managed_context(u64 handle)
{
	struct realm_gpu_context *context;

	list_for_each_entry(context, &private_contexts, link)
		if (context->handle == handle)
			return true;
	return false;
}

static bool managed_group(u64 handle)
{
	struct realm_gpu_group *group;

	list_for_each_entry(group, &private_groups, link)
		if (group->handle == handle)
			return true;
	return false;
}

static bool managed_task(u64 handle)
{
	struct realm_gpu_task *task;

	list_for_each_entry(task, &private_tasks, link)
		if (task->handle == handle)
			return true;
	return false;
}

/* CANCEL has no channel argument. INPUT therefore proves the monotonic token
 * is gone for this actual Client, rather than a closed channel lookup failure.
 * Prepared/uncertain work is never returned or retired by an orphan reaper.
 */
static void reap_tasks(void)
{
	struct realm_gpu_task *task, *next;

	list_for_each_entry_safe(task, next, &private_tasks, link) {
		struct realm_gpu_call cancel = { .operation =
							 REALM_GPU_TASK_CANCEL,
						 .handle = task->handle };
		int ret;

		if (!task->abandoned)
			continue;
		ret = gpu_call_locked(&cancel, NULL);
		if (!ret &&
		    (!cancel.status || cancel.status == PRIVATE_STATUS_INPUT)) {
			list_del(&task->link);
			task_drop_hint_locked(task);
			kfree(task);
		}
	}
}

/* The optional hint is retired only after trusted group destruction. INPUT
 * proves this monotonic handle
 * no longer names a group for this actual Client (e.g. after trusted reset).
 * Other failures keep the wrapper and let RMM retain the context/arena hold.
 */
static void reap_groups(void)
{
	struct realm_gpu_group *group, *next;

	list_for_each_entry_safe(group, next, &private_groups, link) {
		struct realm_gpu_call call = { .operation =
						       REALM_GPU_GROUP_DESTROY,
					       .handle = group->handle };
		unsigned int budget = DIV_ROUND_UP(REALM_GPU_CONTROL_MAX_PAGES,
						   REALM_GPU_BATCH_PAGES) +
				      1;
		int ret;

		if (!group->retired)
			continue;
		do {
			ret = gpu_call_locked(&call, NULL);
			if (ret || call.status != PRIVATE_STATUS_INCOMPLETE)
				break;
			cond_resched();
		} while (--budget);
		if (!ret &&
		    (!call.status || call.status == PRIVATE_STATUS_INPUT)) {
			list_del(&group->link);
			if (group->local_hint)
				group->local_hint->abandoned = true;
			kfree(group);
		}
	}
}

static void free_backing(struct realm_gpu_bo *bo)
{
	unsigned long index;

	if (bo->clear_wc)
		vunmap(bo->clear_wc);
	for (index = 0; index < bo->nr_pages; index++) {
		if (bo->pages[index]) {
			clear_highpage(bo->pages[index]);
			__free_page(bo->pages[index]);
		}
	}
	kvfree(bo->pages);
	kfree(bo);
}

/* A successful RMM destroy is the release authority, not a Proxy fence.
 * Before hardware use this drains bounded registration batches. Once a BO
 * is mapped/in use, RMM refuses and all backing remains owned here.
 */
static int unregister_bo(struct realm_gpu_bo *bo)
{
	struct realm_gpu_call call = {
		.operation = bo->control ? REALM_GPU_CONTROL_DESTROY :
					   ((bo->resident || bo->uncached) ?
						    REALM_GPU_BO_RELEASE :
						    REALM_GPU_BO_DESTROY),
		.handle = bo->handle,
	};
	unsigned long budget =
		DIV_ROUND_UP(bo->nr_pages, REALM_GPU_BATCH_PAGES) + 1;
	int ret;

	if (!bo->handle)
		return 0;
	do {
		ret = gpu_call_locked(&call, NULL);
		if (ret)
			return ret;
		if (call.status != PRIVATE_STATUS_INCOMPLETE)
			return private_status(call.status);
		cond_resched();
	} while (--budget);
	return -EIO;
}

/* Kernel-only tiler storage has no readback consumer. After initialization,
 * permanently donate CPU access; the RMM, not this flag, proves residency.
 * Set the local flag before the call so uncertain replies still use the
 * scrub/restore release path and never free a potentially hidden page.
 */
static int seal_bo_locked(struct realm_gpu_bo *bo)
{
	struct realm_gpu_call call = { .operation = REALM_GPU_BO_SEAL,
				       .handle = bo->handle };
	unsigned long budget =
		DIV_ROUND_UP(bo->nr_pages, REALM_GPU_BATCH_PAGES);
	u64 previous = 0;
	int ret;

	bo->resident = true;
	do {
		ret = gpu_call_locked(&call, NULL);
		if (ret)
			return ret;
		ret = private_status(call.status);
		if (ret && ret != -EAGAIN)
			return ret;
		if (call.result[1] || call.result[2] || call.result[3] ||
		    call.result[0] <= previous ||
		    call.result[0] > bo->nr_pages ||
		    call.result[0] - previous > REALM_GPU_BATCH_PAGES ||
		    (!ret && call.result[0] != bo->nr_pages) ||
		    (ret == -EAGAIN && call.result[0] == bo->nr_pages))
			return -EPROTO;
		previous = call.result[0];
		if (!ret)
			return 0;
		cond_resched();
	} while (--budget);
	return -EIO;
}

/* Retry retained backing after diagnostic UNMAP/CONTEXT_DESTROY. No timer,
 * no guessed timeout, and no reuse merely because the owner closed its fd.
 */
static void reap_backing(unsigned int budget)
{
	struct realm_gpu_bo *entry;
	unsigned int count = 0;

	list_for_each_entry(entry, &private_bos, link)
		count++;
	budget = min(budget, count);

	/* Rotate all entries so busy/active BOs cannot starve later orphans. */
	while (budget-- && !list_empty(&private_bos)) {
		struct realm_gpu_bo *bo = list_first_entry(
			&private_bos, struct realm_gpu_bo, link);

		list_move_tail(&bo->link, &private_bos);
		if (!refcount_read(&bo->refs) && !unregister_bo(bo)) {
			list_del(&bo->link);
			free_backing(bo);
		}
	}
}

static void reap_contexts(void)
{
	struct realm_gpu_context *context, *next;

	list_for_each_entry_safe(context, next, &private_contexts, link) {
		struct realm_gpu_call call = {
			.operation = REALM_GPU_CONTEXT_DESTROY,
			.handle = context->handle
		};

		if (context->retired && !heap_context_busy(context->handle) &&
		    !gpu_call_locked(&call, NULL) && !call.status) {
			list_del(&context->link);
			kfree(context);
		}
	}
}

void realm_gpu_reap_private(void)
{
	mutex_lock(&gpu_lock);
	reap_tasks();
	reap_groups();
	reap_heaps();
	reap_contexts();
	reap_backing(UINT_MAX);
	mutex_unlock(&gpu_lock);
}
EXPORT_SYMBOL_GPL(realm_gpu_reap_private);

struct realm_gpu_context *realm_gpu_context_create(u64 channel)
{
	struct realm_gpu_call call = { .operation = REALM_GPU_CONTEXT_CREATE,
				       .handle = channel };
	struct realm_gpu_context *context;
	int ret;

	if (!is_realm_world() || !channel)
		return ERR_PTR(-EOPNOTSUPP);
	context = kzalloc(sizeof(*context), GFP_KERNEL);
	if (!context)
		return ERR_PTR(-ENOMEM);
	mutex_lock(&gpu_lock);
	ret = gpu_call_locked(&call, NULL);
	if (!ret)
		ret = private_status(call.status);
	if (!ret && !call.result[0])
		ret = -EPROTO;
	if (!ret) {
		context->handle = call.result[0];
		list_add_tail(&context->link, &private_contexts);
	}
	mutex_unlock(&gpu_lock);
	if (ret) {
		kfree(context);
		return ERR_PTR(ret);
	}
	return context;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_create);

u64 realm_gpu_context_handle(const struct realm_gpu_context *context)
{
	return context->handle;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_handle);

void realm_gpu_context_put(struct realm_gpu_context *context)
{
	if (!context)
		return;
	mutex_lock(&gpu_lock);
	if (context->map_batch_calls)
		pr_info("realm-gpu: MAP_BATCH calls=%llu pages=%llu extents=%llu authoritative_lists=%llu\n",
			context->map_batch_calls, context->map_batch_pages,
			context->map_batch_extents, context->map_batch_auto);
	context->retired = true;
	reap_groups();
	reap_heaps();
	reap_contexts();
	reap_backing(8);
	mutex_unlock(&gpu_lock);
}
EXPORT_SYMBOL_GPL(realm_gpu_context_put);

struct realm_gpu_group *
realm_gpu_group_create(struct realm_gpu_context *context, u64 channel,
		       u32 streams)
{
	struct realm_gpu_call call = { .operation = REALM_GPU_GROUP_CREATE,
				       .args = { channel, streams } };
	struct realm_gpu_group *group;
	int ret;

	if (!is_realm_world() || !context || !channel || !streams)
		return ERR_PTR(-EINVAL);
	group = kzalloc(sizeof(*group), GFP_KERNEL);
	if (!group)
		return ERR_PTR(-ENOMEM);
	mutex_lock(&gpu_lock);
	reap_groups();
	if (context->retired || !managed_context(context->handle)) {
		ret = -EINVAL;
		goto out_unlock;
	}
	call.handle = context->handle;
	ret = gpu_call_locked(&call, NULL);
	if (!ret)
		ret = private_status(call.status);
	if (!ret &&
	    (!call.result[0] || call.result[1] != streams || !call.result[3] ||
	     call.result[3] > REALM_GPU_CONTROL_MAX_PAGES))
		ret = -EPROTO;
	if (call.result[0]) {
		/* CREATE can fail after reserving a quarantined cleanup handle. */
		group->handle = call.result[0];
		group->context = context->handle;
		group->retired = ret != 0;
		list_add_tail(&group->link, &private_groups);
		if (ret) {
			group = NULL;
			reap_groups();
		}
	}
out_unlock:
	mutex_unlock(&gpu_lock);
	if (ret) {
		kfree(group);
		return ERR_PTR(ret);
	}
	return group;
}
EXPORT_SYMBOL_GPL(realm_gpu_group_create);

u64 realm_gpu_group_handle(const struct realm_gpu_group *group)
{
	return group->handle;
}
EXPORT_SYMBOL_GPL(realm_gpu_group_handle);

int realm_gpu_group_configure(struct realm_gpu_group *group, u64 channel,
			      const struct realm_gpu_queue_config *queues,
			      u32 count)
{
	struct realm_gpu_call call = { .operation = REALM_GPU_GROUP_CONFIGURE,
				       .args = { 0, channel, count } };
	struct page *snapshot;
	int ret;

	if (!is_realm_world() || !group || !channel || !queues || !count ||
	    count > REALM_GPU_MAX_GROUP_STREAMS)
		return -EINVAL;
	snapshot = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!snapshot)
		return -ENOMEM;
	memcpy(page_address(snapshot), queues, count * sizeof(*queues));
	mutex_lock(&gpu_lock);
	if (group->retired || !managed_group(group->handle)) {
		ret = -EINVAL;
	} else {
		call.handle = group->handle;
		ret = gpu_call_locked(&call, snapshot);
		if (!ret)
			ret = private_status(call.status);
		if (!ret && (call.result[0] != count || !call.result[1] ||
			     call.result[1] > REALM_GPU_CONTROL_MAX_PAGES))
			ret = -EPROTO;
	}
	mutex_unlock(&gpu_lock);
	__free_page(snapshot);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_group_configure);

int realm_gpu_group_unusable(struct realm_gpu_group *group, u64 channel,
			     u32 streams, bool *unusable)
{
	struct realm_gpu_call call = { .operation = REALM_GPU_GROUP_INSPECT,
				       .args = { channel } };
	int ret = -EINVAL;

	if (!is_realm_world() || !group || !channel || !unusable || !streams ||
	    streams > REALM_GPU_MAX_GROUP_STREAMS)
		return ret;
	mutex_lock(&gpu_lock);
	if (group->retired || !managed_group(group->handle))
		goto out;
	call.handle = group->handle;
	ret = gpu_call_locked(&call, NULL);
	if (!ret)
		ret = private_status(call.status);
	if (ret)
		goto out;
	/* GROUP_INSPECT authenticates the actual owner and channel peer. These
	 * are RMM lifecycle states, not DRM flag bits or device completion proof.
	 */
	ret = -EPROTO;
	if (call.result[0] < 1 || call.result[0] > 6 ||
	    call.result[1] != streams || !call.result[2] ||
	    call.result[2] > (u64)REALM_GPU_CONTROL_MAX_PAGES * PAGE_SIZE ||
	    call.result[3] > REALM_GPU_CONTROL_MAX_PAGES)
		goto out;
	*unusable = call.result[0] == 2 || call.result[0] == 3;
	ret = 0;
out:
	mutex_unlock(&gpu_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_group_unusable);

void realm_gpu_group_put(struct realm_gpu_group *group)
{
	if (!group)
		return;
	mutex_lock(&gpu_lock);
	group->retired = true;
	reap_groups();
	reap_heaps();
	reap_contexts();
	reap_backing(8);
	mutex_unlock(&gpu_lock);
}
EXPORT_SYMBOL_GPL(realm_gpu_group_put);

struct realm_gpu_task *
realm_gpu_task_stage(struct realm_gpu_group *group, u64 channel,
		     const struct realm_gpu_task_command *commands, u32 count,
		     bool delegate)
{
	struct realm_gpu_call call = {
		.operation = REALM_GPU_TASK_STAGE_BATCH,
		.args = { 0, channel, count,
			  REALM_GPU_TASK_DEFERRED |
				  REALM_GPU_TASK_MAPPING_VERSION }
	};
	struct realm_gpu_task *task;
	struct page *snapshot;
	u32 mask = 0;
	int ret;

	if (delegate)
		call.args[3] |= REALM_GPU_TASK_DELEGATE;
	if (!is_realm_world() || !group || !channel || !commands || !count ||
	    count > REALM_GPU_TASK_BATCH_MAX)
		return ERR_PTR(-EINVAL);
	task = kzalloc(sizeof(*task), GFP_KERNEL);
	if (!task)
		return ERR_PTR(-ENOMEM);
	snapshot = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!snapshot) {
		kfree(task);
		return ERR_PTR(-ENOMEM);
	}
	memcpy(page_address(snapshot), commands, count * sizeof(*commands));
	const struct realm_gpu_task_command *input = page_address(snapshot);

	ret = -EINVAL;
	for (u32 i = 0; i < count; i++) {
		if (input[i].queue >= REALM_GPU_MAX_GROUP_STREAMS ||
		    input[i].pad || !IS_ALIGNED(input[i].start, 64) ||
		    !IS_ALIGNED(input[i].bytes, 8) ||
		    ((input[i].start == 0) != (input[i].bytes == 0)))
			goto out_snapshot;
		mask |= 1U << input[i].queue;
	}
	task->channel = channel;
	task->queue = input[0].queue;
	task->count = count;
	task->queue_mask = mask;
	mutex_lock(&gpu_lock);
	reap_tasks();
	if (group->retired || !managed_group(group->handle)) {
		ret = -EINVAL;
		goto out_unlock;
	}
	call.handle = group->handle;
	task->context = group->context;
	/* RMM emits the hint only after validating the unchanged original stream. */
	if (count == 1 && group->local_hint && !group->local_hint_task)
		local_hint_commands(task, group, &call);
	ret = gpu_call_locked(&call, snapshot);
	if (!ret)
		ret = private_status(call.status);
	if (!ret) {
		/* A malformed reply must never cancel another managed task. */
		if (!call.result[0] || managed_task(call.result[0])) {
			ret = -EPROTO;
			goto out_unlock;
		}
		/* Retain a returned token before checking optional reply fields, so
		 * malformed metadata cannot drop a real mapping freeze on the floor.
		 */
		task->handle = call.result[0];
		if (task->hint_bo)
			group->local_hint_task = task->handle;
		task->mapping_version = call.result[3];
		if (!task->handle || call.result[1] != count ||
		    call.result[2] != mask)
			ret = -EPROTO;
		if (task->handle) {
			list_add_tail(&task->link, &private_tasks);
			if (ret) {
				task->abandoned = true;
				reap_tasks();
				task = NULL; /* Freed or retained by the private list. */
			}
		}
	}
out_unlock:
	if (ret && task)
		task_drop_hint_locked(task);
	mutex_unlock(&gpu_lock);
out_snapshot:
	__free_page(snapshot);
	if (ret) {
		kfree(task);
		return ERR_PTR(ret);
	}
	return task;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_stage);

u64 realm_gpu_task_handle(const struct realm_gpu_task *task)
{
	return task->handle;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_handle);

int realm_gpu_task_cancel_unprepared(struct realm_gpu_task *task)
{
	struct realm_gpu_call call = { .operation = REALM_GPU_TASK_CANCEL };
	int ret;

	if (!task)
		return -EINVAL;
	mutex_lock(&gpu_lock);
	if (!task->handle || task->abandoned || !managed_task(task->handle)) {
		ret = -EINVAL;
		goto out;
	}
	call.handle = task->handle;
	ret = gpu_call_locked(&call, NULL);
	if (ret)
		goto out;
	ret = private_status(call.status);
	if (ret)
		goto out;
	/* Only trusted cancellation proves PREPARE never reserved hardware or
	 * published control state. Proxy errors alone cannot authorize a retry.
	 * Keep the wrapper/token on any uncertain or malformed reply.
	 */
	if (call.result[0] || call.result[1] || call.result[2] ||
	    call.result[3]) {
		ret = -EPROTO;
		goto out;
	}
	list_del(&task->link);
	task_drop_hint_locked(task);
	task->handle = 0;
out:
	mutex_unlock(&gpu_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_cancel_unprepared);

static int task_call(struct realm_gpu_task *task, u32 operation, u64 members,
		     struct realm_gpu_call *result)
{
	struct realm_gpu_call call = { .operation = operation };
	int ret;

	if (!task || !result ||
	    (operation != REALM_GPU_TASK_READY &&
	     operation != REALM_GPU_TASK_READY_PUBLISH &&
	     operation != REALM_GPU_TASK_READY_LAUNCH &&
	     operation != REALM_GPU_TASK_DISPATCH_LIVE &&
	     operation != REALM_GPU_TASK_COMPLETE &&
	     operation != REALM_GPU_TASK_RETURN &&
	     operation != REALM_GPU_TASK_RETIRE &&
	     operation != REALM_GPU_TASK_PROGRESS &&
	     operation != REALM_GPU_TASK_PUBLISH &&
	     operation != REALM_GPU_TASK_RECLAIM &&
	     operation != REALM_GPU_TASK_FINISH &&
	     operation != REALM_GPU_TASK_OBSERVER_ARM))
		return -EINVAL;
	memset(result, 0, sizeof(*result));
	mutex_lock(&gpu_lock);
	if (!task->handle || task->abandoned || !managed_task(task->handle)) {
		ret = -EINVAL;
		goto out;
	}
	call.handle = task->handle;
	call.args[0] = task->channel;
	if (operation == REALM_GPU_TASK_DISPATCH_LIVE)
		call.args[1] = task->mapping_version;
	if (operation == REALM_GPU_TASK_PUBLISH) {
		if (!task->count || task->count > REALM_GPU_TASK_BATCH_MAX ||
		    (members & ~((1ULL << task->count) - 1))) {
			ret = -EINVAL;
			goto out;
		}
		call.args[1] = members;
	}
	ret = gpu_call_locked(&call, NULL);
	if (ret)
		goto out;
	ret = private_status(call.status);
	if (!ret || ret == -EAGAIN) {
		bool complete = !ret;

		if (operation == REALM_GPU_TASK_OBSERVER_ARM) {
			if (ret || call.result[0] != 64U ||
			    call.result[1] != task->queue || call.result[2] ||
			    call.result[3]) {
				ret = -EPROTO;
				goto out;
			}
			*result = call;
			goto out; /* Observation credit never retires or releases. */
		}
		if (operation == REALM_GPU_TASK_DISPATCH_LIVE) {
			if (ret || call.result[2] || call.result[3] ||
			    (call.result[0] == 0 ?
				     call.result[1] != 0 :
				     ((call.result[0] != 4 &&
				       call.result[0] != 5) ||
				      call.result[1] != task->queue))) {
				ret = -EPROTO;
				goto out;
			}
			*result = call;
			goto out; /* A miss/acceptance never retires the task. */
		}
		if (operation == REALM_GPU_TASK_PROGRESS ||
		    operation == REALM_GPU_TASK_PUBLISH) {
			if (!task->count ||
			    task->count > REALM_GPU_TASK_BATCH_MAX ||
			    call.result[1] != task->count ||
			    call.result[2] != task->queue_mask ||
			    call.result[3] ||
			    (call.result[0] & ~((1ULL << task->count) - 1)) ||
			    (ret == -EAGAIN && call.result[0]) ||
			    (operation == REALM_GPU_TASK_PUBLISH &&
			     (ret || call.result[0] != members))) {
				ret = -EPROTO;
				goto out;
			}
			*result = call;
			goto out; /* A full mask does not retire or release this task. */
		}
		/* Successful native-state preservation scrubs zero pages. Only an
		 * incomplete RETIRE needs positive scrub progress; success still
		 * requires the exact completion flag, queue and bounded reply.
		 */
		if (call.result[0] != complete ||
		    call.result[1] != task->queue ||
		    (operation == REALM_GPU_TASK_FINISH ?
			     (call.result[3] > 1 ||
			      (complete && call.result[3])) :
			     call.result[3]) ||
		    ((operation == REALM_GPU_TASK_COMPLETE ||
		      operation == REALM_GPU_TASK_RECLAIM ||
		      operation == REALM_GPU_TASK_FINISH) &&
		     call.result[2]) ||
		    (operation == REALM_GPU_TASK_RETIRE &&
		     ((!complete && !call.result[2]) ||
		      call.result[2] > REALM_GPU_CONTROL_MAX_PAGES))) {
			ret = -EPROTO;
			goto out;
		}
		*result = call;
		if ((operation == REALM_GPU_TASK_RETIRE ||
		     operation == REALM_GPU_TASK_RECLAIM ||
		     operation == REALM_GPU_TASK_FINISH) &&
		    complete) {
			list_del(&task->link);
			task_drop_hint_locked(task);
			task->handle = 0;
		}
	}
out:
	mutex_unlock(&gpu_lock);
	return ret;
}

int realm_gpu_task_call(struct realm_gpu_task *task, u32 operation,
			struct realm_gpu_call *result)
{
	if (operation == REALM_GPU_TASK_PUBLISH)
		return -EINVAL;
	return task_call(task, operation, 0, result);
}
EXPORT_SYMBOL_GPL(realm_gpu_task_call);

int realm_gpu_task_publish(struct realm_gpu_task *task, u64 members,
			   struct realm_gpu_call *result)
{
	return task_call(task, REALM_GPU_TASK_PUBLISH, members, result);
}
EXPORT_SYMBOL_GPL(realm_gpu_task_publish);

void realm_gpu_task_put(struct realm_gpu_task *task)
{
	if (!task)
		return;
	mutex_lock(&gpu_lock);
	if (task->handle) {
		task->abandoned = true;
		reap_tasks();
	} else {
		kfree(task);
	}
	mutex_unlock(&gpu_lock);
}
EXPORT_SYMBOL_GPL(realm_gpu_task_put);

int realm_gpu_private_call(struct realm_gpu_call *call)
{
	int ret;

	if (!is_realm_world())
		return -EOPNOTSUPP;
	if (!call || call->operation > REALM_GPU_MAX_OPERATION ||
	    call->operation == REALM_GPU_MAP_BATCH ||
	    call->operation == REALM_GPU_MAP_BEGIN ||
	    call->operation == REALM_GPU_BO_APPEND ||
	    call->operation == REALM_GPU_CONTROL_APPEND ||
	    call->operation == REALM_GPU_GROUP_CONFIGURE ||
	    call->operation == REALM_GPU_TASK_STAGE_BATCH ||
	    call->operation == REALM_GPU_TASK_STAGE_HINT ||
	    call->operation == REALM_GPU_TASK_CANCEL ||
	    call->operation == REALM_GPU_TASK_READY ||
	    call->operation == REALM_GPU_TASK_READY_PUBLISH ||
	    call->operation == REALM_GPU_TASK_READY_LAUNCH ||
	    call->operation == REALM_GPU_TASK_DISPATCH_LIVE ||
	    call->operation == REALM_GPU_TASK_RETURN ||
	    call->operation == REALM_GPU_TASK_RETIRE ||
	    call->operation == REALM_GPU_TASK_COMPLETE ||
	    call->operation == REALM_GPU_TASK_RECLAIM ||
	    call->operation == REALM_GPU_TASK_FINISH ||
	    call->operation == REALM_GPU_TASK_OBSERVER_ARM ||
	    call->operation == REALM_GPU_TASK_PROGRESS ||
	    call->operation == REALM_GPU_TASK_PUBLISH ||
	    call->operation == REALM_GPU_TASK_HEAP_EVENT ||
	    call->operation == REALM_GPU_TASK_HEAP_GROW ||
	    call->operation == REALM_GPU_BO_SEAL ||
	    call->operation == REALM_GPU_BO_UNCACHED ||
	    call->operation == REALM_GPU_FW_WRITE)
		return -EINVAL;
	mutex_lock(&gpu_lock);
	if (heap_range_busy(call))
		ret = -EBUSY;
	else if (((call->operation == REALM_GPU_BO_DESTROY ||
		   call->operation == REALM_GPU_BO_RELEASE ||
		   call->operation == REALM_GPU_CONTROL_DESTROY) &&
		  managed_handle(call->handle)) ||
		 (call->operation == REALM_GPU_CONTEXT_DESTROY &&
		  managed_context(call->handle)) ||
		 (call->operation == REALM_GPU_GROUP_DESTROY &&
		  managed_group(call->handle)))
		ret = -EBUSY;
	else
		ret = gpu_call_locked(call, NULL);
	reap_tasks();
	reap_groups();
	reap_heaps();
	reap_contexts();
	reap_backing(8);
	mutex_unlock(&gpu_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_private_call);

int realm_gpu_private_call_checked(struct realm_gpu_call *call)
{
	int ret = realm_gpu_private_call(call);

	ret = ret ?: private_status(call->status);
	if (ret && call)
		pr_warn_ratelimited(
			"realm-gpu: checked operation=%llu status=%llu error=%d\n",
			call->operation, call->status, ret);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_private_call_checked);

static struct realm_gpu_bo *private_bo_alloc(u64 channel, u64 bytes, u32 access,
					     bool control)
{
	struct realm_gpu_call call = {
		.operation = control ? REALM_GPU_CONTROL_CREATE :
				       REALM_GPU_BO_CREATE,
		.handle = channel,
		.args = { bytes, access }
	};
	struct realm_gpu_bo *bo;
	struct page *list;
	u64 *ipas;
	unsigned long index, offset;
	int ret;

	if (!is_realm_world() || PAGE_SIZE != 4096)
		return ERR_PTR(-EOPNOTSUPP);
	if (!bytes || !PAGE_ALIGNED(bytes) ||
	    bytes / PAGE_SIZE > PRIVATE_MAX_PAGES ||
	    (!control && (!channel || !(access & REALM_GPU_READ) ||
			  (access & ~(REALM_GPU_READ | REALM_GPU_WRITE |
				      REALM_GPU_EXEC)))) ||
	    (control && (channel || access ||
			 bytes / PAGE_SIZE > REALM_GPU_CONTROL_MAX_PAGES)))
		return ERR_PTR(-EINVAL);
	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);
	INIT_LIST_HEAD(&bo->cache_link);
	bo->nr_pages = bytes / PAGE_SIZE;
	bo->control = control;
	bo->pages = kvcalloc(bo->nr_pages, sizeof(*bo->pages), GFP_KERNEL);
	if (!bo->pages) {
		kfree(bo);
		return ERR_PTR(-ENOMEM);
	}
	for (index = 0; index < bo->nr_pages; index++) {
		bo->pages[index] = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!bo->pages[index]) {
			ret = -ENOMEM;
			goto free;
		}
		cond_resched();
	}
	list = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!list) {
		ret = -ENOMEM;
		goto free;
	}
	ipas = page_address(list);
	mutex_lock(&gpu_lock);
	ret = gpu_call_locked(&call, NULL);
	if (ret || (ret = private_status(call.status)))
		goto unlock;
	bo->handle = call.result[0];
	if (!bo->handle) {
		ret = -EPROTO;
		goto unlock;
	}
	for (offset = 0; offset < bo->nr_pages;
	     offset += REALM_GPU_BATCH_PAGES) {
		unsigned long count = min(bo->nr_pages - offset,
					  (unsigned long)REALM_GPU_BATCH_PAGES);

		for (index = 0; index < count; index++)
			ipas[index] = page_to_phys(bo->pages[offset + index]);
		call = (struct realm_gpu_call){
			.operation = control ? REALM_GPU_CONTROL_APPEND :
					       REALM_GPU_BO_APPEND,
			.handle = bo->handle,
			.args = { 0, count, offset * PAGE_SIZE },
		};
		ret = gpu_call_locked(&call, list);
		if (ret || (ret = private_status(call.status)))
			goto unlock;
		cond_resched();
	}
	refcount_set(&bo->refs, 1);
	list_add_tail(&bo->link, &private_bos);
	mutex_unlock(&gpu_lock);
	__free_page(list);
	return bo;

unlock:
	/* Failure part-way through registration still owns its registered pages. */
	if (unregister_bo(bo)) {
		refcount_set(&bo->refs, 0);
		list_add_tail(&bo->link, &private_bos);
		pr_err("realm-gpu: retained failed registration handle=%llx\n",
		       bo->handle);
		bo = NULL;
	}
	mutex_unlock(&gpu_lock);
	__free_page(list);
free:
	if (bo)
		free_backing(bo);
	return ERR_PTR(ret);
}

struct realm_gpu_bo *realm_gpu_bo_alloc(u64 channel, u64 bytes, u32 access)
{
	return private_bo_alloc(channel, bytes, access, false);
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_alloc);

/* Called before the BO is published to Mesa/Proxy. RMM changes actual RTT
 * attributes, including the kernel WB linear alias; a Guest S1 hint alone is
 * insufficient. Set release intent before any possibly uncertain RSI reply.
 */
int realm_gpu_bo_set_uncached(struct realm_gpu_bo *bo)
{
	struct realm_gpu_call call = { .operation = REALM_GPU_BO_UNCACHED };
	unsigned long budget;
	u64 previous = 0;
	int ret = -EINVAL;

	if (!bo || bo->control || bo->resident)
		return ret;
	call.handle = bo->handle;
	budget = DIV_ROUND_UP(bo->nr_pages, REALM_GPU_BATCH_PAGES);
	mutex_lock(&gpu_lock);
	if (bo->uncached_complete) {
		mutex_unlock(&gpu_lock);
		return 0;
	}
	bo->uncached = true;
	do {
		ret = gpu_call_locked(&call, NULL);
		if (ret)
			break;
		ret = private_status(call.status);
		if (ret && ret != -EAGAIN)
			break;
		if (call.result[1] || call.result[2] || call.result[3] ||
		    call.result[0] <= previous ||
		    call.result[0] > bo->nr_pages ||
		    call.result[0] - previous > REALM_GPU_BATCH_PAGES ||
		    (!ret && call.result[0] != bo->nr_pages) ||
		    (ret == -EAGAIN && call.result[0] == bo->nr_pages)) {
			ret = -EPROTO;
			break;
		}
		previous = call.result[0];
		if (!ret)
			break;
		cond_resched();
	} while (--budget);
	if (!ret)
		bo->uncached_complete = true;
	mutex_unlock(&gpu_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_set_uncached);

/* Per-DRM-file NC backing reuse. Neither local references nor a Proxy fence
 * authorize reuse: RMM must independently certify every candidate idle.
 */
static void bo_cache_put(struct realm_gpu_bo_cache *cache)
{
	if (cache && refcount_dec_and_test(&cache->refs))
		kfree(cache);
}

static bool bo_idle_locked(struct realm_gpu_bo *bo)
{
	struct realm_gpu_call call = { .operation = REALM_GPU_BO_IDLE,
				       .handle = bo->handle };

	return !gpu_call_locked(&call, NULL) && !call.status &&
	       call.result[0] == bo->nr_pages * PAGE_SIZE &&
	       !(call.result[1] | call.result[2] | call.result[3]);
}

static void bo_cache_detach_locked(struct realm_gpu_bo_cache *cache,
				   struct realm_gpu_bo *bo)
{
	list_del_init(&bo->cache_link);
	cache->idle_slots--;
	cache->idle_pages -= bo->nr_pages;
	atomic_long_sub(bo->nr_pages, &bo_cache_pages);
}

/* Drop the WC alias before RMM can restore the linear mapping's WB attrs.
 * A refusal keeps the real backing pinned on private_bos with zero refs,
 * exactly as the original deferred-reclamation protocol requires.
 */
static unsigned long bo_release_locked(struct realm_gpu_bo *bo)
{
	unsigned long pages = bo->nr_pages;

	if (bo->clear_wc) {
		vunmap(bo->clear_wc);
		bo->clear_wc = NULL;
	}
	if (!unregister_bo(bo)) {
		list_del(&bo->link);
		free_backing(bo);
		return pages;
	}
	pr_warn("realm-gpu: retained live backing handle=%llx pages=%lu\n",
		bo->handle, bo->nr_pages);
	return 0;
}

static unsigned long bo_cache_evict_locked(struct realm_gpu_bo_cache *cache)
{
	struct realm_gpu_bo *bo;

	if (list_empty(&cache->idle_lru))
		return 0;
	bo = list_first_entry(&cache->idle_lru, struct realm_gpu_bo, cache_link);
	bo_cache_detach_locked(cache, bo);
	refcount_set(&bo->refs, 0);
	cache->evicted++;
	return bo_release_locked(bo);
}

/* vmap can allocate/reclaim page tables. Keep the BO's exclusive reference,
 * but leave gpu_lock available to the cache shrinker during that allocation.
 */
static bool bo_cache_prepare_mapping(struct realm_gpu_bo *bo)
{
	if (!bo->clear_wc)
		bo->clear_wc = vmap(bo->pages, bo->nr_pages, VM_MAP,
				    pgprot_writecombine(PAGE_KERNEL));
	return bo->clear_wc != NULL;
}

static bool bo_cache_zero_locked(struct realm_gpu_bo *bo)
{
	if (!bo->clear_wc)
		return false;
	memset_io((void __iomem *)bo->clear_wc, 0,
		  bo->nr_pages * PAGE_SIZE);
	wmb();
	return true;
}

struct realm_gpu_bo_cache *realm_gpu_bo_cache_create(u64 channel, u32 access)
{
	struct realm_gpu_bo_cache *cache = kzalloc(sizeof(*cache), GFP_KERNEL);

	if (cache) {
		refcount_set(&cache->refs, 1);
		INIT_LIST_HEAD(&cache->idle_lru);
		cache->channel = channel;
		cache->access = access;
		cache->max_slots = min(READ_ONCE(bo_cache_slots), 64U);
		cache->max_pages = (unsigned long)min(READ_ONCE(bo_cache_mib),
						    256U) * (SZ_1M / PAGE_SIZE);
		mutex_lock(&gpu_lock);
		list_add_tail(&cache->link, &private_bo_caches);
		mutex_unlock(&gpu_lock);
	}
	return cache;
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_cache_create);

void realm_gpu_bo_cache_close(struct realm_gpu_bo_cache *cache)
{
	if (!cache)
		return;
	mutex_lock(&gpu_lock);
	cache->closing = true;
	list_del_init(&cache->link);
	pr_info("realm-gpu: BO_CACHE hits=%llu misses=%llu rejected=%llu evicted=%llu pressure=%llu zero_bytes=%llu peak_pages=%lu slots=%u budget_pages=%lu\n",
		cache->hits, cache->misses, cache->rejected, cache->evicted,
		cache->pressure, cache->zero_bytes, cache->peak_pages,
		cache->max_slots, cache->max_pages);
	while (!list_empty(&cache->idle_lru))
		bo_cache_evict_locked(cache);
	mutex_unlock(&gpu_lock);
	bo_cache_put(cache);
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_cache_close);

struct realm_gpu_bo *realm_gpu_bo_alloc_cached(struct realm_gpu_bo_cache *cache,
					       u64 bytes)
{
	struct realm_gpu_bo *bo = NULL, *candidate;

	if (!cache || !bytes || !PAGE_ALIGNED(bytes) ||
	    bytes / PAGE_SIZE > PRIVATE_MAX_PAGES)
		return ERR_PTR(-EINVAL);
	mutex_lock(&gpu_lock);
	if (cache->closing) {
		mutex_unlock(&gpu_lock);
		return ERR_PTR(-ESHUTDOWN);
	}
	refcount_inc(&cache->refs);
	list_for_each_entry(candidate, &cache->idle_lru, cache_link) {
		if (candidate->nr_pages * PAGE_SIZE == bytes) {
			bo = candidate;
			bo_cache_detach_locked(cache, bo);
			break;
		}
	}
	mutex_unlock(&gpu_lock);
	if (bo)
		bo_cache_prepare_mapping(bo);
	mutex_lock(&gpu_lock);
	if (bo) {
		/* Never touch stale contents after an uncertain conversion or a
		 * fresh RMM refusal. The object is locally exclusively held here.
		 */
		if (!cache->closing && bo->uncached_complete &&
		    !bo->control && !bo->resident && bo_idle_locked(bo) &&
		    bo_cache_zero_locked(bo)) {
			cache->hits++;
			cache->zero_bytes += bytes;
		} else {
			cache->rejected++;
			refcount_set(&bo->refs, 0);
			bo_release_locked(bo);
			bo = NULL;
		}
	}
	if (!bo)
		cache->misses++;
	mutex_unlock(&gpu_lock);
	if (!bo) {
		/* Reclaim can enter the shrinker here: do not hold gpu_lock while
		 * allocating fresh zeroed pages or registering a replacement BO.
		 */
		bo = private_bo_alloc(cache->channel, bytes, cache->access, false);
		if (IS_ERR(bo)) {
			bo_cache_put(cache);
			return bo;
		}
	}
	mutex_lock(&gpu_lock);
	if (!cache->closing && cache->max_slots && bytes >= SZ_1M &&
	    bo->nr_pages <= cache->max_pages) {
		refcount_inc(&cache->refs);
		bo->cache = cache;
	}
	mutex_unlock(&gpu_lock);
	bo_cache_put(cache);
	return bo;
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_alloc_cached);

struct realm_gpu_bo *realm_gpu_control_alloc(u64 bytes)
{
	return private_bo_alloc(0, bytes, 0, true);
}
EXPORT_SYMBOL_GPL(realm_gpu_control_alloc);

void realm_gpu_bo_put(struct realm_gpu_bo *bo)
{
	struct realm_gpu_bo_cache *cache;

	if (!bo)
		return;
	mutex_lock(&gpu_lock);
	if (!refcount_dec_and_test(&bo->refs)) {
		mutex_unlock(&gpu_lock);
		return;
	}
	cache = bo->cache;
	bo->cache = NULL;
	if (cache && !cache->closing && cache->max_slots &&
	    bo->nr_pages <= cache->max_pages && bo->uncached_complete &&
	    !bo->control && !bo->resident && bo_idle_locked(bo)) {
		while (cache->idle_slots >= cache->max_slots ||
		       cache->idle_pages > cache->max_pages - bo->nr_pages)
			bo_cache_evict_locked(cache);
		refcount_set(&bo->refs, 1);
		list_add_tail(&bo->cache_link, &cache->idle_lru);
		cache->idle_slots++;
		cache->idle_pages += bo->nr_pages;
		cache->peak_pages = max(cache->peak_pages, cache->idle_pages);
		atomic_long_add(bo->nr_pages, &bo_cache_pages);
		mutex_unlock(&gpu_lock);
		bo_cache_put(cache);
		return;
	}
	if (cache)
		cache->rejected++;
	bo_release_locked(bo);
	mutex_unlock(&gpu_lock);
	bo_cache_put(cache);
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_put);

static unsigned long bo_cache_count(struct shrinker *shrinker,
				    struct shrink_control *sc)
{
	unsigned long pages = atomic_long_read(&bo_cache_pages);

	(void)shrinker;
	(void)sc;
	return pages ?: SHRINK_EMPTY;
}

static unsigned long bo_cache_scan(struct shrinker *shrinker,
				   struct shrink_control *sc)
{
	struct realm_gpu_bo_cache *cache;
	unsigned long freed = 0;
	unsigned int objects = 0;

	(void)shrinker;
	if (!mutex_trylock(&gpu_lock))
		return SHRINK_STOP;
	sc->nr_scanned = 0;
	list_for_each_entry(cache, &private_bo_caches, link) {
		while (!list_empty(&cache->idle_lru)) {
			struct realm_gpu_bo *bo = list_first_entry(
				&cache->idle_lru, struct realm_gpu_bo, cache_link);

			sc->nr_scanned += bo->nr_pages;
			cache->pressure++;
			freed += bo_cache_evict_locked(cache);
			if (++objects == 8 || sc->nr_scanned >= sc->nr_to_scan)
				goto out;
		}
	}
out:
	mutex_unlock(&gpu_lock);
	return freed;
}

static int __init realm_gpu_cache_init(void)
{
	struct shrinker *shrinker;

	shrinker = shrinker_alloc(0, "realm-gpu-bo-cache");
	if (!shrinker) {
		bo_cache_slots = 0;
		return -ENOMEM;
	}
	shrinker->count_objects = bo_cache_count;
	shrinker->scan_objects = bo_cache_scan;
	shrinker->seeks = DEFAULT_SEEKS;
	shrinker->batch = 256;
	shrinker_register(shrinker);
	return 0;
}
module_init(realm_gpu_cache_init);

u64 realm_gpu_bo_handle(const struct realm_gpu_bo *bo)
{
	return bo->handle;
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_handle);

/* Configure the Client's kernel/user VA split once, while its wrapper is
 * live. The fixed private-PT ABI is 48-bit and reserves the top 16MiB for RMM.
 * Caller holds its file/submit lock against concurrent context destruction.
 */
int realm_gpu_context_set_va_split(struct realm_gpu_context *context, u64 start)
{
	int ret = -EINVAL;

	if (!context || !start || !PAGE_ALIGNED(start) ||
	    start >= PRIVATE_GPU_VA_END)
		return ret;
	mutex_lock(&gpu_lock);
	if (!context->retired && managed_context(context->handle) &&
	    (!context->heap_start || context->heap_start == start)) {
		context->heap_start = start;
		ret = 0;
	}
	mutex_unlock(&gpu_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_set_va_split);

u64 realm_gpu_context_user_va_range(const struct realm_gpu_context *context)
{
	return context->heap_start;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_user_va_range);

int realm_gpu_context_mapping_version(struct realm_gpu_context *context,
				      u64 *version)
{
	struct realm_gpu_call call = { .operation = REALM_GPU_MAPPING_VERSION };
	int ret = -EINVAL;

	if (!context || !version || !is_realm_world())
		return ret;
	mutex_lock(&gpu_lock);
	if (context->retired || !managed_context(context->handle))
		goto out;
	ret = -EIO;
	if (context->map_failed)
		goto out;
	call.handle = context->handle;
	ret = gpu_call_locked(&call, NULL);
	if (!ret)
		ret = private_status(call.status);
	if (!ret && (call.result[1] || call.result[2] || call.result[3]))
		ret = -EPROTO;
	if (!ret)
		*version = call.result[0];
out:
	mutex_unlock(&gpu_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_mapping_version);

/* STAGE acquired the RMM mapping hold before returning this version. No
 * extra RSI is needed; malformed local context state must still block launch.
 */
int realm_gpu_task_mapping_version(struct realm_gpu_context *context,
				   struct realm_gpu_task *task, u64 *version)
{
	int ret = -EINVAL;

	if (!context || !task || !version || !is_realm_world())
		return ret;
	mutex_lock(&gpu_lock);
	if (context->retired || !managed_context(context->handle) ||
	    !managed_task(task->handle) || task->context != context->handle ||
	    task->abandoned)
		goto out;
	ret = -EIO;
	if (context->map_failed)
		goto out;
	*version = task->mapping_version;
	ret = 0;
out:
	mutex_unlock(&gpu_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_mapping_version);

/* Caller owns the context and BO references and serializes its GPUVA view.
 * Holding gpu_lock across bounded continuations also excludes local heap and
 * diagnostic edits. RMM independently freezes execution and backing lifetime.
 */
static void map_batch_extents(struct realm_gpu_map_batch_request *batch,
			      struct realm_gpu_bo *bo)
{
	u64 cursor = 0, first = batch->map.offset / PAGE_SIZE;

	if (!bo)
		return;
	while (cursor < batch->map.count) {
		u64 ipa = page_to_phys(bo->pages[first + cursor]);
		u64 count = 1;

		if (batch->extent_count == REALM_GPU_MAP_BATCH_MAX_EXTENTS) {
			/* Highly fragmented input still uses a single RSI: RMM will
			 * expand its already-registered, owner-bound backing list. */
			memset(batch->extents, 0, sizeof(batch->extents));
			batch->extent_count = 0;
			return;
		}
		while (cursor + count < batch->map.count && count < 512 &&
		       ((ipa & (SZ_2M - 1)) + count * PAGE_SIZE) < SZ_2M &&
		       page_to_phys(bo->pages[first + cursor + count]) ==
						ipa + count * PAGE_SIZE)
			count++;
		batch->extents[batch->extent_count++] =
			(struct realm_gpu_map_extent){ .ipa = ipa, .count = count };
		cursor += count;
	}
}

int realm_gpu_context_map(struct realm_gpu_context *context,
			  struct realm_gpu_bo *bo, u64 offset, u64 va,
			  u64 bytes, u32 prot, u64 *version)
{
	struct realm_gpu_call call = { .operation = REALM_GPU_MAPPING_VERSION };
	struct realm_gpu_map_request *request;
	struct page *snapshot;
	u64 base, token = 0, batches, steps;
	int ret;

	if (!is_realm_world() || !context || !version || !bytes ||
	    !PAGE_ALIGNED(offset | va | bytes) ||
	    bytes / PAGE_SIZE > PRIVATE_MAX_PAGES || (!bo && (offset || prot)))
		return -EINVAL;
	/* The extent builder reads the local page array before entering RMM. */
	if (bo && (offset / PAGE_SIZE >= bo->nr_pages ||
		   bytes / PAGE_SIZE > bo->nr_pages - offset / PAGE_SIZE))
		return -EINVAL;
	snapshot = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!snapshot)
		return -ENOMEM;
	mutex_lock(&gpu_lock);
	ret = -EINVAL;
	if (context->retired || !managed_context(context->handle) ||
	    !context->heap_start || va >= context->heap_start ||
	    bytes > context->heap_start - va ||
	    (bo && (!managed_handle(bo->handle) || bo->control ||
		    !refcount_read(&bo->refs))))
		goto out;
	ret = -EIO;
	if (context->map_failed)
		goto out;
	ret = -EOVERFLOW;
	if (context->map_request_id == U64_MAX)
		goto out;
	if (!context->map_batch_checked) {
		struct realm_gpu_call features = { .operation = REALM_GPU_VERSION };

		ret = gpu_call_locked(&features, NULL);
		if (ret || (ret = private_status(features.status)))
			goto out;
		if (features.result[0] != REALM_GPU_ABI ||
		    features.result[2] != REALM_GPU_BATCH_PAGES) {
			ret = -EPROTO;
			goto out;
		}
		context->map_batch = features.result[1] & REALM_GPU_CAP_MAP_BATCH;
		context->map_batch_checked = true;
	}
	call.handle = context->handle;
	ret = gpu_call_locked(&call, NULL);
	if (!ret)
		ret = private_status(call.status);
	if (ret)
		goto out;
	ret = -EPROTO;
	if (call.result[1] || call.result[2] || call.result[3] ||
	    call.result[0] == U64_MAX)
		goto out;
	base = call.result[0];
	request = page_address(snapshot);
	*request = (struct realm_gpu_map_request){
		.request_id = ++context->map_request_id,
		.version = base,
		.object = bo ? bo->handle : 0,
		.offset = offset,
		.iova = va,
		.count = bytes / PAGE_SIZE,
		.prot = prot,
	};
	if (context->map_batch) {
		struct realm_gpu_map_batch_request *batch = page_address(snapshot);

		static_assert(sizeof(*batch) == 4096);
		map_batch_extents(batch, bo);
		call = (struct realm_gpu_call){ .operation = REALM_GPU_MAP_BATCH,
			.handle = context->handle };
		ret = gpu_call_locked(&call, snapshot);
		if (ret) {
			context->map_failed = true;
			goto out;
		}
		ret = private_status(call.status);
		if (ret) {
			if (call.status != PRIVATE_STATUS_INPUT &&
			    call.status != PRIVATE_STATUS_FULL)
				context->map_failed = true;
			goto out;
		}
		steps = 2 * DIV_ROUND_UP(batch->map.count, REALM_GPU_BATCH_PAGES) + 1;
		if (!call.result[0] || call.result[1] != base + 1 ||
		    call.result[2] != steps || call.result[3] != REALM_GPU_MAP_DONE) {
			context->map_failed = true;
			ret = -EPROTO;
			goto out;
		}
		context->map_batch_calls++;
		context->map_batch_pages += batch->map.count;
		context->map_batch_extents += batch->extent_count;
		context->map_batch_auto += !batch->extent_count && bo != NULL;
		*version = call.result[1];
		goto out;
	}
	call = (struct realm_gpu_call){ .operation = REALM_GPU_MAP_BEGIN,
					.handle = context->handle };
	ret = gpu_call_locked(&call, snapshot);
	if (ret) {
		context->map_failed = true;
		goto out;
	}
	if (call.status != PRIVATE_STATUS_INCOMPLETE) {
		ret = private_status(call.status) ?: -EPROTO;
		goto out;
	}
	token = call.result[0];
	ret = -EPROTO;
	if (!token || call.result[1] != base || call.result[2] ||
	    call.result[3] != REALM_GPU_MAP_RESERVE)
		goto abort;
	batches = DIV_ROUND_UP(request->count, REALM_GPU_BATCH_PAGES);
	steps = 2 * batches + 1;
	for (u64 sequence = 0; sequence < steps; sequence++) {
		u64 phase = sequence + 1 < batches     ? REALM_GPU_MAP_RESERVE :
			    sequence + 1 < 2 * batches ? REALM_GPU_MAP_APPLY :
			    sequence + 1 < steps       ? REALM_GPU_MAP_COMMIT :
							 REALM_GPU_MAP_DONE;
		bool committed = phase == REALM_GPU_MAP_DONE;

		call = (struct realm_gpu_call){ .operation = REALM_GPU_MAP_STEP,
						.handle = token,
						.args = { sequence } };
		ret = gpu_call_locked(&call, NULL);
		if (ret)
			goto abort;
		if (call.status !=
		    (committed ? 0 : PRIVATE_STATUS_INCOMPLETE)) {
			ret = private_status(call.status) ?: -EPROTO;
			goto abort;
		}
		if (call.result[0] != token ||
		    call.result[1] != base + committed ||
		    call.result[2] != sequence + 1 || call.result[3] != phase) {
			ret = -EPROTO;
			goto abort;
		}
		if (committed) {
			*version = call.result[1];
			ret = 0;
			goto out;
		}
		cond_resched();
	}
	ret = -EPROTO;
abort:
	/* An uncertain/partly applied transaction must never enable another
	 * task through this wrapper. RMM retains live resources independently.
	 */
	call = (struct realm_gpu_call){ .operation = REALM_GPU_MAP_ABORT,
					.handle = token };
	if (!token || gpu_call_locked(&call, NULL) || call.status ||
	    call.result[0] != token || call.result[1] != base ||
	    call.result[3] != REALM_GPU_MAP_ABORTED) {
		/* A pre-edit reserve failure already discarded the transaction;
		 * ABORT then reports FAILED. Only an unchanged authoritative, idle
		 * version permits this wrapper to remain usable after that case.
		 */
		call = (struct realm_gpu_call){
			.operation = REALM_GPU_MAPPING_VERSION,
			.handle = context->handle
		};
		if (gpu_call_locked(&call, NULL) || call.status ||
		    call.result[0] != base || call.result[1] ||
		    call.result[2] || call.result[3])
			context->map_failed = true;
	}
out:
	mutex_unlock(&gpu_lock);
	__free_page(snapshot);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_map);

static bool heap_unmap_range_locked(u64 context, struct realm_gpu_bo *bo,
				    u64 base, u32 attempted, u32 *cursor,
				    unsigned int *budget)
{
	while (*cursor < attempted && *budget) {
		u32 count = min(attempted - *cursor, REALM_GPU_BATCH_PAGES);
		struct realm_gpu_call call = {
			.operation = REALM_GPU_UNMAP_BO,
			.handle = context,
			.args = { bo->handle, (u64)*cursor * PAGE_SIZE,
				  base + (u64)*cursor * PAGE_SIZE, count }
		};

		int ret;

		(*budget)--;
		ret = gpu_call_locked(&call, NULL);

		if (ret || call.status ||
		    call.result[0] != (u64)count * PAGE_SIZE ||
		    call.result[1] || call.result[2] || call.result[3]) {
			struct realm_gpu_call query = {
				.operation = REALM_GPU_QUERY, .handle = context
			};

			/* Trusted whole-device retirement clears every real PTE. An
			 * ordinary closed channel/timeout is not this proof.
			 */
			if (gpu_call_locked(&query, NULL) || query.status ||
			    query.result[0] || query.result[1] > 1 ||
			    query.result[2] || query.result[3] != 1)
				return false;
			*cursor = attempted;
			break;
		}
		*cursor += count;
		cond_resched();
	}
	return *cursor == attempted;
}

static bool heap_unmap_locked(struct realm_gpu_heap *heap, unsigned int budget)
{
	struct realm_gpu_heap_chunk *chunk;

	/* Allocation drops gpu_lock. Keep both the heap and its VA reservation
	 * alive until the allocator reacquires it, including a concurrent put.
	 */
	if (heap->allocating ||
	    !heap_unmap_range_locked(heap->context, heap->bo, heap->base,
				     heap->attempted_pages, &heap->unmap_cursor,
				     &budget))
		return false;
	list_for_each_entry(chunk, &heap->chunks, link)
		if (!heap_unmap_range_locked(heap->context, chunk->bo,
					     chunk->base,
					     chunk->attempted_pages,
					     &chunk->unmap_cursor, &budget))
			return false;
	return true;
}

static void heap_forget_locked(struct realm_gpu_heap *heap)
{
	struct realm_gpu_heap_chunk *chunk, *next;

	list_del(&heap->link);
	/* The normal BO reaper must still obtain actual RMM BO_DESTROY success
	 * before clearing/freeing any backing. No Proxy result is involved.
	 */
	if (refcount_dec_and_test(&heap->bo->refs))
		reap_backing(1);
	list_for_each_entry_safe(chunk, next, &heap->chunks, link) {
		list_del(&chunk->link);
		if (refcount_dec_and_test(&chunk->bo->refs))
			reap_backing(1);
		kfree(chunk);
	}
	kfree(heap);
}

/* Includes failed/partial OOM reservations, not just installed PTEs. */
static u64 heap_free_va_locked(u64 context, u64 start, u64 bytes)
{
	struct realm_gpu_heap *heap;
	struct realm_gpu_heap_chunk *chunk;
	u64 base = start, end;
	bool overlap;

	do {
		overlap = false;
		if (base >= PRIVATE_GPU_VA_END ||
		    bytes > PRIVATE_GPU_VA_END - base)
			return 0;
		end = base + bytes;
		list_for_each_entry(heap, &private_heaps, link) {
			if (heap->context != context)
				continue;
			if (base < heap->base + heap->bytes &&
			    heap->base < end) {
				base = heap->base + heap->bytes;
				overlap = true;
				break;
			}
			list_for_each_entry(chunk, &heap->chunks, link) {
				if (base >= chunk->base + chunk->bytes ||
				    chunk->base >= end)
					continue;
				base = chunk->base + chunk->bytes;
				overlap = true;
				break;
			}
			if (overlap)
				break;
		}
	} while (overlap);
	return base;
}

static void reap_heaps(void)
{
	struct realm_gpu_heap *heap, *next;

	list_for_each_entry_safe(heap, next, &private_heaps, link)
		if (heap->abandoned && heap_unmap_locked(heap, 8))
			heap_forget_locked(heap);
}

struct realm_gpu_heap *realm_gpu_heap_create(struct realm_gpu_context *context,
					     u64 channel, u32 initial_chunks,
					     u32 chunk_size, u32 max_chunks,
					     u32 target_in_flight)
{
	struct realm_gpu_heap *heap, *other;
	struct realm_gpu_bo *bo;
	u64 bytes;
	u32 heaps = 0;
	int ret = -EINVAL;

	if (!is_realm_world() || !context || !channel || !initial_chunks ||
	    initial_chunks > max_chunks || !PAGE_ALIGNED(chunk_size) ||
	    chunk_size < SZ_128K || chunk_size > SZ_8M ||
	    initial_chunks > (PRIVATE_MAX_PAGES - 1) / (chunk_size / PAGE_SIZE))
		return ERR_PTR(ret);
	bytes = PAGE_SIZE + (u64)initial_chunks * chunk_size;
	heap = kzalloc(sizeof(*heap), GFP_KERNEL);
	if (!heap)
		return ERR_PTR(-ENOMEM);
	bo = realm_gpu_bo_alloc(channel, bytes,
				REALM_GPU_READ | REALM_GPU_WRITE);
	if (IS_ERR(bo)) {
		kfree(heap);
		return ERR_CAST(bo);
	}
	heap->bo = bo;
	INIT_LIST_HEAD(&heap->chunks);
	heap->context = context->handle;
	heap->channel = channel;
	heap->bytes = bytes;
	heap->initial_chunks = initial_chunks;
	heap->chunk_size = chunk_size;
	heap->max_chunks = max_chunks;
	heap->target_in_flight = target_in_flight;
	mutex_lock(&gpu_lock);
	reap_heaps();
	if (context->retired || !managed_context(context->handle) ||
	    !context->heap_start)
		goto out_unlock;
	list_for_each_entry(other, &private_heaps, link)
		if (other->context == heap->context)
			heaps++;
	if (heaps >= PRIVATE_HEAPS_PER_CONTEXT) {
		ret = -ENOSPC;
		goto out_unlock;
	}
	heap->base =
		heap_free_va_locked(heap->context, context->heap_start, bytes);
	if (!heap->base) {
		ret = -ENOSPC;
		goto out_unlock;
	}
	/* Each initialized chunk points to the preceding chunk. The newest
	 * chunk becomes first, exactly as in native panthor_heap.c. Context and
	 * all remaining 64-byte chunk-header fields are zero from allocation.
	 */
	for (u32 i = 0; i < initial_chunks; i++) {
		u64 offset = PAGE_SIZE + (u64)i * chunk_size;
		__le64 next =
			cpu_to_le64(i ? (heap->base + offset - chunk_size) |
						    (chunk_size >> PAGE_SHIFT) :
					0);

		memcpy(page_address(bo->pages[offset >> PAGE_SHIFT]), &next,
		       sizeof(next));
	}
	ret = seal_bo_locked(bo);
	if (ret)
		goto out_unlock;
	list_add_tail(&heap->link, &private_heaps);
	for (u32 first = 0; first < bo->nr_pages;) {
		u32 count =
			min_t(u64, bo->nr_pages - first, REALM_GPU_BATCH_PAGES);
		struct realm_gpu_call map = {
			.operation = REALM_GPU_MAP,
			.handle = heap->context,
			.args = { bo->handle, (u64)first * PAGE_SIZE,
				  heap->base + (u64)first * PAGE_SIZE, count,
				  REALM_GPU_READ | REALM_GPU_WRITE |
					  REALM_GPU_CACHE }
		};

		/* A failed transport or sync can leave a real mapped prefix. Keep
		 * its VA reserved until trusted unmap/reset, never just free the BO.
		 */
		heap->attempted_pages = first + count;
		ret = gpu_call_locked(&map, NULL);
		if (!ret)
			ret = private_status(map.status);
		if (!ret && (map.result[0] != (u64)count * PAGE_SIZE ||
			     map.result[1] || map.result[2] || map.result[3]))
			ret = -EPROTO;
		if (ret)
			goto out_abandon;
		first += count;
		cond_resched();
	}
	mutex_unlock(&gpu_lock);
	return heap;

out_abandon:
	heap->abandoned = true;
	reap_heaps();
	mutex_unlock(&gpu_lock);
	/* The private list now owns the allocation or it already retired it. */
	realm_gpu_reap_private();
	return ERR_PTR(ret);
out_unlock:
	mutex_unlock(&gpu_lock);
	realm_gpu_bo_put(bo);
	kfree(heap);
	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(realm_gpu_heap_create);

u64 realm_gpu_heap_context_va(const struct realm_gpu_heap *heap)
{
	return heap->base;
}
EXPORT_SYMBOL_GPL(realm_gpu_heap_context_va);

u64 realm_gpu_heap_first_chunk_va(const struct realm_gpu_heap *heap)
{
	return heap->base + PAGE_SIZE +
	       (u64)(heap->initial_chunks - 1) * heap->chunk_size;
}
EXPORT_SYMBOL_GPL(realm_gpu_heap_first_chunk_va);

void realm_gpu_heap_put(struct realm_gpu_heap *heap)
{
	struct realm_gpu_heap_chunk *chunk;
	unsigned int budget;

	if (!heap)
		return;
	mutex_lock(&gpu_lock);
	heap->abandoned = true;
	budget = DIV_ROUND_UP(heap->attempted_pages, REALM_GPU_BATCH_PAGES);
	list_for_each_entry(chunk, &heap->chunks, link)
		budget += DIV_ROUND_UP(chunk->attempted_pages,
				       REALM_GPU_BATCH_PAGES);
	if (heap_unmap_locked(heap, budget))
		heap_forget_locked(heap);
	reap_groups();
	reap_heaps();
	reap_contexts();
	reap_backing(8);
	mutex_unlock(&gpu_lock);
}
EXPORT_SYMBOL_GPL(realm_gpu_heap_put);

/* Local hints are untrusted scheduling data, never a completion certificate.
 * Reuse the kernel-VA reservation and trusted-unmap reaper used for heaps.
 * A separate BO reference pins the CPU-readable page through task retirement,
 * including reset/unknown-token cleanup after the group wrapper disappears.
 */
static void task_drop_hint_locked(struct realm_gpu_task *task)
{
	struct realm_gpu_group *group;

	if (!task->hint_bo)
		return;
	list_for_each_entry(group, &private_groups, link)
		if (group->handle == task->hint_group &&
		    group->local_hint_task == task->handle)
			group->local_hint_task = 0;
	refcount_dec(&task->hint_bo->refs);
	task->hint_bo = NULL;
}

int realm_gpu_group_local_hint(struct realm_gpu_group *group,
			       struct realm_gpu_context *context, u64 channel)
{
	struct realm_gpu_heap *hint;
	struct realm_gpu_bo *bo;
	struct realm_gpu_call map = { .operation = REALM_GPU_MAP };
	struct realm_gpu_call version = { .operation = REALM_GPU_VERSION };
	int ret;

	if (!group || !context || !channel)
		return -EINVAL;
	ret = realm_gpu_private_call(&version);
	if (ret || version.status ||
	    !(version.result[1] & REALM_GPU_CAP_TASK_STAGE_HINT))
		return ret ? ret : -EOPNOTSUPP;
	hint = kzalloc(sizeof(*hint), GFP_KERNEL);
	if (!hint)
		return -ENOMEM;
	bo = realm_gpu_bo_alloc(channel, PAGE_SIZE,
				REALM_GPU_READ | REALM_GPU_WRITE);
	if (IS_ERR(bo)) {
		kfree(hint);
		return PTR_ERR(bo);
	}
	ret = realm_gpu_bo_set_uncached(bo);
	if (ret)
		goto fail;
	hint->bo = bo;
	hint->context = context->handle;
	hint->channel = channel;
	hint->bytes = PAGE_SIZE;
	INIT_LIST_HEAD(&hint->chunks);
	mutex_lock(&gpu_lock);
	if (context->retired || group->retired || group->local_hint ||
	    group->context != context->handle || !context->heap_start ||
	    !managed_context(context->handle) ||
	    !managed_group(group->handle)) {
		ret = -EINVAL;
		goto unlock;
	}
	hint->base = heap_free_va_locked(context->handle, context->heap_start,
					 PAGE_SIZE);
	if (!hint->base) {
		ret = -ENOSPC;
		goto unlock;
	}
	list_add_tail(&hint->link, &private_heaps);
	hint->attempted_pages = 1; /* Retain even an ambiguous MAP outcome. */
	map.handle = context->handle;
	map.args[0] = bo->handle;
	map.args[2] = hint->base;
	map.args[3] = 1;
	map.args[4] = REALM_GPU_READ | REALM_GPU_WRITE;
	ret = gpu_call_locked(&map, NULL);
	if (!ret)
		ret = private_status(map.status);
	if (!ret && (map.result[0] != PAGE_SIZE || map.result[1] ||
		     map.result[2] || map.result[3]))
		ret = -EPROTO;
	if (ret) {
		hint->abandoned = true;
		reap_heaps();
		mutex_unlock(&gpu_lock);
		return ret;
	}
	group->local_hint = hint;
	mutex_unlock(&gpu_lock);
	return 0;
unlock:
	mutex_unlock(&gpu_lock);
fail:
	realm_gpu_bo_put(bo);
	kfree(hint);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_group_local_hint);

/* Initialize only advisory data. Original command bytes/start are unchanged. */
static void local_hint_commands(struct realm_gpu_task *task,
				struct realm_gpu_group *group,
				struct realm_gpu_call *call)
{
	struct realm_gpu_heap *hint = group->local_hint;
	u64 *words = page_address(hint->bo->pages[0]);

	memset(words, 0, 16);
	wmb();
	call->operation = REALM_GPU_TASK_STAGE_HINT;
	call->args[4] = hint->base;
	task->hint_bo = hint->bo;
	task->hint_group = group->handle;
	refcount_inc(&hint->bo->refs);
}

/* Caller owns the live task until its serialized worker drains. Reapers only
 * free abandoned tasks; this predicate never authorizes completion or reuse.
 */
bool realm_gpu_task_has_hint(struct realm_gpu_task *task)
{
	return task && task->hint_bo && task->handle && !task->abandoned;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_has_hint);

bool realm_gpu_task_hint_pending(struct realm_gpu_task *task)
{
	const u64 *words;

	/* Caller serializes task calls and put. Hint input may always lie; only
	 * a bounded skip is permitted and the original FINISH remains mandatory.
	 */
	if (!task || !task->hint_bo || !task->handle || task->abandoned)
		return false;
	words = page_address(task->hint_bo->pages[0]);
	return READ_ONCE(words[0]) == 0 && READ_ONCE(words[1]) == 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_hint_pending);

/* Called only by the serialized Client task worker while waiting for COMPLETE.
 * No Proxy heap RPC, caller-selected heap address, raw pointer or root enters
 * this path. A task carries identifiers, never a pointer to reclaimable chunks.
 */
int realm_gpu_task_heap_service(struct realm_gpu_task *task)
{
	struct realm_gpu_call call = { .operation = REALM_GPU_TASK_HEAP_EVENT };
	struct realm_gpu_heap *heap = NULL, *candidate;
	struct realm_gpu_heap_chunk *chunk;
	struct realm_gpu_bo *bo;
	u32 chunks, in_flight;
	int ret = -EINVAL;

	if (!task)
		return ret;
	mutex_lock(&gpu_lock);
	if (!task->handle || task->abandoned || !managed_task(task->handle))
		goto out;
	if (task->heap_event)
		goto publish;
	call.handle = task->handle;
	call.args[0] = task->channel;
	ret = gpu_call_locked(&call, NULL);
	if (ret || (ret = private_status(call.status)))
		goto out;
	if (!call.result[0]) {
		if (call.result[1] || call.result[2] || call.result[3])
			ret = -EPROTO;
		goto out;
	}
	in_flight = (u32)call.result[2];
	if (!call.result[1] || !IS_ALIGNED(call.result[1], 64) ||
	    call.result[1] >= PRIVATE_GPU_VA_END || !in_flight ||
	    (call.result[2] >> 32) >= in_flight ||
	    call.result[3] >= REALM_GPU_MAX_GROUP_STREAMS ||
	    !(task->queue_mask & (1U << call.result[3]))) {
		ret = -EPROTO;
		goto out;
	}
	list_for_each_entry(candidate, &private_heaps, link)
		if (candidate->context == task->context &&
		    candidate->channel == task->channel &&
		    candidate->base == call.result[1] &&
		    !candidate->abandoned) {
			heap = candidate;
			break;
		}
	if (!heap) {
		ret = -ENOENT;
		goto out;
	}
	if (heap->allocating) {
		ret = -EAGAIN;
		goto out;
	}
	task->heap_event = call.result[0];
	task->heap_queue = call.result[3];
	task->heap_object = task->heap_va = 0;
	task->heap_total = task->heap_pages = 0;
	chunks = heap->initial_chunks;
	list_for_each_entry(chunk, &heap->chunks, link)
		chunks++;
	/* Match native policy: let firmware wait/reclaim at the target or cap.
	 * Allocation/VA exhaustion also permits zero-chunk ENOMEM fallback, but
	 * transport, ownership and malformed replies are not memory pressure.
	 */
	if (in_flight > heap->target_in_flight || chunks >= heap->max_chunks)
		goto publish;
	chunk = kzalloc(sizeof(*chunk), GFP_KERNEL);
	if (!chunk)
		goto publish;
	chunk->bytes = heap->chunk_size;
	chunk->base =
		heap_free_va_locked(heap->context, heap->base, chunk->bytes);
	if (!chunk->base) {
		kfree(chunk);
		goto publish;
	}
	list_add_tail(&chunk->link, &heap->chunks);
	heap->allocating = true;
	mutex_unlock(&gpu_lock);
	/* This allocator takes gpu_lock to register original-Client pages. The
	 * allocating flag pins the heap/reservation across this unlocked region.
	 * New chunk contents, including its header, are zero from allocation.
	 */
	bo = realm_gpu_bo_alloc(task->channel, chunk->bytes,
				REALM_GPU_READ | REALM_GPU_WRITE);
	mutex_lock(&gpu_lock);
	heap->allocating = false;
	if (IS_ERR(bo) || heap->abandoned) {
		ret = IS_ERR(bo) ? PTR_ERR(bo) : -ECANCELED;
		list_del(&chunk->link);
		kfree(chunk);
		if (!IS_ERR(bo)) {
			mutex_unlock(&gpu_lock);
			realm_gpu_bo_put(bo);
			return ret;
		}
		if (ret != -ENOMEM && ret != -ENOSPC)
			goto out;
		goto publish;
	}
	chunk->bo = bo;
	ret = seal_bo_locked(bo);
	if (ret)
		goto out;
	/* Reserve the complete uncertain range before the first RMM call. The
	 * exact-BO unmap keeps another BO's leaves and failed VA remains reserved.
	 */
	chunk->attempted_pages = bo->nr_pages;
	task->heap_object = bo->handle;
	task->heap_va = chunk->base;
	task->heap_total = bo->nr_pages;
publish:
	/* A reset/retirement may have reaped chunks since an earlier batch.
	 * Re-find identifiers under the lock instead of dereferencing old memory.
	 */
	if (task->heap_object) {
		bool found = false;

		list_for_each_entry(candidate, &private_heaps, link) {
			if (candidate->context != task->context ||
			    candidate->channel != task->channel ||
			    candidate->abandoned)
				continue;
			list_for_each_entry(chunk, &candidate->chunks, link)
				if (chunk->bo &&
				    chunk->bo->handle == task->heap_object &&
				    chunk->base == task->heap_va &&
				    chunk->bo->nr_pages == task->heap_total)
					found = true;
		}
		if (!found) {
			ret = -EBUSY;
			goto out;
		}
	}
	call = (struct realm_gpu_call){
		.operation = REALM_GPU_TASK_HEAP_GROW,
		.handle = task->handle,
		.args = { task->channel, task->heap_event, task->heap_object,
			  task->heap_va }
	};
	ret = gpu_call_locked(&call, NULL);
	if (ret)
		goto out;
	ret = private_status(call.status);
	if (!ret || ret == -EAGAIN) {
		if (call.result[0] != !ret ||
		    call.result[1] != task->heap_event ||
		    call.result[3] != task->heap_queue ||
		    (!ret && call.result[2] != task->heap_total) ||
		    (ret == -EAGAIN && (!task->heap_object ||
					call.result[2] <= task->heap_pages ||
					call.result[2] >= task->heap_total ||
					call.result[2] - task->heap_pages >
						REALM_GPU_BATCH_PAGES))) {
			ret = -EPROTO;
			goto out;
		}
		task->heap_pages = call.result[2];
		if (!ret)
			task->heap_event = 0;
	}
out:
	mutex_unlock(&gpu_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_heap_service);

static void private_vma_open(struct vm_area_struct *vma)
{
	struct realm_gpu_bo *bo = vma->vm_private_data;

	refcount_inc(&bo->refs);
}

static void private_vma_close(struct vm_area_struct *vma)
{
	realm_gpu_bo_put(vma->vm_private_data);
}

static const struct vm_operations_struct private_vm_ops = {
	.open = private_vma_open,
	.close = private_vma_close,
};

int realm_gpu_bo_mmap(struct realm_gpu_bo *bo, struct vm_area_struct *vma,
		      u64 offset)
{
	unsigned long first = offset >> PAGE_SHIFT;
	int ret;

	if (bo && (bo->control || bo->resident))
		return -EACCES;
	if (!bo || !PAGE_ALIGNED(offset) || first >= bo->nr_pages ||
	    vma_pages(vma) > bo->nr_pages - first ||
	    !(vma->vm_flags & VM_SHARED) || (vma->vm_flags & VM_EXEC))
		return -EINVAL;
	vm_flags_clear(vma, VM_MAYEXEC);
	vm_flags_set(vma, VM_DONTEXPAND | VM_DONTDUMP);
	/* Preserve identical S1 attributes for user and linear aliases. NC BOs
	 * are forced non-cacheable by RMM Stage-2 across every CPU alias; ordinary
	 * WB BOs still require full task cache maintenance. This is not an
	 * advertisement of completed execution/security acceptance.
	 */
	ret = vm_map_pages_zero(vma, bo->pages + first, bo->nr_pages - first);
	if (ret)
		return ret;
	refcount_inc(&bo->refs);
	vma->vm_private_data = bo;
	vma->vm_ops = &private_vm_ops;
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_mmap);

static int private_file_mmap(struct file *file, struct vm_area_struct *vma)
{
	if (vma->vm_pgoff > U64_MAX >> PAGE_SHIFT)
		return -EINVAL;
	return realm_gpu_bo_mmap(file->private_data, vma,
				 (u64)vma->vm_pgoff << PAGE_SHIFT);
}

static int private_file_release(struct inode *inode, struct file *file)
{
	realm_gpu_bo_put(file->private_data);
	return 0;
}

static const struct file_operations private_file_ops = {
	.owner = THIS_MODULE,
	.mmap = private_file_mmap,
	.release = private_file_release,
};

static long private_alloc_ioctl(unsigned long arg, bool control)
{
	struct realm_gpu_alloc alloc;
	struct realm_gpu_bo *bo;
	struct file *file;
	int fd;

	if (copy_from_user(&alloc, (void __user *)arg, sizeof(alloc)))
		return -EFAULT;
	if (alloc.reserved || alloc.pad || alloc.handle || alloc.fd)
		return -EINVAL;
	if (control && (alloc.channel || alloc.access))
		return -EINVAL;
	bo = control ? realm_gpu_control_alloc(alloc.size) :
		       realm_gpu_bo_alloc(alloc.channel, alloc.size,
					  alloc.access);
	if (IS_ERR(bo))
		return PTR_ERR(bo);
	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		realm_gpu_bo_put(bo);
		return fd;
	}
	file = anon_inode_getfile("realm-gpu-bo", &private_file_ops, bo,
				  O_RDWR);
	if (IS_ERR(file)) {
		put_unused_fd(fd);
		realm_gpu_bo_put(bo);
		return PTR_ERR(file);
	}
	alloc.handle = bo->handle;
	alloc.fd = fd;
	if (copy_to_user((void __user *)arg, &alloc, sizeof(alloc))) {
		put_unused_fd(fd);
		fput(file);
		return -EFAULT;
	}
	fd_install(fd, file);
	return 0;
}

long realm_gpu_ioctl(unsigned int cmd, unsigned long arg)
{
	struct realm_gpu_call call;
	struct page *list = NULL;
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (cmd == REALM_GPU_ALLOC || cmd == REALM_GPU_CONTROL_ALLOC)
		return private_alloc_ioctl(arg, cmd == REALM_GPU_CONTROL_ALLOC);
	if (cmd != REALM_GPU_CALL)
		return -ENOTTY;
	if (copy_from_user(&call, (void __user *)arg, sizeof(call)))
		return -EFAULT;
	if (call.operation > REALM_GPU_MAX_OPERATION)
		return -EINVAL;
	if (call.operation == REALM_GPU_MAP_BATCH ||
	    call.operation == REALM_GPU_MAP_BEGIN ||
	    call.operation == REALM_GPU_BO_APPEND ||
	    call.operation == REALM_GPU_CONTROL_APPEND ||
	    call.operation == REALM_GPU_GROUP_CONFIGURE ||
	    call.operation == REALM_GPU_TASK_STAGE_BATCH ||
	    call.operation == REALM_GPU_TASK_STAGE_HINT ||
	    call.operation == REALM_GPU_FW_WRITE) {
		u64 bytes = call.args[1];

		if (call.operation == REALM_GPU_MAP_BEGIN ||
		    call.operation == REALM_GPU_MAP_BATCH) {
			if (call.args[1] | call.args[2] | call.args[3] |
			    call.args[4])
				return -EINVAL;
			bytes = call.operation == REALM_GPU_MAP_BATCH ?
				sizeof(struct realm_gpu_map_batch_request) :
				sizeof(struct realm_gpu_map_request);
		}
		if (call.operation == REALM_GPU_BO_APPEND ||
		    call.operation == REALM_GPU_CONTROL_APPEND) {
			if (!bytes || bytes > REALM_GPU_BATCH_PAGES)
				return -EINVAL;
			bytes *= sizeof(u64);
		}
		if (call.operation == REALM_GPU_GROUP_CONFIGURE) {
			if (!call.args[2] ||
			    call.args[2] > REALM_GPU_MAX_GROUP_STREAMS)
				return -EINVAL;
			bytes = call.args[2] *
				sizeof(struct realm_gpu_queue_config);
		}
		if (call.operation == REALM_GPU_TASK_STAGE_BATCH ||
		    call.operation == REALM_GPU_TASK_STAGE_HINT) {
			if (!call.args[2] ||
			    call.args[2] > REALM_GPU_TASK_BATCH_MAX)
				return -EINVAL;
			bytes = call.args[2] *
				sizeof(struct realm_gpu_task_command);
		}
		if (!bytes || bytes > PAGE_SIZE)
			return -EINVAL;
		list = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!list)
			return -ENOMEM;
		if (copy_from_user(page_address(list),
				   u64_to_user_ptr(call.args[0]), bytes)) {
			__free_page(list);
			return -EFAULT;
		}
	}
	mutex_lock(&gpu_lock);
	if (heap_range_busy(&call))
		ret = -EBUSY;
	else if ((call.operation == REALM_GPU_MAP_BEGIN ||
		  call.operation == REALM_GPU_MAP_BATCH) &&
		 managed_context(call.handle))
		/* Diagnostic transactions cannot bypass the kernel heap/GPUVA manager. */
		ret = -EBUSY;
	else if ((call.operation == REALM_GPU_BO_APPEND ||
		  call.operation == REALM_GPU_CONTROL_APPEND ||
		  call.operation == REALM_GPU_BO_DESTROY ||
		  call.operation == REALM_GPU_BO_RELEASE ||
		  call.operation == REALM_GPU_BO_SEAL ||
		  call.operation == REALM_GPU_BO_UNCACHED ||
		  call.operation == REALM_GPU_CONTROL_DESTROY) &&
		 managed_handle(call.handle))
		ret = -EBUSY;
	else if (call.operation == REALM_GPU_CONTEXT_DESTROY &&
		 managed_context(call.handle))
		ret = -EBUSY;
	else if ((call.operation == REALM_GPU_GROUP_DESTROY ||
		  call.operation == REALM_GPU_GROUP_CONFIGURE ||
		  call.operation == REALM_GPU_TASK_STAGE_BATCH ||
		  call.operation == REALM_GPU_TASK_STAGE_HINT) &&
		 managed_group(call.handle))
		ret = -EBUSY;
	else if ((call.operation == REALM_GPU_TASK_CANCEL ||
		  call.operation == REALM_GPU_TASK_READY ||
		  call.operation == REALM_GPU_TASK_READY_PUBLISH ||
		  call.operation == REALM_GPU_TASK_READY_LAUNCH ||
		  call.operation == REALM_GPU_TASK_DISPATCH_LIVE ||
		  call.operation == REALM_GPU_TASK_COMPLETE ||
		  call.operation == REALM_GPU_TASK_RECLAIM ||
		  call.operation == REALM_GPU_TASK_FINISH ||
		  call.operation == REALM_GPU_TASK_PROGRESS ||
		  call.operation == REALM_GPU_TASK_PUBLISH ||
		  call.operation == REALM_GPU_TASK_HEAP_EVENT ||
		  call.operation == REALM_GPU_TASK_HEAP_GROW ||
		  call.operation == REALM_GPU_TASK_RETURN ||
		  call.operation == REALM_GPU_TASK_RETIRE) &&
		 managed_task(call.handle))
		ret = -EBUSY;
	else
		ret = gpu_call_locked(&call, list);
	reap_tasks();
	reap_groups();
	reap_heaps();
	reap_contexts();
	reap_backing(8);
	mutex_unlock(&gpu_lock);
	if (list)
		__free_page(list);
	if (ret)
		return ret;
	return copy_to_user((void __user *)arg, &call, sizeof(call)) ? -EFAULT :
								       0;
}
