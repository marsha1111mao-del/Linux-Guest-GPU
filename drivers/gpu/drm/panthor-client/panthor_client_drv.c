// SPDX-License-Identifier: GPL-2.0 or MIT
/*
 * Panthor client VM DRM frontend.
 *
 * Client-owned BOs and local DRM fences use the RMM private GPU backend.
 * Proxy RPCs manage metadata and advance explicitly authorized execution.
 */

#include <linux/bits.h>
#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/dma-fence.h>
#include <linux/dma-fence-chain.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/ktime.h>
#include <linux/jiffies.h>
#include <linux/irq_work.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/refcount.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/uaccess.h>
#include <linux/vmshm_comm.h>
#include <linux/workqueue.h>
#include <linux/panthor_vmshm.h>
#include <linux/realm_xshm.h>
#include <linux/realm_gpu.h>
#include <linux/xarray.h>

#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/drm_syncobj.h>
#include <uapi/drm/drm.h>
#include <drm/panthor_drm.h>

#define DRIVER_NAME "panthor"
#define PLATFORM_NAME "panthor-client"
#define DRIVER_DESC "Panthor client VM DRM frontend"
#define DRIVER_DATE "20260528"
#define DRIVER_MAJOR 1
#define DRIVER_MINOR 0
#define PANTHOR_CLIENT_DEV_QUERY_PERF_RTT_ITERS 1000
#define PANTHOR_CLIENT_DRIVER_FEATURES                 \
	(DRIVER_RENDER | DRIVER_GEM | DRIVER_SYNCOBJ | \
	 DRIVER_SYNCOBJ_TIMELINE | DRIVER_GEM_GPUVA)
#define PANTHOR_CLIENT_BO_MMAP_OFFSET_BASE (1ULL << 32)
#define PANTHOR_CLIENT_SYNC_OP_FLAGS_MASK \
	(DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_MASK | DRM_PANTHOR_SYNC_OP_SIGNAL)
#define PANTHOR_CLIENT_SYNC_FILE_WAIT_NSEC (60ULL * NSEC_PER_SEC)

/* Capability marker only: no boot parameter can select an older backend. */
static int panthor_client_private_gpu_get(char *buffer,
					  const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE, "1\n");
}

static int panthor_client_private_gpu_set(const char *value,
					  const struct kernel_param *kp)
{
	return -EPERM;
}

static const struct kernel_param_ops panthor_client_private_gpu_ops = {
	.set = panthor_client_private_gpu_set,
	.get = panthor_client_private_gpu_get,
};
module_param_cb(private_gpu, &panthor_client_private_gpu_ops, NULL, 0444);
MODULE_PARM_DESC(private_gpu,
		 "Client-private BO and RMM execution backend (always enabled)");

struct panthor_client_device {
	struct drm_device drm;
	struct platform_device *platform;
	struct page *flush_id_page;
};

struct panthor_client_bo {
	u64 session_id;
	u32 client_handle;
	u32 proxy_handle;
	u32 flags;
	u64 size;
	u64 mmap_offset;
	struct realm_gpu_bo *private_bo;
	refcount_t refcnt;
	bool destroy_pending;
};

struct panthor_client_mapping {
	struct list_head link;
	struct panthor_client_bo *bo;
	u64 va, size, offset;
	u32 flags;
};

/* GPUVA and pending metadata are serialized by private_gpu_lock. References
 * from queued binds/groups outlive VM_DESTROY; closing rejects new work.
 */
struct panthor_client_vm {
	struct realm_gpu_context *context;
	struct list_head mappings;
	refcount_t refs;
	u64 mapping_version, sync_sequence;
	struct panthor_vmshm_vm_bind_op pending;
	struct panthor_client_bo *pending_bo;
	bool dirty, closing;
};

static void panthor_client_vm_put(struct panthor_client_vm *vm);

struct panthor_client_group {
	u64 session_id;
	u32 client_handle;
	u32 proxy_handle;
	struct realm_gpu_group *private_group;
	struct panthor_client_vm *private_vm;
	u32 private_vm_id;
	u32 private_queue_count;
	u64 private_user_va_end;
	/* Serialized by private_submit_lock, including same-ioctl FIFO edges. */
	struct dma_fence *private_last[PANTHOR_VMSHM_MAX_GROUP_QUEUES];
	/* Performance hints only, serialized by private_gpu_lock. Each queue
	 * learns independently; a hint never establishes device completion.
	 */
	u64 private_poll_delay_ns[PANTHOR_VMSHM_MAX_GROUP_QUEUES];
	refcount_t refcnt;
	bool destroy_pending;
};

struct panthor_client_heap {
	struct realm_gpu_heap *private_heap;
	u32 client_handle;
	u32 client_vm_id;
	u64 tiler_heap_ctx_gpu_va;
	u64 first_heap_chunk_gpu_va;
};

enum panthor_client_private_phase {
	PANTHOR_PRIVATE_PREPARE,
	PANTHOR_PRIVATE_READY,
	PANTHOR_PRIVATE_COMPLETE,
	PANTHOR_PRIVATE_PHASE_COUNT,
};

/* The disabled mode is an actual matched-control/native fallback user. */
static bool local_fence_work = true;
module_param(local_fence_work, bool, 0444);
MODULE_PARM_DESC(local_fence_work,
		 "Bounded local chain completion work after trusted GPU FINISH");

struct panthor_client_file {
	struct realm_gpu_bo_cache *private_bo_cache;
	u64 session_id;
	struct mutex lock;
	struct xarray bos;
	struct xarray private_vms;
	u64 local_irq_signals, local_irq_scopes, local_irq_queued,
		local_irq_drained;
	u64 local_irq_spilled, local_irq_coalesced, local_irq_native_calls;
	u64 local_irq_native_samples, local_irq_native_ns;
	u64 private_live_dispatches, private_live_misses;
	bool private_observer;
	u64 private_observer_waits, private_observer_errors,
		private_observer_ns;
	/* Local private operations are ordered independently of Proxy replies.
	 * postclose cancels dependency waits and drains this queue before releasing
	 * the RPC session or any Client metadata/backing.
	 */
	struct workqueue_struct *private_wq;
	/* GPU dependency polling must not share the ordered VM_BIND worker:
	 * a bind can itself wait for a GPU job from this file.
	 */
	struct workqueue_struct *private_gpu_wq;
	struct delayed_work private_gpu_work;
	struct mutex private_gpu_lock;
	struct list_head private_jobs;
	struct list_head private_map_waiters;
	struct panthor_client_private_run *private_run;
	atomic_t private_gpu_pending;
	/* Wall time inside each typed phase and between worker invocations.
	 * Serialized by private_gpu_lock; emitted once after the worker drains.
	 */
	u64 private_phase_calls[PANTHOR_PRIVATE_PHASE_COUNT],
		private_phase_ns[PANTHOR_PRIVATE_PHASE_COUNT],
		private_phase_again[PANTHOR_PRIVATE_PHASE_COUNT];
	u64 private_phase_gap_ns[PANTHOR_PRIVATE_PHASE_COUNT];
	u64 private_phase_pages[PANTHOR_PRIVATE_PHASE_COUNT],
		private_phase_empty_calls[PANTHOR_PRIVATE_PHASE_COUNT],
		private_phase_empty_ns[PANTHOR_PRIVATE_PHASE_COUNT];
	u64 private_cache_regressions;
	u64 private_retired_slices;
	u64 private_local_hint_skips, private_local_hint_tasks;
	u64 private_hint_pause_watches, private_hint_pause_early,
		private_hint_pause_reads;
	u64 private_slow_hint_watches, private_slow_hint_early,
		private_slow_hint_ns;
	/* Diagnostic buckets: short pause, relock, immediate/delayed queue, entry lock. */
	u64 private_complete_wait_calls[5], private_complete_wait_ns[5];
	u64 private_complete_wait_max_ns[5], private_complete_wait_late[5];
	u64 private_first_poll_pauses, private_first_poll_pause_ns,
		private_poll_trainings;
	bool private_gpu_failed;
	struct mutex private_submit_lock;
	atomic_t private_pending;
	bool private_closing;
	struct xarray groups;
	struct xarray heaps;
	u64 next_mmap_offset;
};

static struct panthor_client_device *panthor_client;

static int panthor_client_bo_destroy_rpc_session(u64 session_id,
						 u32 client_bo_handle,
						 u32 *proxy_bo_handle);
static int panthor_client_group_destroy_rpc_session(u64 session_id,
						    u32 client_group_handle,
						    u32 *proxy_group_handle);

static void panthor_client_group_put(struct panthor_client_group *group)
{
	u32 proxy_group_handle = 0;
	int ret;

	if (!group)
		return;

	if (!refcount_dec_and_test(&group->refcnt))
		return;

	if (group->destroy_pending) {
		ret = panthor_client_group_destroy_rpc_session(
			group->session_id, group->client_handle,
			&proxy_group_handle);
		if (ret)
			pr_warn("panthor-client: delayed GROUP_DESTROY failed session=%llu client_group=%u ret=%d\n",
				group->session_id, group->client_handle, ret);
		else
			pr_info("panthor-client: GROUP_DESTROY session=%llu client_group=%u proxy_group=%u\n",
				group->session_id, group->client_handle,
				proxy_group_handle);
	}

	realm_gpu_group_put(group->private_group);
	panthor_client_vm_put(group->private_vm);
	for (u32 i = 0; i < ARRAY_SIZE(group->private_last); i++)
		dma_fence_put(group->private_last[i]);
	kfree(group);
}

static bool panthor_client_group_get(struct panthor_client_group *group)
{
	return group && refcount_inc_not_zero(&group->refcnt);
}

static void panthor_client_bo_put(struct panthor_client_bo *bo)
{
	u32 proxy_bo_handle = 0;
	int ret;

	if (!bo)
		return;

	if (!refcount_dec_and_test(&bo->refcnt))
		return;

	if (bo->destroy_pending) {
		ret = panthor_client_bo_destroy_rpc_session(
			bo->session_id, bo->client_handle, &proxy_bo_handle);
		if (ret)
			pr_warn("panthor-client: delayed BO_DESTROY failed session=%llu client_bo=%u ret=%d\n",
				bo->session_id, bo->client_handle, ret);
		else
			pr_info("panthor-client: BO_DESTROY session=%llu client_bo=%u proxy_bo=%u\n",
				bo->session_id, bo->client_handle,
				proxy_bo_handle);
	}

	realm_gpu_bo_put(bo->private_bo);
	kfree(bo);
}

static bool panthor_client_bo_get(struct panthor_client_bo *bo)
{
	return bo && refcount_inc_not_zero(&bo->refcnt);
}

static void panthor_client_vm_put(struct panthor_client_vm *vm)
{
	struct panthor_client_mapping *map, *next;
	u64 version;

	if (!vm || !refcount_dec_and_test(&vm->refs))
		return;
	list_for_each_entry_safe(map, next, &vm->mappings, link) {
		/* RMM refuses unsafe cleanup and keeps physical backing registered
		 * even after these local BO references are returned to its reaper.
		 */
		realm_gpu_context_map(vm->context, NULL, 0, map->va, map->size,
				      0, &version);
		list_del(&map->link);
		panthor_client_bo_put(map->bo);
		kfree(map);
	}
	panthor_client_bo_put(vm->pending_bo);
	realm_gpu_context_put(vm->context);
	kfree(vm);
}

static u64 panthor_client_alloc_mmap_offset(struct panthor_client_file *pcfile,
					    u64 size)
{
	u64 offset = pcfile->next_mmap_offset;
	u64 aligned_size;

	if (!size || size > U64_MAX - (PAGE_SIZE - 1))
		return 0;

	aligned_size = PAGE_ALIGN(size);
	if (!aligned_size || offset > U64_MAX - aligned_size ||
	    offset >= DRM_PANTHOR_USER_MMIO_OFFSET)
		return 0;

	pcfile->next_mmap_offset += aligned_size;
	return offset;
}

static struct panthor_client_bo *
panthor_client_bo_lookup_locked(struct panthor_client_file *pcfile,
				u32 client_bo_handle)
{
	return xa_load(&pcfile->bos, client_bo_handle);
}

static struct panthor_client_bo *
panthor_client_bo_lookup_mmap_get(struct panthor_client_file *pcfile,
				  u64 mmap_offset, u64 *bo_offset)
{
	struct panthor_client_bo *bo;
	unsigned long index;

	mutex_lock(&pcfile->lock);
	xa_for_each(&pcfile->bos, index, bo) {
		u64 map_size = PAGE_ALIGN(bo->size);

		if (bo->mmap_offset && mmap_offset >= bo->mmap_offset &&
		    mmap_offset - bo->mmap_offset < map_size &&
		    panthor_client_bo_get(bo)) {
			if (bo_offset)
				*bo_offset = mmap_offset - bo->mmap_offset;
			mutex_unlock(&pcfile->lock);
			return bo;
		}
	}
	mutex_unlock(&pcfile->lock);

	return NULL;
}

static void panthor_client_bos_release_local(struct panthor_client_file *pcfile)
{
	struct panthor_client_bo *bo;
	unsigned long index;

	mutex_lock(&pcfile->lock);
	xa_for_each(&pcfile->bos, index, bo) {
		panthor_client_bo_put(bo);
	}
	mutex_unlock(&pcfile->lock);
	xa_destroy(&pcfile->bos);
}

/* Jobs are drained before postclose drops the file's GROUP references. */
static void
panthor_client_groups_release_local(struct panthor_client_file *pcfile)
{
	struct panthor_client_group *group;
	unsigned long index = 1;

	if (!pcfile)
		return;

	for (;;) {
		mutex_lock(&pcfile->lock);
		group = xa_find(&pcfile->groups, &index, ULONG_MAX, XA_PRESENT);
		if (group)
			xa_erase(&pcfile->groups, index);
		mutex_unlock(&pcfile->lock);
		if (!group)
			break;

		group->destroy_pending = true;
		panthor_client_group_put(group);
		index++;
	}

	xa_destroy(&pcfile->groups);
}

static void
panthor_client_heaps_release_local(struct panthor_client_file *pcfile)
{
	struct panthor_client_heap *heap;
	unsigned long index = 1;

	if (!pcfile)
		return;
	for (;;) {
		mutex_lock(&pcfile->lock);
		heap = xa_find(&pcfile->heaps, &index, ULONG_MAX, XA_PRESENT);
		if (heap)
			xa_erase(&pcfile->heaps, index);
		mutex_unlock(&pcfile->lock);
		if (!heap)
			break;
		realm_gpu_heap_put(heap->private_heap);
		kfree(heap);
		index++;
	}
	xa_destroy(&pcfile->heaps);
}

static int panthor_client_rpc_call(u32 req_type, const void *req, u32 req_len,
				   u32 rsp_type, void *rsp, u32 rsp_capacity,
				   u32 rsp_min_len,
				   struct vmshm_comm_rx *rx_out)
{
	struct vmshm_comm_rx rx;
	int ret;

	ret = client_comm_vmshm_call(req_type, 0, req, req_len, rsp_type, rsp,
				     rsp_capacity, &rx);
	if (ret)
		return ret;

	if (rx.len < rsp_min_len || rx.len > rsp_capacity)
		return -EPROTO;

	if (rx_out)
		*rx_out = rx;

	return 0;
}

static int panthor_client_rpc_open_session(u64 *session_id, u64 *feature_bits)
{
	struct panthor_vmshm_open_session_req req = {
		.version = PANTHOR_VMSHM_ABI_VERSION,
	};
	struct panthor_vmshm_open_session_rsp rsp;
	int ret;

	if (!session_id)
		return -EINVAL;

	ret = panthor_client_rpc_call(PANTHOR_VMSHM_MSG_OPEN_SESSION_REQ, &req,
				      sizeof(req),
				      PANTHOR_VMSHM_MSG_OPEN_SESSION_RSP, &rsp,
				      sizeof(rsp), sizeof(rsp), NULL);
	if (ret)
		return ret;
	if (rsp.ret)
		return rsp.ret;
	if (!rsp.session_id)
		return -EPROTO;

	*session_id = rsp.session_id;
	*feature_bits = rsp.feature_bits;
	pr_info("panthor-client: OPEN_SESSION session=%llu features=0x%llx\n",
		*session_id, *feature_bits);
	return 0;
}

static int panthor_client_rpc_close_session(u64 session_id)
{
	struct panthor_vmshm_close_session_req req = {
		.session_id = session_id,
	};
	struct panthor_vmshm_close_session_rsp rsp;
	int ret;

	if (!session_id)
		return 0;

	ret = panthor_client_rpc_call(PANTHOR_VMSHM_MSG_CLOSE_SESSION_REQ, &req,
				      sizeof(req),
				      PANTHOR_VMSHM_MSG_CLOSE_SESSION_RSP, &rsp,
				      sizeof(rsp), sizeof(rsp), NULL);
	if (ret)
		return ret;

	return rsp.ret;
}

static int
panthor_client_rpc_dev_query(const struct panthor_vmshm_dev_query_req *req,
			     struct panthor_vmshm_dev_query_rsp *rsp)
{
	struct vmshm_comm_rx rx;
	int ret;

	ret = panthor_client_rpc_call(
		PANTHOR_VMSHM_MSG_DEV_QUERY_REQ, req, sizeof(*req),
		PANTHOR_VMSHM_MSG_DEV_QUERY_RSP, rsp, sizeof(*rsp),
		offsetof(struct panthor_vmshm_dev_query_rsp, data), &rx);
	if (ret)
		return ret;

	if (rsp->data_len > sizeof(rsp->data) ||
	    rsp->data_len >
		    rx.len - offsetof(struct panthor_vmshm_dev_query_rsp, data))
		return -EPROTO;

	return 0;
}

static int
panthor_client_rpc_vm_destroy(const struct panthor_vmshm_vm_destroy_req *req,
			      struct panthor_vmshm_vm_destroy_rsp *rsp)
{
	return panthor_client_rpc_call(PANTHOR_VMSHM_MSG_VM_DESTROY_REQ, req,
				       sizeof(*req),
				       PANTHOR_VMSHM_MSG_VM_DESTROY_RSP, rsp,
				       sizeof(*rsp), sizeof(*rsp), NULL);
}

static int panthor_client_rpc_vm_get_state(
	const struct panthor_vmshm_vm_get_state_req *req,
	struct panthor_vmshm_vm_get_state_rsp *rsp)
{
	return panthor_client_rpc_call(PANTHOR_VMSHM_MSG_VM_GET_STATE_REQ, req,
				       sizeof(*req),
				       PANTHOR_VMSHM_MSG_VM_GET_STATE_RSP, rsp,
				       sizeof(*rsp), sizeof(*rsp), NULL);
}

static int
panthor_client_rpc_bo_destroy(const struct panthor_vmshm_bo_destroy_req *req,
			      struct panthor_vmshm_bo_destroy_rsp *rsp)
{
	return panthor_client_rpc_call(PANTHOR_VMSHM_MSG_BO_DESTROY_REQ, req,
				       sizeof(*req),
				       PANTHOR_VMSHM_MSG_BO_DESTROY_RSP, rsp,
				       sizeof(*rsp), sizeof(*rsp), NULL);
}

static int panthor_client_rpc_group_create(
	const struct panthor_vmshm_group_create_req *req,
	struct panthor_vmshm_group_create_rsp *rsp)
{
	return panthor_client_rpc_call(PANTHOR_VMSHM_MSG_GROUP_CREATE_REQ, req,
				       sizeof(*req),
				       PANTHOR_VMSHM_MSG_GROUP_CREATE_RSP, rsp,
				       sizeof(*rsp), sizeof(*rsp), NULL);
}

static int panthor_client_rpc_group_destroy(
	const struct panthor_vmshm_group_destroy_req *req,
	struct panthor_vmshm_group_destroy_rsp *rsp)
{
	return panthor_client_rpc_call(PANTHOR_VMSHM_MSG_GROUP_DESTROY_REQ, req,
				       sizeof(*req),
				       PANTHOR_VMSHM_MSG_GROUP_DESTROY_RSP, rsp,
				       sizeof(*rsp), sizeof(*rsp), NULL);
}

static int panthor_client_dev_query(struct panthor_client_file *pcfile,
				    struct drm_panthor_dev_query *args)
{
	struct panthor_vmshm_dev_query_req req = {
		.session_id = pcfile ? pcfile->session_id : 0,
		.type = args->type,
		.size = args->size,
		.flags = args->pointer ? PANTHOR_VMSHM_DEV_QUERY_F_DATA : 0,
	};
	struct panthor_vmshm_dev_query_rsp rsp;
	u32 user_size = args->size;
	void __user *user_ptr = u64_to_user_ptr(args->pointer);
	int ret;

	ret = panthor_client_rpc_dev_query(&req, &rsp);
	if (ret)
		return ret;
	if (rsp.ret)
		return rsp.ret;
	if (rsp.type != args->type || rsp.data_len > user_size)
		return -EPROTO;

	if (!args->pointer) {
		args->size = rsp.size;
		if (pcfile)
			pr_info("panthor-client: DEV_QUERY session=%llu type=%u size=%u data=0\n",
				pcfile->session_id, args->type, rsp.size);
		return 0;
	}

	if (rsp.data_len && copy_to_user(user_ptr, rsp.data, rsp.data_len))
		return -EFAULT;

	if (user_size > rsp.data_len &&
	    clear_user(u64_to_user_ptr(args->pointer + rsp.data_len),
		       user_size - rsp.data_len))
		return -EFAULT;

	if (pcfile)
		pr_info("panthor-client: DEV_QUERY session=%llu type=%u size=%u data=%u\n",
			pcfile->session_id, args->type, rsp.size, rsp.data_len);
	return 0;
}

static int panthor_client_bo_destroy_rpc_session(u64 session_id,
						 u32 client_bo_handle,
						 u32 *proxy_bo_handle)
{
	struct panthor_vmshm_bo_destroy_req req = {
		.session_id = session_id,
		.client_bo_handle = client_bo_handle,
	};
	struct panthor_vmshm_bo_destroy_rsp rsp;
	int ret;

	ret = panthor_client_rpc_bo_destroy(&req, &rsp);
	if (ret)
		return ret;
	if (rsp.ret)
		return rsp.ret;

	if (proxy_bo_handle)
		*proxy_bo_handle = rsp.proxy_bo_handle;
	return 0;
}

static int panthor_client_bo_destroy_rpc(struct panthor_client_file *pcfile,
					 u32 client_bo_handle,
					 u32 *proxy_bo_handle)
{
	return panthor_client_bo_destroy_rpc_session(
		pcfile ? pcfile->session_id : 0, client_bo_handle,
		proxy_bo_handle);
}

static int panthor_client_bo_destroy(struct panthor_client_file *pcfile,
				     u32 client_bo_handle)
{
	struct panthor_client_bo *bo;

	if (!pcfile || !client_bo_handle)
		return -EINVAL;

	mutex_lock(&pcfile->lock);
	bo = xa_erase(&pcfile->bos, client_bo_handle);
	mutex_unlock(&pcfile->lock);
	if (!bo)
		return -EINVAL;

	bo->destroy_pending = true;
	panthor_client_bo_put(bo);
	return 0;
}

static int panthor_client_group_destroy_rpc_session(u64 session_id,
						    u32 client_group_handle,
						    u32 *proxy_group_handle)
{
	struct panthor_vmshm_group_destroy_req req = {
		.session_id = session_id,
		.client_group_handle = client_group_handle,
	};
	struct panthor_vmshm_group_destroy_rsp rsp;
	int ret;

	ret = panthor_client_rpc_group_destroy(&req, &rsp);
	if (ret)
		return ret;
	if (rsp.ret)
		return rsp.ret;

	if (proxy_group_handle)
		*proxy_group_handle = rsp.proxy_group_handle;
	return 0;
}

static int panthor_client_group_destroy(struct panthor_client_file *pcfile,
					u32 client_group_handle)
{
	struct panthor_client_group *group;

	if (!pcfile || !client_group_handle)
		return -EINVAL;

	mutex_lock(&pcfile->lock);
	group = xa_erase(&pcfile->groups, client_group_handle);
	mutex_unlock(&pcfile->lock);
	if (!group)
		return -EINVAL;

	group->destroy_pending = true;
	panthor_client_group_put(group);
	return 0;
}

static int panthor_client_tiler_heap_destroy(struct panthor_client_file *pcfile,
					     u32 client_heap_handle)
{
	struct panthor_client_heap *heap;

	if (!pcfile || !client_heap_handle)
		return -EINVAL;
	mutex_lock(&pcfile->lock);
	heap = xa_erase(&pcfile->heaps, client_heap_handle);
	mutex_unlock(&pcfile->lock);
	if (!heap)
		return -EINVAL;
	realm_gpu_heap_put(heap->private_heap);
	kfree(heap);
	return 0;
}

static int panthor_client_vm_create(struct panthor_client_file *pcfile,
				    struct drm_panthor_vm_create *args)
{
	struct panthor_vmshm_vm_create_req req;
	struct panthor_vmshm_vm_create_rsp rsp;
	struct realm_gpu_context *context = NULL;
	struct panthor_client_vm *vm = NULL;
	int ret;

	if (!pcfile)
		return -EINVAL;
	if (args->flags)
		return -EINVAL;

	memset(&req, 0, sizeof(req));
	req.session_id = pcfile->session_id;
	req.flags = args->flags;
	req.user_va_range = args->user_va_range;

	struct panthor_vmshm_vm_import_req import = { .create = req };

	vm = kzalloc(sizeof(*vm), GFP_KERNEL);
	if (!vm)
		return -ENOMEM;
	INIT_LIST_HEAD(&vm->mappings);
	refcount_set(&vm->refs, 1);
	context = realm_gpu_context_create(client_comm_vmshm_rmm_channel());
	if (IS_ERR(context)) {
		ret = PTR_ERR(context);
		kfree(vm);
		return ret;
	}
	vm->context = context;
	import.context = realm_gpu_context_handle(context);
	ret = panthor_client_rpc_call(PANTHOR_VMSHM_MSG_VM_IMPORT_REQ, &import,
				      sizeof(import),
				      PANTHOR_VMSHM_MSG_VM_IMPORT_RSP, &rsp,
				      sizeof(rsp), sizeof(rsp), NULL);
	if (ret)
		goto err_context;
	if (rsp.ret) {
		ret = rsp.ret;
		goto err_context;
	}
	if (!rsp.client_vm_id || !rsp.proxy_vm_id || !rsp.user_va_range) {
		ret = -EPROTO;
		goto err_context;
	}
	if (context) {
		ret = args->user_va_range &&
				      rsp.user_va_range < args->user_va_range ?
			      -EPROTO :
			      realm_gpu_context_set_va_split(context,
							     rsp.user_va_range);
		if (!ret)
			ret = xa_insert(&pcfile->private_vms, rsp.client_vm_id,
					vm, GFP_KERNEL);
		if (ret) {
			struct panthor_vmshm_vm_destroy_req destroy = {
				.session_id = pcfile->session_id,
				.client_vm_id = rsp.client_vm_id,
			};
			struct panthor_vmshm_vm_destroy_rsp ignored;

			panthor_client_rpc_vm_destroy(&destroy, &ignored);
			goto err_context;
		}
	}

	args->id = rsp.client_vm_id;
	args->user_va_range = rsp.user_va_range;

	pr_info("panthor-client: VM_CREATE session=%llu client_vm=%u proxy_vm=%u user_va_range=0x%llx\n",
		pcfile->session_id, rsp.client_vm_id, rsp.proxy_vm_id,
		rsp.user_va_range);
	return 0;
err_context:
	panthor_client_vm_put(vm);
	return ret;
}

/* VM retirement also removes its local heap handles. In-use/uncertain
 * hardware mappings remain owned by the realm-gpu reaper, independently of
 * this DRM file or a recycled Proxy VM ID.
 */
static void
panthor_client_private_heaps_release_vm(struct panthor_client_file *pcfile,
					u32 vm_id)
{
	struct panthor_client_heap *heap;
	unsigned long index;

	for (;;) {
		struct panthor_client_heap *found = NULL;

		mutex_lock(&pcfile->lock);
		xa_for_each(&pcfile->heaps, index, heap) {
			if (heap->private_heap && heap->client_vm_id == vm_id) {
				found = xa_erase(&pcfile->heaps, index);
				break;
			}
		}
		mutex_unlock(&pcfile->lock);
		if (!found)
			break;
		realm_gpu_heap_put(found->private_heap);
		kfree(found);
	}
}

static int panthor_client_vm_destroy(struct panthor_client_file *pcfile,
				     struct drm_panthor_vm_destroy *args)
{
	struct panthor_vmshm_vm_destroy_req req = { 0 };
	struct panthor_vmshm_vm_destroy_rsp rsp;
	struct panthor_client_vm *vm = NULL;
	int ret;

	if (!pcfile)
		return -EINVAL;
	if (args->pad)
		return -EINVAL;

	req.session_id = pcfile->session_id;
	req.client_vm_id = args->id;

	mutex_lock(&pcfile->private_gpu_lock);
	ret = panthor_client_rpc_vm_destroy(&req, &rsp);
	ret = ret ?: rsp.ret;
	if (ret)
		goto out;
	mutex_lock(&pcfile->lock);
	vm = xa_erase(&pcfile->private_vms, args->id);
	if (vm)
		vm->closing = true;
	mutex_unlock(&pcfile->lock);
	panthor_client_private_heaps_release_vm(pcfile, args->id);
	panthor_client_vm_put(vm);

	pr_info("panthor-client: VM_DESTROY session=%llu client_vm=%u proxy_vm=%u\n",
		pcfile->session_id, args->id, rsp.proxy_vm_id);
out:
	mutex_unlock(&pcfile->private_gpu_lock);
	return ret;
}

static int panthor_client_vm_get_state(struct panthor_client_file *pcfile,
				       struct drm_panthor_vm_get_state *args)
{
	struct panthor_vmshm_vm_get_state_req req = { 0 };
	struct panthor_vmshm_vm_get_state_rsp rsp;
	int ret;

	if (!pcfile || !args || !args->vm_id)
		return -EINVAL;

	req.session_id = pcfile->session_id;
	req.client_vm_id = args->vm_id;

	ret = panthor_client_rpc_vm_get_state(&req, &rsp);
	if (ret)
		return ret;
	if (rsp.ret)
		return rsp.ret;
	if (rsp.state != DRM_PANTHOR_VM_STATE_USABLE &&
	    rsp.state != DRM_PANTHOR_VM_STATE_UNUSABLE)
		return -EPROTO;

	args->state = rsp.state;
	pr_info("panthor-client: VM_GET_STATE session=%llu client_vm=%u proxy_vm=%u state=%u\n",
		pcfile->session_id, args->vm_id, rsp.proxy_vm_id, rsp.state);
	return 0;
}

static int
panthor_client_copy_group_queues(struct drm_panthor_group_create *args,
				 struct drm_panthor_queue_create *queues)
{
	void __user *user_ptr = u64_to_user_ptr(args->queues.array);
	u32 i;

	if (!args->queues.count)
		return -EINVAL;
	if (args->queues.count > PANTHOR_VMSHM_MAX_GROUP_QUEUES)
		return -E2BIG;
	if (!args->queues.array)
		return -EINVAL;
	if (args->queues.stride <
	    offsetofend(struct drm_panthor_queue_create, ringbuf_size))
		return -EINVAL;

	for (i = 0; i < args->queues.count; i++) {
		int ret = copy_struct_from_user(&queues[i], sizeof(queues[i]),
						user_ptr, args->queues.stride);

		if (ret)
			return ret;

		user_ptr += args->queues.stride;
	}

	return 0;
}

static int panthor_client_group_create(struct panthor_client_file *pcfile,
				       struct drm_panthor_group_create *args)
{
	struct drm_panthor_queue_create
		queues[PANTHOR_VMSHM_MAX_GROUP_QUEUES] = { 0 };
	struct panthor_vmshm_group_create_req req = { 0 };
	struct panthor_vmshm_group_create_rsp rsp;
	struct panthor_client_group *group;
	int ret;

	if (!pcfile || !args || args->pad)
		return -EINVAL;
	if (args->priority > PANTHOR_GROUP_PRIORITY_MEDIUM)
		return -EACCES;

	ret = panthor_client_copy_group_queues(args, queues);
	if (ret)
		return ret;
	for (u32 i = 0; i < args->queues.count; i++) {
		const struct drm_panthor_queue_create *queue = &queues[i];

		if (queue->pad[0] || queue->pad[1] || queue->pad[2] ||
		    queue->priority > 15 || queue->ringbuf_size < 4096 ||
		    queue->ringbuf_size > 65536 ||
		    !is_power_of_2(queue->ringbuf_size))
			return -EINVAL;
	}

	group = kzalloc(sizeof(*group), GFP_KERNEL);
	if (!group)
		return -ENOMEM;
	struct realm_gpu_context *context;
	struct panthor_client_vm *vm;
	struct realm_gpu_queue_config config[PANTHOR_VMSHM_MAX_GROUP_QUEUES];

	/* Serialize the raw context pointer against VM_DESTROY. RMM holds
	 * the context independently once its group has been reserved.
	 */
	mutex_lock(&pcfile->lock);
	vm = xa_load(&pcfile->private_vms, args->vm_id);
	context = vm ? vm->context : NULL;
	group->private_group =
		context ?
			realm_gpu_group_create(context,
					       client_comm_vmshm_rmm_channel(),
					       args->queues.count) :
			ERR_PTR(-ENOENT);
	if (context) {
		refcount_inc(&vm->refs);
		group->private_vm = vm;
		group->private_vm_id = args->vm_id;
		group->private_queue_count = args->queues.count;
		group->private_user_va_end =
			realm_gpu_context_user_va_range(context);
	}
	mutex_unlock(&pcfile->lock);
	if (IS_ERR(group->private_group)) {
		ret = PTR_ERR(group->private_group);
		group->private_group = NULL;
		goto err_group;
	}
	req.private_group = realm_gpu_group_handle(group->private_group);
	for (u32 i = 0; i < args->queues.count; i++) {
		config[i].ring_bytes = queues[i].ringbuf_size;
		config[i].priority = queues[i].priority;
	}
	ret = realm_gpu_group_configure(group->private_group,
					client_comm_vmshm_rmm_channel(), config,
					args->queues.count);
	if (ret)
		goto err_group;
	mutex_lock(&pcfile->lock);
	context = group->private_vm->context;
	ret = realm_gpu_group_local_hint(group->private_group, context,
					 client_comm_vmshm_rmm_channel());
	mutex_unlock(&pcfile->lock);
	pr_info("panthor-client: TRUSTED_HINT_SETUP ret=%d\n", ret);
	ret = 0; /* Optional path; original behavior is the fallback. */

	req.session_id = pcfile->session_id;
	req.client_vm_id = args->vm_id;
	req.queue_count = args->queues.count;
	req.max_compute_cores = args->max_compute_cores;
	req.max_fragment_cores = args->max_fragment_cores;
	req.max_tiler_cores = args->max_tiler_cores;
	req.priority = args->priority;
	req.compute_core_mask = args->compute_core_mask;
	req.fragment_core_mask = args->fragment_core_mask;
	req.tiler_core_mask = args->tiler_core_mask;
	memcpy(req.queues, queues, sizeof(queues[0]) * args->queues.count);

	ret = panthor_client_rpc_group_create(&req, &rsp);
	if (ret)
		goto err_group;
	if (rsp.ret) {
		ret = rsp.ret;
		goto err_group;
	}
	if (!rsp.client_group_handle || !rsp.proxy_vm_id ||
	    rsp.proxy_group_handle != 0) {
		ret = -EPROTO;
		goto err_remote;
	}

	group->session_id = pcfile->session_id;
	group->client_handle = rsp.client_group_handle;
	group->proxy_handle = rsp.proxy_group_handle;
	refcount_set(&group->refcnt, 1);

	mutex_lock(&pcfile->lock);
	ret = xa_insert(&pcfile->groups, rsp.client_group_handle, group,
			GFP_KERNEL);
	mutex_unlock(&pcfile->lock);
	if (ret)
		goto err_remote;

	args->group_handle = rsp.client_group_handle;
	pr_info("panthor-client: GROUP_CREATE session=%llu client_group=%u proxy_group=%u client_vm=%u proxy_vm=%u queues=%u\n",
		pcfile->session_id, rsp.client_group_handle,
		rsp.proxy_group_handle, args->vm_id, rsp.proxy_vm_id,
		args->queues.count);
	return 0;

err_remote:
	if (rsp.client_group_handle)
		panthor_client_group_destroy_rpc_session(
			pcfile->session_id, rsp.client_group_handle, NULL);
err_group:
	realm_gpu_group_put(group->private_group);
	panthor_client_vm_put(group->private_vm);
	kfree(group);
	return ret;
}

static int
panthor_client_group_get_state(struct panthor_client_file *pcfile,
			       struct drm_panthor_group_get_state *args)
{
	struct panthor_client_group *group;
	bool unusable;
	int ret = 0;

	if (!pcfile || !args || args->pad || !args->group_handle)
		return -EINVAL;
	mutex_lock(&pcfile->lock);
	group = xa_load(&pcfile->groups, args->group_handle);
	if (!group || !panthor_client_group_get(group))
		ret = -ENOENT;
	mutex_unlock(&pcfile->lock);
	if (ret)
		return ret;

	/* PanVK queries the owner's RMM GROUP before fence waits. Proxy has no
	 * native hardware GROUP and cannot establish device or completion state.
	 */
	mutex_lock(&pcfile->private_gpu_lock);
	ret = realm_gpu_group_unusable(group->private_group,
				       client_comm_vmshm_rmm_channel(),
				       group->private_queue_count, &unusable);
	if (!ret) {
		args->state = unusable || pcfile->private_gpu_failed ?
				      DRM_PANTHOR_GROUP_STATE_FATAL_FAULT :
				      0;
		/* RMM does not expose per-queue fault attribution here. */
		args->fatal_queues = 0;
	}
	mutex_unlock(&pcfile->private_gpu_lock);
	panthor_client_group_put(group);
	return ret;
}

static int panthor_client_check_group_submit_sync_op(
	const struct drm_panthor_sync_op *sync_op)
{
	u8 handle_type;

	if (sync_op->flags & ~PANTHOR_CLIENT_SYNC_OP_FLAGS_MASK)
		return -EINVAL;

	handle_type = sync_op->flags & DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_MASK;
	if (handle_type != DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_SYNCOBJ &&
	    handle_type != DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_TIMELINE_SYNCOBJ)
		return -EINVAL;

	if (handle_type == DRM_PANTHOR_SYNC_OP_HANDLE_TYPE_SYNCOBJ &&
	    sync_op->timeline_value)
		return -EINVAL;

	return 0;
}

static int
panthor_client_copy_group_submit(struct drm_panthor_group_submit *args,
				 struct drm_panthor_queue_submit *jobs,
				 struct drm_panthor_sync_op *syncs,
				 u32 *sync_starts, u32 *sync_counts,
				 u32 *sync_count)
{
	void __user *job_ptr = u64_to_user_ptr(args->queue_submits.array);
	u32 total_syncs = 0;
	u32 i;

	if (!args->queue_submits.count)
		return -EINVAL;
	if (args->queue_submits.count > PANTHOR_VMSHM_MAX_GROUP_SUBMITS)
		return -E2BIG;
	if (!args->queue_submits.array)
		return -EINVAL;
	if (args->queue_submits.stride <
	    offsetofend(struct drm_panthor_queue_submit, syncs))
		return -EINVAL;

	for (i = 0; i < args->queue_submits.count; i++) {
		u32 count;
		void __user *sync_ptr;
		int ret;
		u32 j;

		ret = copy_struct_from_user(&jobs[i], sizeof(jobs[i]), job_ptr,
					    args->queue_submits.stride);
		if (ret)
			return ret;

		if (jobs[i].pad)
			return -EINVAL;
		if (jobs[i].latest_flush & GENMASK(30, 24))
			return -EINVAL;

		count = jobs[i].syncs.count;
		if (count > PANTHOR_VMSHM_MAX_GROUP_SUBMIT_SYNCS ||
		    total_syncs > PANTHOR_VMSHM_MAX_GROUP_SUBMIT_SYNCS - count)
			return -E2BIG;
		if (count && !jobs[i].syncs.array)
			return -EINVAL;
		if (count && jobs[i].syncs.stride <
				     offsetofend(struct drm_panthor_sync_op,
						 timeline_value))
			return -EINVAL;

		sync_starts[i] = total_syncs;
		sync_counts[i] = count;
		sync_ptr = u64_to_user_ptr(jobs[i].syncs.array);

		for (j = 0; j < count; j++) {
			ret = copy_struct_from_user(&syncs[total_syncs + j],
						    sizeof(syncs[0]), sync_ptr,
						    jobs[i].syncs.stride);
			if (ret)
				return ret;

			ret = panthor_client_check_group_submit_sync_op(
				&syncs[total_syncs + j]);
			if (ret)
				return ret;

			sync_ptr += jobs[i].syncs.stride;
		}

		total_syncs += count;
		job_ptr += args->queue_submits.stride;
	}

	*sync_count = total_syncs;
	return 0;
}

static int
panthor_client_private_heap_create(struct panthor_client_file *pcfile,
				   struct drm_panthor_tiler_heap_create *args)
{
	struct panthor_client_heap *heap;
	struct realm_gpu_context *context;
	struct panthor_client_vm *vm;
	u32 id;
	int ret = -ENOENT;

	heap = kzalloc(sizeof(*heap), GFP_KERNEL);
	if (!heap)
		return -ENOMEM;
	/* The submit/file locks serialize the context pointer against VM_DESTROY.
	 * No native heap RPC, Proxy-chosen GPU address or shared data backing.
	 */
	mutex_lock(&pcfile->lock);
	vm = xa_load(&pcfile->private_vms, args->vm_id);
	context = vm ? vm->context : NULL;
	if (!context)
		goto out_unlock;
	heap->private_heap = realm_gpu_heap_create(
		context, client_comm_vmshm_rmm_channel(),
		args->initial_chunk_count, args->chunk_size, args->max_chunks,
		args->target_in_flight);
	if (IS_ERR(heap->private_heap)) {
		ret = PTR_ERR(heap->private_heap);
		goto out_unlock;
	}
	heap->client_vm_id = args->vm_id;
	heap->tiler_heap_ctx_gpu_va =
		realm_gpu_heap_context_va(heap->private_heap);
	heap->first_heap_chunk_gpu_va =
		realm_gpu_heap_first_chunk_va(heap->private_heap);
	ret = xa_alloc(&pcfile->heaps, &id, heap, XA_LIMIT(1, U32_MAX),
		       GFP_KERNEL);
	if (ret) {
		realm_gpu_heap_put(heap->private_heap);
		goto out_unlock;
	}
	heap->client_handle = id;
	args->handle = id;
	args->tiler_heap_ctx_gpu_va = heap->tiler_heap_ctx_gpu_va;
	args->first_heap_chunk_gpu_va = heap->first_heap_chunk_gpu_va;
	mutex_unlock(&pcfile->lock);
	return 0;
out_unlock:
	mutex_unlock(&pcfile->lock);
	kfree(heap);
	return ret;
}

static int
panthor_client_tiler_heap_create(struct panthor_client_file *pcfile,
				 struct drm_panthor_tiler_heap_create *args)
{
	if (!pcfile || !args || !args->vm_id)
		return -EINVAL;
	return panthor_client_private_heap_create(pcfile, args);
}

static int panthor_client_copy_vm_bind_ops(struct drm_panthor_vm_bind *args,
					   struct drm_panthor_vm_bind_op *ops,
					   struct drm_panthor_sync_op *syncs,
					   u32 *sync_starts, u32 *sync_counts,
					   u32 *sync_count)
{
	void __user *user_ptr = u64_to_user_ptr(args->ops.array);
	u32 total_syncs = 0;
	u32 i;

	if (!args->ops.count)
		return 0;
	if (!args->ops.array)
		return -EINVAL;
	if (args->ops.stride <
	    offsetofend(struct drm_panthor_vm_bind_op, syncs))
		return -EINVAL;

	for (i = 0; i < args->ops.count; i++) {
		int ret = copy_struct_from_user(&ops[i], sizeof(ops[i]),
						user_ptr, args->ops.stride);

		if (ret)
			return ret;

		if (args->flags & DRM_PANTHOR_VM_BIND_ASYNC) {
			u32 count = ops[i].syncs.count;
			void __user *sync_ptr;
			u32 j;

			if (count > PANTHOR_VMSHM_MAX_VM_BIND_SYNCS ||
			    total_syncs >
				    PANTHOR_VMSHM_MAX_VM_BIND_SYNCS - count)
				return -E2BIG;
			if (count && !ops[i].syncs.array)
				return -EINVAL;
			if (count &&
			    ops[i].syncs.stride <
				    offsetofend(struct drm_panthor_sync_op,
						timeline_value))
				return -EINVAL;

			sync_starts[i] = total_syncs;
			sync_counts[i] = count;
			sync_ptr = u64_to_user_ptr(ops[i].syncs.array);

			for (j = 0; j < count; j++) {
				ret = copy_struct_from_user(
					&syncs[total_syncs + j],
					sizeof(syncs[0]), sync_ptr,
					ops[i].syncs.stride);
				if (ret)
					return ret;

				ret = panthor_client_check_group_submit_sync_op(
					&syncs[total_syncs + j]);
				if (ret)
					return ret;

				sync_ptr += ops[i].syncs.stride;
			}

			total_syncs += count;
		} else if (ops[i].syncs.count || ops[i].syncs.array) {
			return -EINVAL;
		}

		user_ptr += args->ops.stride;
	}

	*sync_count = total_syncs;
	return 0;
}

/* Returns with private_gpu_lock held on success. No Client input supplies
 * physical addresses or overrides the RMM's independent mapping/task checks.
 */
static int
panthor_client_private_mapping_lock(struct panthor_client_file *pcfile, u32 vm);

#define PANTHOR_CLIENT_PRIVATE_BATCH_LIMIT 128

struct panthor_client_private_fence {
	struct dma_fence base;
	spinlock_t lock;
};

struct panthor_client_private_bind_op {
	struct panthor_vmshm_vm_bind_op wire;
	struct panthor_client_bo *bo;
	struct dma_fence *done;
	struct dma_fence *deps[PANTHOR_VMSHM_MAX_VM_BIND_SYNCS];
	u32 dep_count;
};

struct panthor_client_private_bind {
	struct work_struct work;
	refcount_t refs;
	struct panthor_client_file *pcfile;
	u64 context;
	struct panthor_client_vm *local_vm;
	u32 vm, count, failed_op;
	int status;
	struct panthor_client_private_bind_op ops[PANTHOR_VMSHM_MAX_VM_BIND_OPS];
};

struct panthor_client_private_signal {
	struct drm_syncobj *syncobj;
	struct dma_fence_chain *chain;
	struct dma_fence *fence;
	u32 handle;
	u64 point;
};

static const char *panthor_client_private_fence_driver(struct dma_fence *fence)
{
	return "panthor-client-private";
}

static const char *
panthor_client_private_fence_timeline(struct dma_fence *fence)
{
	return "RMM-verified-private";
}

static void panthor_client_private_fence_release(struct dma_fence *fence)
{
	kfree(container_of(fence, struct panthor_client_private_fence, base));
}

static const struct dma_fence_ops panthor_client_private_fence_ops = {
	.get_driver_name = panthor_client_private_fence_driver,
	.get_timeline_name = panthor_client_private_fence_timeline,
	.release = panthor_client_private_fence_release,
};

static struct dma_fence *panthor_client_private_fence_alloc(void)
{
	struct panthor_client_private_fence *fence =
		kzalloc(sizeof(*fence), GFP_KERNEL);

	if (!fence)
		return NULL;
	spin_lock_init(&fence->lock);
	/* Different operations have independent contexts. This avoids claiming
	 * ordering between fences before they have actually been published.
	 */
	dma_fence_init(&fence->base, &panthor_client_private_fence_ops,
		       &fence->lock, dma_fence_context_alloc(1), 1);
	return &fence->base;
}

static void
panthor_client_private_bind_put(struct panthor_client_private_bind *batch)
{
	if (!refcount_dec_and_test(&batch->refs))
		return;
	for (u32 i = 0; i < batch->count; i++) {
		for (u32 j = 0; j < batch->ops[i].dep_count; j++)
			dma_fence_put(batch->ops[i].deps[j]);
		dma_fence_put(batch->ops[i].done);
		panthor_client_bo_put(batch->ops[i].bo);
	}
	panthor_client_vm_put(batch->local_vm);
	kfree(batch);
}

/* Failure-only diagnostics. Metadata retries never replay a real mapping.
 * No address or backing content is published.
 */
static int panthor_client_private_bind_error(struct panthor_client_file *pcfile,
					     u32 vm, const char *stage,
					     u32 flags, int ret)
{
	pr_warn_ratelimited(
		"panthor-client: PRIVATE_BIND_ERROR session=%llu vm=%u stage=%s ret=%d bind_pending=%d gpu_pending=%d flags=%u\n",
		pcfile->session_id, vm, stage, ret,
		atomic_read(&pcfile->private_pending),
		atomic_read(&pcfile->private_gpu_pending), flags);
	return ret;
}

/* A lost response leaves one immutable delta and its BO reference alive.
 * The next bind/task reconciles it before changing or consuming the GPUVA.
 */
static int panthor_client_private_vm_sync(struct panthor_client_file *pcfile,
					  struct panthor_client_vm *vm, u32 id)
{
	struct panthor_vmshm_vm_sync_req req = {
		.session_id = pcfile->session_id,
		.client_vm_id = id,
		.sequence = vm->sync_sequence,
		.mapping_version = vm->mapping_version,
		.op = vm->pending
	};
	struct panthor_vmshm_vm_sync_rsp rsp = { 0 };
	int ret;

	if (vm->closing)
		return -ENOENT;
	if (!vm->dirty)
		return 0;
	ret = panthor_client_rpc_call(PANTHOR_VMSHM_MSG_VM_SYNC_REQ, &req,
				      sizeof(req),
				      PANTHOR_VMSHM_MSG_VM_SYNC_RSP, &rsp,
				      sizeof(rsp), sizeof(rsp), NULL);
	if (!ret)
		ret = rsp.ret;
	if (!ret && (!rsp.proxy_vm_id || rsp.sequence != req.sequence ||
		     rsp.mapping_version != req.mapping_version))
		ret = -EPROTO;
	if (ret)
		return ret;
	vm->dirty = false;
	panthor_client_bo_put(vm->pending_bo);
	vm->pending_bo = NULL;
	return 0;
}

static void panthor_client_mapping_free(struct panthor_client_mapping *map)
{
	if (!map)
		return;
	panthor_client_bo_put(map->bo);
	kfree(map);
}

/* At most two boundary survivors plus the new mapping are needed. Allocate
 * and acquire every local reference BEFORE committing real RMM PTEs.
 */
static struct panthor_client_mapping *
panthor_client_mapping_alloc(struct panthor_client_bo *bo, u64 va, u64 size,
			     u64 offset, u32 flags)
{
	struct panthor_client_mapping *map = kzalloc(sizeof(*map), GFP_KERNEL);

	if (!map)
		return NULL;
	if (!panthor_client_bo_get(bo)) {
		kfree(map);
		return NULL;
	}
	map->bo = bo;
	map->va = va;
	map->size = size;
	map->offset = offset;
	map->flags = flags;
	return map;
}

static int panthor_client_private_bind_execute_locked(
	struct panthor_client_private_bind *batch,
	struct panthor_client_private_bind_op *op)
{
	struct panthor_client_vm *vm = batch->local_vm;
	struct panthor_client_mapping *map, *next, *fresh[3] = { 0 };
	u64 start = op->wire.va, end = start + op->wire.size, version;
	u32 prot = 0, count = 0;
	int ret;

	ret = panthor_client_private_vm_sync(batch->pcfile, vm, batch->vm);
	if (ret)
		return panthor_client_private_bind_error(batch->pcfile,
							 batch->vm,
							 "metadata-reconcile",
							 op->wire.flags, ret);
	if (vm->sync_sequence == U64_MAX)
		return -EOVERFLOW;
	list_for_each_entry(map, &vm->mappings, link) {
		u64 last = map->va + map->size;

		if (map->va >= end || last <= start)
			continue;
		if (map->va < start)
			fresh[count++] = panthor_client_mapping_alloc(
				map->bo, map->va, start - map->va, map->offset,
				map->flags);
		if (last > end)
			fresh[count++] = panthor_client_mapping_alloc(
				map->bo, end, last - end,
				map->offset + end - map->va, map->flags);
	}
	if (op->bo) {
		fresh[count++] = panthor_client_mapping_alloc(
			op->bo, start, op->wire.size,
			(u64)op->wire.bo_page_offset * PAGE_SIZE,
			op->wire.flags);
		prot = REALM_GPU_READ;
		if (!(op->wire.flags & DRM_PANTHOR_VM_BIND_OP_MAP_READONLY))
			prot |= REALM_GPU_WRITE;
		if (!(op->wire.flags & DRM_PANTHOR_VM_BIND_OP_MAP_NOEXEC))
			prot |= REALM_GPU_EXEC;
		if (!(op->wire.flags & DRM_PANTHOR_VM_BIND_OP_MAP_UNCACHED))
			prot |= REALM_GPU_CACHE;
	}
	ret = -ENOMEM;
	for (u32 i = 0; i < count; i++)
		if (!fresh[i])
			goto out;
	ret = realm_gpu_context_map(vm->context,
				    op->bo ? op->bo->private_bo : NULL,
				    (u64)op->wire.bo_page_offset * PAGE_SIZE,
				    start, op->wire.size, prot, &version);
	if (ret)
		goto out;
	list_for_each_entry_safe(map, next, &vm->mappings, link) {
		if (map->va >= end || map->va + map->size <= start)
			continue;
		list_del(&map->link);
		panthor_client_mapping_free(map);
	}
	for (u32 i = 0; i < count; i++) {
		list_add_tail(&fresh[i]->link, &vm->mappings);
		fresh[i] = NULL;
	}
	vm->mapping_version = version;
	vm->sync_sequence++;
	vm->pending = op->wire;
	vm->pending_bo = op->bo;
	if (op->bo)
		refcount_inc(
			&op->bo->refcnt); /* Existing op reference cannot vanish. */
	vm->dirty = true;
	/* Commit plus the infallible local update are bind completion authority.
	 * A subsequent Proxy error must never overwrite this fence's result.
	 */
	dma_fence_signal(op->done);
	ret = panthor_client_private_vm_sync(batch->pcfile, vm, batch->vm);
	if (ret)
		panthor_client_private_bind_error(batch->pcfile, batch->vm,
						  "metadata-pending",
						  op->wire.flags, ret);
	return 0;
out:
	for (u32 i = 0; i < count; i++)
		panthor_client_mapping_free(fresh[i]);
	return panthor_client_private_bind_error(batch->pcfile, batch->vm,
						 "map-transaction",
						 op->wire.flags, ret);
}

static int
panthor_client_private_bind_execute(struct panthor_client_private_bind *batch,
				    struct panthor_client_private_bind_op *op)
{
	int ret;

	/* Explicit sync-only work never edits a mapping and must remain able to
	 * satisfy another queue's dependency while a GPU task is active.
	 */
	if ((op->wire.flags & DRM_PANTHOR_VM_BIND_OP_TYPE_MASK) ==
	    DRM_PANTHOR_VM_BIND_OP_TYPE_SYNC_ONLY)
		return 0;
	ret = panthor_client_private_mapping_lock(batch->pcfile, batch->vm);
	if (ret)
		return panthor_client_private_bind_error(batch->pcfile,
							 batch->vm,
							 "mapping-lock",
							 op->wire.flags, ret);
	ret = panthor_client_private_bind_execute_locked(batch, op);
	mutex_unlock(&batch->pcfile->private_gpu_lock);
	return ret;
}

static void panthor_client_private_bind_work(struct work_struct *work)
{
	struct panthor_client_private_bind *batch =
		container_of(work, struct panthor_client_private_bind, work);
	int ret = 0;

	for (u32 i = 0; i < batch->count; i++) {
		struct panthor_client_private_bind_op *op = &batch->ops[i];
		bool executed = false;
		unsigned long deadline =
			jiffies +
			nsecs_to_jiffies(PANTHOR_CLIENT_SYNC_FILE_WAIT_NSEC);

		if (!ret && READ_ONCE(batch->pcfile->private_closing))
			ret = -ECANCELED;
		for (u32 j = 0; !ret && j < op->dep_count; j++) {
			while (!dma_fence_is_signaled(op->deps[j])) {
				if (READ_ONCE(batch->pcfile->private_closing)) {
					ret = -ECANCELED;
					break;
				}
				if (time_after_eq(jiffies, deadline)) {
					ret = -ETIMEDOUT;
					break;
				}
				dma_fence_wait_timeout(op->deps[j], false,
						       max_t(long, 1, HZ / 10));
			}
			if (!ret) {
				int status = dma_fence_get_status(op->deps[j]);

				/* A timeline chain waits for its prefix but does not
				 * propagate the current point's contained fence error.
				 * Check that point after the full dependency has signaled.
				 * Chaining through a contained fence is forbidden by the
				 * dma_fence_chain API; completed/collected earlier points
				 * are not an error history we can reconstruct here.
				 */
				if (status > 0)
					status = dma_fence_get_status(
						dma_fence_chain_contained(
							op->deps[j]));
				if (status < 0)
					ret = status;
			}
		}
		if (!ret && READ_ONCE(batch->pcfile->private_closing))
			ret = -ECANCELED;
		if (!ret) {
			executed = true;
			ret = panthor_client_private_bind_execute(batch, op);
		}
		if (ret && !batch->status) {
			if (!executed)
				panthor_client_private_bind_error(
					batch->pcfile, batch->vm, "dependency",
					op->wire.flags, ret);
			batch->status = ret;
			batch->failed_op = i;
		}
		if (ret)
			dma_fence_set_error(op->done, ret);
		/* Publish status before the final fence wakes a synchronous caller.
		 * Earlier operations keep their own success/error semantics.
		 */
		if (!dma_fence_is_signaled(op->done))
			dma_fence_signal(op->done);
	}
	atomic_dec(&batch->pcfile->private_pending);
	panthor_client_private_bind_put(batch);
}

static int panthor_client_private_vm_bind(struct panthor_client_file *pcfile,
					  struct drm_file *file,
					  struct drm_panthor_vm_bind *args)
{
	struct drm_panthor_vm_bind_op ops[PANTHOR_VMSHM_MAX_VM_BIND_OPS] = { 0 };
	struct drm_panthor_sync_op syncs[PANTHOR_VMSHM_MAX_VM_BIND_SYNCS] = {
		0
	};
	struct panthor_client_private_signal
		signals[PANTHOR_VMSHM_MAX_VM_BIND_SYNCS] = { 0 };
	u32 starts[PANTHOR_VMSHM_MAX_VM_BIND_OPS] = { 0 };
	u32 counts[PANTHOR_VMSHM_MAX_VM_BIND_OPS] = { 0 };
	struct panthor_client_private_bind *batch;
	struct realm_gpu_context *context;
	struct panthor_client_vm *vm;
	u32 sync_count = 0, signal_count = 0;
	u64 user_end;
	bool async = args->flags & DRM_PANTHOR_VM_BIND_ASYNC;
	int ret;

	if (args->flags & ~DRM_PANTHOR_VM_BIND_ASYNC)
		return -EINVAL;
	if (args->ops.count > PANTHOR_VMSHM_MAX_VM_BIND_OPS)
		return -E2BIG;
	ret = panthor_client_copy_vm_bind_ops(args, ops, syncs, starts, counts,
					      &sync_count);
	if (ret)
		return ret;
	/* Like native synchronous VM_BIND, only asynchronous operations accept
	 * explicit input/output sync objects.
	 */
	if (!async && sync_count)
		return -EINVAL;
	batch = kzalloc(sizeof(*batch), GFP_KERNEL);
	if (!batch)
		return -ENOMEM;
	refcount_set(&batch->refs, 1);
	INIT_WORK(&batch->work, panthor_client_private_bind_work);
	batch->pcfile = pcfile;
	batch->vm = args->vm_id;
	batch->count = args->ops.count;
	batch->failed_op = U32_MAX;
	mutex_lock(&pcfile->private_submit_lock);
	/* Async binds may accumulate behind a GPU dependency. Rejecting the
	 * 129th bind breaks ordinary Mesa submission instead of applying native
	 * VM_BIND semantics. Queue locally allocated work; allocation failure
	 * remains explicit, and RMM validates every actual mapping commit.
	 * Do not wait here: a queued bind can depend on a later GPU submission.
	 */
	if (!pcfile->private_wq || READ_ONCE(pcfile->private_closing)) {
		ret = panthor_client_private_bind_error(
			pcfile, args->vm_id,
			READ_ONCE(pcfile->private_closing) ? "closing" :
							     "no-worker",
			args->flags, -EBUSY);
		goto out_unlock;
	}
	mutex_lock(&pcfile->lock);
	vm = xa_load(&pcfile->private_vms, args->vm_id);
	context = vm ? vm->context : NULL;
	if (!context) {
		ret = -ENOENT;
		goto out_objects;
	}
	refcount_inc(&vm->refs);
	batch->local_vm = vm;
	batch->context = realm_gpu_context_handle(context);
	user_end = realm_gpu_context_user_va_range(context);
	for (u32 i = 0; i < batch->count; i++) {
		struct panthor_client_private_bind_op *op = &batch->ops[i];
		u32 type = ops[i].flags & DRM_PANTHOR_VM_BIND_OP_TYPE_MASK;

		op->wire.flags = ops[i].flags;
		op->wire.va = ops[i].va;
		op->wire.size = ops[i].size;
		if (type == DRM_PANTHOR_VM_BIND_OP_TYPE_SYNC_ONLY) {
			if (!async || !counts[i] || ops[i].bo_handle ||
			    ops[i].bo_offset || ops[i].va || ops[i].size ||
			    ops[i].flags != type) {
				ret = -EINVAL;
				goto out_objects;
			}
		} else if (!ops[i].size ||
			   !IS_ALIGNED(ops[i].va | ops[i].size |
					       ops[i].bo_offset,
				       PAGE_SIZE) ||
			   ops[i].va >= user_end ||
			   ops[i].size > user_end - ops[i].va) {
			ret = -EINVAL;
			goto out_objects;
		}
		if (type == DRM_PANTHOR_VM_BIND_OP_TYPE_MAP) {
			struct panthor_client_bo *bo =
				xa_load(&pcfile->bos, ops[i].bo_handle);

			if (!bo || !bo->private_bo ||
			    ops[i].bo_offset >= bo->size ||
			    ops[i].size > bo->size - ops[i].bo_offset ||
			    (ops[i].bo_offset >> PAGE_SHIFT) > U32_MAX ||
			    (ops[i].flags &
			     ~(DRM_PANTHOR_VM_BIND_OP_TYPE_MASK |
			       DRM_PANTHOR_VM_BIND_OP_MAP_READONLY |
			       DRM_PANTHOR_VM_BIND_OP_MAP_NOEXEC |
			       DRM_PANTHOR_VM_BIND_OP_MAP_UNCACHED)) ||
			    !panthor_client_bo_get(bo)) {
				ret = -EINVAL;
				goto out_objects;
			}
			op->bo = bo;
			op->wire.client_bo_handle = bo->client_handle;
			op->wire.bo_page_offset = ops[i].bo_offset >>
						  PAGE_SHIFT;
		} else if (type == DRM_PANTHOR_VM_BIND_OP_TYPE_UNMAP) {
			if (ops[i].bo_handle || ops[i].bo_offset ||
			    ops[i].flags != type) {
				ret = -EINVAL;
				goto out_objects;
			}
		} else if (type != DRM_PANTHOR_VM_BIND_OP_TYPE_SYNC_ONLY) {
			ret = -EINVAL;
			goto out_objects;
		}
	}
	mutex_unlock(&pcfile->lock);
	/* Capture all output objects and original point fences before resolving
	 * waits, matching native Panthor's batch-local signal namespace.
	 */
	for (u32 i = 0; i < sync_count; i++) {
		struct panthor_client_private_signal *signal;
		struct dma_fence *original = NULL;
		u32 j;

		if (!(syncs[i].flags & DRM_PANTHOR_SYNC_OP_SIGNAL))
			continue;
		for (j = 0; j < signal_count; j++)
			if (signals[j].handle == syncs[i].handle &&
			    signals[j].point == syncs[i].timeline_value)
				break;
		if (j < signal_count)
			continue;
		signal = &signals[signal_count++];
		signal->handle = syncs[i].handle;
		signal->point = syncs[i].timeline_value;
		signal->syncobj = drm_syncobj_find(file, signal->handle);
		if (!signal->syncobj) {
			ret = -ENOENT;
			goto out_unlock;
		}
		if (signal->point) {
			signal->chain = dma_fence_chain_alloc();
			if (!signal->chain) {
				ret = -ENOMEM;
				goto out_unlock;
			}
		}
		if (!drm_syncobj_find_fence(file, signal->handle, signal->point,
					    0, &original))
			signal->fence = original;
	}
	for (u32 i = 0; i < batch->count; i++) {
		struct panthor_client_private_bind_op *op = &batch->ops[i];

		op->done = panthor_client_private_fence_alloc();
		if (!op->done) {
			ret = -ENOMEM;
			goto out_unlock;
		}
		for (u32 j = starts[i]; j < starts[i] + counts[i]; j++) {
			struct dma_fence *dep = NULL;
			u32 k;

			if (syncs[j].flags & DRM_PANTHOR_SYNC_OP_SIGNAL)
				continue;
			for (k = 0; k < signal_count; k++)
				if (signals[k].handle == syncs[j].handle &&
				    signals[k].point == syncs[j].timeline_value)
					break;
			if (k < signal_count) {
				dep = dma_fence_get(signals[k].fence);
				ret = dep ? 0 : -EINVAL;
			} else {
				ret = drm_syncobj_find_fence(
					file, syncs[j].handle,
					syncs[j].timeline_value, 0, &dep);
			}
			if (ret)
				goto out_unlock;
			op->deps[op->dep_count++] = dep;
		}
		for (u32 j = starts[i]; j < starts[i] + counts[i]; j++) {
			if (!(syncs[j].flags & DRM_PANTHOR_SYNC_OP_SIGNAL))
				continue;
			for (u32 k = 0; k < signal_count; k++) {
				if (signals[k].handle != syncs[j].handle ||
				    signals[k].point != syncs[j].timeline_value)
					continue;
				dma_fence_put(signals[k].fence);
				signals[k].fence = dma_fence_get(op->done);
				break;
			}
		}
	}
	if (!batch->count) {
		ret = 0;
		goto out_unlock;
	}
	/* All allocation and validation is complete. The local file/submit lock
	 * keeps the queue alive; postclose drains work before freeing pcfile.
	 * Publication cannot fail, and every queued fence has a finite error path.
	 */
	refcount_inc(&batch->refs);
	atomic_inc(&pcfile->private_pending);
	for (u32 i = 0; i < signal_count; i++) {
		if (signals[i].chain) {
			drm_syncobj_add_point(signals[i].syncobj,
					      signals[i].chain,
					      signals[i].fence,
					      signals[i].point);
			signals[i].chain = NULL;
		} else {
			drm_syncobj_replace_fence(signals[i].syncobj,
						  signals[i].fence);
		}
	}
	queue_work(pcfile->private_wq, &batch->work);
	mutex_unlock(&pcfile->private_submit_lock);
	ret = 0;
	if (!async) {
		ret = dma_fence_wait(batch->ops[batch->count - 1].done, true);
		if (!ret) {
			ret = batch->status;
			if (ret)
				args->ops.count = batch->failed_op;
		}
	}
	goto out_put;

out_objects:
	mutex_unlock(&pcfile->lock);
out_unlock:
	mutex_unlock(&pcfile->private_submit_lock);
out_put:
	for (u32 i = 0; i < signal_count; i++) {
		if (signals[i].chain)
			dma_fence_chain_free(signals[i].chain);
		dma_fence_put(signals[i].fence);
		if (signals[i].syncobj)
			drm_syncobj_put(signals[i].syncobj);
	}
	panthor_client_private_bind_put(batch);
	return ret;
}

/* Private GROUP_SUBMIT: ready queue heads, independent Client fences, and a
 * complete RMM cache lease per slice. Progress alone never signals a fence.
 * This deliberately does not append new batches to an active GPUVM: READY
 * currently transfers the entire context, including GPU-writable pages.
 */
#define PANTHOR_CLIENT_PRIVATE_POLL_DELAY_MAX_NS 200000ULL

struct panthor_client_private_job {
	struct list_head link;
	struct panthor_client_group *group;
	struct realm_gpu_task_command command;
	struct dma_fence *done;
	struct dma_fence *deps[PANTHOR_VMSHM_MAX_GROUP_SUBMIT_SYNCS + 1];
	u32 dep_count;
	unsigned long deadline;
};

struct panthor_client_private_run {
	struct panthor_client_private_job *jobs[REALM_GPU_TASK_BATCH_MAX];
	struct realm_gpu_task *task;
	u32 count;
	enum panthor_client_private_phase phase;
	unsigned long deadline;
	u64 profile_queued_at;
	u64 profile_work_queued_at;
	bool profile_work_delayed;
	u64 profile_cache_pages;
	u32 completion_polls;
	u32 local_hint_skips;
	bool slow_hint_wait_done;
	bool observer_wait_done;
	u64 gpu_started_at, last_gpu_pending_ns;
	bool exposed;
	bool launch_accepted;
	u64 mapping_version;
};

struct panthor_client_private_mapping_waiter {
	struct list_head link;
	u32 vm;
};

/* GPUVM-wide RMM leases prohibit changing a live context. Wait only for an
 * already selected run, not for all queued jobs: a queued job can itself
 * depend on this bind. Stack tickets stop new same-VM slices overtaking a
 * ready mapping operation while other VMs can still make progress.
 */
static int
panthor_client_private_mapping_lock(struct panthor_client_file *pcfile, u32 vm)
{
	struct panthor_client_private_mapping_waiter waiter = { .vm = vm };
	unsigned long deadline =
		jiffies + nsecs_to_jiffies(PANTHOR_CLIENT_SYNC_FILE_WAIT_NSEC);
	int ret;

	mutex_lock(&pcfile->private_gpu_lock);
	list_add_tail(&waiter.link, &pcfile->private_map_waiters);
	for (;;) {
		struct dma_fence *done;

		if (READ_ONCE(pcfile->private_closing)) {
			ret = -ECANCELED;
			break;
		}
		if (pcfile->private_gpu_failed) {
			ret = -EIO;
			break;
		}
		if (!pcfile->private_run ||
		    pcfile->private_run->jobs[0]->group->private_vm_id != vm) {
			list_del(&waiter.link);
			return 0; /* Held across RMM commit, local update and metadata sync. */
		}
		if (time_after_eq(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			break;
		}
		/* All jobs in an independent slice publish their fences under this
		 * lock, after trusted COMPLETE/RETURN/RETIRE. Recheck run identity
		 * and failure after every wake; a fence is not mapping authority.
		 */
		done = dma_fence_get(pcfile->private_run->jobs[0]->done);
		mutex_unlock(&pcfile->private_gpu_lock);
		dma_fence_wait_timeout(done, false, max_t(long, 1, HZ / 10));
		dma_fence_put(done);
		mutex_lock(&pcfile->private_gpu_lock);
	}
	list_del(&waiter.link);
	mutex_unlock(&pcfile->private_gpu_lock);
	return ret;
}

static bool
panthor_client_private_mapping_waiting(struct panthor_client_file *pcfile,
				       u32 vm)
{
	struct panthor_client_private_mapping_waiter *waiter;

	list_for_each_entry(waiter, &pcfile->private_map_waiters, link)
		if (waiter->vm == vm)
			return true;
	return false;
}

static void
panthor_client_private_job_put(struct panthor_client_private_job *job)
{
	if (!job)
		return;
	for (u32 i = 0; i < job->dep_count; i++)
		dma_fence_put(job->deps[i]);
	dma_fence_put(job->done);
	panthor_client_group_put(job->group);
	kfree(job);
}

/*
 * Only called for this file's original completed/error job fences.
 * It keeps the original fence signal and all native callbacks; the scope
 * merely collects their chain IRQ work and drains it after the lock exits.
 * postclose still synchronously drains this same ordered GPU work item.
 */
static void panthor_client_private_signal(struct panthor_client_file *pcfile,
					  struct dma_fence *fence)
{
	struct irq_work_local_batch batch;
	bool scoped;

	pcfile->local_irq_signals++;
	scoped = irq_work_local_begin(&batch, local_fence_work,
				      pcfile->local_irq_signals % 61U == 0U);
	dma_fence_signal(fence);
	if (!scoped)
		return;
	irq_work_local_end(&batch);
	pcfile->local_irq_scopes++;
	pcfile->local_irq_queued += batch.queued;
	pcfile->local_irq_drained += batch.drained;
	pcfile->local_irq_spilled += batch.spilled;
	pcfile->local_irq_coalesced += batch.coalesced;
	pcfile->local_irq_native_calls += batch.native_calls;
	pcfile->local_irq_native_samples += batch.native_samples;
	pcfile->local_irq_native_ns += batch.native_ns;
}

static void
panthor_client_private_job_finish(struct panthor_client_file *pcfile,
				  struct panthor_client_private_job *job,
				  int error)
{
	if (error)
		dma_fence_set_error(job->done, error);
	panthor_client_private_signal(pcfile, job->done);
	atomic_dec(&pcfile->private_gpu_pending);
	panthor_client_private_job_put(job);
}

/* Never wait here: another queue or later ioctl may satisfy a dependency. */
static int
panthor_client_private_job_ready(struct panthor_client_private_job *job)
{
	for (u32 i = 0; i < job->dep_count; i++) {
		int status = dma_fence_get_status(job->deps[i]);

		if (!status)
			return time_after_eq(jiffies, job->deadline) ?
				       -ETIMEDOUT :
				       0;
		if (status > 0)
			status = dma_fence_get_status(
				dma_fence_chain_contained(job->deps[i]));
		if (status < 0)
			return status;
	}
	return 1;
}

static int
panthor_client_private_task_rpc(struct panthor_client_file *pcfile,
				struct panthor_client_private_run *run,
				u32 action)
{
	struct panthor_vmshm_rmm_task_req req = {
		.session_id = pcfile->session_id,
		.token = realm_gpu_task_handle(run->task),
		.client_group_handle = run->jobs[0]->group->client_handle,
		.action = action,
		.mapping_version = action == PANTHOR_VMSHM_RMM_TASK_QUIESCE ?
					   0 :
					   run->mapping_version,
		.metadata_sequence =
			run->jobs[0]->group->private_vm->sync_sequence,
	};
	struct panthor_vmshm_rmm_task_rsp rsp = { 0 };
	u32 state;
	int ret;

	switch (action) {
	case PANTHOR_VMSHM_RMM_TASK_DISPATCH_LEASE:
		state = 5;
		break;
	case PANTHOR_VMSHM_RMM_TASK_QUIESCE:
		state = 6;
		break;
	default:
		return -EINVAL;
	}
	/* No transport replay: a lost reply can follow an accepted launch. Even
	 * a well-formed Proxy success is only a hint to the next trusted call.
	 */
	ret = panthor_client_rpc_call(PANTHOR_VMSHM_MSG_RMM_TASK_REQ, &req,
				      sizeof(req),
				      PANTHOR_VMSHM_MSG_RMM_TASK_RSP, &rsp,
				      sizeof(rsp), sizeof(rsp), NULL);
	if (ret)
		return ret;
	if (rsp.ret)
		return rsp.ret < 0 ? rsp.ret : -EPROTO;
	if (action == PANTHOR_VMSHM_RMM_TASK_DISPATCH_LEASE && rsp.state == 4)
		state = 4;
	if (rsp.state != state || rsp.token != req.token || rsp.pad ||
	    rsp.queue != run->jobs[0]->command.queue)
		return -EPROTO;
	if (action == PANTHOR_VMSHM_RMM_TASK_DISPATCH_LEASE)
		run->launch_accepted = state == 5;
	return 0;
}

/* Sole worker owns run/task calls/put. postclose synchronously drains it
 * before freeing metadata. Capture everything before unlocking, then consume
 * exactly one credit; a reply (including forged success) is only a wake hint.
 */
static void
panthor_client_private_observer_wait(struct panthor_client_file *pcfile,
				     struct panthor_client_private_run *run)
{
	struct panthor_vmshm_rmm_task_req request = {
		.session_id = pcfile->session_id,
		.token = realm_gpu_task_handle(run->task),
		.client_group_handle = run->jobs[0]->group->client_handle,
		.action = PANTHOR_VMSHM_RMM_TASK_WAIT_HINT,
	};
	struct panthor_vmshm_rmm_task_rsp reply = { 0 };
	struct realm_gpu_call armed;
	struct vmshm_comm_rx rx;
	u32 queue = run->jobs[0]->command.queue;
	u64 before;
	int ret;

	run->observer_wait_done = true;
	if (realm_gpu_task_call(run->task, REALM_GPU_TASK_OBSERVER_ARM, &armed))
		return; /* No new publication; original Client path below still runs. */
	pcfile->private_observer_waits++;
	before = ktime_get_ns();
	mutex_unlock(&pcfile->private_gpu_lock);
	ret = client_comm_vmshm_call(PANTHOR_VMSHM_MSG_RMM_TASK_REQ, 0,
				     &request, sizeof(request),
				     PANTHOR_VMSHM_MSG_RMM_TASK_RSP, &reply,
				     sizeof(reply), &rx);
	mutex_lock(&pcfile->private_gpu_lock);
	pcfile->private_observer_ns += ktime_get_ns() - before;
	if (ret || rx.len != sizeof(reply) || reply.ret || reply.state > 1U ||
	    reply.token != request.token || reply.queue != queue || reply.pad)
		pcfile->private_observer_errors++;
	/* Neither a hint nor an error changes task/phase/refs or signals a fence.
	 * The caller rechecks closing/deadline and enters real FINISH unchanged.
	 */
}

static void
panthor_client_private_run_finish(struct panthor_client_file *pcfile, int error)
{
	struct panthor_client_private_run *run = pcfile->private_run;

	if (error)
		pr_warn("panthor-client: private task failed phase=%u members=%u exposed=%u error=%d\n",
			run->phase, run->count, run->exposed, error);
	if (error && run->exposed) {
		/* Stop once if possible; an abort never becomes successful execution.
		 * No Proxy reply releases a task/cache/backing hold. A failed or
		 * abandoned lease remains in realm_gpu until trusted retirement/reset.
		 * Reject further submissions from this file rather than reuse it.
		 */
		pcfile->private_gpu_failed = true;
		panthor_client_private_task_rpc(pcfile, run,
						PANTHOR_VMSHM_RMM_TASK_QUIESCE);
	}
	realm_gpu_task_put(run->task);
	for (u32 i = 0; i < run->count; i++)
		panthor_client_private_job_finish(pcfile, run->jobs[i], error);
	kfree(run);
	pcfile->private_run = NULL;
}

static struct panthor_client_private_run *
panthor_client_private_pick(struct panthor_client_file *pcfile)
{
	struct panthor_client_private_run *run = NULL;
	struct panthor_client_private_job *job, *next;
	u32 queues = 0;

	list_for_each_entry_safe(job, next, &pcfile->private_jobs, link) {
		int ready = panthor_client_private_job_ready(job);

		if (pcfile->private_gpu_failed ||
		    READ_ONCE(pcfile->private_closing))
			ready = -ECANCELED;
		if (ready < 0) {
			list_del(&job->link);
			panthor_client_private_job_finish(pcfile, job, ready);
			continue;
		}
		if (!ready ||
		    panthor_client_private_mapping_waiting(
			    pcfile, job->group->private_vm_id) ||
		    (run && (run->count == REALM_GPU_TASK_BATCH_MAX ||
			     run->jobs[0]->group != job->group)) ||
		    (queues & BIT(job->command.queue)))
			continue;
		if (!run) {
			run = kzalloc(sizeof(*run), GFP_KERNEL);
			if (!run) {
				list_del(&job->link);
				panthor_client_private_job_finish(pcfile, job,
								  -ENOMEM);
				continue;
			}
			run->deadline =
				jiffies +
				nsecs_to_jiffies(
					PANTHOR_CLIENT_SYNC_FILE_WAIT_NSEC);
		}
		list_del(&job->link);
		run->jobs[run->count++] = job;
		queues |= BIT(job->command.queue);
	}
	return run;
}

enum panthor_client_private_wait_kind {
	PANTHOR_PRIVATE_WAIT_SHORT_PAUSE,
	PANTHOR_PRIVATE_WAIT_RELOCK,
	PANTHOR_PRIVATE_WAIT_QUEUE_IMMEDIATE,
	PANTHOR_PRIVATE_WAIT_QUEUE_DELAYED,
	PANTHOR_PRIVATE_WAIT_ENTRY_LOCK,
};

/* Observation only: a long wait never establishes readiness or completion. */
static void
panthor_client_private_wait_profile(struct panthor_client_file *pcfile,
				    u32 kind, u64 elapsed)
{
	pcfile->private_complete_wait_calls[kind]++;
	pcfile->private_complete_wait_ns[kind] += elapsed;
	if (elapsed > pcfile->private_complete_wait_max_ns[kind])
		pcfile->private_complete_wait_max_ns[kind] = elapsed;
	pcfile->private_complete_wait_late[kind] += elapsed >= 10000000ULL;
}

static void panthor_client_private_gpu_work(struct work_struct *work)
{
	struct panthor_client_file *pcfile =
		container_of(to_delayed_work(work), struct panthor_client_file,
			     private_gpu_work);
	struct panthor_client_private_run *run;
	struct realm_gpu_call result;
	unsigned long delay = max_t(unsigned long, 1, msecs_to_jiffies(1));
	u64 profile_entry = ktime_get_ns();
	u64 profile_start = 0;
	u32 profile_phase = 0;
	bool short_complete_pause = false;
	u64 complete_pause_ns = 50000ULL;
	bool first_poll_pause = false;
	bool returning = false;
	bool profile_cache_empty = false;
	int ret = 0;

	mutex_lock(&pcfile->private_gpu_lock);
	if (READ_ONCE(pcfile->private_closing))
		goto out;
	if (!pcfile->private_run)
		pcfile->private_run = panthor_client_private_pick(pcfile);
	run = pcfile->private_run;
	if (!run)
		goto reschedule;
	if (run->phase == PANTHOR_PRIVATE_COMPLETE &&
	    run->profile_work_queued_at) {
		panthor_client_private_wait_profile(
			pcfile,
			run->profile_work_delayed ?
				PANTHOR_PRIVATE_WAIT_QUEUE_DELAYED :
				PANTHOR_PRIVATE_WAIT_QUEUE_IMMEDIATE,
			profile_entry - run->profile_work_queued_at);
		panthor_client_private_wait_profile(
			pcfile, PANTHOR_PRIVATE_WAIT_ENTRY_LOCK,
			ktime_get_ns() - profile_entry);
	}
	if (run->profile_queued_at)
		pcfile->private_phase_gap_ns[run->phase] +=
			ktime_get_ns() - run->profile_queued_at;
	if (time_after_eq(jiffies, run->deadline)) {
		ret = -ETIMEDOUT;
		goto finish;
	}
	if (!run->task) {
		struct realm_gpu_task_command commands[REALM_GPU_TASK_BATCH_MAX];
		struct panthor_client_vm *vm = run->jobs[0]->group->private_vm;

		ret = panthor_client_private_vm_sync(
			pcfile, vm, run->jobs[0]->group->private_vm_id);
		if (ret)
			goto finish;

		for (u32 i = 0; i < run->count; i++)
			commands[i] = run->jobs[i]->command;
		run->task =
			realm_gpu_task_stage(run->jobs[0]->group->private_group,
					     client_comm_vmshm_rmm_channel(),
					     commands, run->count, true);
		if (IS_ERR(run->task)) {
			ret = PTR_ERR(run->task);
			run->task = NULL;
			/* RMM task capacity is shared across Clients. Keep this slice
			 * and its original deadline while waiting for admission.
			 */
			if (ret == -ENOSPC)
				goto reschedule;
			goto finish;
		}
		ret = realm_gpu_task_mapping_version(vm->context, run->task,
						     &run->mapping_version);
		if (ret)
			goto finish;
	}
	profile_phase = run->phase;
	profile_start = ktime_get_ns();
	switch (run->phase) {
	case PANTHOR_PRIVATE_PREPARE:
		run->exposed =
			true; /* Before a potentially accepted remote operation. */
		ret = realm_gpu_task_call(
			run->task, REALM_GPU_TASK_DISPATCH_LIVE, &result);
		if (ret || result.result[0]) {
			/* An error may follow hardware exposure: never replay via
			 * Proxy. Successful acceptance still requires real FINISH.
			 */
			if (!ret) {
				run->launch_accepted = result.result[0] == 5;
				pcfile->private_live_dispatches++;
			}
			goto prepared;
		}
		pcfile->private_live_misses++;
		ret = panthor_client_private_task_rpc(
			pcfile, run, PANTHOR_VMSHM_RMM_TASK_DISPATCH_LEASE);
prepared:
		if (ret == -ENOSPC &&
		    !realm_gpu_task_cancel_unprepared(run->task)) {
			/* Full CSGs have not entered preparation. RMM cancellation,
			 * not the Proxy reply, proves no execution can use this token.
			 * A new token is staged next time; never replay uncertain work.
			 */
			realm_gpu_task_put(run->task);
			run->task = NULL;
			run->exposed = false;
			goto reschedule;
		}
		/* Acceptance is a scheduling hint; FINISH proves actual execution
		 * even if Proxy forges STARTED. Combined work is charged to PREPARE.
		 */
		if (!ret && run->launch_accepted)
			run->phase = PANTHOR_PRIVATE_READY;
		break;
	case PANTHOR_PRIVATE_READY:
		/* Proxy has already selected this exact token and granted one-shot
		 * launch permission in RMM. Full cache handoff/publication/START run
		 * in RMM; success only advances to trusted completion observation.
		 */
		ret = realm_gpu_task_call(run->task,
					  REALM_GPU_TASK_READY_LAUNCH, &result);
		break;
	case PANTHOR_PRIVATE_COMPLETE: {
		if (pcfile->private_observer && run->count == 1U &&
		    !run->observer_wait_done &&
		    realm_gpu_task_has_hint(run->task)) {
			panthor_client_private_observer_wait(pcfile, run);
			if (READ_ONCE(pcfile->private_closing)) {
				ret = -ECANCELED;
				goto finish;
			}
			if (time_after_eq(jiffies, run->deadline)) {
				ret = -ETIMEDOUT;
				goto finish;
			}
		}
		u64 observation_at = ktime_get_ns();

		/* A pending observation supplies only a scheduling sample. Include
		 * neither successful FINISH's quiesce/return/retirement time nor CPU
		 * RETURN continuations in the estimated initial GPU wait.
		 */
		/* A local miss never signals/retire/releases. Eight misses force
		 * the original FINISH + OOM service and disable skipping for this
		 * task, so a missing/forged hint cannot suppress trusted checks.
		 */
		if (run->local_hint_skips < 8 &&
		    realm_gpu_task_hint_pending(run->task)) {
			if (!run->local_hint_skips)
				pcfile->private_local_hint_tasks++;
			pcfile->private_local_hint_skips++;
			run->local_hint_skips++;
			short_complete_pause = true;
			delay = 0;
			profile_start = 0; /* No RMM COMPLETE call occurred. */
			goto reschedule;
		}
		run->local_hint_skips = 8;
		ret = realm_gpu_task_call(run->task, REALM_GPU_TASK_FINISH,
					  &result);
		returning = ret == -EAGAIN && result.result[3] == 1;
		if (ret == -EAGAIN && !returning) {
			run->last_gpu_pending_ns =
				observation_at - run->gpu_started_at;
			ret = realm_gpu_task_heap_service(run->task);
			/* Handling an event does not complete a task. Keep waiting for
			 * real COMPLETE under the original absolute deadline; never
			 * repeat START or signal a fence for an accepted heap chunk.
			 */
			if (!ret)
				ret = -EAGAIN;
		}
		break;
	}
	default:
		ret = -EINVAL;
		break;
	}
	if (profile_phase == PANTHOR_PRIVATE_READY &&
	    (!ret || ret == -EAGAIN)) {
		u64 previous = run->profile_cache_pages;

		/* Counts are synchronization operations, not unique physical pages:
		 * two authorized aliases can refer to the same data page. Diagnostic
		 * regressions never influence authorization or completion decisions.
		 */
		if (result.result[2] >= previous) {
			pcfile->private_phase_pages[profile_phase] +=
				result.result[2] - previous;
			profile_cache_empty = result.result[2] == previous;
		} else {
			pcfile->private_cache_regressions++;
		}
		run->profile_cache_pages = result.result[2];
	}
	/* Only typed RMM cache/completion operations permit bounded continuation.
	 * Proxy -EAGAIN is an error, not permission to replay PREPARE or START.
	 */
	if (ret == -EAGAIN && (run->phase == PANTHOR_PRIVATE_READY ||
			       run->phase == PANTHOR_PRIVATE_COMPLETE)) {
		/* READY and FINISH return continuations are bounded CPU cursors.
		 * Give each next <=512-entry slice its own work item immediately,
		 * dropping this mutex between slices and retaining the deadline.
		 * GPU pending uses a bounded pause, then the ordinary delayed tick.
		 */
		if (run->phase != PANTHOR_PRIVATE_COMPLETE || returning)
			delay = 0;
		else if (run->completion_polls < 8) {
			/* Short jobs should not pay a full timer tick after the first
			 * pending observation. Bound the fast retry window; long jobs
			 * return to the ordinary tick without extending their deadline.
			 */
			run->completion_polls++;
			short_complete_pause = true;
			delay = 0;
		}
		goto reschedule;
	}
	if (!ret && run->phase != PANTHOR_PRIVATE_COMPLETE) {
		if (run->phase == PANTHOR_PRIVATE_READY) {
			run->gpu_started_at = ktime_get_ns();
			if (run->count == 1) {
				complete_pause_ns = min_t(
					u64,
					run->jobs[0]->group->private_poll_delay_ns
						[run->jobs[0]->command.queue],
					PANTHOR_CLIENT_PRIVATE_POLL_DELAY_MAX_NS);
				short_complete_pause = complete_pause_ns != 0;
				first_poll_pause = short_complete_pause;
			}
		}
		run->phase = run->phase == PANTHOR_PRIVATE_PREPARE ?
				     PANTHOR_PRIVATE_READY :
				     PANTHOR_PRIVATE_COMPLETE;
		delay = 0;
		goto reschedule;
	}
finish:
	if (!ret && run->phase == PANTHOR_PRIVATE_COMPLETE && run->count == 1) {
		u64 *estimate = &run->jobs[0]->group->private_poll_delay_ns
					 [run->jobs[0]->command.queue];
		u64 target = min_t(u64, run->last_gpu_pending_ns,
				   PANTHOR_CLIENT_PRIVATE_POLL_DELAY_MAX_NS);

		/* Smooth the last pending-query start time, not the final completion
		 * wall time. A first-query success decays a possibly excessive hint.
		 * Cap before arithmetic and never train on failed or uncertain work.
		 */
		*estimate = (min_t(u64, *estimate,
				   PANTHOR_CLIENT_PRIVATE_POLL_DELAY_MAX_NS) *
				     3 +
			     target) /
			    4;
		pcfile->private_poll_trainings++;
	}
	panthor_client_private_run_finish(pcfile, ret);
	delay = 0;
reschedule:
	if (profile_start) {
		u64 elapsed = ktime_get_ns() - profile_start;

		pcfile->private_phase_calls[profile_phase]++;
		pcfile->private_phase_ns[profile_phase] += elapsed;
		pcfile->private_phase_again[profile_phase] += ret == -EAGAIN;
		if (profile_cache_empty) {
			pcfile->private_phase_empty_calls[profile_phase]++;
			pcfile->private_phase_empty_ns[profile_phase] +=
				elapsed;
		}
		/* At most one public aggregate per 1024 retired slices. Keep a
		 * timestamped history for late-scene regressions without per-page
		 * logging or any change to the trusted call/response protocol.
		 */
		if (profile_phase == PANTHOR_PRIVATE_COMPLETE && !ret)
			pcfile->private_retired_slices++;
		if (profile_phase == PANTHOR_PRIVATE_COMPLETE && !ret &&
		    !(pcfile->private_retired_slices & 1023))
			pr_info("panthor-client: PRIVATE_WINDOW tasks=%llu stride=1024 active_pause=1 ready_calls=%llu ready_pages=%llu ready_ns=%llu ready_empty=%llu ready_empty_ns=%llu complete_calls=%llu complete_ns=%llu complete_gap_ns=%llu sleep_ns=%llu relock_ns=%llu queue0_ns=%llu queue1_ns=%llu entry_lock_ns=%llu\n",
				pcfile->private_retired_slices,
				pcfile->private_phase_calls
					[PANTHOR_PRIVATE_READY],
				pcfile->private_phase_pages
					[PANTHOR_PRIVATE_READY],
				pcfile->private_phase_ns[PANTHOR_PRIVATE_READY],
				pcfile->private_phase_empty_calls
					[PANTHOR_PRIVATE_READY],
				pcfile->private_phase_empty_ns
					[PANTHOR_PRIVATE_READY],
				pcfile->private_phase_calls
					[PANTHOR_PRIVATE_COMPLETE],
				pcfile->private_phase_ns
					[PANTHOR_PRIVATE_COMPLETE],
				pcfile->private_phase_gap_ns
					[PANTHOR_PRIVATE_COMPLETE],
				pcfile->private_complete_wait_ns
					[PANTHOR_PRIVATE_WAIT_SHORT_PAUSE],
				pcfile->private_complete_wait_ns
					[PANTHOR_PRIVATE_WAIT_RELOCK],
				pcfile->private_complete_wait_ns
					[PANTHOR_PRIVATE_WAIT_QUEUE_IMMEDIATE],
				pcfile->private_complete_wait_ns
					[PANTHOR_PRIVATE_WAIT_QUEUE_DELAYED],
				pcfile->private_complete_wait_ns
					[PANTHOR_PRIVATE_WAIT_ENTRY_LOCK]);
	}
	if (pcfile->private_run)
		pcfile->private_run->profile_queued_at = ktime_get_ns();
	if (short_complete_pause) {
		/* No lock is held during this bounded elapsed-time pause. Active
		 * observation avoids depending on a timer wakeup for short jobs;
		 * at most 200us before the first query and eight later 50us pauses,
		 * then ordinary delayed polling resumes. No deadline is extended.
		 * cpu_relax is intentional: arm64 udelay can use WFE/WFxT.
		 * Host descheduling can still exceed this requested duration.
		 * postclose drains this worker before releasing pcfile.
		 */
		struct realm_gpu_task *hint_task = NULL;
		u64 before = ktime_get_ns(), after, hint_reads = 0;
		bool hint_early = false;

		/* This work item is the sole caller of task calls/put. postclose
		 * cancels it synchronously before run_finish and group destruction;
		 * the task's BO reference pins the NC hint across this unlocked wait.
		 * Reapers cannot release this non-abandoned, worker-owned task.
		 */
		if (pcfile->private_run &&
		    pcfile->private_run->phase == PANTHOR_PRIVATE_COMPLETE &&
		    realm_gpu_task_has_hint(pcfile->private_run->task))
			hint_task = pcfile->private_run->task;
		mutex_unlock(&pcfile->private_gpu_lock);
		while (ktime_get_ns() - before < complete_pause_ns &&
		       !READ_ONCE(pcfile->private_closing)) {
			if (hint_task) {
				hint_reads++;
				if (!realm_gpu_task_hint_pending(hint_task)) {
					hint_early = true;
					break;
				}
			}
			cpu_relax();
		}
		after = ktime_get_ns();
		mutex_lock(&pcfile->private_gpu_lock);
		pcfile->private_hint_pause_watches += hint_task != NULL;
		pcfile->private_hint_pause_early += hint_early;
		pcfile->private_hint_pause_reads += hint_reads;
		panthor_client_private_wait_profile(
			pcfile, PANTHOR_PRIVATE_WAIT_SHORT_PAUSE,
			after - before);
		panthor_client_private_wait_profile(pcfile,
						    PANTHOR_PRIVATE_WAIT_RELOCK,
						    ktime_get_ns() - after);
		if (first_poll_pause) {
			pcfile->private_first_poll_pauses++;
			pcfile->private_first_poll_pause_ns += after - before;
		}
	}
	/* One slow interval per task may watch the same NC scheduling hint
	 * as the short pauses. It replaces time in the already-selected timer
	 * interval, rather than adding a second delay. A hint never signals a
	 * fence, releases backing or replaces the next real FINISH/OOM check.
	 */
	if (!short_complete_pause && delay &&
	    !READ_ONCE(pcfile->private_closing) && pcfile->private_run &&
	    pcfile->private_run->phase == PANTHOR_PRIVATE_COMPLETE &&
	    !pcfile->private_run->slow_hint_wait_done &&
	    realm_gpu_task_has_hint(pcfile->private_run->task)) {
		struct realm_gpu_task *hint_task = pcfile->private_run->task;
		unsigned long due = jiffies + delay;
		unsigned long after_jiffies;
		u64 before = ktime_get_ns(), after;
		u64 budget = jiffies_to_nsecs(delay);
		bool early = false;

		/* The worker owns calls/put; postclose sets private_closing and
		 * synchronously drains this work before freeing the run or hint BO.
		 * Consume the sole credit before dropping the lock. A forged or
		 * premature hint therefore cannot create an unbounded fast loop.
		 */
		pcfile->private_run->slow_hint_wait_done = true;
		mutex_unlock(&pcfile->private_gpu_lock);
		while (ktime_get_ns() - before < budget &&
		       time_before(jiffies, due) &&
		       !READ_ONCE(pcfile->private_closing)) {
			if (!realm_gpu_task_hint_pending(hint_task)) {
				early = true;
				break;
			}
			cpu_relax();
		}
		after = ktime_get_ns();
		mutex_lock(&pcfile->private_gpu_lock);
		after_jiffies = jiffies;
		pcfile->private_slow_hint_watches++;
		pcfile->private_slow_hint_early += early;
		pcfile->private_slow_hint_ns += after - before;
		/* If the interval elapsed while observing, queue its original
		 * FINISH now. Never append another full timer wait or extend the
		 * task's absolute deadline. All later slow waits use the old path.
		 */
		delay = early || time_after_eq(after_jiffies, due) ||
					after - before >= budget ?
				0 :
				due - after_jiffies;
	}
	if (!READ_ONCE(pcfile->private_closing) &&
	    (pcfile->private_run || !list_empty(&pcfile->private_jobs))) {
		if (pcfile->private_run) {
			pcfile->private_run->profile_work_delayed = delay != 0;
			pcfile->private_run->profile_work_queued_at =
				ktime_get_ns();
		}
		queue_delayed_work(pcfile->private_gpu_wq,
				   &pcfile->private_gpu_work, delay);
	}
out:
	mutex_unlock(&pcfile->private_gpu_lock);
}

static bool
panthor_client_private_gpu_vm_busy(struct panthor_client_file *pcfile, u32 vm)
{
	struct panthor_client_private_job *job;
	bool busy = false;

	mutex_lock(&pcfile->private_gpu_lock);
	if (pcfile->private_run &&
	    pcfile->private_run->jobs[0]->group->private_vm_id == vm)
		busy = true;
	list_for_each_entry(job, &pcfile->private_jobs, link)
		if (job->group->private_vm_id == vm)
			busy = true;
	mutex_unlock(&pcfile->private_gpu_lock);
	return busy;
}

static void panthor_client_private_gpu_stop(struct panthor_client_file *pcfile)
{
	struct panthor_client_private_job *job, *next;

	if (!pcfile->private_gpu_wq)
		return;
	cancel_delayed_work_sync(&pcfile->private_gpu_work);
	mutex_lock(&pcfile->private_gpu_lock);
	if (pcfile->private_run)
		panthor_client_private_run_finish(pcfile, -ECANCELED);
	list_for_each_entry_safe(job, next, &pcfile->private_jobs, link) {
		list_del(&job->link);
		panthor_client_private_job_finish(pcfile, job, -ECANCELED);
	}
	mutex_unlock(&pcfile->private_gpu_lock);
	destroy_workqueue(pcfile->private_gpu_wq);
	pcfile->private_gpu_wq = NULL;
	pr_info("panthor-client: TRUSTED_HINT_STATS tasks=%llu skips=%llu\n",
		pcfile->private_local_hint_tasks,
		pcfile->private_local_hint_skips);
	pr_info("panthor-client: HINT_WAIT_STATS watches=%llu early=%llu reads=%llu\n",
		pcfile->private_hint_pause_watches,
		pcfile->private_hint_pause_early,
		pcfile->private_hint_pause_reads);
	for (u32 i = 0; i < ARRAY_SIZE(pcfile->private_phase_calls); i++)
		if (pcfile->private_phase_calls[i])
			pr_info("panthor-client: PRIVATE_PHASE phase=%u calls=%llu again=%llu op_ns=%llu gap_ns=%llu pages=%llu empty_calls=%llu empty_ns=%llu\n",
				i, pcfile->private_phase_calls[i],
				pcfile->private_phase_again[i],
				pcfile->private_phase_ns[i],
				pcfile->private_phase_gap_ns[i],
				pcfile->private_phase_pages[i],
				pcfile->private_phase_empty_calls[i],
				pcfile->private_phase_empty_ns[i]);
	for (u32 i = 0; i < ARRAY_SIZE(pcfile->private_complete_wait_calls);
	     i++)
		if (pcfile->private_complete_wait_calls[i])
			pr_info("panthor-client: PRIVATE_COMPLETION kind=%u active_pause=1 calls=%llu ns=%llu max_ns=%llu late_10ms=%llu\n",
				i, pcfile->private_complete_wait_calls[i],
				pcfile->private_complete_wait_ns[i],
				pcfile->private_complete_wait_max_ns[i],
				pcfile->private_complete_wait_late[i]);
	if (pcfile->private_cache_regressions)
		pr_info("panthor-client: PRIVATE_CACHE_REGRESSIONS count=%llu\n",
			pcfile->private_cache_regressions);
	pr_info("panthor-client: PRIVATE_POLL_PREDICT initial_calls=%llu initial_ns=%llu trainings=%llu max_requested_ns=%llu\n",
		pcfile->private_first_poll_pauses,
		pcfile->private_first_poll_pause_ns,
		pcfile->private_poll_trainings,
		PANTHOR_CLIENT_PRIVATE_POLL_DELAY_MAX_NS);
	pr_info("panthor-client: PRIVATE_SLOW_HINT enabled=1 watches=%llu early=%llu ns=%llu\n",
		pcfile->private_slow_hint_watches,
		pcfile->private_slow_hint_early, pcfile->private_slow_hint_ns);
	pr_info("panthor-client: LOCAL_IRQ_WORK enabled=%u signals=%llu scopes=%llu queued=%llu drained=%llu spilled=%llu coalesced=%llu native_calls=%llu native_samples=%llu native_ns=%llu\n",
		local_fence_work, pcfile->local_irq_signals,
		pcfile->local_irq_scopes, pcfile->local_irq_queued,
		pcfile->local_irq_drained, pcfile->local_irq_spilled,
		pcfile->local_irq_coalesced, pcfile->local_irq_native_calls,
		pcfile->local_irq_native_samples, pcfile->local_irq_native_ns);
	pr_info("panthor-client: PRIVATE_OBSERVER enabled=%u waits=%llu errors=%llu ns=%llu\n",
		pcfile->private_observer, pcfile->private_observer_waits,
		pcfile->private_observer_errors, pcfile->private_observer_ns);
	pr_info("panthor-client: PRIVATE_LIVE_DISPATCH enabled=1 accepted=%llu misses=%llu\n",
		pcfile->private_live_dispatches, pcfile->private_live_misses);
}

static int
panthor_client_private_group_submit(struct panthor_client_file *pcfile,
				    struct drm_file *file,
				    struct drm_panthor_group_submit *args)
{
	struct drm_panthor_queue_submit
		inputs[PANTHOR_VMSHM_MAX_GROUP_SUBMITS] = { 0 };
	struct drm_panthor_sync_op
		syncs[PANTHOR_VMSHM_MAX_GROUP_SUBMIT_SYNCS] = { 0 };
	struct panthor_client_private_signal
		signals[PANTHOR_VMSHM_MAX_GROUP_SUBMIT_SYNCS] = { 0 };
	struct panthor_client_private_job
		*jobs[PANTHOR_VMSHM_MAX_GROUP_SUBMITS] = { 0 };
	struct dma_fence *tails[PANTHOR_VMSHM_MAX_GROUP_QUEUES] = { 0 };
	u32 starts[PANTHOR_VMSHM_MAX_GROUP_SUBMITS] = { 0 };
	u32 counts[PANTHOR_VMSHM_MAX_GROUP_SUBMITS] = { 0 };
	struct panthor_client_group *group;
	u32 sync_count = 0, signal_count = 0, count;
	int ret;

	if (!args || args->pad || !args->group_handle)
		return -EINVAL;
	ret = panthor_client_copy_group_submit(args, inputs, syncs, starts,
					       counts, &sync_count);
	if (ret)
		return ret;
	count = args->queue_submits.count;
	mutex_lock(&pcfile->private_submit_lock);
	if (!pcfile->private_gpu_wq || READ_ONCE(pcfile->private_closing) ||
	    (u32)atomic_read(&pcfile->private_gpu_pending) >
		    PANTHOR_CLIENT_PRIVATE_BATCH_LIMIT - count) {
		ret = -EBUSY;
		goto out;
	}
	mutex_lock(&pcfile->lock);
	group = xa_load(&pcfile->groups, args->group_handle);
	if (!group || !group->private_group ||
	    !panthor_client_group_get(group)) {
		mutex_unlock(&pcfile->lock);
		ret = -ENOENT;
		goto out;
	}
	mutex_unlock(&pcfile->lock);
	for (u32 i = 0; i < count; i++) {
		struct drm_panthor_queue_submit *input = &inputs[i];
		struct panthor_client_private_job *job;

		if (input->queue_index >= group->private_queue_count ||
		    !IS_ALIGNED(input->stream_addr, 64) ||
		    !IS_ALIGNED(input->stream_size, 8) ||
		    ((input->stream_addr == 0) != (input->stream_size == 0)) ||
		    (input->stream_size &&
		     (input->stream_addr >= group->private_user_va_end ||
		      input->stream_size > group->private_user_va_end -
						   input->stream_addr))) {
			ret = -EINVAL;
			goto out_group;
		}
		job = kzalloc(sizeof(*job), GFP_KERNEL);
		if (!job) {
			ret = -ENOMEM;
			goto out_group;
		}
		jobs[i] = job;
		panthor_client_group_get(
			group); /* The lookup reference keeps it live. */
		job->group = group;
		job->command = (struct realm_gpu_task_command){
			.queue = input->queue_index,
			.start = input->stream_addr,
			.bytes = input->stream_size,
			.latest_flush = input->latest_flush,
		};
		job->deadline =
			jiffies +
			nsecs_to_jiffies(PANTHOR_CLIENT_SYNC_FILE_WAIT_NSEC);
		job->done = panthor_client_private_fence_alloc();
		if (!job->done) {
			ret = -ENOMEM;
			goto out_group;
		}
	}
	/* Native batch-local namespace: snapshot original output point fences
	 * first, then resolve waits/update signals in array order. No output or
	 * queue tail is visible until all input, allocation and lookup succeeds.
	 */
	for (u32 i = 0; i < sync_count; i++) {
		struct panthor_client_private_signal *signal;
		struct dma_fence *original = NULL;
		u32 j;

		if (!(syncs[i].flags & DRM_PANTHOR_SYNC_OP_SIGNAL))
			continue;
		for (j = 0; j < signal_count; j++)
			if (signals[j].handle == syncs[i].handle &&
			    signals[j].point == syncs[i].timeline_value)
				break;
		if (j != signal_count)
			continue;
		signal = &signals[signal_count++];
		signal->handle = syncs[i].handle;
		signal->point = syncs[i].timeline_value;
		signal->syncobj = drm_syncobj_find(file, signal->handle);
		if (!signal->syncobj) {
			ret = -ENOENT;
			goto out_group;
		}
		if (signal->point) {
			signal->chain = dma_fence_chain_alloc();
			if (!signal->chain) {
				ret = -ENOMEM;
				goto out_group;
			}
		}
		if (!drm_syncobj_find_fence(file, signal->handle, signal->point,
					    0, &original))
			signal->fence = original;
	}
	for (u32 i = 0; i < ARRAY_SIZE(tails); i++)
		tails[i] = dma_fence_get(group->private_last[i]);
	for (u32 i = 0; i < count; i++) {
		struct panthor_client_private_job *job = jobs[i];
		u32 queue = job->command.queue;

		if (tails[queue])
			job->deps[job->dep_count++] =
				dma_fence_get(tails[queue]);
		for (u32 j = starts[i]; j < starts[i] + counts[i]; j++) {
			struct dma_fence *dep = NULL;
			u32 k;

			if (syncs[j].flags & DRM_PANTHOR_SYNC_OP_SIGNAL)
				continue;
			for (k = 0; k < signal_count; k++)
				if (signals[k].handle == syncs[j].handle &&
				    signals[k].point == syncs[j].timeline_value)
					break;
			if (k < signal_count) {
				dep = dma_fence_get(signals[k].fence);
				ret = dep ? 0 : -EINVAL;
			} else {
				ret = drm_syncobj_find_fence(
					file, syncs[j].handle,
					syncs[j].timeline_value, 0, &dep);
			}
			if (ret)
				goto out_group;
			job->deps[job->dep_count++] = dep;
		}
		for (u32 j = starts[i]; j < starts[i] + counts[i]; j++) {
			if (!(syncs[j].flags & DRM_PANTHOR_SYNC_OP_SIGNAL))
				continue;
			for (u32 k = 0; k < signal_count; k++) {
				if (signals[k].handle != syncs[j].handle ||
				    signals[k].point != syncs[j].timeline_value)
					continue;
				dma_fence_put(signals[k].fence);
				signals[k].fence = dma_fence_get(job->done);
				break;
			}
		}
		dma_fence_put(tails[queue]);
		tails[queue] = dma_fence_get(job->done);
	}
	mutex_lock(&pcfile->private_gpu_lock);
	if (pcfile->private_gpu_failed) {
		ret = -EIO;
		goto out_gpu;
	}
	/* Commit is infallible. Work and file cleanup retain every published job. */
	for (u32 i = 0; i < ARRAY_SIZE(tails); i++) {
		dma_fence_put(group->private_last[i]);
		group->private_last[i] = tails[i];
		tails[i] = NULL;
	}
	for (u32 i = 0; i < signal_count; i++) {
		if (signals[i].chain) {
			drm_syncobj_add_point(signals[i].syncobj,
					      signals[i].chain,
					      signals[i].fence,
					      signals[i].point);
			signals[i].chain = NULL;
		} else {
			drm_syncobj_replace_fence(signals[i].syncobj,
						  signals[i].fence);
		}
	}
	for (u32 i = 0; i < count; i++) {
		list_add_tail(&jobs[i]->link, &pcfile->private_jobs);
		jobs[i] = NULL;
		atomic_inc(&pcfile->private_gpu_pending);
	}
	queue_delayed_work(pcfile->private_gpu_wq, &pcfile->private_gpu_work,
			   0);
	ret = 0;
out_gpu:
	mutex_unlock(&pcfile->private_gpu_lock);
out_group:
	panthor_client_group_put(group);
out:
	mutex_unlock(&pcfile->private_submit_lock);
	for (u32 i = 0; i < ARRAY_SIZE(jobs); i++)
		panthor_client_private_job_put(jobs[i]);
	for (u32 i = 0; i < ARRAY_SIZE(tails); i++)
		dma_fence_put(tails[i]);
	for (u32 i = 0; i < signal_count; i++) {
		dma_fence_chain_free(signals[i].chain);
		dma_fence_put(signals[i].fence);
		if (signals[i].syncobj)
			drm_syncobj_put(signals[i].syncobj);
	}
	return ret;
}

static int panthor_client_private_bo_create(struct panthor_client_file *pcfile,
					    struct drm_panthor_bo_create *args)
{
	struct panthor_vmshm_bo_import_req req = {
		.create = { .session_id = pcfile->session_id,
			    .flags = args->flags,
			    .client_exclusive_vm_id = args->exclusive_vm_id },
	};
	struct panthor_vmshm_bo_create_rsp rsp = { 0 };
	struct panthor_client_bo *bo;
	u64 size;
	int ret;

	if (args->size > U64_MAX - (PAGE_SIZE - 1))
		return -EOVERFLOW;
	size = PAGE_ALIGN(args->size);
	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return -ENOMEM;
	if ((args->flags & DRM_PANTHOR_BO_NO_MMAP) && pcfile->private_bo_cache)
		bo->private_bo = realm_gpu_bo_alloc_cached(
			pcfile->private_bo_cache, size);
	else
		bo->private_bo = realm_gpu_bo_alloc(
			client_comm_vmshm_rmm_channel(), size,
			REALM_GPU_READ | REALM_GPU_WRITE | REALM_GPU_EXEC);
	if (IS_ERR(bo->private_bo)) {
		ret = PTR_ERR(bo->private_bo);
		kfree(bo);
		return ret;
	}
	ret = realm_gpu_bo_set_uncached(bo->private_bo);
	if (ret)
		goto err_backing;
	req.private_handle = realm_gpu_bo_handle(bo->private_bo);
	req.create.size = size;
	ret = panthor_client_rpc_call(PANTHOR_VMSHM_MSG_BO_IMPORT_REQ, &req,
				      sizeof(req),
				      PANTHOR_VMSHM_MSG_BO_IMPORT_RSP, &rsp,
				      sizeof(rsp), sizeof(rsp), NULL);
	if (ret)
		goto err_backing;
	if (rsp.ret) {
		ret = rsp.ret;
		goto err_backing;
	}
	if (!rsp.client_bo_handle || !rsp.proxy_bo_handle || rsp.size != size ||
	    rsp.pad) {
		ret = -EPROTO;
		goto err_proxy;
	}
	bo->session_id = pcfile->session_id;
	bo->client_handle = rsp.client_bo_handle;
	bo->proxy_handle = rsp.proxy_bo_handle;
	bo->flags = args->flags;
	bo->size = size;
	refcount_set(&bo->refcnt, 1);
	mutex_lock(&pcfile->lock);
	ret = xa_insert(&pcfile->bos, bo->client_handle, bo, GFP_KERNEL);
	mutex_unlock(&pcfile->lock);
	if (ret)
		goto err_proxy;
	args->size = size;
	args->handle = bo->client_handle;
	return 0;
err_proxy:
	if (rsp.client_bo_handle)
		panthor_client_bo_destroy_rpc(pcfile, rsp.client_bo_handle,
					      NULL);
err_backing:
	realm_gpu_bo_put(bo->private_bo);
	kfree(bo);
	return ret;
}

static int panthor_client_bo_create(struct panthor_client_file *pcfile,
				    struct drm_panthor_bo_create *args)
{
	if (!pcfile || !args || !args->size || args->pad ||
	    (args->flags & ~DRM_PANTHOR_BO_NO_MMAP))
		return -EINVAL;
	return panthor_client_private_bo_create(pcfile, args);
}

static int
panthor_client_bo_mmap_offset(struct panthor_client_file *pcfile,
			      struct drm_panthor_bo_mmap_offset *args)
{
	struct panthor_client_bo *bo;
	u64 size;

	if (!pcfile)
		return -EINVAL;
	if (args->pad)
		return -EINVAL;

	mutex_lock(&pcfile->lock);
	bo = panthor_client_bo_lookup_locked(pcfile, args->handle);
	if (!bo) {
		mutex_unlock(&pcfile->lock);
		return -ENOENT;
	}
	if (bo->flags & DRM_PANTHOR_BO_NO_MMAP) {
		mutex_unlock(&pcfile->lock);
		return -EINVAL;
	}
	if (!bo->mmap_offset) {
		bo->mmap_offset =
			panthor_client_alloc_mmap_offset(pcfile, bo->size);
		if (!bo->mmap_offset) {
			mutex_unlock(&pcfile->lock);
			return -EOVERFLOW;
		}
	}

	args->offset = bo->mmap_offset;
	size = bo->size;
	mutex_unlock(&pcfile->lock);

	pr_debug(
		"panthor-client: BO_MMAP_OFFSET session=%llu client_bo=%u offset=0x%llx size=0x%llx\n",
		pcfile->session_id, args->handle, args->offset, size);
	return 0;
}

static int panthor_client_ioctl_dev_query(struct drm_device *ddev, void *data,
					  struct drm_file *file)
{
	return panthor_client_dev_query(file->driver_priv, data);
}

static int panthor_client_ioctl_vm_create(struct drm_device *ddev, void *data,
					  struct drm_file *file)
{
	struct panthor_client_file *pcfile = file->driver_priv;
	int ret;

	mutex_lock(&pcfile->private_submit_lock);
	ret = panthor_client_vm_create(pcfile, data);
	mutex_unlock(&pcfile->private_submit_lock);
	return ret;
}

static int panthor_client_ioctl_vm_destroy(struct drm_device *ddev, void *data,
					   struct drm_file *file)
{
	struct panthor_client_file *pcfile = file->driver_priv;
	int ret;

	/* No queued bind may address a recycled remote VM id or a freed local
	 * context. Workers do not take this lock; dependency waits are bounded.
	 */
	mutex_lock(&pcfile->private_submit_lock);
	if (panthor_client_private_gpu_vm_busy(
		    pcfile, ((struct drm_panthor_vm_destroy *)data)->id)) {
		mutex_unlock(&pcfile->private_submit_lock);
		return -EBUSY;
	}
	flush_workqueue(pcfile->private_wq);
	ret = panthor_client_vm_destroy(pcfile, data);
	mutex_unlock(&pcfile->private_submit_lock);
	return ret;
}

static int panthor_client_ioctl_vm_bind(struct drm_device *ddev, void *data,
					struct drm_file *file)
{
	struct panthor_client_file *pcfile = file->driver_priv;

	return panthor_client_private_vm_bind(pcfile, file, data);
}

static int panthor_client_ioctl_vm_get_state(struct drm_device *ddev,
					     void *data, struct drm_file *file)
{
	return panthor_client_vm_get_state(file->driver_priv, data);
}

static int panthor_client_ioctl_bo_create(struct drm_device *ddev, void *data,
					  struct drm_file *file)
{
	return panthor_client_bo_create(file->driver_priv, data);
}

static int panthor_client_ioctl_bo_mmap_offset(struct drm_device *ddev,
					       void *data,
					       struct drm_file *file)
{
	return panthor_client_bo_mmap_offset(file->driver_priv, data);
}

static int panthor_client_ioctl_group_create(struct drm_device *ddev,
					     void *data, struct drm_file *file)
{
	return panthor_client_group_create(file->driver_priv, data);
}

static int panthor_client_ioctl_group_destroy(struct drm_device *ddev,
					      void *data, struct drm_file *file)
{
	struct drm_panthor_group_destroy *args = data;

	if (!args || args->pad)
		return -EINVAL;

	return panthor_client_group_destroy(file->driver_priv,
					    args->group_handle);
}

static int panthor_client_ioctl_group_get_state(struct drm_device *ddev,
						void *data,
						struct drm_file *file)
{
	return panthor_client_group_get_state(file->driver_priv, data);
}

static int panthor_client_ioctl_group_submit(struct drm_device *ddev,
					     void *data, struct drm_file *file)
{
	struct panthor_client_file *pcfile = file->driver_priv;

	return panthor_client_private_group_submit(pcfile, file, data);
}

static int panthor_client_ioctl_tiler_heap_create(struct drm_device *ddev,
						  void *data,
						  struct drm_file *file)
{
	struct panthor_client_file *pcfile = file->driver_priv;
	struct drm_panthor_tiler_heap_create *args = data;
	int ret;

	if (!args || !args->vm_id)
		return -EINVAL;
	mutex_lock(&pcfile->private_submit_lock);
	ret = panthor_client_private_mapping_lock(pcfile, args->vm_id);
	if (!ret) {
		ret = panthor_client_tiler_heap_create(pcfile, data);
		mutex_unlock(&pcfile->private_gpu_lock);
	}
	mutex_unlock(&pcfile->private_submit_lock);
	return ret;
}

static int panthor_client_ioctl_tiler_heap_destroy(struct drm_device *ddev,
						   void *data,
						   struct drm_file *file)
{
	struct drm_panthor_tiler_heap_destroy *args = data;
	struct panthor_client_file *pcfile = file->driver_priv;
	struct panthor_client_heap *heap;
	u32 vm;
	int ret;

	if (!args || args->pad)
		return -EINVAL;

	mutex_lock(&pcfile->private_submit_lock);
	mutex_lock(&pcfile->lock);
	heap = xa_load(&pcfile->heaps, args->handle);
	vm = heap ? heap->client_vm_id : 0;
	mutex_unlock(&pcfile->lock);
	ret = vm ? panthor_client_private_mapping_lock(pcfile, vm) : -EINVAL;
	if (!ret) {
		ret = panthor_client_tiler_heap_destroy(pcfile, args->handle);
		mutex_unlock(&pcfile->private_gpu_lock);
	}
	mutex_unlock(&pcfile->private_submit_lock);
	return ret;
}

static const struct drm_ioctl_desc panthor_client_ioctls[] = {
	DRM_IOCTL_DEF_DRV(PANTHOR_DEV_QUERY, panthor_client_ioctl_dev_query,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_VM_CREATE, panthor_client_ioctl_vm_create,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_VM_DESTROY, panthor_client_ioctl_vm_destroy,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_VM_BIND, panthor_client_ioctl_vm_bind,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_VM_GET_STATE,
			  panthor_client_ioctl_vm_get_state, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_BO_CREATE, panthor_client_ioctl_bo_create,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_BO_MMAP_OFFSET,
			  panthor_client_ioctl_bo_mmap_offset,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_GROUP_CREATE,
			  panthor_client_ioctl_group_create, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_GROUP_DESTROY,
			  panthor_client_ioctl_group_destroy, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_GROUP_GET_STATE,
			  panthor_client_ioctl_group_get_state,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_GROUP_SUBMIT,
			  panthor_client_ioctl_group_submit, DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_TILER_HEAP_CREATE,
			  panthor_client_ioctl_tiler_heap_create,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(PANTHOR_TILER_HEAP_DESTROY,
			  panthor_client_ioctl_tiler_heap_destroy,
			  DRM_RENDER_ALLOW),
};

static int panthor_client_mmap_flush_id(struct vm_area_struct *vma)
{
	unsigned long map_size = vma->vm_end - vma->vm_start;
	int ret;

	if (!panthor_client || !panthor_client->flush_id_page)
		return -ENODEV;
	if ((vma->vm_flags & VM_SHARED) == 0)
		return -EINVAL;
	if (map_size != PAGE_SIZE || (vma->vm_flags & (VM_WRITE | VM_EXEC)))
		return -EINVAL;

	vm_flags_clear(vma, VM_MAYWRITE);
	vm_flags_set(vma, VM_DONTCOPY | VM_DONTEXPAND | VM_DONTDUMP);

	ret = vm_insert_page(vma, vma->vm_start, panthor_client->flush_id_page);
	if (ret)
		return ret;

	pr_info("panthor-client: MMAP_FLUSH_ID offset=0x%llx size=0x%lx value=0x%08x\n",
		(unsigned long long)DRM_PANTHOR_USER_FLUSH_ID_MMIO_OFFSET,
		map_size, *(u32 *)page_address(panthor_client->flush_id_page));
	return 0;
}

static long panthor_client_ioctl_dispatch(struct file *filp, unsigned int cmd,
					  unsigned long arg)
{
	struct drm_file *file = filp->private_data;
	struct panthor_client_file *pcfile = file ? file->driver_priv : NULL;

	if (cmd == DRM_IOCTL_GET_CAP) {
		struct drm_get_cap cap;

		if (copy_from_user(&cap, (void __user *)arg, sizeof(cap)))
			return -EFAULT;
		if (cap.capability == DRM_CAP_PRIME) {
			cap.value = 0;
			return copy_to_user((void __user *)arg, &cap,
					    sizeof(cap)) ?
				       -EFAULT :
				       0;
		}
	}
	if (cmd == DRM_IOCTL_PRIME_HANDLE_TO_FD ||
	    cmd == DRM_IOCTL_PRIME_FD_TO_HANDLE)
		return -EOPNOTSUPP;
	if (cmd == DRM_IOCTL_GEM_CLOSE) {
		struct drm_gem_close close;

		if (copy_from_user(&close, (void __user *)arg, sizeof(close)))
			return -EFAULT;
		return panthor_client_bo_destroy(pcfile, close.handle);
	}
	/* Fences, sync_file, timelines and eventfd belong to Client DRM core.
	 * drm_ioctl selects by command number and zero-extends short inputs,
	 * so the legacy smaller WAIT layouts need no second implementation.
	 */
	return drm_ioctl(filp, cmd, arg);
}

#ifdef CONFIG_COMPAT
static long panthor_client_compat_ioctl(struct file *filp, unsigned int cmd,
					unsigned long arg)
{
	switch (cmd) {
	case DRM_IOCTL_GET_CAP:
	case DRM_IOCTL_GEM_CLOSE:
	case DRM_IOCTL_PRIME_HANDLE_TO_FD:
	case DRM_IOCTL_PRIME_FD_TO_HANDLE:
		return panthor_client_ioctl_dispatch(filp, cmd, arg);
	default:
		return drm_compat_ioctl(filp, cmd, arg);
	}
}
#else
#define panthor_client_compat_ioctl NULL
#endif

static int panthor_client_mmap(struct file *filp, struct vm_area_struct *vma)
{
	struct drm_file *file = filp->private_data;
	struct panthor_client_file *pcfile = file ? file->driver_priv : NULL;
	struct panthor_client_bo *bo;
	u64 offset = (u64)vma->vm_pgoff << PAGE_SHIFT;
	u64 bo_offset = 0;
	u64 map_size = vma->vm_end - vma->vm_start;
	int ret;

	if (!pcfile)
		return -EINVAL;

#ifdef CONFIG_ARM64
	if (test_tsk_thread_flag(current, TIF_32BIT) &&
	    offset >= DRM_PANTHOR_USER_MMIO_OFFSET_32BIT) {
		offset += DRM_PANTHOR_USER_MMIO_OFFSET_64BIT -
			  DRM_PANTHOR_USER_MMIO_OFFSET_32BIT;
		vma->vm_pgoff = offset >> PAGE_SHIFT;
	}
#endif

	if (offset >= DRM_PANTHOR_USER_MMIO_OFFSET) {
		if (offset == DRM_PANTHOR_USER_FLUSH_ID_MMIO_OFFSET)
			return panthor_client_mmap_flush_id(vma);
		return -EOPNOTSUPP;
	}

	bo = panthor_client_bo_lookup_mmap_get(pcfile, offset, &bo_offset);
	if (!bo)
		return -EINVAL;

	if (bo->flags & DRM_PANTHOR_BO_NO_MMAP) {
		ret = -EINVAL;
		goto out_put_bo;
	}

	if (!map_size || bo_offset >= bo->size ||
	    map_size > PAGE_ALIGN(bo->size) - bo_offset) {
		ret = -EINVAL;
		goto out_put_bo;
	}
	ret = realm_gpu_bo_mmap(bo->private_bo, vma, bo_offset);

out_put_bo:
	panthor_client_bo_put(bo);
	return ret;
}

static const struct file_operations panthor_client_fops = {
	.owner = THIS_MODULE,
	.open = drm_open,
	.release = drm_release,
	.unlocked_ioctl = panthor_client_ioctl_dispatch,
	.compat_ioctl = panthor_client_compat_ioctl,
	.poll = drm_poll,
	.read = drm_read,
	.llseek = noop_llseek,
	.mmap = panthor_client_mmap,
	.fop_flags = FOP_UNSIGNED_OFFSET,
};

static int panthor_client_open(struct drm_device *ddev, struct drm_file *file)
{
	struct realm_gpu_call gpu = { .operation = REALM_GPU_VERSION };
	const u64 required =
		REALM_GPU_CAP_REGISTRATION | REALM_GPU_CAP_PAGE_TABLES |
		REALM_GPU_CAP_MAP_TRANSACTION |
		REALM_GPU_CAP_TASK_MAPPING_VERSION |
		REALM_GPU_CAP_CONTROL_HANDOFF | REALM_GPU_CAP_PT_INSTALL |
		REALM_GPU_CAP_GROUP_MEMORY | REALM_GPU_CAP_GROUP_VALIDATION |
		REALM_GPU_CAP_GROUP_RINGS | REALM_GPU_CAP_MAPPING_CHECK |
		REALM_GPU_CAP_UNMAP_BO | REALM_GPU_CAP_TASK_PROGRESS |
		REALM_GPU_CAP_TASK_PUBLISH | REALM_GPU_CAP_TASK_BATCH |
		REALM_GPU_CAP_TASK_HEAP | REALM_GPU_CAP_BO_RESIDENT |
		REALM_GPU_CAP_BO_UNCACHED | REALM_GPU_CAP_TASK_PREPARE |
		REALM_GPU_CAP_TASK_READY | REALM_GPU_CAP_TASK_START |
		REALM_GPU_CAP_TASK_QUIESCE | REALM_GPU_CAP_TASK_COMPLETE |
		REALM_GPU_CAP_TASK_RETURN | REALM_GPU_CAP_TASK_RETIRE |
		REALM_GPU_CAP_TASK_RECLAIM | REALM_GPU_CAP_TASK_READY_LAUNCH |
		REALM_GPU_CAP_TASK_FINISH | REALM_GPU_CAP_TASK_DISPATCH |
		REALM_GPU_CAP_TASK_DISPATCH_LIVE | REALM_GPU_CAP_BO_IDLE |
		REALM_GPU_CAP_IRQ_SECURITY;
	const u64 proxy_required = PANTHOR_VMSHM_FEATURE_RMM_MEMORY |
				   PANTHOR_VMSHM_FEATURE_RMM_DIRECT_MAP |
				   PANTHOR_VMSHM_FEATURE_RMM_TASK_CONTROL |
				   PANTHOR_VMSHM_FEATURE_RMM_TASK_READY_LAUNCH |
				   PANTHOR_VMSHM_FEATURE_RMM_TASK_DISPATCH |
				   PANTHOR_VMSHM_FEATURE_RMM_TASK_DISPATCH_LIVE;
	struct panthor_client_file *pcfile;
	u64 features;
	int ret;

	if (!client_comm_vmshm_get())
		return -ENODEV;
	pcfile = kzalloc(sizeof(*pcfile), GFP_KERNEL);
	if (!pcfile) {
		client_comm_vmshm_put();
		return -ENOMEM;
	}
	mutex_init(&pcfile->lock);
	mutex_init(&pcfile->private_submit_lock);
	mutex_init(&pcfile->private_gpu_lock);
	INIT_LIST_HEAD(&pcfile->private_jobs);
	INIT_LIST_HEAD(&pcfile->private_map_waiters);
	INIT_DELAYED_WORK(&pcfile->private_gpu_work,
			  panthor_client_private_gpu_work);
	atomic_set(&pcfile->private_pending, 0);
	atomic_set(&pcfile->private_gpu_pending, 0);
	xa_init(&pcfile->bos);
	xa_init(&pcfile->private_vms);
	xa_init(&pcfile->groups);
	xa_init_flags(&pcfile->heaps, XA_FLAGS_ALLOC);
	pcfile->next_mmap_offset = PANTHOR_CLIENT_BO_MMAP_OFFSET_BASE;

	ret = panthor_client_rpc_open_session(&pcfile->session_id, &features);
	if (ret)
		goto err_file;
	ret = realm_gpu_private_call(&gpu);
	if (!ret && (gpu.status || gpu.result[0] != REALM_GPU_ABI ||
		     (gpu.result[1] & required) != required ||
		     (features & proxy_required) != proxy_required))
		ret = -EOPNOTSUPP;
	if (ret)
		goto err_session;

	pcfile->private_observer =
		(features & PANTHOR_VMSHM_FEATURE_RMM_TASK_OBSERVER) &&
		(gpu.result[1] & REALM_GPU_CAP_TASK_OBSERVER);
	pcfile->private_wq =
		alloc_ordered_workqueue("panthor-client-private", 0);
	if (!pcfile->private_wq) {
		ret = -ENOMEM;
		goto err_session;
	}
	pcfile->private_gpu_wq =
		alloc_ordered_workqueue("panthor-client-gpu", WQ_HIGHPRI);
	if (!pcfile->private_gpu_wq) {
		ret = -ENOMEM;
		goto err_private_wq;
	}
	pcfile->private_bo_cache = realm_gpu_bo_cache_create(
		client_comm_vmshm_rmm_channel(),
		REALM_GPU_READ | REALM_GPU_WRITE | REALM_GPU_EXEC);
	file->driver_priv = pcfile;
	return 0;

err_private_wq:
	destroy_workqueue(pcfile->private_wq);
err_session:
	panthor_client_rpc_close_session(pcfile->session_id);
err_file:
	xa_destroy(&pcfile->private_vms);
	xa_destroy(&pcfile->heaps);
	xa_destroy(&pcfile->groups);
	xa_destroy(&pcfile->bos);
	kfree(pcfile);
	client_comm_vmshm_put();
	return ret;
}

static void panthor_client_postclose(struct drm_device *ddev,
				     struct drm_file *file)
{
	struct panthor_client_file *pcfile = file->driver_priv;
	struct panthor_client_vm *vm;
	unsigned long vm_id;
	int ret;

	if (!pcfile)
		return;
	WRITE_ONCE(pcfile->private_closing, true);
	/* Cancel GPU fences first, so a bind waiting on one can drain. */
	panthor_client_private_gpu_stop(pcfile);
	destroy_workqueue(pcfile->private_wq);
	realm_gpu_bo_cache_close(pcfile->private_bo_cache);
	panthor_client_groups_release_local(pcfile);
	panthor_client_heaps_release_local(pcfile);
	panthor_client_bos_release_local(pcfile);
	xa_for_each(&pcfile->private_vms, vm_id, vm)
		panthor_client_vm_put(vm);
	xa_destroy(&pcfile->private_vms);

	ret = panthor_client_rpc_close_session(pcfile->session_id);
	if (ret)
		pr_warn_ratelimited(
			"panthor-client: CLOSE_SESSION failed session=%llu ret=%d\n",
			pcfile->session_id, ret);
	else
		pr_info("panthor-client: CLOSE_SESSION session=%llu\n",
			pcfile->session_id);
	realm_gpu_reap_private();
	kfree(pcfile);
	file->driver_priv = NULL;
	client_comm_vmshm_put();
}

static const struct drm_driver panthor_client_driver = {
	.driver_features = PANTHOR_CLIENT_DRIVER_FEATURES,
	.open = panthor_client_open,
	.postclose = panthor_client_postclose,
	.ioctls = panthor_client_ioctls,
	.num_ioctls = ARRAY_SIZE(panthor_client_ioctls),
	.fops = &panthor_client_fops,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.date = DRIVER_DATE,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
};

#ifdef CONFIG_DRM_PANTHOR_CLIENT_DEV_QUERY_SELFTEST
static int panthor_client_selftest_query_size(u32 type, u32 *size)
{
	struct panthor_vmshm_dev_query_req req = {
		.type = type,
	};
	struct panthor_vmshm_dev_query_rsp rsp;
	int ret;

	ret = panthor_client_rpc_dev_query(&req, &rsp);
	if (ret)
		return ret;
	if (rsp.ret)
		return rsp.ret;
	if (rsp.type != type)
		return -EPROTO;

	*size = rsp.size;
	return 0;
}

static int panthor_client_selftest_query_data(u32 type, u32 size, void *data,
					      u32 data_size)
{
	struct panthor_vmshm_dev_query_req req = {
		.type = type,
		.size = size,
		.flags = PANTHOR_VMSHM_DEV_QUERY_F_DATA,
	};
	struct panthor_vmshm_dev_query_rsp rsp;
	int ret;

	if (size > data_size)
		return -EINVAL;

	ret = panthor_client_rpc_dev_query(&req, &rsp);
	if (ret)
		return ret;
	if (rsp.ret)
		return rsp.ret;
	if (rsp.type != type || rsp.size != size || rsp.data_len > data_size)
		return -EPROTO;

	memcpy(data, rsp.data, rsp.data_len);
	return 0;
}

static int panthor_client_dev_query_selftest_run(void)
{
	struct drm_panthor_gpu_info gpu_info;
	struct drm_panthor_csif_info csif_info;
	u32 gpu_info_size, csif_info_size;
	int ret;

	ret = panthor_client_selftest_query_size(DRM_PANTHOR_DEV_QUERY_GPU_INFO,
						 &gpu_info_size);
	if (ret)
		return ret;

	memset(&gpu_info, 0, sizeof(gpu_info));
	ret = panthor_client_selftest_query_data(DRM_PANTHOR_DEV_QUERY_GPU_INFO,
						 gpu_info_size, &gpu_info,
						 sizeof(gpu_info));
	if (ret)
		return ret;

	pr_info("panthor-client: DEV_QUERY GPU_INFO size=%u gpu_id=0x%08x gpu_rev=0x%08x csf_id=0x%08x shader_present=0x%llx l2_present=0x%llx tiler_present=0x%llx as_present=0x%x\n",
		gpu_info_size, gpu_info.gpu_id, gpu_info.gpu_rev,
		gpu_info.csf_id, gpu_info.shader_present, gpu_info.l2_present,
		gpu_info.tiler_present, gpu_info.as_present);

	ret = panthor_client_selftest_query_size(
		DRM_PANTHOR_DEV_QUERY_CSIF_INFO, &csif_info_size);
	if (ret)
		return ret;

	memset(&csif_info, 0, sizeof(csif_info));
	ret = panthor_client_selftest_query_data(
		DRM_PANTHOR_DEV_QUERY_CSIF_INFO, csif_info_size, &csif_info,
		sizeof(csif_info));
	if (ret)
		return ret;

	pr_info("panthor-client: DEV_QUERY CSIF_INFO size=%u csg_slots=%u cs_slots=%u cs_regs=%u scoreboard_slots=%u unpreserved_cs_regs=%u\n",
		csif_info_size, csif_info.csg_slot_count,
		csif_info.cs_slot_count, csif_info.cs_reg_count,
		csif_info.scoreboard_slot_count,
		csif_info.unpreserved_cs_reg_count);

	pr_info("panthor-client: DEV_QUERY selftest passed\n");
	return 0;
}
#else
static int panthor_client_dev_query_selftest_run(void)
{
	return 0;
}
#endif

#ifdef CONFIG_DRM_PANTHOR_CLIENT_DEV_QUERY_PERF_SELFTEST
static int panthor_client_dev_query_perf_rtt(void)
{
	u64 min_ns = U64_MAX, max_ns = 0, total_ns = 0, elapsed_ns;
	u32 iters = PANTHOR_CLIENT_DEV_QUERY_PERF_RTT_ITERS;
	struct drm_panthor_gpu_info gpu_info;
	u32 gpu_info_size;
	int ret, i;

	ret = panthor_client_selftest_query_size(DRM_PANTHOR_DEV_QUERY_GPU_INFO,
						 &gpu_info_size);
	if (ret)
		return ret;
	if (gpu_info_size > sizeof(gpu_info))
		return -EOVERFLOW;

	for (i = 0; i < iters; i++) {
		u64 start_ns;

		memset(&gpu_info, 0, sizeof(gpu_info));
		start_ns = ktime_get_ns();
		ret = panthor_client_selftest_query_data(
			DRM_PANTHOR_DEV_QUERY_GPU_INFO, gpu_info_size,
			&gpu_info, sizeof(gpu_info));
		if (ret) {
			pr_warn("panthor-client: DEV_QUERY perf gpu_info_rtt failed iter=%d ret=%d\n",
				i, ret);
			return ret;
		}

		elapsed_ns = ktime_get_ns() - start_ns;
		if (elapsed_ns < min_ns)
			min_ns = elapsed_ns;
		if (elapsed_ns > max_ns)
			max_ns = elapsed_ns;
		total_ns += elapsed_ns;
	}

	pr_info("panthor-client: DEV_QUERY perf gpu_info_rtt iters=%u size=%u min_ns=%llu avg_ns=%llu max_ns=%llu total_ns=%llu\n",
		iters, gpu_info_size, min_ns, div64_u64(total_ns, iters),
		max_ns, total_ns);
	pr_info("panthor-client: DEV_QUERY perf selftest passed\n");
	return 0;
}
#else
static int panthor_client_dev_query_perf_rtt(void)
{
	return 0;
}
#endif

static int __init panthor_client_init(void)
{
	struct platform_device *pdev;
	int ret;

	pdev = platform_device_register_simple(PLATFORM_NAME, -1, NULL, 0);
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);

	if (!devres_open_group(&pdev->dev, NULL, GFP_KERNEL)) {
		ret = -ENOMEM;
		goto err_unregister_platform;
	}

	ret = dma_coerce_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(64));
	if (ret)
		goto err_release_devres;

	panthor_client = devm_drm_dev_alloc(&pdev->dev, &panthor_client_driver,
					    struct panthor_client_device, drm);
	if (IS_ERR(panthor_client)) {
		ret = PTR_ERR(panthor_client);
		panthor_client = NULL;
		goto err_release_devres;
	}

	panthor_client->platform = pdev;
	panthor_client->flush_id_page = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!panthor_client->flush_id_page) {
		ret = -ENOMEM;
		goto err_release_devres;
	}

	ret = drm_dev_register(&panthor_client->drm, 0);
	if (ret)
		goto err_free_flush_id_page;

	ret = panthor_client_dev_query_selftest_run();
	if (ret)
		pr_warn("panthor-client: DEV_QUERY selftest failed (%d)\n",
			ret);

	ret = panthor_client_dev_query_perf_rtt();
	if (ret)
		pr_warn("panthor-client: DEV_QUERY perf selftest failed (%d)\n",
			ret);

	pr_info("panthor-client: registered DRM frontend\n");
	return 0;

err_free_flush_id_page:
	__free_page(panthor_client->flush_id_page);
	panthor_client->flush_id_page = NULL;
err_release_devres:
	devres_release_group(&pdev->dev, NULL);
err_unregister_platform:
	platform_device_unregister(pdev);
	return ret;
}

static void __exit panthor_client_exit(void)
{
	struct platform_device *pdev;

	if (!panthor_client)
		return;

	pdev = panthor_client->platform;
	drm_dev_unregister(&panthor_client->drm);

	__free_page(panthor_client->flush_id_page);
	panthor_client->flush_id_page = NULL;
	devres_release_group(&pdev->dev, NULL);
	platform_device_unregister(pdev);
	panthor_client = NULL;
}

module_init(panthor_client_init);
module_exit(panthor_client_exit);

MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL and additional rights");
