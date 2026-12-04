// SPDX-License-Identifier: GPL-2.0 or MIT
/*
 * Panthor proxy VM bridge.
 *
 * The proxy provides private BO/GPUVM metadata and RMM group reservations.
 * It forwards bounded task operations; private data, hardware publication
 * and completion authority remain with the Client and RMM.
 */

#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/kstrtox.h>
#include <linux/list.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/refcount.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/vmshm_comm.h>
#include <linux/xarray.h>
#include <linux/workqueue.h>
#include <linux/panthor_vmshm.h>
#include <linux/realm_gpu.h>
#include <linux/opencca_hvc.h>
#include <linux/dma-fence.h>
#include <linux/realm_xshm.h>

#define PANTHOR_PROXY_SEND_RETRIES 1000
#define PANTHOR_PROXY_SEND_WAIT_US 1000
#define PANTHOR_PROXY_MAX_SESSIONS 64
#define PANTHOR_PROXY_MAX_SESSIONS_PER_CLIENT 8
#define PANTHOR_PROXY_MAX_VMS_PER_SESSION 32
#define PANTHOR_PROXY_MAX_BOS_PER_SESSION 4096
#define PANTHOR_PROXY_MAX_GROUPS_PER_SESSION 128
#define PANTHOR_PROXY_RPC_STATS_MAX 40
#define PANTHOR_PROXY_TRANSLATION_MAX_SLOTS 16
#define PANTHOR_PROXY_TRANSLATION_MAX_PAGES \
	(256UL * SZ_1M / PAGE_SIZE)

struct panthor_proxy_vm {
	u32 client_vm_id;
	u32 proxy_vm_id;
	u64 user_va_range;
	u64 private_context;
	u64 sync_sequence, mapping_version;
	struct panthor_vmshm_vm_sync_req last_sync;
	bool sync_pending;
};

struct panthor_proxy_bo {
	u32 client_bo_handle;
	u32 proxy_bo_handle;
	u64 allocation_id;
};

struct panthor_proxy_group {
	u32 client_group_handle;
	u32 client_vm_id;
	u32 proxy_vm_id;
	u64 private_group;
	u32 queue_count;
};

struct panthor_proxy_translation {
	struct list_head link;
	u64 allocation_id, offset, bytes;
	u32 client_vm_id;
	u64 *hpas;
};

struct panthor_proxy_session {
	struct list_head translations;
	unsigned long translation_pages;
	u32 translation_slots;
	u64 translation_hits, translation_misses;
	struct list_head node;
	u64 session_id;
	u32 owner_vmid;
	struct panthor_vmshm_session *real_session;
	struct proxy_comm_vmshm_channel *channel;
	struct mutex lock;
	struct xarray vms;
	struct xarray bos;
	struct xarray groups;
	refcount_t refcnt;
	bool closing;
};

struct panthor_proxy_session_budget {
	u32 owner_vmid;
	u32 sessions;
};

typedef void (*panthor_proxy_msg_handler_t)(
	struct proxy_comm_vmshm_channel *channel,
	const struct vmshm_comm_rx *rx, const void *req);

struct panthor_proxy_msg_handler {
	u32 req_type;
	u32 rsp_type;
	u32 req_size;
	const char *name;
	panthor_proxy_msg_handler_t handler;
};

struct panthor_proxy_rpc_stat {
	u64 calls;
	u64 total_ns;
	u64 max_ns;
};

struct panthor_proxy_rpc_stats {
	u64 bad_rx;
	u64 unknown_type;
	u64 bad_len;
	u64 response_calls;
	u64 response_errors;
	u64 response_ns;
	u64 response_max_ns;
	struct panthor_proxy_rpc_stat op[PANTHOR_PROXY_RPC_STATS_MAX];
};

static DEFINE_MUTEX(panthor_proxy_sessions_lock);
static LIST_HEAD(panthor_proxy_sessions);
static atomic64_t panthor_proxy_next_session_id = ATOMIC64_INIT(0);
static atomic_t panthor_proxy_active_sessions = ATOMIC_INIT(0);
static struct panthor_proxy_session_budget
	panthor_proxy_session_budgets[PANTHOR_PROXY_MAX_SESSIONS];
static bool panthor_proxy_session_id_exhausted;
static DEFINE_SPINLOCK(panthor_proxy_rpc_stats_lock);
static bool panthor_proxy_rpc_stats_enabled;
static struct panthor_proxy_rpc_stats panthor_proxy_rpc_stats_data;
static void panthor_proxy_rpc_stats_dump_snapshot(
	const struct panthor_proxy_rpc_stats *stats);
static void panthor_proxy_rpc_stats_dump_current_if_enabled(const char *reason);

static bool panthor_proxy_rpc_stats_is_enabled(void)
{
	return READ_ONCE(panthor_proxy_rpc_stats_enabled);
}

static void panthor_proxy_rpc_stats_record_bad_rx(void)
{
	unsigned long flags;

	if (!panthor_proxy_rpc_stats_is_enabled())
		return;

	spin_lock_irqsave(&panthor_proxy_rpc_stats_lock, flags);
	panthor_proxy_rpc_stats_data.bad_rx++;
	spin_unlock_irqrestore(&panthor_proxy_rpc_stats_lock, flags);
}

static void panthor_proxy_rpc_stats_record_unknown_type(void)
{
	unsigned long flags;

	if (!panthor_proxy_rpc_stats_is_enabled())
		return;

	spin_lock_irqsave(&panthor_proxy_rpc_stats_lock, flags);
	panthor_proxy_rpc_stats_data.unknown_type++;
	spin_unlock_irqrestore(&panthor_proxy_rpc_stats_lock, flags);
}

static void panthor_proxy_rpc_stats_record_bad_len(void)
{
	unsigned long flags;

	if (!panthor_proxy_rpc_stats_is_enabled())
		return;

	spin_lock_irqsave(&panthor_proxy_rpc_stats_lock, flags);
	panthor_proxy_rpc_stats_data.bad_len++;
	spin_unlock_irqrestore(&panthor_proxy_rpc_stats_lock, flags);
}

static void panthor_proxy_rpc_stats_record_op(u32 index, u64 elapsed_ns)
{
	struct panthor_proxy_rpc_stat *stat;
	unsigned long flags;

	if (!panthor_proxy_rpc_stats_is_enabled() ||
	    index >= PANTHOR_PROXY_RPC_STATS_MAX)
		return;

	spin_lock_irqsave(&panthor_proxy_rpc_stats_lock, flags);
	stat = &panthor_proxy_rpc_stats_data.op[index];
	stat->calls++;
	stat->total_ns += elapsed_ns;
	if (elapsed_ns > stat->max_ns)
		stat->max_ns = elapsed_ns;
	spin_unlock_irqrestore(&panthor_proxy_rpc_stats_lock, flags);
}

static void panthor_proxy_rpc_stats_dump_current_if_enabled(const char *reason)
{
	struct panthor_proxy_rpc_stats snapshot;
	unsigned long flags;
	bool enabled;

	spin_lock_irqsave(&panthor_proxy_rpc_stats_lock, flags);
	enabled = panthor_proxy_rpc_stats_enabled;
	if (enabled)
		snapshot = panthor_proxy_rpc_stats_data;
	spin_unlock_irqrestore(&panthor_proxy_rpc_stats_lock, flags);

	if (!enabled)
		return;

	pr_debug("panthor-proxy: [MZH][PANTHOR_PROXY_RPC_STATS_SNAPSHOT] reason=%s\n",
		reason ? reason : "unspecified");
	panthor_proxy_rpc_stats_dump_snapshot(&snapshot);
}

static struct panthor_proxy_session *
panthor_proxy_session_find_locked(u64 session_id)
{
	struct panthor_proxy_session *session;

	list_for_each_entry(session, &panthor_proxy_sessions, node) {
		if (session->session_id == session_id)
			return session;
	}

	return NULL;
}

static void panthor_proxy_log_session_access_denied(const char *op,
						    u64 session_id,
						    u32 owner_vmid,
						    u32 requester_vmid)
{
	pr_warn_ratelimited(
		"panthor-proxy: SESSION_ACCESS_DENIED op=%s session=%llu owner_vmid=%u requester_vmid=%u\n",
		op, session_id, owner_vmid, requester_vmid);
}

static int panthor_proxy_session_reserve(u32 owner_vmid)
{
	struct panthor_proxy_session_budget *budget = NULL;
	unsigned int index;
	int ret = -ENOSPC;

	mutex_lock(&panthor_proxy_sessions_lock);
	if (panthor_proxy_session_id_exhausted) {
		ret = -EOVERFLOW;
		goto out;
	}
	if (atomic_read(&panthor_proxy_active_sessions) >=
	    PANTHOR_PROXY_MAX_SESSIONS)
		goto out;
	for (index = 0; index < PANTHOR_PROXY_MAX_SESSIONS; index++) {
		struct panthor_proxy_session_budget *entry =
			&panthor_proxy_session_budgets[index];

		if (entry->owner_vmid == owner_vmid) {
			budget = entry;
			break;
		}
		if (!entry->owner_vmid && !budget)
			budget = entry;
	}
	if (!budget ||
	    budget->sessions >= PANTHOR_PROXY_MAX_SESSIONS_PER_CLIENT)
		goto out;
	budget->owner_vmid = owner_vmid;
	budget->sessions++;
	atomic_inc(&panthor_proxy_active_sessions);
	ret = 0;
out:
	mutex_unlock(&panthor_proxy_sessions_lock);
	return ret;
}

static void panthor_proxy_session_unreserve(u32 owner_vmid)
{
	unsigned int index;
	bool last_session = false;

	mutex_lock(&panthor_proxy_sessions_lock);
	for (index = 0; index < PANTHOR_PROXY_MAX_SESSIONS; index++) {
		struct panthor_proxy_session_budget *budget =
			&panthor_proxy_session_budgets[index];

		if (budget->owner_vmid != owner_vmid)
			continue;
		if (WARN_ON_ONCE(!budget->sessions))
			break;
		if (!--budget->sessions)
			budget->owner_vmid = 0;
		last_session =
			atomic_dec_and_test(&panthor_proxy_active_sessions);
		break;
	}
	WARN_ON_ONCE(index == PANTHOR_PROXY_MAX_SESSIONS);
	mutex_unlock(&panthor_proxy_sessions_lock);
	if (last_session)
		panthor_proxy_rpc_stats_dump_current_if_enabled(
			"proxy-last-session-close");
}

static int
panthor_proxy_session_create(struct proxy_comm_vmshm_channel *channel,
			     u32 owner_vmid, u64 *session_id)
{
	struct panthor_proxy_session *session;
	int ret;

	if (!owner_vmid || !session_id)
		return -EINVAL;

	ret = panthor_proxy_session_reserve(owner_vmid);
	if (ret)
		return ret;
	if (!proxy_comm_vmshm_channel_get(channel)) {
		ret = -ENODEV;
		goto out_budget;
	}
	session = kzalloc(sizeof(*session), GFP_KERNEL);
	if (!session) {
		ret = -ENOMEM;
		goto out_channel;
	}
	session->channel = channel;

	session->owner_vmid = owner_vmid;
	mutex_init(&session->lock);
	INIT_LIST_HEAD(&session->translations);
	xa_init_flags(&session->vms, XA_FLAGS_ALLOC1);
	xa_init_flags(&session->bos, XA_FLAGS_ALLOC1);
	xa_init_flags(&session->groups, XA_FLAGS_ALLOC1);
	refcount_set(&session->refcnt, 1);

	ret = panthor_vmshm_session_open(&session->real_session);
	if (ret)
		goto out_session;

	mutex_lock(&panthor_proxy_sessions_lock);
	if (panthor_proxy_session_id_exhausted) {
		ret = -EOVERFLOW;
		goto out_unlock;
	}
	session->session_id =
		(u64)atomic64_inc_return(&panthor_proxy_next_session_id);
	if (!session->session_id) {
		panthor_proxy_session_id_exhausted = true;
		ret = -EOVERFLOW;
		goto out_unlock;
	}

	list_add_tail(&session->node, &panthor_proxy_sessions);
	mutex_unlock(&panthor_proxy_sessions_lock);

	*session_id = session->session_id;
	return 0;
out_unlock:
	mutex_unlock(&panthor_proxy_sessions_lock);
	panthor_vmshm_session_close(session->real_session);
out_session:
	xa_destroy(&session->groups);
	xa_destroy(&session->bos);
	xa_destroy(&session->vms);
	kfree(session);
out_channel:
	proxy_comm_vmshm_channel_put(channel);
out_budget:
	panthor_proxy_session_unreserve(owner_vmid);
	return ret;
}

static void panthor_proxy_session_release(struct panthor_proxy_session *session)
{
	struct panthor_proxy_bo *bo;
	struct panthor_proxy_group *group;
	struct panthor_proxy_translation *translation, *tmp;
	struct panthor_proxy_vm *vm;
	unsigned long i;
	u32 leftover_bos = 0, leftover_vms = 0, leftover_groups = 0;
	u32 owner_vmid;

	if (!session)
		return;
	owner_vmid = session->owner_vmid;
	list_for_each_entry_safe(translation, tmp, &session->translations, link) {
		list_del(&translation->link);
		kvfree(translation->hpas);
		kfree(translation);
	}
	if (panthor_proxy_rpc_stats_is_enabled())
		pr_notice("normal-vm: HPA_CACHE hits=%llu misses=%llu\n",
			  session->translation_hits, session->translation_misses);

	/* These are metadata reservations. Only the Client/RMM lifecycle can
	 * release private groups, mappings and backing pages.
	 */
	xa_for_each(&session->groups, i, group) {
		leftover_groups++;
		kfree(group);
	}
	xa_destroy(&session->groups);
	xa_for_each(&session->bos, i, bo) {
		leftover_bos++;
		panthor_vmshm_bo_destroy(session->real_session,
					 bo->proxy_bo_handle);
		kfree(bo);
	}
	xa_destroy(&session->bos);
	xa_for_each(&session->vms, i, vm) {
		leftover_vms++;
		kfree(vm);
	}
	xa_destroy(&session->vms);
	if (leftover_bos || leftover_vms || leftover_groups)
		pr_debug("panthor-proxy: SESSION_RELEASE session=%llu leftover_bos=%u leftover_vms=%u leftover_groups=%u\n",
			session->session_id, leftover_bos, leftover_vms,
			leftover_groups);

	panthor_vmshm_session_close(session->real_session);
	proxy_comm_vmshm_channel_put(session->channel);
	kfree(session);
	panthor_proxy_session_unreserve(owner_vmid);
}

static void panthor_proxy_session_put(struct panthor_proxy_session *session)
{
	if (session && refcount_dec_and_test(&session->refcnt))
		panthor_proxy_session_release(session);
}

static void
panthor_proxy_translation_release_locked(struct panthor_proxy_session *session,
					 struct panthor_proxy_translation *t)
{
	list_del(&t->link);
	session->translation_pages -= t->bytes >> PAGE_SHIFT;
	session->translation_slots--;
	kvfree(t->hpas);
	kfree(t);
}

static void
panthor_proxy_translation_drop_vm_locked(struct panthor_proxy_session *session,
					 u32 client_vm_id)
{
	struct panthor_proxy_translation *t, *tmp;

	list_for_each_entry_safe(t, tmp, &session->translations, link)
		if (t->client_vm_id == client_vm_id)
			panthor_proxy_translation_release_locked(session, t);
}

static void
panthor_proxy_translation_evict_lru_locked(
	struct panthor_proxy_session *session)
{
	struct panthor_proxy_translation *t = NULL;

	if (list_empty(&session->translations))
		return;
	t = list_first_entry(&session->translations,
			     struct panthor_proxy_translation, link);
	panthor_proxy_translation_release_locked(session, t);
}


static int panthor_proxy_session_destroy(u64 session_id, u32 requester_vmid)
{
	struct panthor_proxy_session *session;

	if (!session_id)
		return -EINVAL;

	mutex_lock(&panthor_proxy_sessions_lock);
	session = panthor_proxy_session_find_locked(session_id);
	if (session && session->owner_vmid != requester_vmid) {
		panthor_proxy_log_session_access_denied("destroy", session_id,
							session->owner_vmid,
							requester_vmid);
		session = NULL;
	}
	if (session) {
		session->closing = true;
		list_del(&session->node);
	}
	mutex_unlock(&panthor_proxy_sessions_lock);

	if (!session)
		return -ENOENT;

	panthor_proxy_session_put(session);
	return 0;
}

static void panthor_proxy_sessions_destroy_all(void)
{
	struct panthor_proxy_session *session, *tmp;
	LIST_HEAD(sessions);

	mutex_lock(&panthor_proxy_sessions_lock);
	list_for_each_entry_safe(session, tmp, &panthor_proxy_sessions, node) {
		session->closing = true;
		list_move_tail(&session->node, &sessions);
	}
	mutex_unlock(&panthor_proxy_sessions_lock);

	list_for_each_entry_safe(session, tmp, &sessions, node) {
		list_del(&session->node);

		panthor_proxy_session_put(session);
	}
}

static struct panthor_proxy_session *
panthor_proxy_session_lookup(u64 session_id, u32 requester_vmid)
{
	struct panthor_proxy_session *session;

	if (!session_id || !requester_vmid)
		return NULL;

	mutex_lock(&panthor_proxy_sessions_lock);
	session = panthor_proxy_session_find_locked(session_id);
	if (session && session->owner_vmid != requester_vmid) {
		panthor_proxy_log_session_access_denied("lookup", session_id,
							session->owner_vmid,
							requester_vmid);
		session = NULL;
	}
	if (session && session->closing)
		session = NULL;
	if (session)
		refcount_inc(&session->refcnt);
	mutex_unlock(&panthor_proxy_sessions_lock);

	return session;
}

static bool panthor_proxy_session_exists(u64 session_id, u32 requester_vmid)
{
	struct panthor_proxy_session *session;
	bool exists;

	if (!session_id)
		return true;

	session = panthor_proxy_session_lookup(session_id, requester_vmid);
	exists = session;
	panthor_proxy_session_put(session);
	return exists;
}

static int
panthor_proxy_session_vm_create(struct panthor_proxy_session *session,
				const struct panthor_vmshm_vm_create_req *req,
				struct panthor_vmshm_vm_create_rsp *rsp,
				u64 private_context)
{
	struct panthor_proxy_vm *vm;
	struct drm_panthor_vm_create args = {
		.user_va_range = req->user_va_range,
	};
	u32 client_vm_id;
	int ret;

	if (!session || !rsp || !private_context)
		return -EINVAL;
	if (req->flags)
		return -EINVAL;

	vm = kzalloc(sizeof(*vm), GFP_KERNEL);
	if (!vm)
		return -ENOMEM;

	mutex_lock(&session->lock);
	ret = panthor_vmshm_vm_create(session->real_session, &args);
	if (ret)
		goto err_unlock;

	ret = xa_alloc(&session->vms, &client_vm_id, vm,
		       XA_LIMIT(1, PANTHOR_PROXY_MAX_VMS_PER_SESSION),
		       GFP_KERNEL);
	if (ret)
		goto err_destroy_proxy_vm;

	vm->client_vm_id = client_vm_id;
	vm->proxy_vm_id = args.id;
	vm->user_va_range = args.user_va_range;
	vm->private_context = private_context;

	rsp->client_vm_id = client_vm_id;
	rsp->proxy_vm_id = args.id;
	rsp->user_va_range = args.user_va_range;
	mutex_unlock(&session->lock);
	return 0;

err_destroy_proxy_vm:
	panthor_vmshm_vm_destroy(session->real_session, args.id);

err_unlock:
	mutex_unlock(&session->lock);
	kfree(vm);
	return ret;
}

static int
panthor_proxy_session_vm_destroy(struct panthor_proxy_session *session,
				 u32 client_vm_id, u32 *proxy_vm_id)
{
	struct panthor_proxy_vm *vm;
	struct panthor_proxy_group *group;
	unsigned long index;
	int ret;

	if (!session || !client_vm_id)
		return -EINVAL;

	mutex_lock(&session->lock);
	vm = xa_load(&session->vms, client_vm_id);
	if (!vm) {
		mutex_unlock(&session->lock);
		return -EINVAL;
	}
	xa_for_each(&session->groups, index, group) {
		if (group->client_vm_id == client_vm_id) {
			mutex_unlock(&session->lock);
			return -EBUSY;
		}
	}

	ret = panthor_vmshm_vm_destroy(session->real_session, vm->proxy_vm_id);
	if (ret) {
		mutex_unlock(&session->lock);
		return ret;
	}
	panthor_proxy_translation_drop_vm_locked(session, client_vm_id);
	xa_erase(&session->vms, client_vm_id);
	if (proxy_vm_id)
		*proxy_vm_id = vm->proxy_vm_id;
	mutex_unlock(&session->lock);

	kfree(vm);
	return ret;
}

static int
panthor_proxy_session_translate_vm_locked(struct panthor_proxy_session *session,
					  u32 client_vm_id, u32 *proxy_vm_id)
{
	struct panthor_proxy_vm *vm;

	if (!client_vm_id) {
		if (proxy_vm_id)
			*proxy_vm_id = 0;
		return 0;
	}

	vm = xa_load(&session->vms, client_vm_id);
	if (!vm)
		return -EINVAL;

	if (proxy_vm_id)
		*proxy_vm_id = vm->proxy_vm_id;
	return 0;
}

static int
panthor_proxy_session_bo_create(struct panthor_proxy_session *session,
				const struct panthor_vmshm_bo_create_req *req,
				struct panthor_vmshm_bo_create_rsp *rsp,
				u64 private_handle)
{
	struct drm_panthor_bo_create args = {
		.size = req->size,
		.flags = req->flags,
	};
	struct panthor_proxy_bo *bo;
	u32 client_bo_handle;
	int ret;

	if (!session || !req || !rsp || !private_handle ||
	    !session->owner_vmid || !req->size)
		return -EINVAL;
	if (req->size > U64_MAX - (PAGE_SIZE - 1))
		return -EOVERFLOW;
	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return -ENOMEM;

	mutex_lock(&session->lock);
	/*
	 * Normal-VM: Client BOs stay in the Client's Guest RAM and are mapped
	 * into the GPU page tables by VM_BIND_GPA, so there is no Proxy GEM
	 * import. Only the handle namespace is mirrored here.
	 */
	args.handle = 0;
	ret = xa_alloc(&session->bos, &client_bo_handle, bo,
		       XA_LIMIT(1, PANTHOR_PROXY_MAX_BOS_PER_SESSION),
		       GFP_KERNEL);
	if (ret)
		goto err_unlock;
	/* Non-zero mirror handle; there is no Proxy GEM object behind it. */
	args.handle = client_bo_handle;

	bo->client_bo_handle = client_bo_handle;
	bo->proxy_bo_handle = args.handle;
	bo->allocation_id = private_handle;
	rsp->client_bo_handle = client_bo_handle;
	rsp->proxy_bo_handle = args.handle;
	rsp->size = args.size;
	mutex_unlock(&session->lock);
	return 0;

err_unlock:
	mutex_unlock(&session->lock);
	kfree(bo);
	return ret;
}

static int
panthor_proxy_session_bo_destroy(struct panthor_proxy_session *session,
				 u32 client_bo_handle, u32 *proxy_bo_handle)
{
	struct panthor_proxy_bo *bo;

	if (!session || !client_bo_handle)
		return -EINVAL;

	mutex_lock(&session->lock);
	bo = xa_erase(&session->bos, client_bo_handle);
	if (!bo) {
		mutex_unlock(&session->lock);
		return -EINVAL;
	}
	/* No Proxy GEM object to destroy in the normal-VM path. */
	if (proxy_bo_handle)
		*proxy_bo_handle = bo->proxy_bo_handle;
	mutex_unlock(&session->lock);

	kfree(bo);
	return 0;
}

static int panthor_proxy_session_group_create(
	struct panthor_proxy_session *session,
	const struct panthor_vmshm_group_create_req *req,
	struct panthor_vmshm_group_create_rsp *rsp)
{
	struct panthor_proxy_group *group, *existing;
	struct drm_panthor_group_create native_args = { 0 };
	struct panthor_proxy_vm *vm;
	u64 shader_present, tiler_present;
	u32 client_group_handle;
	unsigned long index;
	int native_handle;
	int ret;

	if (!session || !req || !rsp || !req->client_vm_id ||
	    !req->private_group)
		return -EINVAL;
	if (!req->queue_count ||
	    req->queue_count > PANTHOR_VMSHM_MAX_GROUP_QUEUES)
		return -EINVAL;
	if (req->pad)
		return -EINVAL;
	if (req->priority > PANTHOR_GROUP_PRIORITY_MEDIUM)
		return -EACCES;
	for (u32 i = 0; i < req->queue_count; i++) {
		const struct drm_panthor_queue_create *queue = &req->queues[i];

		if (queue->pad[0] || queue->pad[1] || queue->pad[2] ||
		    queue->priority > 15 || queue->ringbuf_size < 4096 ||
		    queue->ringbuf_size > 65536 ||
		    !is_power_of_2(queue->ringbuf_size))
			return -EINVAL;
	}

	group = kzalloc(sizeof(*group), GFP_KERNEL);
	if (!group)
		return -ENOMEM;

	mutex_lock(&session->lock);
	vm = xa_load(&session->vms, req->client_vm_id);
	if (!vm) {
		ret = -EINVAL;
		goto err_unlock;
	}
	xa_for_each(&session->groups, index, existing) {
		if (existing->private_group == req->private_group) {
			ret = -EEXIST;
			goto err_unlock;
		}
	}
	/* Normal-VM: create the native Panthor group. There is no RMM
	 * reservation; the Client's private VM is bound through the job's VM. */
	native_args.priority = req->priority;
	native_args.vm_id = vm->proxy_vm_id;
	native_args.compute_core_mask = req->compute_core_mask;
	native_args.fragment_core_mask = req->fragment_core_mask;
	native_args.tiler_core_mask = req->tiler_core_mask;
	/* The 1170 RMM group path did not require explicit core masks; the
	 * native driver does. Default to the full device masks. */
	panthor_vmshm_core_masks(session->real_session, &shader_present,
				 &tiler_present);
	if (!native_args.compute_core_mask)
		native_args.compute_core_mask = shader_present;
	if (!native_args.fragment_core_mask)
		native_args.fragment_core_mask = shader_present;
	if (!native_args.tiler_core_mask)
		native_args.tiler_core_mask = tiler_present;
	/* RK3588 shader_present is sparse (0x50005); keep only real cores. */
	native_args.compute_core_mask &= shader_present;
	native_args.fragment_core_mask &= shader_present;
	native_args.tiler_core_mask &= tiler_present;
	if (!native_args.compute_core_mask)
		native_args.compute_core_mask = shader_present;
	if (!native_args.fragment_core_mask)
		native_args.fragment_core_mask = shader_present;
	if (!native_args.tiler_core_mask)
		native_args.tiler_core_mask = tiler_present;
	native_args.max_compute_cores = min_t(u8, req->max_compute_cores,
					     hweight64(native_args.compute_core_mask));
	native_args.max_fragment_cores = min_t(u8, req->max_fragment_cores,
					      hweight64(native_args.fragment_core_mask));
	native_args.max_tiler_cores = min_t(u8, req->max_tiler_cores,
					    hweight64(native_args.tiler_core_mask));
	native_args.queues.count = req->queue_count;
	native_args.queues.stride = sizeof(req->queues[0]);
	native_args.queues.array = 0;
	native_handle = panthor_vmshm_group_create(
		session->real_session, &native_args, req->queues);
	pr_debug("panthor-proxy: GROUP_CREATE native prio=%u cores=%u/%u/%u q0=%u/%u/%u native=%d\n",
		req->priority, req->max_compute_cores, req->max_fragment_cores,
		req->max_tiler_cores, req->queues[0].priority,
		req->queues[0].ringbuf_size, req->queue_count, native_handle);
	if (native_handle < 0) {
		ret = native_handle;
		goto err_unlock;
	}
	/* panthor_vmshm_group_create() returns 0; the native handle is in
	 * native_args.group_handle. */
	group->private_group = native_args.group_handle;

	ret = xa_alloc(&session->groups, &client_group_handle, group,
		       XA_LIMIT(1, PANTHOR_PROXY_MAX_GROUPS_PER_SESSION),
		       GFP_KERNEL);
	if (ret)
		goto err_unlock;

	group->client_group_handle = client_group_handle;
	group->client_vm_id = req->client_vm_id;
	group->proxy_vm_id = vm->proxy_vm_id;
	group->queue_count = req->queue_count;

	rsp->client_group_handle = client_group_handle;
	rsp->proxy_group_handle = (u32)native_args.group_handle;
	rsp->proxy_vm_id = vm->proxy_vm_id;
	mutex_unlock(&session->lock);
	return 0;

err_unlock:
	mutex_unlock(&session->lock);
	kfree(group);
	return ret;
}

static int
panthor_proxy_session_group_destroy(struct panthor_proxy_session *session,
				    u32 client_group_handle,
				    u32 *proxy_group_handle)
{
	struct panthor_proxy_group *group;
	int ret;

	if (!session || !client_group_handle)
		return -EINVAL;

	mutex_lock(&session->lock);
	group = xa_erase(&session->groups, client_group_handle);
	if (!group) {
		mutex_unlock(&session->lock);
		return -EINVAL;
	}

	ret = 0;
	if (group->private_group)
		ret = panthor_vmshm_group_destroy(session->real_session,
						  (u32)group->private_group);
	if (proxy_group_handle)
		*proxy_group_handle = 0;
	mutex_unlock(&session->lock);

	kfree(group);
	return ret;
}

static int
panthor_proxy_session_vm_sync(struct panthor_proxy_session *session,
			      struct proxy_comm_vmshm_channel *channel,
			      const struct panthor_vmshm_vm_sync_req *req,
			      struct panthor_vmshm_vm_sync_rsp *rsp)
{
	struct panthor_proxy_vm *vm;
	struct panthor_proxy_bo *bo;
	struct drm_panthor_vm_bind_op op = {
		.flags = req->op.flags,
		.va = req->op.va,
		.size = req->op.size,
		.bo_offset = (u64)req->op.bo_page_offset
			     << PANTHOR_VMSHM_VM_BIND_PAGE_SHIFT
	};
	u32 type = op.flags & DRM_PANTHOR_VM_BIND_OP_TYPE_MASK;
	int ret = -EINVAL;

	if (session->channel != channel ||
	    session->session_id != req->session_id || req->pad ||
	    !req->sequence || !req->mapping_version || req->op.reserved ||
	    req->op.sync_start || req->op.sync_count || !op.size ||
	    !IS_ALIGNED(op.va | op.size, SZ_4K))
		return -EINVAL;
	mutex_lock(&session->lock);
	vm = xa_load(&session->vms, req->client_vm_id);
	if (session->closing || !vm || op.va >= vm->user_va_range ||
	    op.size > vm->user_va_range - op.va)
		goto out;
	if (type == DRM_PANTHOR_VM_BIND_OP_TYPE_MAP) {
		if (op.flags & ~(DRM_PANTHOR_VM_BIND_OP_TYPE_MASK |
				 DRM_PANTHOR_VM_BIND_OP_MAP_READONLY |
				 DRM_PANTHOR_VM_BIND_OP_MAP_NOEXEC |
				 DRM_PANTHOR_VM_BIND_OP_MAP_UNCACHED))
			goto out;
		bo = xa_load(&session->bos, req->op.client_bo_handle);
		if (!bo)
			goto out;
		op.bo_handle = bo->proxy_bo_handle;
	} else if (type != DRM_PANTHOR_VM_BIND_OP_TYPE_UNMAP ||
		   op.flags != type || req->op.client_bo_handle ||
		   req->op.bo_page_offset) {
		goto out;
	}
	/* The same sequence may be retried after partial native metadata work
	 * or a lost response, but its operation/version can never be replaced.
	 */
	if (req->sequence == vm->last_sync.sequence) {
		if (memcmp(req, &vm->last_sync, sizeof(*req)))
			goto out;
		if (!vm->sync_pending) {
			ret = 0;
			goto reply;
		}
	} else if (vm->sync_pending || vm->sync_sequence == U64_MAX ||
		   req->sequence != vm->sync_sequence + 1 ||
		   req->mapping_version <= vm->mapping_version) {
		ret = -ESTALE;
		goto out;
	}
	/* Normal-VM: the real mapping was committed by VM_BIND_GPA; this
	 * RPC only reconciles the Client's metadata sequence/version. */
	vm->last_sync = *req;
	vm->sync_pending = false;
	vm->sync_sequence = req->sequence;
	vm->mapping_version = req->mapping_version;
	ret = 0;
reply:
	rsp->proxy_vm_id = vm->proxy_vm_id;
	rsp->sequence = req->sequence;
	rsp->mapping_version = req->mapping_version;
out:
	mutex_unlock(&session->lock);
	return ret;
}

static int panthor_proxy_session_vm_get_state(
	struct panthor_proxy_session *session,
	const struct panthor_vmshm_vm_get_state_req *req,
	struct panthor_vmshm_vm_get_state_rsp *rsp)
{
	u32 proxy_vm_id = 0;
	int ret;

	if (!session || !req || !rsp || !req->client_vm_id)
		return -EINVAL;

	mutex_lock(&session->lock);
	ret = panthor_proxy_session_translate_vm_locked(
		session, req->client_vm_id, &proxy_vm_id);
	if (!ret)
		ret = panthor_vmshm_vm_get_state(session->real_session,
						 proxy_vm_id, &rsp->state);
	mutex_unlock(&session->lock);

	rsp->proxy_vm_id = proxy_vm_id;
	return ret;
}

static int panthor_proxy_send_rsp(struct proxy_comm_vmshm_channel *channel,
				  u64 reply_to, u32 type, s32 status,
				  const void *payload, u32 len)
{
	struct vmshm_comm_tx tx = {
		.type = type,
		.reply_to = reply_to,
		.status = status,
		.payload = payload,
		.len = len,
	};
	bool stats_enabled = panthor_proxy_rpc_stats_is_enabled();
	u64 start_ns = stats_enabled ? ktime_get_ns() : 0;
	int ret, i;

	for (i = 0; i < PANTHOR_PROXY_SEND_RETRIES; i++) {
		ret = proxy_comm_vmshm_send_to_channel(channel, &tx);
		if (ret != -EAGAIN)
			break;

		usleep_range(PANTHOR_PROXY_SEND_WAIT_US,
			     PANTHOR_PROXY_SEND_WAIT_US * 2);
	}

	if (i == PANTHOR_PROXY_SEND_RETRIES)
		ret = -ETIMEDOUT;
	if (stats_enabled) {
		u64 elapsed_ns = ktime_get_ns() - start_ns;
		unsigned long flags;

		spin_lock_irqsave(&panthor_proxy_rpc_stats_lock, flags);
		panthor_proxy_rpc_stats_data.response_calls++;
		panthor_proxy_rpc_stats_data.response_errors += !!ret;
		panthor_proxy_rpc_stats_data.response_ns += elapsed_ns;
		panthor_proxy_rpc_stats_data.response_max_ns =
			max(panthor_proxy_rpc_stats_data.response_max_ns,
			    elapsed_ns);
		spin_unlock_irqrestore(&panthor_proxy_rpc_stats_lock, flags);
	}
	return ret;
}

static void
panthor_proxy_handle_open_session(struct proxy_comm_vmshm_channel *channel,
				  const struct vmshm_comm_rx *rx,
				  const void *payload)
{
	const struct panthor_vmshm_open_session_req *req = payload;
	struct panthor_vmshm_open_session_rsp rsp = { 0 };
	u32 owner_vmid = proxy_comm_vmshm_channel_client_vmid(channel);
	int ret;

	if (req->version != PANTHOR_VMSHM_ABI_VERSION || req->flags ||
	    !owner_vmid) {
		rsp.ret = -EINVAL;
		goto out_send;
	}

	rsp.feature_bits = PANTHOR_VMSHM_FEATURE_NORMAL_VM;
	ret = panthor_proxy_session_create(channel, owner_vmid,
					   &rsp.session_id);
	if (ret)
		rsp.ret = ret;
	else
		pr_debug("panthor-proxy: OPEN_SESSION session=%llu owner_vmid=%u\n",
			rsp.session_id, owner_vmid);

out_send:
	ret = panthor_proxy_send_rsp(channel, rx->seq,
				     PANTHOR_VMSHM_MSG_OPEN_SESSION_RSP,
				     rsp.ret, &rsp, sizeof(rsp));
	if (ret) {
		if (rsp.session_id)
			panthor_proxy_session_destroy(rsp.session_id,
						      owner_vmid);
		pr_warn_ratelimited(
			"panthor-proxy: OPEN_SESSION response send failed (%d)\n",
			ret);
	}
}

static void
panthor_proxy_handle_close_session(struct proxy_comm_vmshm_channel *channel,
				   const struct vmshm_comm_rx *rx,
				   const void *payload)
{
	const struct panthor_vmshm_close_session_req *req = payload;
	struct panthor_vmshm_close_session_rsp rsp = { 0 };
	u32 owner_vmid = proxy_comm_vmshm_channel_client_vmid(channel);
	int ret;

	if (req->flags || req->pad || !owner_vmid)
		rsp.ret = -EINVAL;
	else
		rsp.ret = panthor_proxy_session_destroy(req->session_id,
							owner_vmid);
	if (!rsp.ret)
		pr_debug("panthor-proxy: CLOSE_SESSION session=%llu\n",
			req->session_id);

	ret = panthor_proxy_send_rsp(channel, rx->seq,
				     PANTHOR_VMSHM_MSG_CLOSE_SESSION_RSP,
				     rsp.ret, &rsp, sizeof(rsp));
	if (ret)
		pr_warn_ratelimited(
			"panthor-proxy: CLOSE_SESSION response send failed (%d)\n",
			ret);
}

static void
panthor_proxy_handle_dev_query(struct proxy_comm_vmshm_channel *channel,
			       const struct vmshm_comm_rx *rx,
			       const void *payload)
{
	const struct panthor_vmshm_dev_query_req *req = payload;
	struct panthor_vmshm_dev_query_rsp rsp;
	int ret;

	memset(&rsp, 0, sizeof(rsp));
	if (!panthor_proxy_session_exists(
		    req->session_id,
		    proxy_comm_vmshm_channel_client_vmid(channel))) {
		rsp.type = req->type;
		rsp.ret = -ENOENT;
		goto out_send;
	}

	ret = panthor_vmshm_dev_query(req, &rsp);
	if (ret) {
		memset(&rsp, 0, sizeof(rsp));
		rsp.type = req->type;
		rsp.ret = ret;
	}

out_send:
	if (!rsp.ret)
		pr_debug("panthor-proxy: DEV_QUERY session=%llu type=%u size=%u data=%u\n",
			req->session_id, req->type, rsp.size, rsp.data_len);

	ret = panthor_proxy_send_rsp(channel, rx->seq,
				     PANTHOR_VMSHM_MSG_DEV_QUERY_RSP, rsp.ret,
				     &rsp, sizeof(rsp));
	if (ret)
		pr_warn_ratelimited(
			"panthor-proxy: DEV_QUERY response send failed (%d)\n",
			ret);
}

static void
panthor_proxy_handle_vm_destroy(struct proxy_comm_vmshm_channel *channel,
				const struct vmshm_comm_rx *rx,
				const void *payload)
{
	const struct panthor_vmshm_vm_destroy_req *req = payload;
	struct panthor_vmshm_vm_destroy_rsp rsp = { 0 };
	struct panthor_proxy_session *session;
	int ret;

	session = panthor_proxy_session_lookup(
		req->session_id, proxy_comm_vmshm_channel_client_vmid(channel));
	if (!session) {
		rsp.ret = -ENOENT;
		goto out_send;
	}

	rsp.ret = panthor_proxy_session_vm_destroy(session, req->client_vm_id,
						   &rsp.proxy_vm_id);
	panthor_proxy_session_put(session);
	if (!rsp.ret)
		pr_debug("panthor-proxy: VM_DESTROY session=%llu client_vm=%u proxy_vm=%u\n",
			req->session_id, req->client_vm_id, rsp.proxy_vm_id);

out_send:
	ret = panthor_proxy_send_rsp(channel, rx->seq,
				     PANTHOR_VMSHM_MSG_VM_DESTROY_RSP, rsp.ret,
				     &rsp, sizeof(rsp));
	if (ret)
		pr_warn_ratelimited(
			"panthor-proxy: VM_DESTROY response send failed (%d)\n",
			ret);
}

/*
 * Normal-VM Client BO mapping. The Client owns the pages and passes its own
 * Guest GPA; the Proxy translates them with the KVM client_gpa_to_hpa HVC
 * (pinning the pages in its pmthor GPU session) and installs real GPU PTEs.
 * No RMM, no BO_UNCACHED, no shared pool.
 */
static u32
panthor_proxy_expand_extents(const struct vmshm_gpa_extent *descs,
			     u32 extent_count, u32 start, u32 count,
			     u64 *out)
{
	u64 page = 0;
	u32 produced = 0;
	u32 i;

	for (i = 0; i < extent_count && produced < count; i++) {
		u64 cur = (u64)start + produced;
		u64 skip;
		u32 take, j;

		if (cur >= page + descs[i].count) {
			page += descs[i].count;
			continue;
		}
		skip = cur - page;
		take = min_t(u64, count - produced, descs[i].count - skip);
		for (j = 0; j < take; j++)
			out[produced++] = descs[i].gpa +
					  ((skip + j) << PAGE_SHIFT);
		page += descs[i].count;
	}
	return produced;
}

static int
panthor_proxy_translate_hvc67(u32 client_vmid, const u64 *gpas,
			      const struct vmshm_gpa_extent *descs,
			      u32 extent_count, u32 pages, u64 *hpas)
{
	u64 *batch;
	u64 done;
	int ret;

	batch = (void *)__get_free_page(GFP_KERNEL);
	if (!batch)
		return -ENOMEM;

	for (done = 0; done < pages; done += 512U) {
		u32 n = min_t(u64, 512U, pages - done);
		u32 i;

		if (descs) {
			if (panthor_proxy_expand_extents(descs, extent_count,
							 (u32)done, n, batch) != n) {
				ret = -EINVAL;
				goto out;
			}
		} else {
			for (i = 0; i < n; i++)
				batch[i] = READ_ONCE(gpas[done + i]);
		}
		ret = opencca_client_gpa_to_hpa(client_vmid, batch, n);
		if (ret)
			goto out;
		memcpy(hpas + done, batch, n * sizeof(*hpas));
	}
	ret = 0;
out:
	free_page((unsigned long)batch);
	return ret;
}

static int
panthor_proxy_translate_hvc68(u32 client_vmid,
			      const struct vmshm_gpa_extent *descs,
			      u32 extent_count, u32 pages, u64 *hpas)
{
	struct vmshm_gpa_extent *out_descs;
	u64 *batch;
	u32 done = 0;
	int ret;

	batch = (void *)__get_free_page(GFP_KERNEL);
	if (!batch)
		return -ENOMEM;
	out_descs = (struct vmshm_gpa_extent *)batch;

	while (done < pages) {
		u32 want = min_t(u32, VMSHM_GPA_EXTENT_HVC_PAGES,
				 pages - done);
		u32 produced = 0, n = 0, i;
		u64 page_offset = 0;

		for (i = 0; i < extent_count && produced < want; i++) {
			u32 count = descs[i].count;
			u64 cur = (u64)done + produced;
			u64 skip;
			u32 take;

			if (cur >= page_offset + count) {
				page_offset += count;
				continue;
			}
			skip = cur - page_offset;
			take = min_t(u64, want - produced, count - skip);
			out_descs[n].gpa = descs[i].gpa + (skip << PAGE_SHIFT);
			out_descs[n].count = take;
			out_descs[n].reserved = 0;
			n++;
			produced += take;
			page_offset += count;
			if (n == VMSHM_GPA_EXTENT_HVC_MAX)
				break;
		}
		if (!produced) {
			ret = -EINVAL;
			goto out;
		}
		ret = opencca_client_gpa_to_hpa_extents(client_vmid, batch,
							n);
		if (ret)
			goto out;
		memcpy(hpas + done, batch, produced * sizeof(*hpas));
		done += produced;
	}
	ret = 0;
out:
	free_page((unsigned long)batch);
	return ret;
}

static int
panthor_proxy_session_vm_bind_gpa(struct panthor_proxy_session *session,
				  struct proxy_comm_vmshm_channel *channel,
				  const struct panthor_vmshm_vm_bind_gpa_req *req,
				  struct panthor_vmshm_vm_bind_gpa_rsp *rsp)
{
	struct panthor_proxy_vm *vm;
	struct panthor_proxy_translation *t;
	u32 client_vmid = proxy_comm_vmshm_channel_client_vmid(channel);
	u32 type = req->flags & DRM_PANTHOR_VM_BIND_OP_TYPE_MASK;
	u32 pages = req->size >> PAGE_SHIFT;
	u64 *hpas = NULL;
	const u64 *gpas = proxy_comm_vmshm_gpa_list(channel);
	struct vmshm_gpa_extent *descs = NULL;
	bool cached = false;
	int ret = -EINVAL;

	if (session->channel != channel ||
	    session->session_id != req->session_id || !client_vmid ||
	    !req->size ||
	    !IS_ALIGNED(req->va | req->size, SZ_4K) || req->reserved ||
	    req->size > (u64)U32_MAX << PAGE_SHIFT)
		return -EINVAL;

	mutex_lock(&session->lock);
	vm = xa_load(&session->vms, req->client_vm_id);
	if (session->closing || !vm || req->va >= vm->user_va_range ||
	    req->size > vm->user_va_range - req->va)
		goto out_unlock;

	if (type == DRM_PANTHOR_VM_BIND_OP_TYPE_UNMAP) {
		ret = panthor_vmshm_vm_unmap_gpa(session->real_session,
						 vm->proxy_vm_id, req->va,
						 req->size);
		goto out_unlock;
	}
	if (type != DRM_PANTHOR_VM_BIND_OP_TYPE_MAP)
		goto out_unlock;
	if (!gpas || req->extent_count > VMSHM_GPA_EXTENT_MAX ||
	    (!req->extent_count &&
	     pages > VMSHM_GPA_LIST_BYTES / sizeof(u64)))
		goto out_unlock;

	if (req->extent_count) {
		u64 total = 0;
		u32 i;

		descs = kmalloc_array(req->extent_count, sizeof(*descs),
				      GFP_KERNEL);
		if (!descs) {
			ret = -ENOMEM;
			goto out_unlock;
		}
		memcpy(descs, gpas, req->extent_count * sizeof(*descs));
		for (i = 0; i < req->extent_count; i++) {
			if (!descs[i].count || descs[i].reserved ||
			    descs[i].gpa & ~PAGE_MASK ||
			    descs[i].gpa > U64_MAX -
			    (((u64)descs[i].count - 1) << PAGE_SHIFT) ||
			    descs[i].count > pages - total) {
				ret = -EINVAL;
				goto out_free;
			}
			total += descs[i].count;
		}
		if (total != pages) {
			ret = -EINVAL;
			goto out_free;
		}
	}

	if (req->allocation_id) {
		list_for_each_entry(t, &session->translations, link) {
			if (t->allocation_id == req->allocation_id &&
			    t->client_vm_id == req->client_vm_id &&
			    t->offset == req->allocation_offset &&
			    t->bytes == req->size) {
				list_move_tail(&t->link,
					       &session->translations);
				cached = true;
				if (panthor_proxy_rpc_stats_is_enabled())
					session->translation_hits++;
				break;
			}
		}
	}
	if (!cached && panthor_proxy_rpc_stats_is_enabled())
			session->translation_misses++;

	if (!cached) {
		hpas = kvcalloc(pages, sizeof(*hpas), GFP_KERNEL);
		if (!hpas) {
			ret = -ENOMEM;
			goto out_free;
		}
		if (descs)
			ret = panthor_proxy_translate_hvc68(client_vmid, descs,
							    req->extent_count,
							    pages, hpas);
		else
			ret = -EOPNOTSUPP;
		if (ret == -EOPNOTSUPP ||
		    ret == SMCCC_RET_NOT_SUPPORTED)
			ret = panthor_proxy_translate_hvc67(client_vmid, gpas,
							    descs,
							    req->extent_count,
							    pages, hpas);
		if (ret) {
			pr_err("panthor-proxy: GPA translation failed vmid=%u pages=%u extents=%u ret=%d\n",
			       client_vmid, pages, req->extent_count, ret);
			goto out_free;
		}
	}

	ret = panthor_vmshm_vm_bind_gpa(session->real_session, vm->proxy_vm_id,
					req->va, cached ? t->hpas : hpas,
					pages, req->flags,
					req->mapping_version);
	if (ret)
		pr_err("panthor-proxy: vm_bind_gpa failed ret=%d\n", ret);
	if (!ret && !cached && req->size >= SZ_1M && req->allocation_id &&
	    pages <= PANTHOR_PROXY_TRANSLATION_MAX_PAGES) {
		while (session->translation_slots >=
			       PANTHOR_PROXY_TRANSLATION_MAX_SLOTS ||
		       session->translation_pages >
			       PANTHOR_PROXY_TRANSLATION_MAX_PAGES - pages)
			panthor_proxy_translation_evict_lru_locked(session);
		t = kzalloc(sizeof(*t), GFP_KERNEL);
		if (t) {
			t->allocation_id = req->allocation_id;
			t->offset = req->allocation_offset;
			t->bytes = req->size;
			t->client_vm_id = req->client_vm_id;
			t->hpas = hpas;
			list_add_tail(&t->link, &session->translations);
			session->translation_slots++;
			session->translation_pages += pages;
			hpas = NULL;
		}
	}
out_free:
	kvfree(hpas);
	kfree(descs);
out_unlock:
	rsp->proxy_vm_id = vm ? vm->proxy_vm_id : 0;
	rsp->sequence = req->sequence;
	rsp->mapping_version = req->mapping_version;
	mutex_unlock(&session->lock);
	return ret;
}

static void
panthor_proxy_handle_vm_bind_gpa(struct proxy_comm_vmshm_channel *channel,
				 const struct vmshm_comm_rx *rx,
				 const void *payload)
{
	struct panthor_vmshm_vm_bind_gpa_req req;
	struct panthor_vmshm_vm_bind_gpa_rsp rsp = { 0 };
	struct panthor_proxy_session *session;

	memcpy(&req, payload, sizeof(req));
	session = panthor_proxy_session_lookup(
		req.session_id, proxy_comm_vmshm_channel_client_vmid(channel));
	if (!session) {
		rsp.ret = -ENOENT;
	} else {
		rsp.ret = panthor_proxy_session_vm_bind_gpa(session, channel,
							    &req, &rsp);
		panthor_proxy_session_put(session);
	}
	panthor_proxy_send_rsp(channel, rx->seq,
			       PANTHOR_VMSHM_MSG_VM_BIND_GPA_RSP,
			       rsp.ret, &rsp, sizeof(rsp));
}

/* Completion cookie publication: the native dma_fence callback runs in
 * atomic context, so it only writes the shared completion page. The Client
 * polls the page from its own task worker. */
struct opencca_completion {
	struct dma_fence_cb cb;
	struct work_struct work;
	struct proxy_comm_vmshm_channel *channel;
	struct panthor_vmshm_completion_page *page;
	u64 cookie;
};

static void opencca_completion_work(struct work_struct *work)
{
	struct opencca_completion *done =
		container_of(work, struct opencca_completion, work);

	/* Wake the Client's waiters: the fence callback runs in atomic
	 * context, so the xshm doorbell (which may sleep) is deferred here. */
	if (done->channel)
		proxy_comm_vmshm_notify(done->channel, 0, 0);
	proxy_comm_vmshm_channel_put(done->channel);
	kfree(done);
}

static DEFINE_SPINLOCK(opencca_completion_lock);

static void opencca_completion_done(struct dma_fence *fence,
				    struct dma_fence_cb *cb)
{
	struct opencca_completion *done =
		container_of(cb, struct opencca_completion, cb);
	struct panthor_vmshm_completion_page *page = done->page;
	unsigned long flags;

	if (page) {
		u64 prod;
		struct panthor_vmshm_completion_slot *slot;

		spin_lock_irqsave(&opencca_completion_lock, flags);
		prod = page->producer;
		slot = &page->slots[prod % ARRAY_SIZE(page->slots)];
		/* Signal callbacks already hold fence->lock. */
		WRITE_ONCE(slot->status, READ_ONCE(fence->error) ?: 1);
		smp_store_release(&slot->cookie, done->cookie);
		smp_store_release(&page->producer, prod + 1);
		spin_unlock_irqrestore(&opencca_completion_lock, flags);
	}
	schedule_work(&done->work);
}

static int
panthor_proxy_session_group_submit(struct panthor_proxy_session *session,
				   struct proxy_comm_vmshm_channel *channel,
				   const struct panthor_vmshm_group_submit_req *req,
				   struct panthor_vmshm_group_submit_rsp *rsp)
{
	struct panthor_proxy_group *group;
	struct drm_panthor_queue_submit jobs[PANTHOR_VMSHM_MAX_GROUP_SUBMITS] = { 0 };
	struct drm_panthor_sync_op syncs[PANTHOR_VMSHM_MAX_GROUP_SUBMIT_SYNCS] = { 0 };
	u32 sync_starts[PANTHOR_VMSHM_MAX_GROUP_SUBMITS] = { 0 };
	u32 sync_counts[PANTHOR_VMSHM_MAX_GROUP_SUBMITS] = { 0 };
	struct opencca_completion *done;
	struct dma_fence *fence = NULL;
	u32 proxy_group_handle = 0;
	u32 i;
	int ret;

	if (session->channel != channel ||
	    session->session_id != req->session_id ||
	    !req->job_count || req->job_count > PANTHOR_VMSHM_MAX_GROUP_SUBMITS ||
	    req->sync_count > PANTHOR_VMSHM_MAX_GROUP_SUBMIT_SYNCS)
		return -EINVAL;
	pr_debug("panthor-proxy: GROUP_SUBMIT session=%llu group=%u jobs=%u syncs=%u cookie=%u\n",
		req->session_id, req->client_group_handle, req->job_count,
		req->sync_count, req->pad);

	mutex_lock(&session->lock);
	group = xa_load(&session->groups, req->client_group_handle);
	if (!group || !group->private_group) {
		mutex_unlock(&session->lock);
		return -EINVAL;
	}
	proxy_group_handle = (u32)group->private_group;
	mutex_unlock(&session->lock);

	for (i = 0; i < req->job_count; i++) {
		jobs[i].queue_index = req->jobs[i].queue_index;
		jobs[i].stream_size = req->jobs[i].stream_size;
		jobs[i].stream_addr = req->jobs[i].stream_addr;
		jobs[i].latest_flush = req->jobs[i].latest_flush;
	}
	/* Client sync objects stay local in the normal-VM design; the private
	 * submit path sends no sync ops. */
	if (req->sync_count)
		return -EOPNOTSUPP;

	done = kzalloc(sizeof(*done), GFP_KERNEL);
	if (!done)
		return -ENOMEM;
	if (!proxy_comm_vmshm_channel_get(channel)) {
		kfree(done);
		return -ENODEV;
	}
	INIT_WORK(&done->work, opencca_completion_work);
	done->channel = channel;
	done->page = proxy_comm_vmshm_completion_page(channel);
	done->cookie = req->pad;
	ret = panthor_vmshm_group_submit(session->real_session, proxy_group_handle,
					 jobs, syncs, sync_starts, sync_counts,
					 req->job_count, &fence);
	if (ret) {
		proxy_comm_vmshm_channel_put(channel);
		kfree(done);
		return ret;
	}
	if (dma_fence_add_callback(fence, &done->cb, opencca_completion_done))
		opencca_completion_done(fence, &done->cb);
	dma_fence_put(fence);

	rsp->proxy_group_handle = proxy_group_handle;
	rsp->job_count = req->job_count;
	rsp->sync_count = 0;
	return 0;

}

static void
panthor_proxy_handle_group_submit(struct proxy_comm_vmshm_channel *channel,
				  const struct vmshm_comm_rx *rx,
				  const void *payload)
{
	struct panthor_vmshm_group_submit_req req;
	struct panthor_vmshm_group_submit_rsp rsp = { 0 };
	struct panthor_proxy_session *session;

	memcpy(&req, payload, sizeof(req));
	session = panthor_proxy_session_lookup(
		req.session_id, proxy_comm_vmshm_channel_client_vmid(channel));
	if (!session) {
		rsp.ret = -ENOENT;
	} else {
		rsp.ret = panthor_proxy_session_group_submit(session, channel,
							      &req, &rsp);
		panthor_proxy_session_put(session);
	}
	panthor_proxy_send_rsp(channel, rx->seq,
			       PANTHOR_VMSHM_MSG_GROUP_SUBMIT_RSP,
			       rsp.ret, &rsp, sizeof(rsp));
}

static void
panthor_proxy_handle_vm_sync(struct proxy_comm_vmshm_channel *channel,
			     const struct vmshm_comm_rx *rx,
			     const void *payload)
{
	struct panthor_vmshm_vm_sync_req req;
	struct panthor_vmshm_vm_sync_rsp rsp = { 0 };
	struct panthor_proxy_session *session;

	memcpy(&req, payload, sizeof(req));
	session = panthor_proxy_session_lookup(
		req.session_id, proxy_comm_vmshm_channel_client_vmid(channel));
	if (!session) {
		rsp.ret = -ENOENT;
	} else {
		rsp.ret = panthor_proxy_session_vm_sync(session, channel, &req,
							&rsp);
		panthor_proxy_session_put(session);
	}
	panthor_proxy_send_rsp(channel, rx->seq, PANTHOR_VMSHM_MSG_VM_SYNC_RSP,
			       rsp.ret, &rsp, sizeof(rsp));
}

static void
panthor_proxy_handle_vm_get_state(struct proxy_comm_vmshm_channel *channel,
				  const struct vmshm_comm_rx *rx,
				  const void *payload)
{
	const struct panthor_vmshm_vm_get_state_req *req = payload;
	struct panthor_vmshm_vm_get_state_rsp rsp = { 0 };
	struct panthor_proxy_session *session;
	int ret;

	if (req->pad) {
		rsp.ret = -EINVAL;
		goto out_send;
	}

	session = panthor_proxy_session_lookup(
		req->session_id, proxy_comm_vmshm_channel_client_vmid(channel));
	if (!session) {
		rsp.ret = -ENOENT;
		goto out_send;
	}

	ret = panthor_proxy_session_vm_get_state(session, req, &rsp);
	panthor_proxy_session_put(session);
	if (ret)
		rsp.ret = ret;

	pr_debug("panthor-proxy: VM_GET_STATE session=%llu client_vm=%u proxy_vm=%u state=%u ret=%d\n",
		req->session_id, req->client_vm_id, rsp.proxy_vm_id, rsp.state,
		rsp.ret);

out_send:
	ret = panthor_proxy_send_rsp(channel, rx->seq,
				     PANTHOR_VMSHM_MSG_VM_GET_STATE_RSP,
				     rsp.ret, &rsp, sizeof(rsp));
	if (ret)
		pr_warn_ratelimited(
			"panthor-proxy: VM_GET_STATE response send failed (%d)\n",
			ret);
}

static void
panthor_proxy_handle_vm_import(struct proxy_comm_vmshm_channel *channel,
			       const struct vmshm_comm_rx *rx,
			       const void *payload)
{
	const struct panthor_vmshm_vm_import_req *req = payload;
	struct panthor_vmshm_vm_create_rsp rsp = { 0 };
	struct panthor_proxy_session *session;
	int ret;

	session = panthor_proxy_session_lookup(
		req->create.session_id,
		proxy_comm_vmshm_channel_client_vmid(channel));
	if (!session)
		rsp.ret = -ENOENT;
	else {
		rsp.ret = !req->context || req->create.pad ?
				  -EINVAL :
				  panthor_proxy_session_vm_create(session,
								  &req->create,
								  &rsp,
								  req->context);
		panthor_proxy_session_put(session);
	}
	ret = panthor_proxy_send_rsp(channel, rx->seq,
				     PANTHOR_VMSHM_MSG_VM_IMPORT_RSP, rsp.ret,
				     &rsp, sizeof(rsp));
	if (ret)
		pr_warn_ratelimited(
			"panthor-proxy: VM_IMPORT response failed ret=%d\n",
			ret);
}

static void
panthor_proxy_handle_bo_import(struct proxy_comm_vmshm_channel *channel,
			       const struct vmshm_comm_rx *rx,
			       const void *payload)
{
	const struct panthor_vmshm_bo_import_req *req = payload;
	struct panthor_vmshm_bo_create_rsp rsp = { 0 };
	struct panthor_proxy_session *session;
	int ret;

	session = panthor_proxy_session_lookup(
		req->create.session_id,
		proxy_comm_vmshm_channel_client_vmid(channel));
	if (!session)
		rsp.ret = -ENOENT;
	else {
		rsp.ret = !req->private_handle ?
				  -EINVAL :
				  panthor_proxy_session_bo_create(
					  session, &req->create, &rsp,
					  req->private_handle);
		panthor_proxy_session_put(session);
	}
	ret = panthor_proxy_send_rsp(channel, rx->seq,
				     PANTHOR_VMSHM_MSG_BO_IMPORT_RSP, rsp.ret,
				     &rsp, sizeof(rsp));
	if (ret)
		pr_warn_ratelimited(
			"panthor-proxy: BO_IMPORT response failed ret=%d\n",
			ret);
}

static void
panthor_proxy_handle_bo_destroy(struct proxy_comm_vmshm_channel *channel,
				const struct vmshm_comm_rx *rx,
				const void *payload)
{
	const struct panthor_vmshm_bo_destroy_req *req = payload;
	struct panthor_vmshm_bo_destroy_rsp rsp = { 0 };
	struct panthor_proxy_session *session;
	int ret;

	if (req->pad) {
		rsp.ret = -EINVAL;
		goto out_send;
	}

	session = panthor_proxy_session_lookup(
		req->session_id, proxy_comm_vmshm_channel_client_vmid(channel));
	if (!session) {
		rsp.ret = -ENOENT;
		goto out_send;
	}

	rsp.ret = panthor_proxy_session_bo_destroy(
		session, req->client_bo_handle, &rsp.proxy_bo_handle);
	panthor_proxy_session_put(session);
	if (!rsp.ret)
		pr_debug("panthor-proxy: BO_DESTROY session=%llu client_bo=%u proxy_bo=%u\n",
			req->session_id, req->client_bo_handle,
			rsp.proxy_bo_handle);
	else
		pr_debug("panthor-proxy: BO_DESTROY session=%llu client_bo=%u ret=%d\n",
			req->session_id, req->client_bo_handle, rsp.ret);

out_send:
	ret = panthor_proxy_send_rsp(channel, rx->seq,
				     PANTHOR_VMSHM_MSG_BO_DESTROY_RSP, rsp.ret,
				     &rsp, sizeof(rsp));
	if (ret)
		pr_warn_ratelimited(
			"panthor-proxy: BO_DESTROY response send failed (%d)\n",
			ret);
}

static void
panthor_proxy_handle_group_create(struct proxy_comm_vmshm_channel *channel,
				  const struct vmshm_comm_rx *rx,
				  const void *payload)
{
	const struct panthor_vmshm_group_create_req *req = payload;
	struct panthor_vmshm_group_create_rsp rsp = { 0 };
	struct panthor_proxy_session *session;
	int ret;

	session = panthor_proxy_session_lookup(
		req->session_id, proxy_comm_vmshm_channel_client_vmid(channel));
	if (!session) {
		rsp.ret = -ENOENT;
		goto out_send;
	}

	ret = panthor_proxy_session_group_create(session, req, &rsp);
	panthor_proxy_session_put(session);
	if (ret)
		rsp.ret = ret;

	pr_debug("panthor-proxy: GROUP_CREATE session=%llu client_group=%u proxy_group=%u client_vm=%u proxy_vm=%u queues=%u ret=%d\n",
		req->session_id, rsp.client_group_handle,
		rsp.proxy_group_handle, req->client_vm_id, rsp.proxy_vm_id,
		req->queue_count, rsp.ret);

out_send:
	ret = panthor_proxy_send_rsp(channel, rx->seq,
				     PANTHOR_VMSHM_MSG_GROUP_CREATE_RSP,
				     rsp.ret, &rsp, sizeof(rsp));
	if (ret)
		pr_warn_ratelimited(
			"panthor-proxy: GROUP_CREATE response send failed (%d)\n",
			ret);
}

static void
panthor_proxy_handle_group_destroy(struct proxy_comm_vmshm_channel *channel,
				   const struct vmshm_comm_rx *rx,
				   const void *payload)
{
	const struct panthor_vmshm_group_destroy_req *req = payload;
	struct panthor_vmshm_group_destroy_rsp rsp = { 0 };
	struct panthor_proxy_session *session;
	int ret;

	if (req->pad) {
		rsp.ret = -EINVAL;
		goto out_send;
	}

	session = panthor_proxy_session_lookup(
		req->session_id, proxy_comm_vmshm_channel_client_vmid(channel));
	if (!session) {
		rsp.ret = -ENOENT;
		goto out_send;
	}

	rsp.ret = panthor_proxy_session_group_destroy(
		session, req->client_group_handle, &rsp.proxy_group_handle);
	panthor_proxy_session_put(session);
	pr_debug("panthor-proxy: GROUP_DESTROY session=%llu client_group=%u proxy_group=%u ret=%d\n",
		req->session_id, req->client_group_handle,
		rsp.proxy_group_handle, rsp.ret);

out_send:
	ret = panthor_proxy_send_rsp(channel, rx->seq,
				     PANTHOR_VMSHM_MSG_GROUP_DESTROY_RSP,
				     rsp.ret, &rsp, sizeof(rsp));
	if (ret)
		pr_warn_ratelimited(
			"panthor-proxy: GROUP_DESTROY response send failed (%d)\n",
			ret);
}

/* This is a service request, never a completion proof. The RMM binds the
 * opaque token to the actual channel peer, group and context independently.
 * No Client-selected root, AS slot, command pointer or completion address.
 */
static int
panthor_proxy_session_rmm_task(struct panthor_proxy_session *session,
			       struct proxy_comm_vmshm_channel *channel,
			       const struct panthor_vmshm_rmm_task_req *req,
			       struct panthor_vmshm_rmm_task_rsp *rsp)
{
	struct realm_gpu_call call = { .handle = req->token };
	struct panthor_proxy_group *group;
	struct panthor_proxy_vm *vm;
	u32 expected;
	int ret;

	if (!session || !req->token || !req->client_group_handle ||
	    req->session_id != session->session_id)
		return -EINVAL;
	if (channel != session->channel)
		return -EACCES;
	switch (req->action) {
	case PANTHOR_VMSHM_RMM_TASK_DISPATCH_LEASE:
		call.operation = REALM_GPU_TASK_DISPATCH_LEASE;
		expected =
			5; /* Launch acceptance, or bounded PREPARED continuation. */
		break;
	case PANTHOR_VMSHM_RMM_TASK_WAIT_HINT:
		if (req->mapping_version || req->metadata_sequence)
			return -EINVAL;
		call.operation = REALM_GPU_TASK_OBSERVER_POLL;
		expected = 0; /* Advisory progress bit only. */
		break;
	case PANTHOR_VMSHM_RMM_TASK_QUIESCE:
		call.operation = REALM_GPU_TASK_QUIESCE;
		expected = 6; /* RMM group QUIESCED, not task success */
		break;
	default:
		return -EINVAL;
	}
	mutex_lock(&session->lock);
	if (session->closing) {
		ret = -ESHUTDOWN;
		goto out;
	}
	group = xa_load(&session->groups, req->client_group_handle);
	if (!group || !group->private_group || !group->queue_count ||
	    group->queue_count > PANTHOR_VMSHM_MAX_GROUP_QUEUES) {
		ret = -EINVAL;
		goto out;
	}
	vm = xa_load(&session->vms, group->client_vm_id);
	if (!vm || !vm->private_context ||
	    vm->proxy_vm_id != group->proxy_vm_id) {
		ret = -EINVAL;
		goto out;
	}
	if (req->action != PANTHOR_VMSHM_RMM_TASK_QUIESCE &&
	    req->action != PANTHOR_VMSHM_RMM_TASK_WAIT_HINT) {
		if (vm->sync_pending ||
		    req->metadata_sequence != vm->sync_sequence ||
		    req->mapping_version < vm->mapping_version) {
			ret = -ESTALE;
			goto out;
		}
		call.args[3] = req->mapping_version;
	}
	call.args[0] = proxy_comm_vmshm_channel_rmm_channel(channel);
	if (req->action != PANTHOR_VMSHM_RMM_TASK_WAIT_HINT) {
		call.args[1] = vm->private_context;
		call.args[2] = group->private_group;
	}
	if (!call.args[0]) {
		ret = -EACCES;
		goto out;
	}
	if (req->action == PANTHOR_VMSHM_RMM_TASK_WAIT_HINT) {
		u64 deadline = ktime_get_ns() + 200000ULL;

		for (u32 queries = 0U; queries < 64U; queries++) {
			ret = realm_gpu_private_call_checked(&call);
			if (ret)
				goto out;
			if (call.result[0] > 1U ||
			    call.result[1] >= group->queue_count ||
			    call.result[2] > 63U || call.result[3]) {
				ret = -EPROTO;
				goto out;
			}
			expected = call.result[0];
			if (expected || !call.result[2] ||
			    ktime_get_ns() >= deadline)
				break;
			cpu_relax();
		}
		goto advisory_reply;
	}
	ret = realm_gpu_private_call_checked(&call);
	if (ret)
		goto out;
	if (req->action == PANTHOR_VMSHM_RMM_TASK_DISPATCH_LEASE &&
	    call.result[0] == 4)
		expected =
			4; /* Existing Client READY continues; never replay DISPATCH. */
	if (call.result[0] != expected ||
	    call.result[1] >= group->queue_count || call.result[2] ||
	    call.result[3]) {
		ret = -EPROTO;
		goto out;
	}
advisory_reply:
	rsp->state = expected;
	rsp->token = req->token;
	rsp->queue = call.result[1];
out:
	mutex_unlock(&session->lock);
	return ret;
}

static void
panthor_proxy_handle_rmm_task(struct proxy_comm_vmshm_channel *channel,
			      const struct vmshm_comm_rx *rx,
			      const void *payload)
{
	/* Capture the whole request before validation; never reread shared input
	 * after deriving a trusted-channel context/group binding.
	 */
	const struct panthor_vmshm_rmm_task_req req =
		*(const struct panthor_vmshm_rmm_task_req *)payload;
	struct panthor_vmshm_rmm_task_rsp rsp = { 0 };
	struct panthor_proxy_session *session;

	session = panthor_proxy_session_lookup(
		req.session_id, proxy_comm_vmshm_channel_client_vmid(channel));
	rsp.ret = session ? panthor_proxy_session_rmm_task(session, channel,
							   &req, &rsp) :
			    -ENOENT;
	panthor_proxy_session_put(session);
	if (panthor_proxy_send_rsp(channel, rx->seq,
				   PANTHOR_VMSHM_MSG_RMM_TASK_RSP, rsp.ret,
				   &rsp, sizeof(rsp)))
		pr_warn_ratelimited(
			"panthor-proxy: RMM_TASK response lost; no retry or completion assertion\n");
}

static void panthor_proxy_handle_native_heap(struct proxy_comm_vmshm_channel *channel,
					    const struct vmshm_comm_rx *rx,
					    const void *payload)
{
	const struct panthor_vmshm_native_heap_req *req = payload;
	struct panthor_vmshm_native_heap_rsp rsp = { .args = req->args };
	struct panthor_proxy_session *session;
	struct panthor_proxy_vm *vm;

	session = panthor_proxy_session_lookup(req->session_id,
			proxy_comm_vmshm_channel_client_vmid(channel));
	if (!session) {
		rsp.ret = -ENOENT;
		goto reply;
	}
	mutex_lock(&session->lock);
	if (!req->destroy) {
		vm = xa_load(&session->vms, req->args.vm_id);
		if (!vm) {
			rsp.ret = -ENOENT;
			goto unlock;
		}
		rsp.args.vm_id = vm->proxy_vm_id;
	}
	rsp.ret = panthor_vmshm_native_heap(session->real_session, &rsp.args,
					 req->destroy ? req->handle : 0);
unlock:
	mutex_unlock(&session->lock);
	panthor_proxy_session_put(session);
reply:
	panthor_proxy_send_rsp(channel, rx->seq, PANTHOR_VMSHM_MSG_NATIVE_HEAP_RSP,
			      rsp.ret, &rsp, sizeof(rsp));
}

static const struct panthor_proxy_msg_handler panthor_proxy_handlers[] = {
	{
		.req_type = PANTHOR_VMSHM_MSG_NATIVE_HEAP_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_NATIVE_HEAP_RSP,
		.req_size = sizeof(struct panthor_vmshm_native_heap_req),
		.name = "NATIVE_HEAP",
		.handler = panthor_proxy_handle_native_heap,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_OPEN_SESSION_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_OPEN_SESSION_RSP,
		.req_size = sizeof(struct panthor_vmshm_open_session_req),
		.name = "OPEN_SESSION",
		.handler = panthor_proxy_handle_open_session,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_CLOSE_SESSION_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_CLOSE_SESSION_RSP,
		.req_size = sizeof(struct panthor_vmshm_close_session_req),
		.name = "CLOSE_SESSION",
		.handler = panthor_proxy_handle_close_session,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_DEV_QUERY_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_DEV_QUERY_RSP,
		.req_size = sizeof(struct panthor_vmshm_dev_query_req),
		.name = "DEV_QUERY",
		.handler = panthor_proxy_handle_dev_query,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_VM_DESTROY_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_VM_DESTROY_RSP,
		.req_size = sizeof(struct panthor_vmshm_vm_destroy_req),
		.name = "VM_DESTROY",
		.handler = panthor_proxy_handle_vm_destroy,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_VM_SYNC_REQ,
		.req_size = sizeof(struct panthor_vmshm_vm_sync_req),
		.rsp_type = PANTHOR_VMSHM_MSG_VM_SYNC_RSP,
		.name = "VM_SYNC",
		.handler = panthor_proxy_handle_vm_sync,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_VM_BIND_GPA_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_VM_BIND_GPA_RSP,
		.req_size = sizeof(struct panthor_vmshm_vm_bind_gpa_req),
		.name = "VM_BIND_GPA",
		.handler = panthor_proxy_handle_vm_bind_gpa,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_GROUP_SUBMIT_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_GROUP_SUBMIT_RSP,
		.req_size = sizeof(struct panthor_vmshm_group_submit_req),
		.name = "GROUP_SUBMIT",
		.handler = panthor_proxy_handle_group_submit,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_VM_GET_STATE_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_VM_GET_STATE_RSP,
		.req_size = sizeof(struct panthor_vmshm_vm_get_state_req),
		.name = "VM_GET_STATE",
		.handler = panthor_proxy_handle_vm_get_state,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_BO_IMPORT_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_BO_IMPORT_RSP,
		.req_size = sizeof(struct panthor_vmshm_bo_import_req),
		.name = "BO_IMPORT",
		.handler = panthor_proxy_handle_bo_import,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_VM_IMPORT_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_VM_IMPORT_RSP,
		.req_size = sizeof(struct panthor_vmshm_vm_import_req),
		.name = "VM_IMPORT",
		.handler = panthor_proxy_handle_vm_import,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_BO_DESTROY_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_BO_DESTROY_RSP,
		.req_size = sizeof(struct panthor_vmshm_bo_destroy_req),
		.name = "BO_DESTROY",
		.handler = panthor_proxy_handle_bo_destroy,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_GROUP_CREATE_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_GROUP_CREATE_RSP,
		.req_size = sizeof(struct panthor_vmshm_group_create_req),
		.name = "GROUP_CREATE",
		.handler = panthor_proxy_handle_group_create,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_GROUP_DESTROY_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_GROUP_DESTROY_RSP,
		.req_size = sizeof(struct panthor_vmshm_group_destroy_req),
		.name = "GROUP_DESTROY",
		.handler = panthor_proxy_handle_group_destroy,
	},
	{
		.req_type = PANTHOR_VMSHM_MSG_RMM_TASK_REQ,
		.rsp_type = PANTHOR_VMSHM_MSG_RMM_TASK_RSP,
		.req_size = sizeof(struct panthor_vmshm_rmm_task_req),
		.name = "RMM_TASK",
		.handler = panthor_proxy_handle_rmm_task,
	},
};

static const struct panthor_proxy_msg_handler *
panthor_proxy_find_handler(u32 type)
{
	u32 i;

	for (i = 0; i < ARRAY_SIZE(panthor_proxy_handlers); i++) {
		if (panthor_proxy_handlers[i].req_type == type)
			return &panthor_proxy_handlers[i];
	}

	return NULL;
}

static u32
panthor_proxy_handler_index(const struct panthor_proxy_msg_handler *handler)
{
	return handler ? (u32)(handler - panthor_proxy_handlers) :
			 PANTHOR_PROXY_RPC_STATS_MAX;
}

static void panthor_proxy_rpc_stats_dump_snapshot(
	const struct panthor_proxy_rpc_stats *stats)
{
	u32 i;

	if (!stats)
		return;

	pr_notice("panthor-proxy: [MZH][PANTHOR_PROXY_RPC_STATS_SUMMARY] bad_rx=%llu unknown_type=%llu bad_len=%llu\n",
		stats->bad_rx, stats->unknown_type, stats->bad_len);
	if (stats->response_calls)
		pr_notice("panthor-proxy: [MZH][PANTHOR_PROXY_RESPONSE_STATS] calls=%llu errors=%llu total_ns=%llu avg_ns=%llu max_ns=%llu\n",
			stats->response_calls, stats->response_errors,
			stats->response_ns,
			div64_u64(stats->response_ns, stats->response_calls),
			stats->response_max_ns);

	for (i = 0; i < ARRAY_SIZE(panthor_proxy_handlers) &&
		    i < PANTHOR_PROXY_RPC_STATS_MAX;
	     i++) {
		const struct panthor_proxy_rpc_stat *stat = &stats->op[i];
		u64 avg_ns;

		if (!stat->calls)
			continue;

		avg_ns = div64_u64(stat->total_ns, stat->calls);
		pr_notice("panthor-proxy: [MZH][PANTHOR_PROXY_RPC_STATS] op=%s type=0x%x calls=%llu total_ns=%llu avg_ns=%llu max_ns=%llu\n",
			panthor_proxy_handlers[i].name,
			panthor_proxy_handlers[i].req_type, stat->calls,
			stat->total_ns, avg_ns, stat->max_ns);
	}
}

static int panthor_proxy_rx_handler(const struct vmshm_comm_rx *rx, void *priv)
{
	const struct panthor_proxy_msg_handler *handler;
	u64 start_ns = 0;

	if (!rx) {
		panthor_proxy_rpc_stats_record_bad_rx();
		return -EPROTO;
	}

	handler = panthor_proxy_find_handler(rx->type);
	if (!handler) {
		panthor_proxy_rpc_stats_record_unknown_type();
		return -ENOENT;
	}

	if (rx->len != handler->req_size) {
		panthor_proxy_rpc_stats_record_bad_len();
		return -EPROTO;
	}

	if (panthor_proxy_rpc_stats_is_enabled())
		start_ns = ktime_get_ns();
	handler->handler(rx->proxy_channel, rx, rx->payload);
	if (start_ns)
		panthor_proxy_rpc_stats_record_op(
			panthor_proxy_handler_index(handler),
			ktime_get_ns() - start_ns);

	return 0;
}

static int panthor_proxy_rpc_stats_set(const char *val,
				       const struct kernel_param *kp)
{
	struct panthor_proxy_rpc_stats snapshot = { 0 };
	unsigned long flags;
	bool enabled;
	bool dump = false;
	int ret;

	ret = kstrtobool(val, &enabled);
	if (ret)
		return ret;

	spin_lock_irqsave(&panthor_proxy_rpc_stats_lock, flags);
	if (enabled && !panthor_proxy_rpc_stats_enabled) {
		memset(&panthor_proxy_rpc_stats_data, 0,
		       sizeof(panthor_proxy_rpc_stats_data));
	} else if (!enabled && panthor_proxy_rpc_stats_enabled) {
		snapshot = panthor_proxy_rpc_stats_data;
		dump = true;
	}
	WRITE_ONCE(panthor_proxy_rpc_stats_enabled, enabled);
	spin_unlock_irqrestore(&panthor_proxy_rpc_stats_lock, flags);

	if (dump)
		panthor_proxy_rpc_stats_dump_snapshot(&snapshot);

	return 0;
}

static const struct kernel_param_ops panthor_proxy_rpc_stats_param_ops = {
	.set = panthor_proxy_rpc_stats_set,
	.get = param_get_bool,
};

module_param_cb(rpc_stats, &panthor_proxy_rpc_stats_param_ops,
		&panthor_proxy_rpc_stats_enabled, 0644);
MODULE_PARM_DESC(rpc_stats,
		 "Collect aggregated vmshm RPC handler latency stats");

static int __init panthor_proxy_init(void)
{
	int ret, i;

	for (i = 0; i < ARRAY_SIZE(panthor_proxy_handlers); i++) {
		ret = proxy_comm_vmshm_register_handler(
			panthor_proxy_handlers[i].req_type,
			panthor_proxy_rx_handler, NULL);
		if (ret) {
			pr_warn("panthor-proxy: handler %s register failed type=0x%x ret=%d\n",
				panthor_proxy_handlers[i].name,
				panthor_proxy_handlers[i].req_type, ret);
			goto err_unregister_handlers;
		}
	}

	pr_debug("panthor-proxy: vmshm handler registered\n");
	return 0;

err_unregister_handlers:
	while (--i >= 0)
		proxy_comm_vmshm_unregister_handler(
			panthor_proxy_handlers[i].req_type,
			panthor_proxy_rx_handler, NULL);

	return ret;
}

static void __exit panthor_proxy_exit(void)
{
	int i;

	for (i = ARRAY_SIZE(panthor_proxy_handlers) - 1; i >= 0; i--)
		proxy_comm_vmshm_unregister_handler(
			panthor_proxy_handlers[i].req_type,
			panthor_proxy_rx_handler, NULL);
	panthor_proxy_sessions_destroy_all();
}

module_init(panthor_proxy_init);
module_exit(panthor_proxy_exit);

MODULE_DESCRIPTION("Panthor proxy VM vmshm bridge");
MODULE_LICENSE("GPL and additional rights");
