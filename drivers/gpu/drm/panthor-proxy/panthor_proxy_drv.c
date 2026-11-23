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
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/vmshm_comm.h>
#include <linux/xarray.h>
#include <linux/workqueue.h>
#include <linux/panthor_vmshm.h>
#include <linux/realm_gpu.h>
#include <linux/realm_xshm.h>

#define PANTHOR_PROXY_SEND_RETRIES 1000
#define PANTHOR_PROXY_SEND_WAIT_US 1000
#define PANTHOR_PROXY_MAX_SESSIONS 64
#define PANTHOR_PROXY_MAX_SESSIONS_PER_CLIENT 8
#define PANTHOR_PROXY_MAX_VMS_PER_SESSION 32
#define PANTHOR_PROXY_MAX_BOS_PER_SESSION 4096
#define PANTHOR_PROXY_MAX_GROUPS_PER_SESSION 128
#define PANTHOR_PROXY_RPC_STATS_MAX 40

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
};

struct panthor_proxy_group {
	u32 client_group_handle;
	u32 client_vm_id;
	u32 proxy_vm_id;
	u64 private_group;
	u32 queue_count;
	bool irq_probed;
};

struct panthor_proxy_session {
	struct list_head node;
	u64 session_id;
	u32 owner_vmid;
	struct panthor_vmshm_session *real_session;
	struct proxy_comm_vmshm_channel *channel;
	struct mutex lock;
	struct xarray vms;
	struct xarray bos;
	struct xarray groups;
	unsigned long irq_group_cursor;
	u64 observer_requests, observer_rsi_calls, observer_samples, observer_ready;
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
static void panthor_proxy_irq_work(struct work_struct *work);
static DECLARE_DELAYED_WORK(panthor_proxy_irq_worker, panthor_proxy_irq_work);
static bool panthor_proxy_irq_stopping;
static bool panthor_proxy_irq_probe;
static bool observer_batch;
module_param(observer_batch, bool, 0444);
MODULE_PARM_DESC(observer_batch, "Group up to four checked advisory GPU samples per RSI entry");
static u64 panthor_proxy_irq_cursor;
module_param_named(irq_probe, panthor_proxy_irq_probe, bool, 0400);
MODULE_PARM_DESC(
	irq_probe,
	"Run fixed rejected-event-statement probes on the first observed event");

static void panthor_proxy_irq_kick(void)
{
	if (!READ_ONCE(panthor_proxy_irq_stopping))
		schedule_delayed_work(&panthor_proxy_irq_worker,
				      msecs_to_jiffies(2));
}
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

	pr_info("panthor-proxy: [MZH][PANTHOR_PROXY_RPC_STATS_SNAPSHOT] reason=%s\n",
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
	struct panthor_proxy_vm *vm;
	unsigned long i;
	u32 leftover_bos = 0, leftover_vms = 0, leftover_groups = 0;
	u32 owner_vmid;

	if (!session)
		return;
	owner_vmid = session->owner_vmid;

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
		pr_info("panthor-proxy: SESSION_RELEASE session=%llu leftover_bos=%u leftover_vms=%u leftover_groups=%u\n",
			session->session_id, leftover_bos, leftover_vms,
			leftover_groups);
	if (session->observer_requests)
		pr_info("panthor-proxy: OBSERVER_BATCH enabled=%u requests=%llu rsi_calls=%llu samples=%llu ready=%llu\n",
			observer_batch, session->observer_requests,
			session->observer_rsi_calls, session->observer_samples,
			session->observer_ready);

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

static void panthor_proxy_irq_work(struct work_struct *work)
{
	struct panthor_proxy_session *batch[8], *session;
	unsigned int count = 0;
	bool sessions_remain;
	(void)work;
	mutex_lock(&panthor_proxy_sessions_lock);
	sessions_remain = !list_empty(&panthor_proxy_sessions);
	list_for_each_entry(session, &panthor_proxy_sessions, node) {
		if (count == ARRAY_SIZE(batch))
			break;
		if (session->session_id <= panthor_proxy_irq_cursor ||
		    READ_ONCE(session->closing) ||
		    !refcount_inc_not_zero(&session->refcnt))
			continue;
		batch[count++] = session;
	}
	panthor_proxy_irq_cursor = count ? batch[count - 1]->session_id : 0;
	mutex_unlock(&panthor_proxy_sessions_lock);
	for (unsigned int i = 0; i < count; i++) {
		struct panthor_proxy_group *group;
		unsigned long index;
		unsigned long visited = 0;
		unsigned int budget = 8;
		bool exhausted = false;
		session = batch[i];
		mutex_lock(&session->lock);
		if (READ_ONCE(session->closing))
			goto unlock;
		xa_for_each(&session->groups, index, group) {
			struct realm_gpu_call event = {
				.operation = REALM_GPU_GROUP_IRQ_PEEK,
				.handle = group->private_group,
				.args = { proxy_comm_vmshm_channel_rmm_channel(
					session->channel) }
			};
			int ret;
			if (visited++ < session->irq_group_cursor)
				continue;
			if (!budget--) {
				exhausted = true;
				break;
			}
			if (!group->private_group || !event.args[0])
				continue;
			ret = realm_gpu_private_call(&event);
			if (ret || event.status == 1) {
				continue;
			}
			if (event.status)
				continue;
			struct realm_gpu_call claim = {
				.operation = REALM_GPU_GROUP_IRQ_CLAIM,
				.handle = group->private_group,
				.args = { event.args[0], event.result[0],
					  event.result[1],
					  (event.result[2] &
					   REALM_GPU_IRQ_EVENT_FAULT) ?
						  REALM_GPU_IRQ_FAULT :
						  REALM_GPU_IRQ_PROGRESS,
					  event.result[3] }
			};
			if (READ_ONCE(panthor_proxy_irq_probe) &&
			    !group->irq_probed) {
				struct realm_gpu_call bad = claim;
				bad.args[1]++;
				if (realm_gpu_private_call(&bad) ||
				    (bad.status != 1 && bad.status != 2))
					goto probe_failed;
				bad = claim;
				bad.args[2]++;
				if (realm_gpu_private_call(&bad) ||
				    (bad.status != 1 && bad.status != 2))
					goto probe_failed;
				bad = claim;
				bad.args[4]++;
				if (realm_gpu_private_call(&bad) ||
				    (bad.status != 1 && bad.status != 2))
					goto probe_failed;
			}
			if (realm_gpu_private_call(&claim) || claim.status)
				continue;
			if (READ_ONCE(panthor_proxy_irq_probe) &&
			    !group->irq_probed) {
				struct realm_gpu_call replay = claim;
				if (realm_gpu_private_call(&replay) ||
				    (replay.status != 1 && replay.status != 2))
					goto probe_failed;
				group->irq_probed = true;
				pr_info("GPU_IRQ_PROXY_STATEMENT=PASS future/binding/device/replay rejected legitimate_claim accepted source=%lu\n",
					(unsigned long)(event.result[2] & 7));
			}
			continue;
probe_failed:
			pr_err("GPU_IRQ_PROXY_STATEMENT=FAIL\n");
		}
		session->irq_group_cursor = exhausted ? visited - 1 : 0;
unlock:
		mutex_unlock(&session->lock);
		panthor_proxy_session_put(session);
	}
	if (sessions_remain)
		panthor_proxy_irq_kick();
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
	ret = panthor_vmshm_vm_create_private(
		session->real_session, &args,
		proxy_comm_vmshm_channel_rmm_channel(session->channel),
		private_context);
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
	ret = panthor_proxy_session_translate_vm_locked(
		session, req->client_exclusive_vm_id, &args.exclusive_vm_id);
	if (ret)
		goto err_unlock;
	ret = panthor_vmshm_bo_import_private(
		session->real_session, &args,
		proxy_comm_vmshm_channel_rmm_channel(session->channel),
		private_handle);
	if (ret)
		goto err_unlock;
	ret = xa_alloc(&session->bos, &client_bo_handle, bo,
		       XA_LIMIT(1, PANTHOR_PROXY_MAX_BOS_PER_SESSION),
		       GFP_KERNEL);
	if (ret)
		goto err_destroy_proxy_bo;

	bo->client_bo_handle = client_bo_handle;
	bo->proxy_bo_handle = args.handle;
	rsp->client_bo_handle = client_bo_handle;
	rsp->proxy_bo_handle = args.handle;
	rsp->size = args.size;
	mutex_unlock(&session->lock);
	return 0;

err_destroy_proxy_bo:
	panthor_vmshm_bo_destroy(session->real_session, args.handle);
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
	int ret;

	if (!session || !client_bo_handle)
		return -EINVAL;

	mutex_lock(&session->lock);
	bo = xa_erase(&session->bos, client_bo_handle);
	if (!bo) {
		mutex_unlock(&session->lock);
		return -EINVAL;
	}

	ret = panthor_vmshm_bo_destroy(session->real_session,
				       bo->proxy_bo_handle);
	if (proxy_bo_handle)
		*proxy_bo_handle = bo->proxy_bo_handle;
	mutex_unlock(&session->lock);

	kfree(bo);
	return ret;
}

static int panthor_proxy_session_group_create(
	struct panthor_proxy_session *session,
	const struct panthor_vmshm_group_create_req *req,
	struct panthor_vmshm_group_create_rsp *rsp)
{
	struct panthor_proxy_group *group, *existing;
	struct realm_gpu_call validate;
	struct panthor_proxy_vm *vm;
	u32 client_group_handle;
	unsigned long index;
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
	validate = (struct realm_gpu_call){
		.operation = REALM_GPU_GROUP_VALIDATE,
		.handle = req->private_group,
		.args = { proxy_comm_vmshm_channel_rmm_channel(session->channel),
			  vm->private_context, req->queue_count },
	};

	xa_for_each(&session->groups, index, existing) {
		if (existing->private_group == req->private_group) {
			ret = -EEXIST;
			goto err_unlock;
		}
	}
	ret = realm_gpu_private_call_checked(&validate);
	if (ret)
		goto err_unlock;
	for (u32 i = 0; i < req->queue_count; i++) {
		validate.args[3] = i + 1;
		validate.args[4] = ((u64)req->queues[i].priority << 32) |
				   req->queues[i].ringbuf_size;
		ret = realm_gpu_private_call_checked(&validate);
		if (ret)
			goto err_unlock;
	}
	/* No native allocation, CPU mapping or hardware queue publication.
	 * The Client owns the RMM reservation and its typed destruction.
	 */
	group->private_group = req->private_group;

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
	rsp->proxy_group_handle = 0;
	rsp->proxy_vm_id = vm->proxy_vm_id;
	panthor_proxy_irq_kick();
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
	struct realm_gpu_call check = {
		.operation = REALM_GPU_SERVICE_MAPPING_VERSION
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
	check.handle = vm->private_context;
	check.args[0] = proxy_comm_vmshm_channel_rmm_channel(channel);
	ret = realm_gpu_private_call_checked(&check);
	if (ret)
		goto out;
	if (check.result[0] < req->mapping_version || check.result[1] ||
	    check.result[2] || check.result[3]) {
		ret = -ESTALE;
		goto out;
	}
	vm->last_sync = *req;
	vm->sync_pending = true;
	ret = panthor_vmshm_vm_bind(session->real_session, vm->proxy_vm_id, &op,
				    req->mapping_version);
	if (ret)
		goto out;
	vm->sync_pending = false;
	vm->sync_sequence = req->sequence;
	vm->mapping_version = req->mapping_version;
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

static bool
panthor_proxy_rmm_task_control_available(const struct realm_gpu_call *gpu)
{
	u64 required =
		REALM_GPU_CAP_TASK_BATCH | REALM_GPU_CAP_TASK_PREPARE |
		REALM_GPU_CAP_TASK_READY | REALM_GPU_CAP_TASK_START |
		REALM_GPU_CAP_TASK_QUIESCE | REALM_GPU_CAP_TASK_COMPLETE |
		REALM_GPU_CAP_TASK_RETURN | REALM_GPU_CAP_TASK_RETIRE |
		REALM_GPU_CAP_TASK_READY_LAUNCH | REALM_GPU_CAP_IRQ_SECURITY;

	return !gpu->status && gpu->result[0] == REALM_GPU_ABI &&
	       (gpu->result[1] & required) == required;
}

static void
panthor_proxy_handle_open_session(struct proxy_comm_vmshm_channel *channel,
				  const struct vmshm_comm_rx *rx,
				  const void *payload)
{
	const struct panthor_vmshm_open_session_req *req = payload;
	struct panthor_vmshm_open_session_rsp rsp = { 0 };
	struct realm_gpu_call gpu = { .operation = REALM_GPU_VERSION };
	u32 owner_vmid = proxy_comm_vmshm_channel_client_vmid(channel);
	int ret;

	if (req->version != PANTHOR_VMSHM_ABI_VERSION || req->flags ||
	    !owner_vmid) {
		rsp.ret = -EINVAL;
		goto out_send;
	}

	if (proxy_comm_vmshm_channel_rmm_channel(channel) &&
	    !realm_gpu_private_call(&gpu) && !gpu.status &&
	    gpu.result[0] == REALM_GPU_ABI &&
	    (gpu.result[1] &
	     (REALM_GPU_CAP_REGISTRATION | REALM_GPU_CAP_PAGE_TABLES |
	      REALM_GPU_CAP_SERVICE_MAPPING | REALM_GPU_CAP_MAPPING_AUTH |
	      REALM_GPU_CAP_CONTROL_HANDOFF | REALM_GPU_CAP_PT_INSTALL |
	      REALM_GPU_CAP_GROUP_MEMORY | REALM_GPU_CAP_GROUP_VALIDATION |
	      REALM_GPU_CAP_GROUP_RINGS)) ==
		    (REALM_GPU_CAP_REGISTRATION | REALM_GPU_CAP_PAGE_TABLES |
		     REALM_GPU_CAP_SERVICE_MAPPING |
		     REALM_GPU_CAP_MAPPING_AUTH |
		     REALM_GPU_CAP_CONTROL_HANDOFF | REALM_GPU_CAP_PT_INSTALL |
		     REALM_GPU_CAP_GROUP_MEMORY |
		     REALM_GPU_CAP_GROUP_VALIDATION |
		     REALM_GPU_CAP_GROUP_RINGS))
		rsp.feature_bits |= PANTHOR_VMSHM_FEATURE_RMM_MEMORY;
	if ((rsp.feature_bits & PANTHOR_VMSHM_FEATURE_RMM_MEMORY) &&
	    panthor_proxy_rmm_task_control_available(&gpu))
		rsp.feature_bits |= PANTHOR_VMSHM_FEATURE_RMM_TASK_CONTROL |
				    PANTHOR_VMSHM_FEATURE_RMM_TASK_READY_LAUNCH;
	if ((rsp.feature_bits & PANTHOR_VMSHM_FEATURE_RMM_TASK_READY_LAUNCH) &&
	    (gpu.result[1] & REALM_GPU_CAP_TASK_DISPATCH))
		rsp.feature_bits |= PANTHOR_VMSHM_FEATURE_RMM_TASK_DISPATCH;
	if ((rsp.feature_bits & PANTHOR_VMSHM_FEATURE_RMM_TASK_DISPATCH) &&
	    (gpu.result[1] & REALM_GPU_CAP_TASK_DISPATCH_LIVE))
		rsp.feature_bits |=
			PANTHOR_VMSHM_FEATURE_RMM_TASK_DISPATCH_LIVE;
	if ((rsp.feature_bits & PANTHOR_VMSHM_FEATURE_RMM_TASK_DISPATCH) &&
	    (gpu.result[1] & REALM_GPU_CAP_TASK_OBSERVER))
		rsp.feature_bits |= PANTHOR_VMSHM_FEATURE_RMM_TASK_OBSERVER;
	if ((rsp.feature_bits & PANTHOR_VMSHM_FEATURE_RMM_MEMORY) &&
	    (gpu.result[1] & REALM_GPU_CAP_MAP_TRANSACTION))
		rsp.feature_bits |= PANTHOR_VMSHM_FEATURE_RMM_DIRECT_MAP;
	if (!(rsp.feature_bits & PANTHOR_VMSHM_FEATURE_RMM_MEMORY) ||
	    !(rsp.feature_bits & PANTHOR_VMSHM_FEATURE_RMM_DIRECT_MAP) ||
	    !(rsp.feature_bits & PANTHOR_VMSHM_FEATURE_RMM_TASK_DISPATCH)) {
		rsp.ret = -EOPNOTSUPP;
		goto out_send;
	}
	ret = panthor_proxy_session_create(channel, owner_vmid,
					   &rsp.session_id);
	if (ret)
		rsp.ret = ret;
	else
		pr_info("panthor-proxy: OPEN_SESSION session=%llu owner_vmid=%u\n",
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
		pr_info("panthor-proxy: CLOSE_SESSION session=%llu\n",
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
		pr_info("panthor-proxy: DEV_QUERY session=%llu type=%u size=%u data=%u\n",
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
		pr_info("panthor-proxy: VM_DESTROY session=%llu client_vm=%u proxy_vm=%u\n",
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

	pr_info("panthor-proxy: VM_GET_STATE session=%llu client_vm=%u proxy_vm=%u state=%u ret=%d\n",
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
		pr_info("panthor-proxy: BO_DESTROY session=%llu client_bo=%u proxy_bo=%u\n",
			req->session_id, req->client_bo_handle,
			rsp.proxy_bo_handle);
	else
		pr_info("panthor-proxy: BO_DESTROY session=%llu client_bo=%u ret=%d\n",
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

	pr_info("panthor-proxy: GROUP_CREATE session=%llu client_group=%u proxy_group=%u client_vm=%u proxy_vm=%u queues=%u ret=%d\n",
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
	pr_info("panthor-proxy: GROUP_DESTROY session=%llu client_group=%u proxy_group=%u ret=%d\n",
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
		const u64 deadline = ktime_get_ns() + 200000ULL;
		u32 remaining = 64U;

		session->observer_requests++;
		while (remaining) {
			u32 samples = observer_batch ? min(remaining, 4U) : 1U;

			call.args[1] = observer_batch ? samples : 0U;
			session->observer_rsi_calls++;
			ret = realm_gpu_private_call_checked(&call);
			if (ret)
				goto out;
			if (call.result[0] > 1U ||
			    call.result[1] >= group->queue_count ||
			    call.result[2] >= remaining ||
			    remaining - call.result[2] > samples || call.result[3]) {
				ret = -EPROTO;
				goto out;
			}
			session->observer_samples += remaining - call.result[2];
			remaining = call.result[2];
			expected = call.result[0];
			if (expected || !remaining || ktime_get_ns() >= deadline)
				break;
			cpu_relax();
		}
		session->observer_ready += expected;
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

static const struct panthor_proxy_msg_handler panthor_proxy_handlers[] = {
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

	pr_info("panthor-proxy: [MZH][PANTHOR_PROXY_RPC_STATS_SUMMARY] bad_rx=%llu unknown_type=%llu bad_len=%llu\n",
		stats->bad_rx, stats->unknown_type, stats->bad_len);
	if (stats->response_calls)
		pr_info("panthor-proxy: [MZH][PANTHOR_PROXY_RESPONSE_STATS] calls=%llu errors=%llu total_ns=%llu avg_ns=%llu max_ns=%llu\n",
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
		pr_info("panthor-proxy: [MZH][PANTHOR_PROXY_RPC_STATS] op=%s type=0x%x calls=%llu total_ns=%llu avg_ns=%llu max_ns=%llu\n",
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
	WRITE_ONCE(panthor_proxy_irq_stopping, false);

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

	pr_info("panthor-proxy: vmshm handler registered\n");
	return 0;

err_unregister_handlers:
	WRITE_ONCE(panthor_proxy_irq_stopping, true);
	cancel_delayed_work_sync(&panthor_proxy_irq_worker);
	while (--i >= 0)
		proxy_comm_vmshm_unregister_handler(
			panthor_proxy_handlers[i].req_type,
			panthor_proxy_rx_handler, NULL);

	return ret;
}

static void __exit panthor_proxy_exit(void)
{
	int i;
	WRITE_ONCE(panthor_proxy_irq_stopping, true);
	cancel_delayed_work_sync(&panthor_proxy_irq_worker);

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
