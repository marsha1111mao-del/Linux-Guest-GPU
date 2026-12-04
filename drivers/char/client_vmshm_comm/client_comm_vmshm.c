// SPDX-License-Identifier: GPL-2.0
/*
 * client_comm_vmshm - RMM-authorized Realm queue transport.
 * Pool binding supplies authenticated channel identity and mapped queue pages.
 * Notifications use RMM IRQ subscription; queue data is validated privately.
 * The character device only holds a lifetime reference for unbind checks.
 */

#include <linux/cdev.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/log2.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/panthor_vmshm.h>
#include <linux/platform_device.h>
#include <linux/refcount.h>
#include <linux/realm_xshm.h>
#include <linux/opencca_hvc.h>
#include <asm/rsi.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/vmshm_comm.h>
#include <linux/vmshm_comm_protocol.h>
#include <linux/workqueue.h>

#define CLIENT_COMM_VMSHM_NAME "client_comm_vmshm"
#define CLIENT_COMM_VMSHM_RPC_MIN_TIMEOUT_MS 100
#define CLIENT_COMM_VMSHM_RPC_DEFAULT_TIMEOUT_MS 10000
#define CLIENT_COMM_VMSHM_RPC_MAX_TIMEOUT_MS 60000
#define CLIENT_COMM_VMSHM_PERF_RTT_ITERS 1000
#define CLIENT_COMM_VMSHM_PERF_BURST_ITERS 1024
#define CLIENT_COMM_VMSHM_PERF_BURST_DEPTH 64
#define CLIENT_COMM_VMSHM_RPC_STATS_MAX 64
#define CLIENT_COMM_VMSHM_RX_WORK_BUDGET 256

struct client_comm_vmshm_dev {
	void *base;
	struct proxy_comm_vmshm_header *hdr;
	/* Validated, private geometry and locally owned ring progress. */
	struct proxy_comm_vmshm_queue_object queues[PROXY_COMM_VMSHM_MAX_QUEUES];
	u32 tx_avail[PROXY_COMM_VMSHM_MAX_QUEUES];
	u32 tx_used[PROXY_COMM_VMSHM_MAX_QUEUES];
	u32 rx_used[PROXY_COMM_VMSHM_MAX_QUEUES];
	phys_addr_t gpa;
	resource_size_t size;
	u32 client_vmid;
	bool irq_notify;
	struct work_struct rx_work;
	atomic64_t irq_last_ns;
	u64 irq_work_samples;
	u64 irq_work_min_ns;
	u64 irq_work_total_ns;
	u64 irq_work_max_ns;
	spinlock_t waiters_lock;
	struct list_head waiters;
	dev_t devt;
	struct cdev cdev;
	struct class *class;
	struct device *dev;
	struct mutex lock;
	struct mutex rpc_lock;
	struct mutex poll_lock;
	u64 realm_poll_attempts;
	u64 realm_poll_completed;
	atomic64_t realm_sleep_arms;
	refcount_t users;
	struct device *owner;
	bool quiescing;
	const struct realm_xshm_transport *realm;
	atomic64_t next_seq;
};

struct client_comm_vmshm_waiter {
	struct list_head node;
	struct completion done;
	u64 seq;
	u32 rsp_type;
	void *rsp_payload;
	u32 rsp_payload_capacity;
	struct vmshm_comm_rx rsp_rx;
	int status;
};

struct client_comm_vmshm_rpc_stat {
	bool valid;
	u32 req_type;
	u64 calls;
	u64 errors;
	u64 timeouts;
	u64 total_ns;
	u64 total_max_ns;
	u64 lock_wait_ns;
	u64 lock_wait_max_ns;
	u64 send_ns;
	u64 send_max_ns;
	u64 wait_ns;
	u64 wait_max_ns;
	u64 poll_recv_ns;
	u64 poll_recv_max_ns;
	u64 poll_sleeps;
	u64 queue_ns;
	u64 notify_ns;
	u64 reply_poll_ns;
	u64 arm_ns;
	u64 completion_wait_ns;
};

struct client_comm_vmshm_rpc_sample {
	u32 req_type;
	int ret;
	u64 total_ns;
	u64 lock_wait_ns;
	u64 send_ns;
	u64 wait_ns;
	u64 poll_recv_ns;
	u64 poll_sleeps;
	u64 queue_ns;
	u64 notify_ns;
	u64 reply_poll_ns;
	u64 arm_ns;
	u64 completion_wait_ns;
};

static struct client_comm_vmshm_dev client_comm_vmshm_dev = {
	.lock = __MUTEX_INITIALIZER(client_comm_vmshm_dev.lock),
	.rpc_lock = __MUTEX_INITIALIZER(client_comm_vmshm_dev.rpc_lock),
};
static DEFINE_SPINLOCK(client_comm_vmshm_rpc_stats_lock);
static bool client_comm_vmshm_rpc_stats_enabled;
static struct client_comm_vmshm_rpc_stat
	client_comm_vmshm_rpc_stats[CLIENT_COMM_VMSHM_RPC_STATS_MAX];
static unsigned int client_comm_vmshm_rpc_timeout_ms =
	CLIENT_COMM_VMSHM_RPC_DEFAULT_TIMEOUT_MS;

static bool client_comm_vmshm_rpc_stats_is_enabled(void)
{
	return READ_ONCE(client_comm_vmshm_rpc_stats_enabled);
}

static const char *client_comm_vmshm_req_name(u32 type)
{
	switch (type) {
	case VMSHM_COMM_SELFTEST_HELLO_REQ:
		return "SELFTEST_HELLO";
	case VMSHM_COMM_PERF_NOOP_REQ:
		return "PERF_NOOP";
	case VMSHM_COMM_PERF_REPORT_REQ:
		return "PERF_REPORT";
	case PANTHOR_VMSHM_MSG_OPEN_SESSION_REQ:
		return "OPEN_SESSION";
	case PANTHOR_VMSHM_MSG_CLOSE_SESSION_REQ:
		return "CLOSE_SESSION";
	case PANTHOR_VMSHM_MSG_DEV_QUERY_REQ:
		return "DEV_QUERY";
	case PANTHOR_VMSHM_MSG_VM_IMPORT_REQ:
		return "VM_IMPORT";
	case PANTHOR_VMSHM_MSG_VM_DESTROY_REQ:
		return "VM_DESTROY";
	case PANTHOR_VMSHM_MSG_VM_SYNC_REQ:
		return "VM_SYNC";
	case PANTHOR_VMSHM_MSG_VM_GET_STATE_REQ:
		return "VM_GET_STATE";
	case PANTHOR_VMSHM_MSG_BO_IMPORT_REQ:
		return "BO_IMPORT";
	case PANTHOR_VMSHM_MSG_BO_DESTROY_REQ:
		return "BO_DESTROY";
	case PANTHOR_VMSHM_MSG_GROUP_CREATE_REQ:
		return "GROUP_CREATE";
	case PANTHOR_VMSHM_MSG_GROUP_DESTROY_REQ:
		return "GROUP_DESTROY";
	case PANTHOR_VMSHM_MSG_RMM_TASK_REQ:
		return "RMM_TASK";
	default:
		return "UNKNOWN";
	}
}

static void client_comm_vmshm_rpc_stats_record(
	const struct client_comm_vmshm_rpc_sample *sample)
{
	struct client_comm_vmshm_rpc_stat *stat = NULL;
	unsigned long flags;
	u32 i;

	if (!sample || !client_comm_vmshm_rpc_stats_is_enabled())
		return;

	spin_lock_irqsave(&client_comm_vmshm_rpc_stats_lock, flags);
	for (i = 0; i < ARRAY_SIZE(client_comm_vmshm_rpc_stats); i++) {
		if (client_comm_vmshm_rpc_stats[i].valid &&
		    client_comm_vmshm_rpc_stats[i].req_type ==
			    sample->req_type) {
			stat = &client_comm_vmshm_rpc_stats[i];
			break;
		}
	}
	if (!stat) {
		for (i = 0; i < ARRAY_SIZE(client_comm_vmshm_rpc_stats); i++) {
			if (!client_comm_vmshm_rpc_stats[i].valid) {
				stat = &client_comm_vmshm_rpc_stats[i];
				memset(stat, 0, sizeof(*stat));
				stat->valid = true;
				stat->req_type = sample->req_type;
				break;
			}
		}
	}
	if (stat) {
		stat->calls++;
		if (sample->ret)
			stat->errors++;
		if (sample->ret == -ETIMEDOUT)
			stat->timeouts++;
		stat->total_ns += sample->total_ns;
		if (sample->total_ns > stat->total_max_ns)
			stat->total_max_ns = sample->total_ns;
		stat->lock_wait_ns += sample->lock_wait_ns;
		if (sample->lock_wait_ns > stat->lock_wait_max_ns)
			stat->lock_wait_max_ns = sample->lock_wait_ns;
		stat->send_ns += sample->send_ns;
		if (sample->send_ns > stat->send_max_ns)
			stat->send_max_ns = sample->send_ns;
		stat->wait_ns += sample->wait_ns;
		if (sample->wait_ns > stat->wait_max_ns)
			stat->wait_max_ns = sample->wait_ns;
		stat->poll_recv_ns += sample->poll_recv_ns;
		if (sample->poll_recv_ns > stat->poll_recv_max_ns)
			stat->poll_recv_max_ns = sample->poll_recv_ns;
		stat->poll_sleeps += sample->poll_sleeps;
		stat->queue_ns += sample->queue_ns;
		stat->notify_ns += sample->notify_ns;
		stat->reply_poll_ns += sample->reply_poll_ns;
		stat->arm_ns += sample->arm_ns;
		stat->completion_wait_ns += sample->completion_wait_ns;
	}
	spin_unlock_irqrestore(&client_comm_vmshm_rpc_stats_lock, flags);
}

static void client_comm_vmshm_rpc_stats_dump_snapshot(
	const struct client_comm_vmshm_rpc_stat *snapshot, u32 count,
	const char *reason)
{
	u32 i;

	pr_info("client_comm_vmshm: [MZH][CLIENT_COMM_RPC_STATS_SNAPSHOT] reason=%s entries=%u\n",
		reason ? reason : "unspecified", count);

	for (i = 0; i < count; i++) {
		const struct client_comm_vmshm_rpc_stat *stat = &snapshot[i];
		u64 avg_total, avg_lock, avg_send, avg_wait, avg_poll_recv;

		if (!stat->valid || !stat->calls)
			continue;

		avg_total = div64_u64(stat->total_ns, stat->calls);
		avg_lock = div64_u64(stat->lock_wait_ns, stat->calls);
		avg_send = div64_u64(stat->send_ns, stat->calls);
		avg_wait = div64_u64(stat->wait_ns, stat->calls);
		avg_poll_recv = div64_u64(stat->poll_recv_ns, stat->calls);

		pr_info("client_comm_vmshm: [MZH][CLIENT_COMM_RPC_STATS] op=%s type=0x%x calls=%llu errors=%llu timeouts=%llu total_ns=%llu avg_ns=%llu max_ns=%llu lock_wait_avg_ns=%llu lock_wait_max_ns=%llu send_avg_ns=%llu send_max_ns=%llu wait_avg_ns=%llu wait_max_ns=%llu poll_recv_avg_ns=%llu poll_recv_max_ns=%llu poll_sleeps=%llu queue_avg_ns=%llu notify_avg_ns=%llu reply_poll_avg_ns=%llu arm_avg_ns=%llu completion_wait_avg_ns=%llu\n",
			client_comm_vmshm_req_name(stat->req_type),
			stat->req_type, stat->calls, stat->errors,
			stat->timeouts, stat->total_ns, avg_total,
			stat->total_max_ns, avg_lock, stat->lock_wait_max_ns,
			avg_send, stat->send_max_ns, avg_wait,
			stat->wait_max_ns, avg_poll_recv,
			stat->poll_recv_max_ns, stat->poll_sleeps,
			div64_u64(stat->queue_ns, stat->calls),
			div64_u64(stat->notify_ns, stat->calls),
			div64_u64(stat->reply_poll_ns, stat->calls),
			div64_u64(stat->arm_ns, stat->calls),
			div64_u64(stat->completion_wait_ns, stat->calls));
	}
}

static void
client_comm_vmshm_rpc_stats_dump_current_if_enabled(const char *reason)
{
	struct client_comm_vmshm_rpc_stat *snapshot = NULL;
	unsigned long flags;
	bool enabled;

	spin_lock_irqsave(&client_comm_vmshm_rpc_stats_lock, flags);
	enabled = client_comm_vmshm_rpc_stats_enabled;
	if (enabled)
		snapshot = kmemdup(client_comm_vmshm_rpc_stats,
				   sizeof(client_comm_vmshm_rpc_stats),
				   GFP_ATOMIC);
	spin_unlock_irqrestore(&client_comm_vmshm_rpc_stats_lock, flags);

	if (!enabled || !snapshot)
		return;

	client_comm_vmshm_rpc_stats_dump_snapshot(
		snapshot, CLIENT_COMM_VMSHM_RPC_STATS_MAX, reason);
	kfree(snapshot);
}

static int client_comm_vmshm_rpc_stats_set(const char *val,
					   const struct kernel_param *kp)
{
	struct client_comm_vmshm_rpc_stat *snapshot = NULL;
	unsigned long flags;
	bool enabled;
	bool dump = false;
	int ret;

	ret = kstrtobool(val, &enabled);
	if (ret)
		return ret;

	spin_lock_irqsave(&client_comm_vmshm_rpc_stats_lock, flags);
	if (enabled && !client_comm_vmshm_rpc_stats_enabled) {
		memset(client_comm_vmshm_rpc_stats, 0,
		       sizeof(client_comm_vmshm_rpc_stats));
	} else if (!enabled && client_comm_vmshm_rpc_stats_enabled) {
		snapshot = kmemdup(client_comm_vmshm_rpc_stats,
				   sizeof(client_comm_vmshm_rpc_stats),
				   GFP_ATOMIC);
		dump = true;
	}
	WRITE_ONCE(client_comm_vmshm_rpc_stats_enabled, enabled);
	spin_unlock_irqrestore(&client_comm_vmshm_rpc_stats_lock, flags);

	if (dump && snapshot) {
		client_comm_vmshm_rpc_stats_dump_snapshot(
			snapshot, CLIENT_COMM_VMSHM_RPC_STATS_MAX, "disabled");
		kfree(snapshot);
	}

	return 0;
}

static const struct kernel_param_ops client_comm_vmshm_rpc_stats_param_ops = {
	.set = client_comm_vmshm_rpc_stats_set,
	.get = param_get_bool,
};

module_param_cb(rpc_stats, &client_comm_vmshm_rpc_stats_param_ops,
		&client_comm_vmshm_rpc_stats_enabled, 0644);
MODULE_PARM_DESC(rpc_stats,
		 "Collect aggregated client-side vmshm RPC latency stats");

/* Experiment: IRQ replies are matched by seq/type under waiters_lock.
 * Queue publication still holds d->lock. Keep polling RPCs serialized since
 * their caller consumes replies directly and could discard another reply.
 */
static bool client_comm_vmshm_concurrent_rpc;
static unsigned int client_comm_vmshm_realm_poll_us;
module_param_named(realm_poll_us, client_comm_vmshm_realm_poll_us, uint, 0444);
MODULE_PARM_DESC(
	realm_poll_us,
	"Bounded Realm RPC caller response polling, 0 disables, max 1000 us");
static atomic_t client_comm_vmshm_rpc_active = ATOMIC_INIT(0);
static atomic_t client_comm_vmshm_rpc_peak = ATOMIC_INIT(0);
module_param_named(concurrent_rpc, client_comm_vmshm_concurrent_rpc, bool,
		   0400);
MODULE_PARM_DESC(
	concurrent_rpc,
	"Allow concurrent in-flight IRQ RPCs (experimental, default off)");

static int
client_comm_vmshm_rpc_timeout_param_set(const char *val,
					const struct kernel_param *kp)
{
	unsigned int timeout_ms = client_comm_vmshm_rpc_timeout_ms;
	int ret;

	ret = kstrtouint(val, 0, &timeout_ms);
	if (ret)
		return ret;

	if (timeout_ms < CLIENT_COMM_VMSHM_RPC_MIN_TIMEOUT_MS)
		timeout_ms = CLIENT_COMM_VMSHM_RPC_MIN_TIMEOUT_MS;
	if (timeout_ms > CLIENT_COMM_VMSHM_RPC_MAX_TIMEOUT_MS)
		timeout_ms = CLIENT_COMM_VMSHM_RPC_MAX_TIMEOUT_MS;

	WRITE_ONCE(client_comm_vmshm_rpc_timeout_ms, timeout_ms);
	return 0;
}

static int
client_comm_vmshm_rpc_timeout_param_get(char *buffer,
					const struct kernel_param *kp)
{
	return sprintf(buffer, "%u\n",
		       READ_ONCE(client_comm_vmshm_rpc_timeout_ms));
}

static const struct kernel_param_ops client_comm_vmshm_rpc_timeout_param_ops = {
	.set = client_comm_vmshm_rpc_timeout_param_set,
	.get = client_comm_vmshm_rpc_timeout_param_get,
};

module_param_cb(rpc_timeout_ms, &client_comm_vmshm_rpc_timeout_param_ops,
		&client_comm_vmshm_rpc_timeout_ms, 0644);
MODULE_PARM_DESC(
	rpc_timeout_ms,
	"Client vmshm RPC response timeout in milliseconds (100..60000)");

static unsigned int client_comm_vmshm_rpc_timeout(void)
{
	return READ_ONCE(client_comm_vmshm_rpc_timeout_ms);
}

static void client_comm_vmshm_rx_work(struct work_struct *work);

static bool client_comm_vmshm_range_valid(struct client_comm_vmshm_dev *d,
					  u32 offset, u32 size)
{
	if (offset > d->size)
		return false;

	return size <= d->size - offset;
}

static void *client_comm_vmshm_ptr(struct client_comm_vmshm_dev *d, u32 offset,
				   u32 size)
{
	if (!client_comm_vmshm_range_valid(d, offset, size))
		return NULL;

	return (void *)((u8 *)d->base + offset);
}

static struct proxy_comm_vmshm_queue_object *
client_comm_vmshm_queue_obj(struct client_comm_vmshm_dev *d, u32 queue_id)
{
	if (queue_id >= PROXY_COMM_VMSHM_MAX_QUEUES ||
	    d->queues[queue_id].magic != PROXY_COMM_VMSHM_QUEUE_MAGIC)
		return NULL;
	return &d->queues[queue_id];
}

static struct proxy_comm_vmshm_desc *
client_comm_vmshm_descs(struct client_comm_vmshm_dev *d,
			struct proxy_comm_vmshm_queue_object *q)
{
	return client_comm_vmshm_ptr(
		d, q->desc_off,
		q->queue_size * sizeof(struct proxy_comm_vmshm_desc));
}

static struct proxy_comm_vmshm_avail_ring *
client_comm_vmshm_avail(struct client_comm_vmshm_dev *d,
			struct proxy_comm_vmshm_queue_object *q)
{
	u32 size = sizeof(struct proxy_comm_vmshm_avail_ring) +
		   q->queue_size * sizeof(u16);

	return client_comm_vmshm_ptr(d, q->avail_off, size);
}

static struct proxy_comm_vmshm_used_ring *
client_comm_vmshm_used(struct client_comm_vmshm_dev *d,
		       struct proxy_comm_vmshm_queue_object *q)
{
	u32 size = sizeof(struct proxy_comm_vmshm_used_ring) +
		   q->queue_size * sizeof(struct proxy_comm_vmshm_used_elem);

	return client_comm_vmshm_ptr(d, q->used_off, size);
}

static int client_comm_vmshm_validate_layout(struct client_comm_vmshm_dev *d)
{
	struct proxy_comm_vmshm_header snapshot, *h = &snapshot;
	u32 table_size, i;

	if (d->size < sizeof(snapshot))
		return -EINVAL;
	memcpy(h, d->hdr, sizeof(*h));
	barrier();
	if (h->magic != PROXY_COMM_VMSHM_MAGIC ||
	    h->version != PROXY_COMM_VMSHM_VERSION ||
	    h->header_size != sizeof(*h) ||
	    h->queue_count != PROXY_COMM_VMSHM_MAX_QUEUES ||
	    h->total_size > d->size || h->object_count > h->object_capacity ||
	    h->object_capacity > PROXY_COMM_VMSHM_MAX_OBJECTS)
		return -EINVAL;
	table_size =
		h->object_capacity * sizeof(struct proxy_comm_vmshm_object);
	if (!client_comm_vmshm_range_valid(d, h->object_table_off,
					   table_size) ||
	    !client_comm_vmshm_range_valid(d, h->heap_base_off, h->heap_size))
		return -EINVAL;
	for (i = 0; i < PROXY_COMM_VMSHM_MAX_QUEUES; i++) {
		struct proxy_comm_vmshm_queue_object *q = &d->queues[i];
		void *shared = client_comm_vmshm_ptr(d, h->queues[i].queue_off,
						     sizeof(*q));

		if (!shared)
			return -EINVAL;
		memcpy(q, shared, sizeof(*q));
		barrier();
		if (q->magic != PROXY_COMM_VMSHM_QUEUE_MAGIC ||
		    q->queue_id != i || q->direction != i ||
		    q->queue_size != PROXY_COMM_VMSHM_QUEUE_SIZE ||
		    q->queue_mask != PROXY_COMM_VMSHM_QUEUE_SIZE - 1 ||
		    q->msg_size != PROXY_COMM_VMSHM_MSG_SIZE ||
		    !IS_ALIGNED(q->desc_off, 8) ||
		    !IS_ALIGNED(q->avail_off, 4) ||
		    !IS_ALIGNED(q->used_off, 4) ||
		    !IS_ALIGNED(q->msg_pool_off, 8) ||
		    !client_comm_vmshm_descs(d, q) ||
		    !client_comm_vmshm_avail(d, q) ||
		    !client_comm_vmshm_used(d, q) ||
		    !client_comm_vmshm_ptr(d, q->msg_pool_off,
					   q->queue_size * q->msg_size))
			return -EINVAL;
		if (smp_load_acquire(&client_comm_vmshm_avail(d, q)->idx) !=
			    0 ||
		    smp_load_acquire(&client_comm_vmshm_used(d, q)->idx) != 0)
			return -EBUSY;
	}
	return 0;
}

static int client_comm_vmshm_attach_layout(struct client_comm_vmshm_dev *d)
{
	struct proxy_comm_vmshm_header *h = d->base;
	u32 magic;
	int i, ret;

	if (d->size > U32_MAX)
		return -EOVERFLOW;

	d->hdr = h;
	memset(d->tx_avail, 0, sizeof(d->tx_avail));
	memset(d->tx_used, 0, sizeof(d->tx_used));
	memset(d->rx_used, 0, sizeof(d->rx_used));
	for (i = 0; i < PROXY_COMM_VMSHM_INIT_RETRIES; i++) {
		magic = smp_load_acquire(&h->magic);
		if (magic == PROXY_COMM_VMSHM_MAGIC) {
			ret = client_comm_vmshm_validate_layout(d);
			if (ret)
				return ret;

			smp_wmb();
			h->status[PROXY_COMM_VMSHM_ROLE_CLIENT] =
				PROXY_COMM_VMSHM_STATUS_READY;
			return 0;
		}

		if (magic == PROXY_COMM_VMSHM_INIT_MAGIC || !magic) {
			usleep_range(PROXY_COMM_VMSHM_INIT_WAIT_US,
				     PROXY_COMM_VMSHM_INIT_WAIT_US * 2);
			continue;
		}

		return -EINVAL;
	}

	return -ETIMEDOUT;
}

static int client_comm_vmshm_queue_send(struct client_comm_vmshm_dev *d,
					u32 queue_id,
					const struct vmshm_comm_tx *tx)
{
	struct proxy_comm_vmshm_queue_object *q;
	struct proxy_comm_vmshm_desc *descs, *desc;
	struct proxy_comm_vmshm_avail_ring *avail;
	struct proxy_comm_vmshm_used_ring *used;
	struct proxy_comm_vmshm_msg *msg;
	u32 avail_idx, used_idx, ring_idx, desc_id, msg_off, msg_len;

	if (!tx)
		return -EINVAL;

	q = client_comm_vmshm_queue_obj(d, queue_id);
	if (!q)
		return -EINVAL;
	if (tx->len > q->msg_size - sizeof(*msg))
		return -EMSGSIZE;
	if (tx->len && !tx->payload)
		return -EINVAL;

	descs = client_comm_vmshm_descs(d, q);
	avail = client_comm_vmshm_avail(d, q);
	used = client_comm_vmshm_used(d, q);
	if (!descs || !avail || !used)
		return -EINVAL;

	avail_idx = d->tx_avail[queue_id];
	used_idx = d->tx_used[queue_id];
	if (avail_idx - used_idx >= q->queue_size) {
		u32 consumed = smp_load_acquire(&used->idx);

		if (consumed - used_idx > avail_idx - used_idx)
			return -EPROTO;
		d->tx_used[queue_id] = consumed;
		if (avail_idx - consumed >= q->queue_size)
			return -EAGAIN;
	}

	ring_idx = avail_idx & q->queue_mask;
	desc_id = ring_idx;
	msg_off = q->msg_pool_off + desc_id * q->msg_size;
	msg = client_comm_vmshm_ptr(d, msg_off, q->msg_size);
	if (!msg)
		return -EINVAL;

	memset(msg, 0, sizeof(*msg));
	msg->type = tx->type;
	msg->flags = tx->flags;
	msg->len = tx->len;
	msg->seq = tx->seq;
	msg->reply_to = tx->reply_to;
	msg->status = tx->status;
	if (tx->len)
		memcpy(msg->payload, tx->payload, tx->len);

	msg_len = sizeof(*msg) + tx->len;
	desc = &descs[desc_id];
	desc->msg_off = msg_off;
	desc->msg_capacity = q->msg_size;
	desc->msg_len = msg_len;
	desc->flags = 0;
	desc->seq = tx->seq;

	smp_wmb();
	WRITE_ONCE(avail->ring[ring_idx], desc_id);
	d->tx_avail[queue_id] = avail_idx + 1;
	smp_store_release(&avail->idx, avail_idx + 1);
	return 0;
}

static int client_comm_vmshm_queue_recv(struct client_comm_vmshm_dev *d,
					u32 queue_id, struct vmshm_comm_rx *rx)
{
	struct proxy_comm_vmshm_queue_object *q;
	struct proxy_comm_vmshm_desc *descs, descriptor, *desc = &descriptor;
	struct proxy_comm_vmshm_avail_ring *avail;
	struct proxy_comm_vmshm_used_ring *used;
	u8 snapshot[PROXY_COMM_VMSHM_MSG_SIZE] __aligned(8);
	struct proxy_comm_vmshm_msg *msg = (void *)snapshot;
	void *shared;
	u32 avail_idx, used_idx, ring_idx, desc_id, expected_msg_off;
	int ret = -EINVAL;

	if (!rx)
		return -EINVAL;
	rx->len = 0;

	q = client_comm_vmshm_queue_obj(d, queue_id);
	if (!q)
		return -EINVAL;

	descs = client_comm_vmshm_descs(d, q);
	avail = client_comm_vmshm_avail(d, q);
	used = client_comm_vmshm_used(d, q);
	if (!descs || !avail || !used)
		return -EINVAL;

	used_idx = d->rx_used[queue_id];
	avail_idx = smp_load_acquire(&avail->idx);
	if (used_idx == avail_idx)
		return -ENOENT;
	if (avail_idx - used_idx > q->queue_size)
		return -EPROTO;

	ring_idx = used_idx & q->queue_mask;
	desc_id = READ_ONCE(avail->ring[ring_idx]);
	if (desc_id >= q->queue_size)
		goto out_used;

	memcpy(desc, &descs[desc_id], sizeof(*desc));
	barrier();

	expected_msg_off = q->msg_pool_off + desc_id * q->msg_size;
	if (desc->msg_off != expected_msg_off ||
	    desc->msg_capacity != q->msg_size || desc->msg_len < sizeof(*msg) ||
	    desc->msg_len > q->msg_size)
		goto out_used;

	shared = client_comm_vmshm_ptr(d, expected_msg_off, sizeof(snapshot));
	if (!shared)
		goto out_used;
	memcpy(snapshot, shared, desc->msg_len);
	barrier();

	if (msg->len > q->msg_size - sizeof(*msg) ||
	    sizeof(*msg) + msg->len != desc->msg_len)
		goto out_used;

	if (msg->len) {
		if (!rx->payload || msg->len > rx->payload_capacity) {
			ret = -EMSGSIZE;
			goto out_used;
		}
		memcpy(rx->payload, msg->payload, msg->len);
	}

	rx->type = msg->type;
	rx->flags = msg->flags;
	rx->len = msg->len;
	rx->seq = msg->seq;
	rx->reply_to = msg->reply_to;
	rx->status = msg->status;
	ret = 0;

out_used:
	used->ring[ring_idx].desc_id = desc_id;
	used->ring[ring_idx].status = ret;
	used->ring[ring_idx].len = ret ? 0 : desc->msg_len;
	d->rx_used[queue_id] = used_idx + 1;
	smp_store_release(&used->idx, used_idx + 1);
	return ret;
}

static bool client_comm_vmshm_ready_locked(struct client_comm_vmshm_dev *d)
{
	struct proxy_comm_vmshm_header *h = d->hdr;

	return !READ_ONCE(d->quiescing) && d->base && h &&
	       READ_ONCE(h->magic) == PROXY_COMM_VMSHM_MAGIC &&
	       READ_ONCE(h->status[PROXY_COMM_VMSHM_ROLE_CLIENT]) ==
		       PROXY_COMM_VMSHM_STATUS_READY;
}

/* A consumer holds this from before opening its remote session until its
 * last local file/VMA and remote resources have been released. */
bool client_comm_vmshm_get(void)
{
	struct client_comm_vmshm_dev *d = &client_comm_vmshm_dev;
	bool ready;

	mutex_lock(&d->lock);
	ready = client_comm_vmshm_ready_locked(d);
	if (ready)
		refcount_inc(&d->users);
	mutex_unlock(&d->lock);
	return ready;
}
EXPORT_SYMBOL_GPL(client_comm_vmshm_get);

void client_comm_vmshm_put(void)
{
	refcount_dec(&client_comm_vmshm_dev.users);
}
EXPORT_SYMBOL_GPL(client_comm_vmshm_put);

int client_comm_vmshm_quiesce(struct device *dev)
{
	struct client_comm_vmshm_dev *d = &client_comm_vmshm_dev;
	int ret = 0;

	/* RPCs take rpc_lock before the ring lock. Keep the same ordering. */
	mutex_lock(&d->rpc_lock);
	mutex_lock(&d->lock);
	if (d->owner != dev || !d->base)
		ret = -ENODEV;
	else if (refcount_read(&d->users) != 1)
		ret = -EBUSY;
	else
		WRITE_ONCE(d->quiescing, true);
	mutex_unlock(&d->lock);
	mutex_unlock(&d->rpc_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(client_comm_vmshm_quiesce);

static void
client_comm_vmshm_record_irq_work_latency(struct client_comm_vmshm_dev *d)
{
	u64 irq_ns = (u64)atomic64_xchg(&d->irq_last_ns, 0);
	u64 delta;

	if (!irq_ns)
		return;

	delta = ktime_get_ns() - irq_ns;
	if (!d->irq_work_samples || delta < d->irq_work_min_ns)
		d->irq_work_min_ns = delta;
	if (delta > d->irq_work_max_ns)
		d->irq_work_max_ns = delta;
	d->irq_work_total_ns += delta;
	d->irq_work_samples++;
}

static void client_comm_vmshm_kick_proxy(struct client_comm_vmshm_dev *d,
					 const struct vmshm_comm_tx *tx)
{
	d->realm->notify(d->realm->channel, tx->type, tx->seq);
}

static bool client_comm_vmshm_ready(void)
{
	return client_comm_vmshm_ready_locked(&client_comm_vmshm_dev);
}

u32 client_comm_vmshm_client_vmid(void)
{
	return client_comm_vmshm_dev.client_vmid;
}
EXPORT_SYMBOL_GPL(client_comm_vmshm_client_vmid);

u64 client_comm_vmshm_rmm_channel(void)
{
	struct client_comm_vmshm_dev *d = &client_comm_vmshm_dev;
	u64 id = 0;

	mutex_lock(&d->lock);
	if (d->realm && !d->quiescing)
		id = d->realm->channel;
	mutex_unlock(&d->lock);
	return id;
}
EXPORT_SYMBOL_GPL(client_comm_vmshm_rmm_channel);

static int
client_comm_vmshm_send_to_proxy(const struct vmshm_comm_tx *tx,
				struct client_comm_vmshm_rpc_sample *sample)
{
	struct client_comm_vmshm_dev *d = &client_comm_vmshm_dev;
	u64 start_ns;
	int ret;

	mutex_lock(&d->lock);
	if (!client_comm_vmshm_ready_locked(d)) {
		ret = -ENODEV;
		goto out_unlock;
	}

	start_ns = sample ? ktime_get_ns() : 0;
	ret = client_comm_vmshm_queue_send(
		d, PROXY_COMM_VMSHM_Q_CLIENT_TO_PROXY, tx);
	if (sample)
		sample->queue_ns += ktime_get_ns() - start_ns;
	if (!ret) {
		start_ns = sample ? ktime_get_ns() : 0;
		client_comm_vmshm_kick_proxy(d, tx);
		if (sample)
			sample->notify_ns += ktime_get_ns() - start_ns;
	}

out_unlock:
	mutex_unlock(&d->lock);
	return ret;
}

static int client_comm_vmshm_recv_from_proxy(struct vmshm_comm_rx *rx)
{
	struct client_comm_vmshm_dev *d = &client_comm_vmshm_dev;
	int ret;

	mutex_lock(&d->lock);
	if (!client_comm_vmshm_ready_locked(d)) {
		ret = -ENODEV;
		goto out_unlock;
	}

	ret = client_comm_vmshm_queue_recv(
		d, PROXY_COMM_VMSHM_Q_PROXY_TO_CLIENT, rx);

out_unlock:
	mutex_unlock(&d->lock);
	return ret;
}

/* Queue removal is serialized by d->lock; each dispatcher owns a private
 * snapshot. Reply delivery/removal and stack waiter lifetime use waiters_lock.
 */
static int client_comm_vmshm_dispatch_response(struct client_comm_vmshm_dev *d)
{
	u8 payload[PROXY_COMM_VMSHM_MSG_SIZE -
		   sizeof(struct proxy_comm_vmshm_msg)] = {};
	struct vmshm_comm_rx rx = {
		.payload = payload,
		.payload_capacity = sizeof(payload),
	};
	struct client_comm_vmshm_waiter *waiter;
	int ret = client_comm_vmshm_recv_from_proxy(&rx);

	if (ret)
		return ret;
	if (unlikely(!rx.reply_to))
		return -EPROTO;

	spin_lock(&d->waiters_lock);
	list_for_each_entry(waiter, &d->waiters, node) {
		if (waiter->seq == rx.reply_to && waiter->rsp_type == rx.type)
			goto found_waiter;
	}
	waiter = NULL;

found_waiter:
	if (waiter) {
		if (rx.len > waiter->rsp_payload_capacity) {
			waiter->status = -EMSGSIZE;
		} else {
			if (rx.len)
				memcpy(waiter->rsp_payload, payload, rx.len);
			waiter->rsp_rx = rx;
			waiter->rsp_rx.payload = waiter->rsp_payload;
			waiter->rsp_rx.payload_capacity =
				waiter->rsp_payload_capacity;
			waiter->status = 0;
		}
		list_del_init(&waiter->node);
		complete(&waiter->done);
	}
	spin_unlock(&d->waiters_lock);

	if (!waiter)
		pr_info_ratelimited(
			"client_comm_vmshm: dropping unexpected rsp type=0x%x reply_to=%llu status=%d len=%u\n",
			rx.type, rx.reply_to, rx.status, rx.len);
	return 0;
}

static void client_comm_vmshm_rx_work(struct work_struct *work)
{
	struct client_comm_vmshm_dev *d =
		container_of(work, struct client_comm_vmshm_dev, rx_work);
	bool rechecked = false;
	unsigned int budget = CLIENT_COMM_VMSHM_RX_WORK_BUDGET;
	int ret;

	client_comm_vmshm_record_irq_work_latency(d);
	for (;;) {
		if (!budget--) {
			schedule_work(&d->rx_work);
			break;
		}
		ret = client_comm_vmshm_dispatch_response(d);
		if (ret == -ENOENT && d->realm && d->irq_notify && !rechecked) {
			ret = d->realm->arm(d->realm->channel);
			if (ret < 0)
				break;
			rechecked = ret == 1;
			continue;
		}
		if (ret == -ENOENT || ret == -ENODEV)
			break;
		rechecked = false;
		if (ret) {
			pr_warn_ratelimited(
				"client_comm_vmshm: IRQ recv failed (%d)\n",
				ret);
			break;
		}
	}
}

/* RPC callers retain the channel reference across this window. Only one
 * caller owns the hint. IRQ work can dispatch concurrently through the same
 * queue and waiter locks; it never changes the polling owner's hint.
 */
static void
client_comm_vmshm_poll_response(struct client_comm_vmshm_dev *d,
				struct client_comm_vmshm_waiter *waiter)
{
	unsigned int budget =
		min(READ_ONCE(client_comm_vmshm_realm_poll_us), 1000U);
	struct proxy_comm_vmshm_used_ring *used = NULL;
	u64 deadline;
	int ret;

	if (!budget || !d->realm || !d->irq_notify ||
	    completion_done(&waiter->done) || !mutex_trylock(&d->poll_lock))
		return;

	mutex_lock(&d->lock);
	if (client_comm_vmshm_ready_locked(d)) {
		struct proxy_comm_vmshm_queue_object *q =
			client_comm_vmshm_queue_obj(
				d, PROXY_COMM_VMSHM_Q_PROXY_TO_CLIENT);

		if (q)
			used = client_comm_vmshm_used(d, q);
		if (used) {
			WRITE_ONCE(used->flags,
				   PROXY_COMM_VMSHM_USED_NO_NOTIFY);
			smp_mb();
		}
	}
	mutex_unlock(&d->lock);
	if (!used)
		goto out_unlock;

	d->realm_poll_attempts++;
	deadline = ktime_get_ns() + budget * NSEC_PER_USEC;
	while (!completion_done(&waiter->done) && !need_resched() &&
	       ktime_get_ns() < deadline) {
		ret = client_comm_vmshm_dispatch_response(d);
		if (ret && ret != -ENOENT)
			break;
		if (ret == -ENOENT)
			cpu_relax();
	}

	/* Restore notifications and acquire-recheck even when our reply is done.
	 * The caller arms the trusted event only if it still needs to sleep.
	 * Other waiting callers independently arm before sleeping; their replies
	 * can also be dispatched here through the shared waiter lock.
	 */
	WRITE_ONCE(used->flags, 0);
	smp_mb();
	do {
		ret = client_comm_vmshm_dispatch_response(d);
	} while (!ret);
	if (completion_done(&waiter->done))
		d->realm_poll_completed++;
out_unlock:
	mutex_unlock(&d->poll_lock);
}

/* A completed RPC needs no further wakeup. Every incomplete caller must
 * ARM and then acquire-recheck before sleeping, including callers that could
 * not take poll_lock. Never infer our completion from another waiter's reply.
 */
static void
client_comm_vmshm_prepare_response_wait(struct client_comm_vmshm_dev *d,
					struct client_comm_vmshm_waiter *waiter)
{
	int ret;

	if (!READ_ONCE(client_comm_vmshm_realm_poll_us) || !d->realm ||
	    !d->irq_notify || completion_done(&waiter->done))
		return;

	atomic64_inc(&d->realm_sleep_arms);
	if (d->realm->arm(d->realm->channel) >= 0) {
		do {
			ret = client_comm_vmshm_dispatch_response(d);
		} while (!ret);
	}
}

static ATOMIC_NOTIFIER_HEAD(client_comm_rx_notifiers);

int client_comm_vmshm_register_rx(struct notifier_block *notifier)
{
	return atomic_notifier_chain_register(&client_comm_rx_notifiers, notifier);
}
EXPORT_SYMBOL_GPL(client_comm_vmshm_register_rx);

int client_comm_vmshm_unregister_rx(struct notifier_block *notifier)
{
	return atomic_notifier_chain_unregister(&client_comm_rx_notifiers, notifier);
}
EXPORT_SYMBOL_GPL(client_comm_vmshm_unregister_rx);

static void client_comm_vmshm_receive(void *data)
{
	struct client_comm_vmshm_dev *d = data;

	atomic64_set(&d->irq_last_ns, ktime_get_ns());
	schedule_work(&d->rx_work);
	atomic_notifier_call_chain(&client_comm_rx_notifiers, 0, NULL);
}

/* This local policy does not alter wire flags, identity or response parsing.
 * Only the new typed advisory wait can sleep without the ordinary reply poll.
 */
static bool client_comm_vmshm_event_wait(u32 type, u32 flags,
					 const void *payload, u32 bytes,
					 u32 reply_type, u32 reply_capacity)
{
	struct panthor_vmshm_rmm_task_req request;

	if (type != PANTHOR_VMSHM_MSG_RMM_TASK_REQ || flags != 0U ||
	    payload == NULL || bytes != sizeof(request) ||
	    reply_type != PANTHOR_VMSHM_MSG_RMM_TASK_RSP ||
	    reply_capacity != sizeof(struct panthor_vmshm_rmm_task_rsp))
		return false;
	memcpy(&request, payload, sizeof(request));
	return request.action == PANTHOR_VMSHM_RMM_TASK_WAIT_HINT;
}

int client_comm_vmshm_call(u32 req_type, u32 req_flags, const void *req_payload,
			   u32 req_len, u32 rsp_type, void *rsp_payload,
			   u32 rsp_payload_capacity,
			   struct vmshm_comm_rx *rsp_rx)
{
	struct client_comm_vmshm_dev *d = &client_comm_vmshm_dev;
	struct vmshm_comm_tx tx = {
		.type = req_type,
		.flags = req_flags,
		.payload = req_payload,
		.len = req_len,
	};
	u64 seq;
	int ret;
	unsigned int timeout_ms;
	bool stats_enabled = client_comm_vmshm_rpc_stats_is_enabled();
	bool serialize = !client_comm_vmshm_concurrent_rpc;
	u64 total_start_ns = 0, lock_start_ns = 0, send_start_ns;
	u64 wait_start_ns, phase_start_ns;
	struct client_comm_vmshm_rpc_sample sample = {
		.req_type = req_type,
	};
	bool track_concurrency = stats_enabled && !serialize;
	bool event_wait = client_comm_vmshm_event_wait(req_type, req_flags,
						       req_payload, req_len,
						       rsp_type,
						       rsp_payload_capacity);

	if (req_len && !req_payload)
		return -EINVAL;
	if (rsp_payload_capacity && !rsp_payload)
		return -EINVAL;

	if (stats_enabled) {
		total_start_ns = ktime_get_ns();
		lock_start_ns = total_start_ns;
	}
	if (serialize) {
		mutex_lock(&d->rpc_lock);
		if (stats_enabled)
			sample.lock_wait_ns = ktime_get_ns() - lock_start_ns;
	}
	if (track_concurrency) {
		int active = atomic_inc_return(&client_comm_vmshm_rpc_active);
		int peak = atomic_read(&client_comm_vmshm_rpc_peak);

		while (active > peak) {
			int old = atomic_cmpxchg(&client_comm_vmshm_rpc_peak,
						 peak, active);

			if (old == peak)
				break;
			peak = old;
		}
	}
	if (!client_comm_vmshm_ready()) {
		ret = -ENODEV;
		goto out_unlock;
	}

	seq = (u64)atomic64_inc_return(&d->next_seq);
	if (unlikely(!seq)) {
		seq = (u64)atomic64_inc_return(&d->next_seq);
		if (unlikely(!seq)) {
			ret = -EOVERFLOW;
			goto out_unlock;
		}
	}
	tx.seq = seq;
	timeout_ms = event_wait ? 20U : client_comm_vmshm_rpc_timeout();

	{
		struct client_comm_vmshm_waiter waiter = {
			.seq = seq,
			.rsp_type = rsp_type,
			.rsp_payload = rsp_payload,
			.rsp_payload_capacity = rsp_payload_capacity,
			.status = -ETIMEDOUT,
		};
		unsigned long timeout, expires;

		INIT_LIST_HEAD(&waiter.node);
		init_completion(&waiter.done);
		if (rsp_payload && rsp_payload_capacity)
			memset(rsp_payload, 0, rsp_payload_capacity);

		spin_lock(&d->waiters_lock);
		list_add_tail(&waiter.node, &d->waiters);
		spin_unlock(&d->waiters_lock);

		send_start_ns = stats_enabled ? ktime_get_ns() : 0;
		ret = client_comm_vmshm_send_to_proxy(
			&tx, stats_enabled ? &sample : NULL);
		if (stats_enabled)
			sample.send_ns += ktime_get_ns() - send_start_ns;
		if (ret) {
			spin_lock(&d->waiters_lock);
			if (!list_empty(&waiter.node))
				list_del_init(&waiter.node);
			spin_unlock(&d->waiters_lock);
			goto out_unlock;
		}

		timeout = msecs_to_jiffies(timeout_ms);
		expires = jiffies + timeout;
		wait_start_ns = stats_enabled ? ktime_get_ns() : 0;
		if (!event_wait)
			client_comm_vmshm_poll_response(d, &waiter);
		if (stats_enabled) {
			phase_start_ns = ktime_get_ns();
			sample.reply_poll_ns += phase_start_ns - wait_start_ns;
		}
		client_comm_vmshm_prepare_response_wait(d, &waiter);
		if (stats_enabled)
			sample.arm_ns += ktime_get_ns() - phase_start_ns;
		timeout = time_before(jiffies, expires) ? expires - jiffies : 0;
		phase_start_ns = stats_enabled ? ktime_get_ns() : 0;
		timeout = wait_for_completion_timeout(&waiter.done, timeout);
		if (stats_enabled)
			sample.completion_wait_ns +=
				ktime_get_ns() - phase_start_ns;
		if (!timeout) {
			bool completed;

			if (stats_enabled)
				sample.wait_ns +=
					ktime_get_ns() - wait_start_ns;
			spin_lock(&d->waiters_lock);
			completed = list_empty(&waiter.node);
			if (!list_empty(&waiter.node))
				list_del_init(&waiter.node);
			spin_unlock(&d->waiters_lock);

			ret = completed ? waiter.status : -ETIMEDOUT;
			if (ret == -ETIMEDOUT)
				pr_warn_ratelimited(
					"client_comm_vmshm: RPC timeout op=%s req_type=0x%x seq=%llu timeout_ms=%u\n",
					client_comm_vmshm_req_name(req_type),
					req_type, seq, timeout_ms);
			if (!ret && rsp_rx)
				*rsp_rx = waiter.rsp_rx;
			goto out_unlock;
		}
		if (stats_enabled)
			sample.wait_ns += ktime_get_ns() - wait_start_ns;

		ret = waiter.status;
		if (!ret && rsp_rx)
			*rsp_rx = waiter.rsp_rx;
		goto out_unlock;
	}

out_unlock:
	if (serialize)
		mutex_unlock(&d->rpc_lock);
	if (track_concurrency)
		atomic_dec(&client_comm_vmshm_rpc_active);
	if (stats_enabled) {
		sample.ret = ret;
		sample.total_ns = ktime_get_ns() - total_start_ns;
		client_comm_vmshm_rpc_stats_record(&sample);
		if (req_type == PANTHOR_VMSHM_MSG_CLOSE_SESSION_REQ)
			client_comm_vmshm_rpc_stats_dump_current_if_enabled(
				"panthor-close-session");
		if (track_concurrency &&
		    req_type == PANTHOR_VMSHM_MSG_CLOSE_SESSION_REQ)
			pr_info("client_comm_vmshm: RPC_CONCURRENCY peak=%d\n",
				atomic_read(&client_comm_vmshm_rpc_peak));
	}
	return ret;
}
EXPORT_SYMBOL_GPL(client_comm_vmshm_call);

#ifdef CONFIG_CLIENT_VMSHM_COMM_HELLO_SELFTEST
static int client_comm_vmshm_hello_selftest_run(void)
{
	static const char hello[] = VMSHM_COMM_SELFTEST_HELLO_PAYLOAD;
	char ack[sizeof(VMSHM_COMM_SELFTEST_ACK_PAYLOAD)];
	struct vmshm_comm_rx rx;
	int ret;

	memset(ack, 0, sizeof(ack));
	ret = client_comm_vmshm_call(VMSHM_COMM_SELFTEST_HELLO_REQ, 0, hello,
				     sizeof(hello),
				     VMSHM_COMM_SELFTEST_HELLO_RSP, ack,
				     sizeof(ack), &rx);
	if (ret) {
		pr_warn("client_comm_vmshm: hello selftest request failed (%d)\n",
			ret);
		return ret;
	}

	if (rx.len != sizeof(ack) ||
	    memcmp(ack, VMSHM_COMM_SELFTEST_ACK_PAYLOAD, sizeof(ack))) {
		pr_warn("client_comm_vmshm: hello selftest got bad ACK\n");
		return -EPROTO;
	}

	pr_info("client_comm_vmshm: hello selftest sent %s and got %s\n", hello,
		ack);
	return 0;
}
#else
static int client_comm_vmshm_hello_selftest_run(void)
{
	return 0;
}
#endif

#ifdef CONFIG_CLIENT_VMSHM_COMM_PERF_SELFTEST
static int client_comm_vmshm_perf_noop_rtt(void)
{
	u64 min_ns = U64_MAX, max_ns = 0, total_ns = 0, elapsed_ns;
	u32 iters = CLIENT_COMM_VMSHM_PERF_RTT_ITERS;
	int ret, i;

	for (i = 0; i < iters; i++) {
		u64 start_ns = ktime_get_ns();

		ret = client_comm_vmshm_call(VMSHM_COMM_PERF_NOOP_REQ, 0, NULL,
					     0, VMSHM_COMM_PERF_NOOP_RSP, NULL,
					     0, NULL);
		if (ret) {
			pr_warn("client_comm_vmshm: perf noop_rtt failed iter=%d ret=%d\n",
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

	pr_info("client_comm_vmshm: perf noop_rtt iters=%u min_ns=%llu avg_ns=%llu max_ns=%llu total_ns=%llu\n",
		iters, min_ns, div64_u64(total_ns, iters), max_ns, total_ns);
	return 0;
}

static void
client_comm_vmshm_perf_waiter_remove(struct client_comm_vmshm_dev *d,
				     struct client_comm_vmshm_waiter *waiter)
{
	spin_lock(&d->waiters_lock);
	if (!list_empty(&waiter->node))
		list_del_init(&waiter->node);
	spin_unlock(&d->waiters_lock);
}

static int client_comm_vmshm_perf_burst_batch(struct client_comm_vmshm_dev *d,
					      unsigned int depth)
{
	struct client_comm_vmshm_waiter *waiters;
	struct vmshm_comm_tx tx = {
		.type = VMSHM_COMM_PERF_NOOP_REQ,
	};
	unsigned long timeout;
	unsigned int i, added = 0;
	int ret = 0;

	if (depth > CLIENT_COMM_VMSHM_PERF_BURST_DEPTH)
		return -EINVAL;

	waiters = kcalloc(depth, sizeof(*waiters), GFP_KERNEL);
	if (!waiters)
		return -ENOMEM;

	for (i = 0; i < depth; i++) {
		INIT_LIST_HEAD(&waiters[i].node);
		init_completion(&waiters[i].done);
		waiters[i].seq = (u64)atomic64_inc_return(&d->next_seq);
		waiters[i].rsp_type = VMSHM_COMM_PERF_NOOP_RSP;
		waiters[i].status = -ETIMEDOUT;

		spin_lock(&d->waiters_lock);
		list_add_tail(&waiters[i].node, &d->waiters);
		spin_unlock(&d->waiters_lock);
		added++;

		tx.seq = waiters[i].seq;
		ret = client_comm_vmshm_send_to_proxy(&tx);
		if (ret)
			goto out_remove;
	}

	timeout = msecs_to_jiffies(client_comm_vmshm_rpc_timeout());
	for (i = 0; i < depth; i++) {
		if (!wait_for_completion_timeout(&waiters[i].done, timeout)) {
			ret = -ETIMEDOUT;
			goto out_remove;
		}
		if (waiters[i].status) {
			ret = waiters[i].status;
			goto out_remove;
		}
	}

out_remove:
	for (i = 0; i < added; i++)
		client_comm_vmshm_perf_waiter_remove(d, &waiters[i]);
	kfree(waiters);
	return ret;
}

static int client_comm_vmshm_perf_burst(void)
{
	struct client_comm_vmshm_dev *d = &client_comm_vmshm_dev;
	u32 iters = CLIENT_COMM_VMSHM_PERF_BURST_ITERS;
	u32 depth = CLIENT_COMM_VMSHM_PERF_BURST_DEPTH;
	u64 start_ns, elapsed_ns, rpc_per_sec;
	u32 done = 0;
	int ret;

	start_ns = ktime_get_ns();
	while (done < iters) {
		u32 batch = min_t(u32, depth, iters - done);

		ret = client_comm_vmshm_perf_burst_batch(d, batch);
		if (ret) {
			pr_warn("client_comm_vmshm: perf burst failed done=%u ret=%d\n",
				done, ret);
			return ret;
		}
		done += batch;
	}
	elapsed_ns = ktime_get_ns() - start_ns;
	rpc_per_sec = elapsed_ns ?
			      div64_u64((u64)iters * NSEC_PER_SEC, elapsed_ns) :
			      0;

	pr_info("client_comm_vmshm: perf burst iters=%u depth=%u elapsed_ns=%llu rpc_per_sec=%llu\n",
		iters, depth, elapsed_ns, rpc_per_sec);
	return 0;
}

static void client_comm_vmshm_perf_print_irq_report(void)
{
	struct client_comm_vmshm_dev *d = &client_comm_vmshm_dev;
	u64 avg_ns = 0;

	if (d->irq_work_samples)
		avg_ns = div64_u64(d->irq_work_total_ns, d->irq_work_samples);

	pr_info("client_comm_vmshm: perf irq_to_work samples=%llu min_ns=%llu avg_ns=%llu max_ns=%llu\n",
		d->irq_work_samples, d->irq_work_min_ns, avg_ns,
		d->irq_work_max_ns);
}

static int client_comm_vmshm_perf_fetch_proxy_report(void)
{
	struct vmshm_comm_perf_report report;
	struct vmshm_comm_rx rx;
	int ret;

	memset(&report, 0, sizeof(report));
	ret = client_comm_vmshm_call(VMSHM_COMM_PERF_REPORT_REQ, 0, NULL, 0,
				     VMSHM_COMM_PERF_REPORT_RSP, &report,
				     sizeof(report), &rx);
	if (ret) {
		pr_warn("client_comm_vmshm: perf proxy report failed (%d)\n",
			ret);
		return ret;
	}
	if (rx.len != sizeof(report))
		return -EPROTO;

	pr_info("client_comm_vmshm: perf proxy_report noop_count=%llu irq_to_work_samples=%llu min_ns=%llu avg_ns=%llu max_ns=%llu\n",
		report.noop_count, report.irq_to_work_samples,
		report.irq_to_work_min_ns, report.irq_to_work_avg_ns,
		report.irq_to_work_max_ns);
	return 0;
}

static int client_comm_vmshm_perf_selftest_run(void)
{
	int ret;

	ret = client_comm_vmshm_perf_noop_rtt();
	if (ret)
		return ret;

	ret = client_comm_vmshm_perf_burst();
	if (ret)
		return ret;

	client_comm_vmshm_perf_print_irq_report();
	ret = client_comm_vmshm_perf_fetch_proxy_report();
	if (ret)
		return ret;

	pr_info("client_comm_vmshm: perf selftest passed\n");
	return 0;
}
#else
static int client_comm_vmshm_perf_selftest_run(void)
{
	return 0;
}
#endif

/* The last page of the shared window holds the Proxy's completion cookies. */
void *client_comm_vmshm_completion_page(void)
{
	if (!client_comm_vmshm_dev.base ||
	    client_comm_vmshm_dev.size < 2 * PAGE_SIZE)
		return NULL;
	return (void *)((u8 *)client_comm_vmshm_dev.base +
			client_comm_vmshm_dev.size - PAGE_SIZE);
}
EXPORT_SYMBOL_GPL(client_comm_vmshm_completion_page);

u64 *client_comm_vmshm_gpa_list(void)
{
	struct client_comm_vmshm_dev *d = &client_comm_vmshm_dev;

	if (!d->base || d->size <= VMSHM_GPA_LIST_BYTES + PAGE_SIZE)
		return NULL;
	return d->base + d->size - PAGE_SIZE - VMSHM_GPA_LIST_BYTES;
}
EXPORT_SYMBOL_GPL(client_comm_vmshm_gpa_list);

static int client_comm_vmshm_notify_init(struct platform_device *pdev,
					 struct client_comm_vmshm_dev *d)
{
	int ret = d->realm->subscribe(d->realm->channel,
				      client_comm_vmshm_receive, d);

	if (ret)
		return ret;
	d->irq_notify = true;
	dev_info(&pdev->dev, "RMM event IRQ enabled channel=%llu\n",
		 d->realm->channel);
	schedule_work(&d->rx_work);
	return 0;
}

static void client_comm_vmshm_notify_stop(struct platform_device *pdev,
					  struct client_comm_vmshm_dev *d)
{
	if (d->irq_notify)
		d->realm->unsubscribe(d->realm->channel);
}

static int client_comm_vmshm_open(struct inode *inode, struct file *filp)
{
	if (!client_comm_vmshm_get())
		return -ENODEV;

	filp->private_data = &client_comm_vmshm_dev;
	return 0;
}

static int client_comm_vmshm_release(struct inode *inode, struct file *filp)
{
	client_comm_vmshm_put();
	return 0;
}

static const struct file_operations client_comm_vmshm_fops = {
	.owner = THIS_MODULE,
	.open = client_comm_vmshm_open,
	.release = client_comm_vmshm_release,
};

static int client_comm_vmshm_probe(struct platform_device *pdev)
{
	const struct realm_xshm_transport *realm = dev_get_platdata(&pdev->dev);
	struct resource *res;
	int ret;

	if (client_comm_vmshm_dev.base)
		return -EBUSY;
	/* Normal-VM sharing is enabled by the KVM HVC transport. */
	if (!opencca_normal_vm() || !realm || !realm->client_vmid ||
	    !realm->channel || !realm->notify || !realm->subscribe ||
	    !realm->unsubscribe || !realm->arm)
		return -EPERM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res) {
		dev_err(&pdev->dev, "missing authenticated pool resource\n");
		return -ENODEV;
	}

	client_comm_vmshm_dev.gpa = res->start;
	client_comm_vmshm_dev.size = resource_size(res);
	client_comm_vmshm_dev.client_vmid = realm->client_vmid;
	client_comm_vmshm_dev.realm = realm;
	mutex_init(&client_comm_vmshm_dev.lock);
	mutex_init(&client_comm_vmshm_dev.rpc_lock);
	mutex_init(&client_comm_vmshm_dev.poll_lock);
	client_comm_vmshm_dev.realm_poll_attempts = 0;
	client_comm_vmshm_dev.realm_poll_completed = 0;
	atomic64_set(&client_comm_vmshm_dev.realm_sleep_arms, 0);
	refcount_set(&client_comm_vmshm_dev.users, 1);
	client_comm_vmshm_dev.owner = &pdev->dev;
	client_comm_vmshm_dev.quiescing = false;
	atomic64_set(&client_comm_vmshm_dev.next_seq, 0);
	client_comm_vmshm_dev.irq_notify = false;
	INIT_WORK(&client_comm_vmshm_dev.rx_work, client_comm_vmshm_rx_work);
	INIT_LIST_HEAD(&client_comm_vmshm_dev.waiters);
	spin_lock_init(&client_comm_vmshm_dev.waiters_lock);

	if (client_comm_vmshm_dev.size <
	    sizeof(struct proxy_comm_vmshm_header)) {
		dev_err(&pdev->dev, "shared window too small: 0x%pa\n",
			&client_comm_vmshm_dev.size);
		return -EINVAL;
	}

	dev_info(&pdev->dev, "GPA 0x%pa size 0x%pa client_vmid=%u\n",
		 &client_comm_vmshm_dev.gpa, &client_comm_vmshm_dev.size,
		 client_comm_vmshm_dev.client_vmid);

	client_comm_vmshm_dev.base = memremap(client_comm_vmshm_dev.gpa,
					      client_comm_vmshm_dev.size,
					      MEMREMAP_WB);
	if (!client_comm_vmshm_dev.base) {
		dev_err(&pdev->dev, "memremap failed\n");
		return -ENOMEM;
	}

	ret = client_comm_vmshm_attach_layout(&client_comm_vmshm_dev);
	if (ret) {
		dev_err(&pdev->dev, "shared protocol attach failed (%d)\n",
			ret);
		goto err_unmap;
	}

	ret = client_comm_vmshm_notify_init(pdev, &client_comm_vmshm_dev);
	if (ret)
		goto err_unmap;

	dev_info(
		&pdev->dev,
		"attached protocol generation=%u objects=%u heap=[0x%x,0x%x]\n",
		client_comm_vmshm_dev.hdr->generation,
		client_comm_vmshm_dev.hdr->object_count,
		client_comm_vmshm_dev.hdr->heap_base_off,
		client_comm_vmshm_dev.hdr->heap_size);

	ret = client_comm_vmshm_hello_selftest_run();
	if (ret)
		goto err_unmap;

	ret = client_comm_vmshm_perf_selftest_run();
	if (ret)
		goto err_unmap;

	ret = alloc_chrdev_region(&client_comm_vmshm_dev.devt, 0, 1,
				  CLIENT_COMM_VMSHM_NAME);
	if (ret < 0) {
		dev_err(&pdev->dev, "alloc_chrdev_region failed (%d)\n", ret);
		goto err_unmap;
	}

	cdev_init(&client_comm_vmshm_dev.cdev, &client_comm_vmshm_fops);
	client_comm_vmshm_dev.cdev.owner = THIS_MODULE;
	ret = cdev_add(&client_comm_vmshm_dev.cdev, client_comm_vmshm_dev.devt,
		       1);
	if (ret < 0) {
		dev_err(&pdev->dev, "cdev_add failed (%d)\n", ret);
		goto err_unregister_chrdev;
	}

	client_comm_vmshm_dev.class = class_create(CLIENT_COMM_VMSHM_NAME);
	if (IS_ERR(client_comm_vmshm_dev.class)) {
		ret = PTR_ERR(client_comm_vmshm_dev.class);
		dev_err(&pdev->dev, "class_create failed (%d)\n", ret);
		goto err_cdev_del;
	}

	client_comm_vmshm_dev.dev = device_create(client_comm_vmshm_dev.class,
						  &pdev->dev,
						  client_comm_vmshm_dev.devt,
						  NULL, CLIENT_COMM_VMSHM_NAME);
	if (IS_ERR(client_comm_vmshm_dev.dev)) {
		ret = PTR_ERR(client_comm_vmshm_dev.dev);
		dev_err(&pdev->dev, "device_create failed (%d)\n", ret);
		goto err_class_destroy;
	}

	dev_info(&pdev->dev, "/dev/%s registered (major %d)\n",
		 CLIENT_COMM_VMSHM_NAME, MAJOR(client_comm_vmshm_dev.devt));
	return 0;

err_class_destroy:
	class_destroy(client_comm_vmshm_dev.class);
err_cdev_del:
	cdev_del(&client_comm_vmshm_dev.cdev);
err_unregister_chrdev:
	unregister_chrdev_region(client_comm_vmshm_dev.devt, 1);
err_unmap:
	client_comm_vmshm_notify_stop(pdev, &client_comm_vmshm_dev);
	cancel_work_sync(&client_comm_vmshm_dev.rx_work);
	memunmap(client_comm_vmshm_dev.base);
	client_comm_vmshm_dev.base = NULL;
	return ret;
}

static void client_comm_vmshm_remove(struct platform_device *pdev)
{
	struct client_comm_vmshm_dev *d = &client_comm_vmshm_dev;

	/* The trusted owner must have successfully quiesced before unregister. */
	WARN_ON(refcount_read(&d->users) != 1 || !d->quiescing);
	client_comm_vmshm_notify_stop(pdev, d);
	cancel_work_sync(&d->rx_work);
	if (d->realm)
		dev_info(
			&pdev->dev,
			"[REALM_RESPONSE_POLL_STATS] attempts=%llu completed_before_sleep=%llu arms_before_sleep=%lld\n",
			d->realm_poll_attempts, d->realm_poll_completed,
			atomic64_read(&d->realm_sleep_arms));
	device_destroy(d->class, d->devt);
	class_destroy(d->class);
	cdev_del(&d->cdev);
	unregister_chrdev_region(d->devt, 1);
	mutex_lock(&d->lock);
	memunmap(d->base);
	d->base = NULL;
	d->hdr = NULL;
	d->owner = NULL;
	mutex_unlock(&d->lock);
}

static struct platform_driver client_comm_vmshm_driver = {
	.probe = client_comm_vmshm_probe,
	.remove_new = client_comm_vmshm_remove,
	.driver = {
		.name = CLIENT_COMM_VMSHM_NAME,
		.suppress_bind_attrs = true,
	},
};

builtin_platform_driver(client_comm_vmshm_driver);
