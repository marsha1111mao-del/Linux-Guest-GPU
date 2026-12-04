/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_VMSHM_COMM_H
#define _LINUX_VMSHM_COMM_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/notifier.h>
#include <linux/types.h>

/*
 * Generic in-kernel API for vmshm control transport users.
 *
 * The comm layer does not define message semantics. @type, @flags and payload
 * are owned by the upper driver using the channel.
 */
struct proxy_comm_vmshm_channel;
struct device;

/* Mapping descriptors, separate from BO storage and completion cookies. */
#define VMSHM_GPA_LIST_BYTES (1024U * 1024U)
#define VMSHM_GPA_EXTENT_MAX 65536U
#define VMSHM_GPA_EXTENT_HVC_MAX 256U
#define VMSHM_GPA_EXTENT_HVC_PAGES 512U

/* One page holds the complete extent descriptor list for HVC68. */
struct vmshm_gpa_extent {
	__u64 gpa;
	__u32 count;
	__u32 reserved;
};

struct vmshm_comm_tx {
	u32 type;
	u32 flags;
	u64 seq;
	u64 reply_to;
	s32 status;
	const void *payload;
	u32 len;
};

struct vmshm_comm_rx {
	u32 type;
	u32 flags;
	u64 seq;
	u64 reply_to;
	s32 status;
	void *payload;
	u32 payload_capacity;
	u32 len;
	struct proxy_comm_vmshm_channel *proxy_channel;
};

#define VMSHM_COMM_SELFTEST_HELLO_REQ 0x48454c4fU /* "HELO" */
#define VMSHM_COMM_SELFTEST_HELLO_RSP 0x48454c52U /* "HELR" */
#define VMSHM_COMM_SELFTEST_HELLO_PAYLOAD "hello_world"
#define VMSHM_COMM_SELFTEST_ACK_PAYLOAD "hello_ack"

#define VMSHM_COMM_PERF_NOOP_REQ 0x50464e51U /* "PFNQ" */
#define VMSHM_COMM_PERF_NOOP_RSP 0x50464e53U /* "PFNS" */
#define VMSHM_COMM_PERF_REPORT_REQ 0x50465251U /* "PFRQ" */
#define VMSHM_COMM_PERF_REPORT_RSP 0x50465253U /* "PFRS" */

struct vmshm_comm_perf_report {
	__u64 noop_count;
	__u64 irq_to_work_samples;
	__u64 irq_to_work_min_ns;
	__u64 irq_to_work_avg_ns;
	__u64 irq_to_work_max_ns;
};

typedef int (*proxy_comm_vmshm_rx_handler_t)(const struct vmshm_comm_rx *rx,
					     void *priv);

#if IS_ENABLED(CONFIG_PROXY_VMSHM_COMM)
bool proxy_comm_vmshm_channel_get(struct proxy_comm_vmshm_channel *channel);
void proxy_comm_vmshm_channel_put(struct proxy_comm_vmshm_channel *channel);
int proxy_comm_vmshm_quiesce(struct device *dev);
u32 proxy_comm_vmshm_channel_client_vmid(
	struct proxy_comm_vmshm_channel *channel);
void *proxy_comm_vmshm_completion_page(struct proxy_comm_vmshm_channel *channel);
const u64 *proxy_comm_vmshm_gpa_list(struct proxy_comm_vmshm_channel *channel);
u64 proxy_comm_vmshm_channel_rmm_channel(
	struct proxy_comm_vmshm_channel *channel);
void proxy_comm_vmshm_notify(struct proxy_comm_vmshm_channel *channel,
			      u32 type, u64 seq);
int proxy_comm_vmshm_send_to_channel(struct proxy_comm_vmshm_channel *channel,
				     const struct vmshm_comm_tx *tx);
int proxy_comm_vmshm_register_handler(u32 type,
				      proxy_comm_vmshm_rx_handler_t handler,
				      void *priv);
void proxy_comm_vmshm_unregister_handler(u32 type,
					 proxy_comm_vmshm_rx_handler_t handler,
					 void *priv);
#else
static inline bool
proxy_comm_vmshm_channel_get(struct proxy_comm_vmshm_channel *channel)
{
	return false;
}
static inline void
proxy_comm_vmshm_channel_put(struct proxy_comm_vmshm_channel *channel)
{
}
static inline int proxy_comm_vmshm_quiesce(struct device *dev)
{
	return -ENODEV;
}

static inline u32
proxy_comm_vmshm_channel_client_vmid(struct proxy_comm_vmshm_channel *channel)
{
	return 0;
}
static inline u64
proxy_comm_vmshm_channel_rmm_channel(struct proxy_comm_vmshm_channel *channel)
{
	return 0;
}

static inline int
proxy_comm_vmshm_send_to_channel(struct proxy_comm_vmshm_channel *channel,
				 const struct vmshm_comm_tx *tx)
{
	return -ENODEV;
}

static inline int proxy_comm_vmshm_register_handler(
	u32 type, proxy_comm_vmshm_rx_handler_t handler, void *priv)
{
	return -ENODEV;
}

static inline void proxy_comm_vmshm_unregister_handler(
	u32 type, proxy_comm_vmshm_rx_handler_t handler, void *priv)
{
}
#endif

#if IS_ENABLED(CONFIG_CLIENT_VMSHM_COMM)
bool client_comm_vmshm_get(void);
void client_comm_vmshm_put(void);
int client_comm_vmshm_quiesce(struct device *dev);
u32 client_comm_vmshm_client_vmid(void);
u64 client_comm_vmshm_rmm_channel(void);
void *client_comm_vmshm_completion_page(void);
u64 *client_comm_vmshm_gpa_list(void);
int client_comm_vmshm_register_rx(struct notifier_block *notifier);
int client_comm_vmshm_unregister_rx(struct notifier_block *notifier);
int client_comm_vmshm_call(u32 req_type, u32 req_flags, const void *req_payload,
			   u32 req_len, u32 rsp_type, void *rsp_payload,
			   u32 rsp_payload_capacity,
			   struct vmshm_comm_rx *rsp_rx);
#else
static inline bool client_comm_vmshm_get(void)
{
	return false;
}
static inline u64 *client_comm_vmshm_gpa_list(void)
{
	return NULL;
}
static inline void client_comm_vmshm_put(void)
{
}
static inline int client_comm_vmshm_quiesce(struct device *dev)
{
	return -ENODEV;
}

static inline u32 client_comm_vmshm_client_vmid(void)
{
	return 0;
}
static inline u64 client_comm_vmshm_rmm_channel(void)
{
	return 0;
}

static inline int client_comm_vmshm_call(u32 req_type, u32 req_flags,
					 const void *req_payload, u32 req_len,
					 u32 rsp_type, void *rsp_payload,
					 u32 rsp_payload_capacity,
					 struct vmshm_comm_rx *rsp_rx)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_VMSHM_COMM_H */
