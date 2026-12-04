/* SPDX-License-Identifier: GPL-2.0 or MIT */
#ifndef _LINUX_PANTHOR_VMSHM_H
#define _LINUX_PANTHOR_VMSHM_H

#include <linux/build_bug.h>
#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

#include <drm/panthor_drm.h>

/* Internal Client/Proxy ABI: private BO/GPUVM metadata and RMM execution. */
#define PANTHOR_VMSHM_ABI_VERSION 6

#define PANTHOR_VMSHM_MSG_OPEN_SESSION_REQ 0x50544f52U /* "PTOR" */
#define PANTHOR_VMSHM_MSG_OPEN_SESSION_RSP 0x50544f53U /* "PTOS" */
#define PANTHOR_VMSHM_MSG_CLOSE_SESSION_REQ 0x50544352U /* "PTCR" */
#define PANTHOR_VMSHM_MSG_CLOSE_SESSION_RSP 0x50544353U /* "PTCS" */
#define PANTHOR_VMSHM_MSG_DEV_QUERY_REQ 0x50545152U /* "PTQR" */
#define PANTHOR_VMSHM_MSG_DEV_QUERY_RSP 0x50545153U /* "PTQS" */
#define PANTHOR_VMSHM_MSG_VM_DESTROY_REQ 0x50545752U /* "PTWR" */
#define PANTHOR_VMSHM_MSG_VM_DESTROY_RSP 0x50545753U /* "PTWS" */
#define PANTHOR_VMSHM_MSG_VM_GET_STATE_REQ 0x50545952U /* "PTYR" */
#define PANTHOR_VMSHM_MSG_VM_GET_STATE_RSP 0x50545953U /* "PTYS" */
#define PANTHOR_VMSHM_MSG_BO_DESTROY_REQ 0x50544452U /* "PTDR" */
#define PANTHOR_VMSHM_MSG_BO_DESTROY_RSP 0x50544453U /* "PTDS" */
#define PANTHOR_VMSHM_MSG_GROUP_CREATE_REQ 0x50546752U /* "PTgR" */
#define PANTHOR_VMSHM_MSG_GROUP_CREATE_RSP 0x50546753U /* "PTgS" */
#define PANTHOR_VMSHM_MSG_GROUP_DESTROY_REQ 0x50546852U /* "PThR" */
#define PANTHOR_VMSHM_MSG_GROUP_DESTROY_RSP 0x50546853U /* "PThS" */
#define PANTHOR_VMSHM_MSG_BO_IMPORT_REQ 0x50547a52U
#define PANTHOR_VMSHM_MSG_BO_IMPORT_RSP 0x50547a53U
#define PANTHOR_VMSHM_MSG_VM_IMPORT_REQ 0x50547b52U
#define PANTHOR_VMSHM_MSG_VM_IMPORT_RSP 0x50547b53U
#define PANTHOR_VMSHM_MSG_VM_SYNC_REQ 0x50547d52U
#define PANTHOR_VMSHM_MSG_VM_SYNC_RSP 0x50547d53U
#define PANTHOR_VMSHM_MSG_RMM_TASK_REQ 0x50547c52U
#define PANTHOR_VMSHM_MSG_RMM_TASK_RSP 0x50547c53U
/* Normal-VM Client BO mapping: the Client owns the pages and passes its
 * Guest GPA; the Proxy translates them through the KVM client_gpa_to_hpa
 * HVC and installs real GPU PTEs. */
#define PANTHOR_VMSHM_MSG_VM_BIND_GPA_REQ 0x50547e52U
#define PANTHOR_VMSHM_MSG_VM_BIND_GPA_RSP 0x50547e53U
#define PANTHOR_VMSHM_MSG_NATIVE_HEAP_REQ 0x50547f52U
#define PANTHOR_VMSHM_MSG_NATIVE_HEAP_RSP 0x50547f53U

struct panthor_vmshm_native_heap_req {
	__u64 session_id;
	__u32 destroy;
	__u32 handle;
	struct drm_panthor_tiler_heap_create args;
};

struct panthor_vmshm_native_heap_rsp {
	__s32 ret;
	__u32 pad;
	struct drm_panthor_tiler_heap_create args;
};
/* Normal-VM native submit: the Client's command list goes to the Proxy's
 * native panthor_sched; the Proxy's dma_fence writes the completion cookie
 * (carried in req.pad) into the shared completion page. */
#define PANTHOR_VMSHM_MSG_GROUP_SUBMIT_REQ 0x50546c52U /* "PTlR" */
#define PANTHOR_VMSHM_MSG_GROUP_SUBMIT_RSP 0x50546c53U /* "PTlS" */
#define PANTHOR_VMSHM_MAX_GROUP_SUBMITS 6
#define PANTHOR_VMSHM_MAX_GROUP_SUBMIT_SYNCS 16

struct panthor_vmshm_group_submit_job {
	__u32 queue_index;
	__u32 stream_size;
	__u64 stream_addr;
	__u32 latest_flush;
	__u32 sync_start;
	__u32 sync_count;
	__u32 pad;
};

struct panthor_vmshm_group_submit_sync {
	__u32 flags;
	__u32 client_syncobj_handle;
	__u64 timeline_value;
};

struct panthor_vmshm_group_submit_req {
	__u64 session_id;
	__u32 client_group_handle;
	__u32 job_count;
	__u32 sync_count;
	__u32 pad; /* completion cookie (Client task handle) */
	struct panthor_vmshm_group_submit_job jobs[PANTHOR_VMSHM_MAX_GROUP_SUBMITS];
	struct panthor_vmshm_group_submit_sync syncs[PANTHOR_VMSHM_MAX_GROUP_SUBMIT_SYNCS];
};

struct panthor_vmshm_group_submit_rsp {
	__s32 ret;
	__u32 proxy_group_handle;
	__u32 job_count;
	__u32 sync_count;
};

struct panthor_vmshm_completion_slot {
	__u64 cookie;
	__s32 status;
	__u32 pad;
};

struct panthor_vmshm_completion_page {
	__u64 producer;
	struct panthor_vmshm_completion_slot slots[255];
};

struct panthor_vmshm_vm_bind_gpa_req {
	__u64 session_id;
	__u32 client_vm_id;
	__u32 flags;
	__u64 va;
	__u64 size;
	__u64 allocation_id;
	__u64 allocation_offset;
	__u64 sequence;
	__u64 mapping_version;
	__u32 extent_count;
	__u32 reserved;
};

struct panthor_vmshm_vm_bind_gpa_rsp {
	__s32 ret;
	__u32 proxy_vm_id;
	__u64 sequence;
	__u64 mapping_version;
};

#define PANTHOR_VMSHM_FEATURE_RMM_MEMORY (1ULL << 10)
#define PANTHOR_VMSHM_FEATURE_RMM_TASK_CONTROL (1ULL << 11)
#define PANTHOR_VMSHM_FEATURE_RMM_TASK_READY_LAUNCH (1ULL << 12)
#define PANTHOR_VMSHM_FEATURE_RMM_TASK_DISPATCH (1ULL << 13)
#define PANTHOR_VMSHM_FEATURE_RMM_DIRECT_MAP (1ULL << 14)
#define PANTHOR_VMSHM_FEATURE_RMM_TASK_DISPATCH_LIVE (1ULL << 15)
#define PANTHOR_VMSHM_FEATURE_RMM_TASK_OBSERVER (1ULL << 16)
#define PANTHOR_VMSHM_FEATURE_NORMAL_VM (1ULL << 17)

/* Retired action IDs 1, 2, 4 and 5 must not be reused. */
#define PANTHOR_VMSHM_RMM_TASK_QUIESCE 3U
#define PANTHOR_VMSHM_RMM_TASK_DISPATCH_LEASE 6U
/* Advisory-only, once per Client task. Never authorizes completion. */
#define PANTHOR_VMSHM_RMM_TASK_WAIT_HINT 7U

/* Client-side batching and native sync collection bounds. */
#define PANTHOR_VMSHM_DEV_QUERY_F_DATA (1U << 0)
#define PANTHOR_VMSHM_MAX_QUERY_DATA sizeof(struct drm_panthor_gpu_info)
#define PANTHOR_VMSHM_MAX_VM_BIND_OPS 8
#define PANTHOR_VMSHM_MAX_VM_BIND_SYNCS 8
#define PANTHOR_VMSHM_MAX_GROUP_QUEUES 16
#define PANTHOR_VMSHM_MAX_GROUP_SUBMITS 6
#define PANTHOR_VMSHM_MAX_GROUP_SUBMIT_SYNCS 16
#define PANTHOR_VMSHM_VM_BIND_PAGE_SHIFT 12
#define PANTHOR_VMSHM_COMM_PAYLOAD_LIMIT 476

struct panthor_vmshm_open_session_req {
	__u32 version;
	__u32 flags;
};

struct panthor_vmshm_open_session_rsp {
	__s32 ret;
	__u32 pad;
	__u64 session_id;
	__u64 feature_bits;
};

struct panthor_vmshm_close_session_req {
	__u64 session_id;
	__u32 flags;
	__u32 pad;
};

struct panthor_vmshm_close_session_rsp {
	__s32 ret;
	__u32 pad;
};

struct panthor_vmshm_dev_query_req {
	__u64 session_id;
	__u32 type;
	__u32 size;
	__u32 flags;
	__u32 pad;
};

struct panthor_vmshm_dev_query_rsp {
	__s32 ret;
	__u32 type;
	__u32 size;
	__u32 data_len;
	__u8 data[PANTHOR_VMSHM_MAX_QUERY_DATA];
};

struct panthor_vmshm_vm_create_req {
	__u64 session_id;
	__u32 flags;
	__u32 pad;
	__u64 user_va_range;
};

struct panthor_vmshm_vm_import_req {
	struct panthor_vmshm_vm_create_req create;
	__u64 context;
};

struct panthor_vmshm_vm_create_rsp {
	__s32 ret;
	__u32 client_vm_id;
	__u32 proxy_vm_id;
	__u32 pad;
	__u64 user_va_range;
};

struct panthor_vmshm_vm_destroy_req {
	__u64 session_id;
	__u32 client_vm_id;
	__u32 pad;
};

struct panthor_vmshm_vm_destroy_rsp {
	__s32 ret;
	__u32 proxy_vm_id;
};

struct panthor_vmshm_vm_bind_op {
	__u32 flags;
	__u32 client_bo_handle;
	/* Aligned BO offset in 4 KiB pages. */
	__u32 bo_page_offset;
	/* Reserved: synchronization is local to the Client. */
	__u16 sync_start;
	__u16 sync_count;
	__u64 va;
	__u64 size;
	/* Reserved. VM_SYNC follows the Client/RMM mapping commit. */
	__u64 reserved;
};

struct panthor_vmshm_vm_sync_req {
	__u64 session_id;
	__u32 client_vm_id;
	__u32 pad;
	__u64 sequence;
	__u64 mapping_version;
	struct panthor_vmshm_vm_bind_op op;
};

struct panthor_vmshm_vm_sync_rsp {
	__s32 ret;
	__u32 proxy_vm_id;
	__u64 sequence;
	__u64 mapping_version;
};

struct panthor_vmshm_vm_get_state_req {
	__u64 session_id;
	__u32 client_vm_id;
	__u32 pad;
};

struct panthor_vmshm_vm_get_state_rsp {
	__s32 ret;
	__u32 proxy_vm_id;
	__u32 state;
	__u32 pad;
};

struct panthor_vmshm_bo_create_req {
	__u64 session_id;
	__u64 size;
	__u32 flags;
	__u32 client_exclusive_vm_id;
};

struct panthor_vmshm_bo_import_req {
	struct panthor_vmshm_bo_create_req create;
	__u64 private_handle;
};

struct panthor_vmshm_bo_create_rsp {
	__s32 ret;
	__u32 client_bo_handle;
	__u32 proxy_bo_handle;
	__u32 pad;
	__u64 size;
};

struct panthor_vmshm_bo_destroy_req {
	__u64 session_id;
	__u32 client_bo_handle;
	__u32 pad;
};

struct panthor_vmshm_bo_destroy_rsp {
	__s32 ret;
	__u32 proxy_bo_handle;
};

struct panthor_vmshm_group_create_req {
	__u64 session_id;
	/* Required RMM reservation; this protocol has no native group path. */
	__u64 private_group;
	__u32 client_vm_id;
	__u32 queue_count;
	__u8 max_compute_cores;
	__u8 max_fragment_cores;
	__u8 max_tiler_cores;
	__u8 priority;
	__u32 pad;
	__u64 compute_core_mask;
	__u64 fragment_core_mask;
	__u64 tiler_core_mask;
	struct drm_panthor_queue_create queues[PANTHOR_VMSHM_MAX_GROUP_QUEUES];
};

struct panthor_vmshm_group_create_rsp {
	__s32 ret;
	__u32 client_group_handle;
	__u32 proxy_group_handle;
	__u32 proxy_vm_id;
};

struct panthor_vmshm_group_destroy_req {
	__u64 session_id;
	__u32 client_group_handle;
	__u32 pad;
};

struct panthor_vmshm_group_destroy_rsp {
	__s32 ret;
	__u32 proxy_group_handle;
};

struct panthor_vmshm_rmm_task_req {
	__u64 session_id;
	__u64 token;
	__u32 client_group_handle;
	__u32 action;
	__u64 mapping_version;
	__u64 metadata_sequence;
};

struct panthor_vmshm_rmm_task_rsp {
	__s32 ret;
	__u32 state;
	__u64 token;
	__u32 queue;
	__u32 pad;
};

static_assert(sizeof(struct panthor_vmshm_vm_bind_op) == 40);
static_assert(sizeof(struct panthor_vmshm_vm_sync_req) == 72);
static_assert(sizeof(struct panthor_vmshm_vm_sync_rsp) == 24);
static_assert(sizeof(struct panthor_vmshm_bo_create_rsp) == 24);
static_assert(sizeof(struct panthor_vmshm_group_create_req) <=
	      PANTHOR_VMSHM_COMM_PAYLOAD_LIMIT);
static_assert(sizeof(struct panthor_vmshm_rmm_task_req) == 40);
static_assert(sizeof(struct panthor_vmshm_rmm_task_rsp) == 24);

struct panthor_vmshm_session;
struct dma_fence;

#if IS_ENABLED(CONFIG_DRM_PANTHOR)
int panthor_vmshm_session_open(struct panthor_vmshm_session **session);
void panthor_vmshm_session_close(struct panthor_vmshm_session *session);
int panthor_vmshm_dev_query(const struct panthor_vmshm_dev_query_req *req,
			    struct panthor_vmshm_dev_query_rsp *rsp);
int panthor_vmshm_vm_create_private(struct panthor_vmshm_session *session,
				    struct drm_panthor_vm_create *args,
				    u64 channel, u64 context);
int panthor_vmshm_vm_create(struct panthor_vmshm_session *session,
			    struct drm_panthor_vm_create *args);
int panthor_vmshm_vm_destroy(struct panthor_vmshm_session *session,
			     __u32 vm_id);
int panthor_vmshm_vm_bind(struct panthor_vmshm_session *session, __u32 vm_id,
			  struct drm_panthor_vm_bind_op *op,
			  __u64 mapping_version);
int panthor_vmshm_vm_bind_gpa(struct panthor_vmshm_session *session,
			      __u32 vm_id, __u64 va, const __u64 *hpas,
			      __u32 pages, __u32 flags, __u64 mapping_version);
int panthor_vmshm_vm_unmap_gpa(struct panthor_vmshm_session *session,
			       __u32 vm_id, __u64 va, __u64 size);
int panthor_vmshm_group_submit(struct panthor_vmshm_session *session,
			       __u32 group_handle,
			       const struct drm_panthor_queue_submit *jobs,
			       const struct drm_panthor_sync_op *syncs,
			       const __u32 *sync_starts,
			       const __u32 *sync_counts,
			       __u32 job_count, struct dma_fence **done_fence);
int panthor_vmshm_group_create(struct panthor_vmshm_session *session,
			       struct drm_panthor_group_create *args,
			       const struct drm_panthor_queue_create *queues);
int panthor_vmshm_group_destroy(struct panthor_vmshm_session *session,
				__u32 group_handle);
void panthor_vmshm_core_masks(struct panthor_vmshm_session *session,
			      u64 *shader_present, u64 *tiler_present);
int panthor_vmshm_native_heap(struct panthor_vmshm_session *session,
			      struct drm_panthor_tiler_heap_create *args,
			      u32 destroy_handle);
int panthor_vmshm_vm_get_state(struct panthor_vmshm_session *session,
			       __u32 vm_id, __u32 *state);
int panthor_vmshm_bo_import_private(struct panthor_vmshm_session *session,
				    struct drm_panthor_bo_create *args,
				    u64 channel, u64 private_handle);
int panthor_vmshm_bo_destroy(struct panthor_vmshm_session *session,
			     __u32 bo_handle);
#else
static inline int
panthor_vmshm_session_open(struct panthor_vmshm_session **session)
{
	if (session)
		*session = NULL;

	return -ENODEV;
}

static inline void
panthor_vmshm_session_close(struct panthor_vmshm_session *session)
{
}

static inline int
panthor_vmshm_dev_query(const struct panthor_vmshm_dev_query_req *req,
			struct panthor_vmshm_dev_query_rsp *rsp)
{
	if (rsp)
		rsp->ret = -ENODEV;

	return 0;
}

static inline int
panthor_vmshm_vm_create_private(struct panthor_vmshm_session *session,
				struct drm_panthor_vm_create *args, u64 channel,
				u64 context)
{
	return -ENODEV;
}

static inline int
panthor_vmshm_vm_destroy(struct panthor_vmshm_session *session, __u32 vm_id)
{
	return -ENODEV;
}

static inline int panthor_vmshm_vm_bind(struct panthor_vmshm_session *session,
					__u32 vm_id,
					struct drm_panthor_vm_bind_op *op,
					__u64 mapping_version)
{
	return -ENODEV;
}

static inline int
panthor_vmshm_vm_get_state(struct panthor_vmshm_session *session, __u32 vm_id,
			   __u32 *state)
{
	return -ENODEV;
}

static inline int
panthor_vmshm_bo_import_private(struct panthor_vmshm_session *session,
				struct drm_panthor_bo_create *args, u64 channel,
				u64 private_handle)
{
	return -ENODEV;
}

static inline int
panthor_vmshm_bo_destroy(struct panthor_vmshm_session *session, __u32 bo_handle)
{
	return -ENODEV;
}

#endif

#endif /* _LINUX_PANTHOR_VMSHM_H */
