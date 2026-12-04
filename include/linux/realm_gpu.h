/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_REALM_GPU_H
#define _LINUX_REALM_GPU_H

#include <linux/err.h>
#include <linux/kconfig.h>
#include <linux/types.h>
#include <uapi/linux/realm_gpu.h>

struct realm_gpu_bo;
struct realm_gpu_bo_cache;
struct realm_gpu_context;
struct realm_gpu_group;
struct realm_gpu_task;
struct realm_gpu_heap;
struct vm_area_struct;

#if IS_ENABLED(CONFIG_REALM_XSHM)
/* Only Client-owned pages are supplied to RMM; no HPA or Proxy CPU alias. */
struct realm_gpu_bo *realm_gpu_bo_alloc(u64 channel, u64 bytes, u32 access);
struct realm_gpu_bo_cache *realm_gpu_bo_cache_create(u64 channel, u32 access);
void realm_gpu_bo_cache_close(struct realm_gpu_bo_cache *cache);
struct realm_gpu_bo *realm_gpu_bo_alloc_cached(struct realm_gpu_bo_cache *cache,
					       u64 bytes);
int realm_gpu_bo_set_uncached(struct realm_gpu_bo *bo);
struct realm_gpu_bo *realm_gpu_control_alloc(u64 bytes);
void realm_gpu_bo_put(struct realm_gpu_bo *bo);
u64 realm_gpu_bo_handle(const struct realm_gpu_bo *bo);
int realm_gpu_bo_mmap(struct realm_gpu_bo *bo, struct vm_area_struct *vma,
		      u64 offset);
int realm_gpu_private_call(struct realm_gpu_call *call);
int realm_gpu_private_call_checked(struct realm_gpu_call *call);
struct realm_gpu_context *realm_gpu_context_create(u64 channel);
u64 realm_gpu_context_handle(const struct realm_gpu_context *context);
int realm_gpu_context_set_va_split(struct realm_gpu_context *context,
				   u64 start);
u64 realm_gpu_context_user_va_range(const struct realm_gpu_context *context);
/* One complete user-range MAP (bo != NULL) or UNMAP (bo == NULL). Success
 * alone publishes *version; failed partial edits retain RMM backing holds.
 * Caller holds context/BO references and excludes concurrent context put.
 */
int realm_gpu_context_map(struct realm_gpu_context *context,
			  struct realm_gpu_bo *bo, u64 offset, u64 va,
			  u64 bytes, u32 prot, u64 *version);
int realm_gpu_context_mapping_version(struct realm_gpu_context *context,
				      u64 *version);
int realm_gpu_task_mapping_version(struct realm_gpu_context *context,
				   struct realm_gpu_task *task, u64 *version);
/* Initial tiler storage: Client-owned, RMM RW/XN/WB mappings. No Proxy CPU
 * alias or heap RPC. Caller serializes context/create/put; GPU use must end
 * before put. Failed/in-use unmap retains backing and VA until trusted cleanup.
 * Dynamic OOM chunks are allocated by the original Client's task worker below.
 */
struct realm_gpu_heap *realm_gpu_heap_create(struct realm_gpu_context *context,
					     u64 channel, u32 initial_chunks,
					     u32 chunk_size, u32 max_chunks,
					     u32 target_in_flight);
u64 realm_gpu_heap_context_va(const struct realm_gpu_heap *heap);
u64 realm_gpu_heap_first_chunk_va(const struct realm_gpu_heap *heap);
void realm_gpu_heap_put(struct realm_gpu_heap *heap);
void realm_gpu_context_put(struct realm_gpu_context *context);
struct realm_gpu_group *
realm_gpu_group_create(struct realm_gpu_context *context, u64 channel,
		       u32 streams);
void realm_gpu_group_set_proxy_handle(struct realm_gpu_group *group, u32 handle);
void realm_gpu_context_set_vm_id(struct realm_gpu_context *context, u32 vm_id,
				 u64 session_id);
u64 realm_gpu_group_handle(const struct realm_gpu_group *group);
int realm_gpu_group_local_hint(struct realm_gpu_group *group,
			       struct realm_gpu_context *context, u64 channel);
bool realm_gpu_task_has_hint(struct realm_gpu_task *task);
bool realm_gpu_task_hint_pending(struct realm_gpu_task *task);
int realm_gpu_group_configure(struct realm_gpu_group *group, u64 channel,
			      const struct realm_gpu_queue_config *queues,
			      u32 count);
/* RMM lifecycle metadata only; a usable group does not prove JOB completion.
 * Caller holds the group reference and serializes its use against put.
 */
int realm_gpu_group_unusable(struct realm_gpu_group *group, u64 channel,
			     u32 streams, bool *unusable);
void realm_gpu_group_put(struct realm_gpu_group *group);
/* A task owns an exact Client/channel/group batch token. The caller serializes
 * calls and put; put cancels only unprepared work and otherwise retains the
 * record until trusted retirement/reset. No Proxy reply releases this hold.
 * delegate is explicit consent to service-triggered RMM readiness/launch for
 * this exact batch; resolve all dependencies before staging with it enabled.
 * These are execution plumbing, not a DRM dependency scheduler.
 */
struct realm_gpu_task *
realm_gpu_task_stage(struct realm_gpu_group *group, u64 channel,
		     const struct realm_gpu_task_command *commands, u32 count,
		     bool delegate);
u64 realm_gpu_task_handle(const struct realm_gpu_task *task);
/* Success proves the task never entered preparation and clears its token.
 * Caller must still put the wrapper. Any error retains the task/holds.
 */
int realm_gpu_task_cancel_unprepared(struct realm_gpu_task *task);
/* Only READY/COMPLETE/RETURN/RETIRE/PROGRESS; -EAGAIN is a validated reply.
 * Success on COMPLETE is separate from CPU RETURN and final RETIRE.
 * PROGRESS returns a fresh member mask, not a fence/CPU ownership/release;
 * even an all-members mask retains the exact task and all of its references.
 */
int realm_gpu_task_call(struct realm_gpu_task *task, u32 operation,
			struct realm_gpu_call *result);
/* Stage keeps INSERT zero. Publish cumulative ready prefixes per queue after
 * READY, before/after Proxy START. Caller establishes each member's deps;
 * neither publication nor progress is a CPU-readable completion fence.
 */
int realm_gpu_task_publish(struct realm_gpu_task *task, u64 members,
			   struct realm_gpu_call *result);
/* Query real OOM state and provide a fresh private chunk, or native ENOMEM
 * fallback. -EAGAIN continues the exact BO/VA in bounded batches. Success is
 * only event handling/no event, never task/fence success or CPU data ownership.
 * Caller serializes task calls/put; uncertain errors retain heap backing.
 */
int realm_gpu_task_heap_service(struct realm_gpu_task *task);
void realm_gpu_task_put(struct realm_gpu_task *task);
void realm_gpu_reap_private(void);
long realm_gpu_ioctl(unsigned int cmd, unsigned long arg);
#else
static inline struct realm_gpu_bo *realm_gpu_bo_alloc(u64 channel, u64 bytes,
						      u32 access)
{
	return ERR_PTR(-EOPNOTSUPP);
}
static inline struct realm_gpu_bo_cache *realm_gpu_bo_cache_create(u64 channel,
								   u32 access)
{
	return NULL;
}
static inline void realm_gpu_bo_cache_close(struct realm_gpu_bo_cache *cache)
{
}
static inline struct realm_gpu_bo *
realm_gpu_bo_alloc_cached(struct realm_gpu_bo_cache *cache, u64 bytes)
{
	return ERR_PTR(-EOPNOTSUPP);
}
static inline void realm_gpu_bo_put(struct realm_gpu_bo *bo)
{
}
static inline int realm_gpu_bo_set_uncached(struct realm_gpu_bo *bo)
{
	return -EOPNOTSUPP;
}
static inline struct realm_gpu_bo *realm_gpu_control_alloc(u64 bytes)
{
	return ERR_PTR(-EOPNOTSUPP);
}
static inline u64 realm_gpu_bo_handle(const struct realm_gpu_bo *bo)
{
	return 0;
}
static inline int realm_gpu_bo_mmap(struct realm_gpu_bo *bo,
				    struct vm_area_struct *vma, u64 offset)
{
	return -EOPNOTSUPP;
}
static inline int realm_gpu_private_call(struct realm_gpu_call *call)
{
	return -EOPNOTSUPP;
}
static inline int realm_gpu_private_call_checked(struct realm_gpu_call *call)
{
	return -EOPNOTSUPP;
}
static inline struct realm_gpu_context *realm_gpu_context_create(u64 channel)
{
	return ERR_PTR(-EOPNOTSUPP);
}
static inline u64
realm_gpu_context_handle(const struct realm_gpu_context *context)
{
	return 0;
}
static inline u64
realm_gpu_context_user_va_range(const struct realm_gpu_context *context)
{
	return 0;
}
static inline int realm_gpu_context_map(struct realm_gpu_context *context,
					struct realm_gpu_bo *bo, u64 offset,
					u64 va, u64 bytes, u32 prot,
					u64 *version)
{
	return -EOPNOTSUPP;
}
static inline int
realm_gpu_context_mapping_version(struct realm_gpu_context *context,
				  u64 *version)
{
	return -EOPNOTSUPP;
}
static inline int
realm_gpu_task_mapping_version(struct realm_gpu_context *context,
			       struct realm_gpu_task *task, u64 *version)
{
	return -EOPNOTSUPP;
}
static inline int
realm_gpu_context_set_va_split(struct realm_gpu_context *context, u64 start)
{
	return -EOPNOTSUPP;
}
static inline struct realm_gpu_heap *
realm_gpu_heap_create(struct realm_gpu_context *context, u64 channel,
		      u32 initial_chunks, u32 chunk_size, u32 max_chunks,
		      u32 target_in_flight)
{
	return ERR_PTR(-EOPNOTSUPP);
}
static inline u64 realm_gpu_heap_context_va(const struct realm_gpu_heap *heap)
{
	return 0;
}
static inline u64
realm_gpu_heap_first_chunk_va(const struct realm_gpu_heap *heap)
{
	return 0;
}
static inline void realm_gpu_heap_put(struct realm_gpu_heap *heap)
{
}
static inline void realm_gpu_context_put(struct realm_gpu_context *context)
{
}
static inline struct realm_gpu_group *
realm_gpu_group_create(struct realm_gpu_context *context, u64 channel,
		       u32 streams)
{
	return ERR_PTR(-EOPNOTSUPP);
}
static inline u64 realm_gpu_group_handle(const struct realm_gpu_group *group)
{
	return 0;
}
static inline int realm_gpu_group_local_hint(struct realm_gpu_group *group,
					     struct realm_gpu_context *context,
					     u64 channel)
{
	return -EOPNOTSUPP;
}
static inline bool realm_gpu_task_hint_pending(struct realm_gpu_task *task)
{
	return false;
}
static inline int
realm_gpu_group_configure(struct realm_gpu_group *group, u64 channel,
			  const struct realm_gpu_queue_config *queues,
			  u32 count)
{
	return -EOPNOTSUPP;
}
static inline void realm_gpu_group_put(struct realm_gpu_group *group)
{
}
static inline int realm_gpu_group_unusable(struct realm_gpu_group *group,
					   u64 channel, u32 streams,
					   bool *unusable)
{
	return -EOPNOTSUPP;
}
static inline struct realm_gpu_task *
realm_gpu_task_stage(struct realm_gpu_group *group, u64 channel,
		     const struct realm_gpu_task_command *commands, u32 count,
		     bool delegate)
{
	return ERR_PTR(-EOPNOTSUPP);
}
static inline u64 realm_gpu_task_handle(const struct realm_gpu_task *task)
{
	return 0;
}
static inline int realm_gpu_task_cancel_unprepared(struct realm_gpu_task *task)
{
	return -EOPNOTSUPP;
}
static inline int realm_gpu_task_call(struct realm_gpu_task *task,
				      u32 operation,
				      struct realm_gpu_call *result)
{
	return -EOPNOTSUPP;
}
static inline int realm_gpu_task_publish(struct realm_gpu_task *task,
					 u64 members,
					 struct realm_gpu_call *result)
{
	return -EOPNOTSUPP;
}
static inline void realm_gpu_task_put(struct realm_gpu_task *task)
{
}
static inline int realm_gpu_task_heap_service(struct realm_gpu_task *task)
{
	return -EOPNOTSUPP;
}
static inline void realm_gpu_reap_private(void)
{
}
#endif
#endif
