/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_REALM_GPU_H
#define _UAPI_LINUX_REALM_GPU_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define REALM_GPU_ABI 2U
#define REALM_GPU_BATCH_PAGES 512U
#define REALM_GPU_READ 1U
#define REALM_GPU_WRITE 2U
#define REALM_GPU_EXEC 4U
#define REALM_GPU_CACHE 8U
#define REALM_GPU_CAP_REGISTRATION 1U
#define REALM_GPU_CAP_PAGE_TABLES 2U
#define REALM_GPU_CAP_EXECUTION 4U
#define REALM_GPU_CAP_SERVICE_MAPPING 8U
#define REALM_GPU_CAP_MAPPING_AUTH 16U
#define REALM_GPU_CAP_CONTROL_HANDOFF 32U
#define REALM_GPU_CAP_PT_INSTALL 64U
#define REALM_GPU_CAP_FW_SNAPSHOT 128U
#define REALM_GPU_CAP_FW_PREPARE 256U
#define REALM_GPU_CAP_FW_BOOT 512U
#define REALM_GPU_CAP_FW_CONFIG 1024U
#define REALM_GPU_CAP_CONTROL_MEMORY 2048U
#define REALM_GPU_CAP_GROUP_MEMORY 4096U
#define REALM_GPU_CAP_GROUP_VALIDATION 8192U
#define REALM_GPU_CAP_GROUP_RINGS 16384U
#define REALM_GPU_CAP_TASK_STAGING 32768U
#define REALM_GPU_CAP_TASK_PREPARE 65536U
#define REALM_GPU_CAP_TASK_READY 131072U
#define REALM_GPU_CAP_TASK_START 262144U
#define REALM_GPU_CAP_TASK_QUIESCE 524288U
#define REALM_GPU_CAP_TASK_RETURN 1048576U
#define REALM_GPU_CAP_TASK_RETIRE 2097152U
#define REALM_GPU_CAP_TASK_COMPLETE 4194304U
#define REALM_GPU_CAP_MAPPING_CHECK 8388608U
#define REALM_GPU_CAP_TASK_BATCH 16777216U
#define REALM_GPU_CAP_UNMAP_BO 33554432U
#define REALM_GPU_CAP_TASK_PROGRESS 67108864U
#define REALM_GPU_CAP_TASK_PUBLISH 134217728U
#define REALM_GPU_CAP_TASK_HEAP 268435456U
#define REALM_GPU_CAP_BO_RESIDENT 536870912U
#define REALM_GPU_CAP_BO_UNCACHED 1073741824U
#define REALM_GPU_CAP_TASK_RECLAIM 2147483648U
#define REALM_GPU_CAP_TASK_READY_PUBLISH 4294967296ULL
#define REALM_GPU_CAP_TASK_READY_LAUNCH 8589934592ULL
#define REALM_GPU_CAP_TASK_FINISH 17179869184ULL
#define REALM_GPU_CAP_TASK_DISPATCH 34359738368ULL
#define REALM_GPU_CAP_TASK_STAGE_HINT 68719476736ULL
#define REALM_GPU_CAP_MAP_TRANSACTION 137438953472ULL
#define REALM_GPU_CAP_TASK_MAPPING_VERSION 274877906944ULL
#define REALM_GPU_CAP_TASK_DISPATCH_LIVE 549755813888ULL
#define REALM_GPU_CAP_BO_IDLE 1099511627776ULL
#define REALM_GPU_CAP_TASK_OBSERVATION 2199023255552ULL
#define REALM_GPU_CAP_IRQ_SECURITY 4398046511104ULL
#define REALM_GPU_CAP_TASK_OBSERVER 8796093022208ULL
#define REALM_GPU_CAP_MAP_BATCH 17592186044416ULL
#define REALM_GPU_IRQ_PROGRESS 1U
#define REALM_GPU_IRQ_FAULT 2U
#define REALM_GPU_IRQ_COMPLETE 3U
#define REALM_GPU_IRQ_SOURCE_PHYSICAL 1U
#define REALM_GPU_IRQ_SOURCE_ROOT_SAMPLE 2U
#define REALM_GPU_IRQ_SOURCE_SIMULATION 4U
#define REALM_GPU_IRQ_EVENT_FAULT 8U
#define REALM_GPU_OBSERVATION_READY 1U
#define REALM_GPU_OBSERVATION_STARTED 2U
#define REALM_GPU_OBSERVATION_PENDING 4U
#define REALM_GPU_OBSERVATION_QUIESCED 8U
#define REALM_GPU_OBSERVATION_COMPLETED 16U
#define REALM_GPU_OBSERVATION_RETURNED 32U
#define REALM_GPU_OBSERVATION_QUARANTINED 64U
#define REALM_GPU_OBSERVATION_FAILED 128U
#define REALM_GPU_OBSERVATION_START_ATTEMPTED 256U
#define REALM_GPU_OBSERVATION_STOP_ATTEMPTED 512U
#define REALM_GPU_OBSERVATION_LIVE 1024U
#define REALM_GPU_OBSERVATION_RMM_SOURCE 65536U
#define REALM_GPU_TASK_MAPPING_VERSION 4U
#define REALM_GPU_TASK_DEFERRED 1U
#define REALM_GPU_TASK_DELEGATE 2U
#define REALM_GPU_TASK_BATCH_MAX 6U
#define REALM_GPU_MAX_GROUP_STREAMS 32U
#define REALM_GPU_CONTROL_MAX_PAGES 4096U

enum realm_gpu_operation {
	REALM_GPU_VERSION,
	REALM_GPU_BO_CREATE,
	REALM_GPU_BO_APPEND,
	REALM_GPU_BO_DESTROY,
	REALM_GPU_CONTEXT_CREATE,
	REALM_GPU_CONTEXT_DESTROY,
	REALM_GPU_MAP,
	REALM_GPU_UNMAP,
	REALM_GPU_CONTEXT_ACTIVATE,
	REALM_GPU_QUERY,
	REALM_GPU_BO_INSPECT,
	REALM_GPU_CONTEXT_INSPECT,
	REALM_GPU_SERVICE_MAP,
	REALM_GPU_SERVICE_UNMAP,
	REALM_GPU_MAP_AUTHORIZE,
	REALM_GPU_MAP_CANCEL,
	REALM_GPU_SERVICE_MAP_RELEASE,
	REALM_GPU_SERVICE_ISOLATE,
	REALM_GPU_FW_BEGIN,
	REALM_GPU_FW_WRITE,
	REALM_GPU_FW_SEAL,
	REALM_GPU_FW_INSPECT,
	REALM_GPU_FW_PREPARE,
	REALM_GPU_FW_BOOT,
	REALM_GPU_FW_CONFIGURE,
	REALM_GPU_FW_PROPERTIES,
	REALM_GPU_CONTROL_CREATE,
	REALM_GPU_CONTROL_APPEND,
	REALM_GPU_CONTROL_DESTROY,
	REALM_GPU_FW_CONTROL_BIND,
	REALM_GPU_GROUP_CREATE,
	REALM_GPU_GROUP_DESTROY,
	REALM_GPU_GROUP_INSPECT,
	REALM_GPU_GROUP_VALIDATE,
	REALM_GPU_GROUP_CONFIGURE,
	/* Operation 35 (retired single-command STAGE) is not reused. */
	REALM_GPU_TASK_CANCEL = 36,
	REALM_GPU_TASK_VALIDATE,
	REALM_GPU_TASK_PREPARE,
	REALM_GPU_TASK_READY,
	REALM_GPU_TASK_START,
	REALM_GPU_TASK_QUIESCE,
	REALM_GPU_TASK_RETURN,
	REALM_GPU_TASK_RETIRE,
	REALM_GPU_TASK_COMPLETE,
	REALM_GPU_MAPPING_CHECK,
	REALM_GPU_TASK_STAGE_BATCH,
	REALM_GPU_UNMAP_BO,
	REALM_GPU_TASK_PROGRESS,
	REALM_GPU_TASK_PUBLISH,
	REALM_GPU_TASK_HEAP_EVENT,
	REALM_GPU_TASK_HEAP_GROW,
	REALM_GPU_BO_SEAL,
	REALM_GPU_BO_RELEASE,
	REALM_GPU_BO_UNCACHED,
	REALM_GPU_TASK_RECLAIM,
	REALM_GPU_TASK_READY_PUBLISH,
	REALM_GPU_TASK_PREPARE_LAUNCH,
	REALM_GPU_TASK_READY_LAUNCH,
	REALM_GPU_TASK_FINISH,
	REALM_GPU_TASK_DISPATCH,
	REALM_GPU_TASK_STAGE_HINT,
	REALM_GPU_MAP_BEGIN,
	REALM_GPU_MAP_STEP,
	REALM_GPU_MAP_ABORT,
	REALM_GPU_MAPPING_VERSION,
	REALM_GPU_SERVICE_MAPPING_VERSION,
	REALM_GPU_TASK_DISPATCH_LEASE,
	REALM_GPU_TASK_DISPATCH_LIVE,
	REALM_GPU_BO_IDLE,
	REALM_GPU_TASK_OBSERVATION,
	REALM_GPU_TASK_IRQ_PEEK,
	REALM_GPU_TASK_IRQ_CLAIM,
	REALM_GPU_IRQ_STATUS,
	REALM_GPU_IRQ_SELFTEST,
	REALM_GPU_GROUP_IRQ_PEEK,
	REALM_GPU_GROUP_IRQ_CLAIM,
	REALM_GPU_TASK_OBSERVER_ARM,
	REALM_GPU_TASK_OBSERVER_POLL,
	REALM_GPU_MAP_BATCH
};
#define REALM_GPU_MAX_OPERATION REALM_GPU_MAP_BATCH

/* BO_IDLE: owner-only read-only query, zero args. SUCCESS=[bytes,0,0,0]
 * proves a fully registered NC BO has no mapping, pending grant/transaction
 * or execution/cache hold at this call. Does not revoke or reset anything.
 * Callers serialize reuse against their own mapping/submission operations. */

/* MAP_BEGIN: context handle, args=[page-aligned snapshot IPA,0,0,0,0].
 * Kernel callers copy this descriptor to a temporary private page.
 * MAP_STEP: transaction handle, args=[sequence,0,0,0,0].
 * MAP_ABORT: transaction handle, zero args. Aborting edited PTEs quarantines
 * the context; only trusted reset/revocation can release uncertain backing.
 * MAPPING_VERSION: context handle, zero args. SERVICE_MAPPING_VERSION uses
 * args=[authenticated channel,0,0,0,0]; neither returns an address.
 * Transaction replies: [token, committed-or-base version, next seq, phase].
 * Status INCOMPLETE never permits a bind fence or task launch.
 */
struct realm_gpu_map_request {
	__u64 request_id, version;
	__u64 object, offset, iova, count, prot;
};

/* One private snapshot, one trusted mapping transaction. GPA extents describe
 * the same ordered BO range, never HPAs or an alternative source of backing.
 * count==0 asks RMM to expand its already-registered authoritative page list
 * (also covers fragmentation too large for one descriptor page). */
#define REALM_GPU_MAP_BATCH_MAX_EXTENTS 251U
struct realm_gpu_map_extent {
	__u64 ipa, count;
};
struct realm_gpu_map_batch_request {
	struct realm_gpu_map_request map;
	__u64 extent_count;
	struct realm_gpu_map_extent extents[REALM_GPU_MAP_BATCH_MAX_EXTENTS];
	__u64 reserved[2];
};

enum realm_gpu_map_phase {
	REALM_GPU_MAP_RESERVE = 1,
	REALM_GPU_MAP_APPLY,
	REALM_GPU_MAP_COMMIT,
	REALM_GPU_MAP_DONE,
	REALM_GPU_MAP_ABORTED,
	REALM_GPU_MAP_FAILED
};

/* TASK_DISPATCH_LEASE: isolated service, same arguments as TASK_DISPATCH.
 * Explicitly permits Client continuation within this task's retained domain.
 * TASK_DISPATCH_LIVE: actual Client, handle=token,
 * args=[channel,authoritative mapping version,0,0,0]. Uses only the exact
 * group's hidden, drained anchor and its unconsumed service permission.
 * SUCCESS=[0,0,0,0] is a no-side-effect miss, permitting Proxy fallback.
 * SUCCESS=[4|5,queue,0,0] has DISPATCH semantics. Any error/uncertain result
 * forbids replay through Proxy. FINISH and its 32/8/1 domain bound remain.
 */

/* TASK_DISPATCH: isolated service, handle=token, args=[channel,context,group,version,0].
 * Requires the original Client's STAGE_BATCH DEFERRED|DELEGATE consent.
 * Consumes that consent once, then performs PREPARE_LAUNCH and one bounded
 * READY_LAUNCH. SUCCESS=[4,queue,0,0] means prepared but still needs Client
 * READY_LAUNCH; SUCCESS=[5,queue,0,0] means launch accepted. Neither completes
 * a task. No service retry, including a lost reply; normal Client FINISH
 * remains the only completion authority. No new pointer/root input.
 */

/* TASK_PREPARE_LAUNCH: actual isolated service, handle=token,
 * args=[channel,context,group,0,0]. Fresh deferred task only. Ordinary PREPARE
 * plus one-shot permission for this exact Client/task; no hardware launch.
 * TASK_READY_LAUNCH: original Client, handle=token, args=[channel,0,0,0,0].
 * Bounded READY, full initial PUBLISH and ordinary full START after readiness.
 * INCOMPLETE=[0,queue,cumulative pages,0], publishes/starts nothing.
 * SUCCESS=[1,queue,cumulative pages,0] means accepted, never completed.
 * Permission consumed before START; no replay after success/uncertainty.
 * Explicit READY/PUBLISH/START remain for diagnostic prefix publication.
 */

/* TASK_READY_PUBLISH: original Client, handle=token, args=[channel,0,0,0,0].
 * Only an unpublished deferred batch, before any START/stop attempt. The
 * Client establishes every member's dependencies before calling. Perform one
 * bounded READY slice; INCOMPLETE publishes nothing. On full readiness,
 * publish all members with the independent PUBLISH checks in the same entry.
 * Returns READY's [ready_and_published (0/1), queue, cumulative pages, 0].
 * Success neither starts nor completes the task; the service still requests
 * START. Publication failure is not READY success. Retain resources and do
 * not replay after success or uncertain publication. Explicit READY/PUBLISH
 * remain available for separately published dependency prefixes.
 */

/* TASK_FINISH: original Client, handle=token, args=[channel,0,0,0,0].
 * Trusted COMPLETE then bounded CPU RETURN and retained-state RETIRE in RMM.
 * SUCCESS=[1,queue,0,0] only after retirement (old token invalid).
 * INCOMPLETE=[0,queue,0,kind]: kind=0 GPU pending, kind=1 CPU return progress.
 * All references remain on INCOMPLETE. Every continuation checks fresh stopped
 * hardware state; no completion or stop assertion is accepted from the caller.
 * Explicit COMPLETE/RETURN/RECLAIM/RETIRE retain diagnostic and abort callers.
 */

/* TASK_RECLAIM: original Client, handle=token, args=[channel,0,0,0,0].
 * Requires prior trusted COMPLETE. Bounded CPU RETURN then retained-state
 * RETIRE without leaving RMM. SUCCESS=[1,queue,0,0], INCOMPLETE=[0,queue,0,0].
 * Only SUCCESS retires the token; INCOMPLETE retains every task/backing lease.
 * It cannot replace explicit abort cleanup and never accepts a completion
 * assertion from the caller. The old token is invalid after SUCCESS.
 */

/* Privileged bring-up interface on /dev/realm-xshm. No raw HPA input.
 * VERSION: zero inputs.
 * BO_CREATE: handle=authenticated channel, args=[bytes, access, 0, 0, 0].
 * BO_UNCACHED: original Client, handle=BO, zero args; before GPU mapping.
 *   RMM hides/TLBI/flushes each page then restores it with Stage-2 Normal NC,
 *   including the Client kernel linear alias. CPU access remains permitted.
 *   SUCCESS/INCOMPLETE=[converted pages,0,0,0], at most BATCH_PAGES per call.
 *   Any failure retains backing. BO_RELEASE hides/scrubs/restores default WB
 *   before freeing; BO_DESTROY cannot bypass this. bit30 advertises this.
 * BO_SEAL: original Client, handle=BO, zero args. Before mapping/authorization,
 *   irreversibly removes CPU access and flushes initialized non-executable
 *   data to the GPU. SUCCESS/INCOMPLETE=[hidden pages,0,0,0]; continue the same
 *   BO on INCOMPLETE. A failed seal retains backing until BO_RELEASE succeeds.
 *   Sealed pages stay CPU-inaccessible across task RETURN/RETIRE and reset.
 * BO_RELEASE: original Client, handle=BO, zero args. After all mapping/GPU
 *   holds retire, scrubs hidden pages before restoring original CPU access;
 *   also restores BO_UNCACHED pages to default WB attributes.
 *   SUCCESS/INCOMPLETE=[remaining registered pages,0,0,0]. No data readback;
 *   ordinary BO_DESTROY cannot release a sealed BO. bit29 advertises this.
 * BO_APPEND: handle=BO, args=[userspace IPA-list pointer, count, offset, 0, 0].
 *   The IPA-list is privately copied by the kernel, not passed as user VA.
 *   Actual data pages must be pinned by a trusted kernel consumer (e.g. a
 *   persistent private pool); this ioctl does not pin arbitrary user memory.
 * CONTEXT_CREATE: handle=authenticated channel, zero args.
 * MAP: handle=context, args=[BO, byte offset, GPUVA, page count, protection].
 * UNMAP: handle=context, args=[GPUVA, page count, 0, 0, 0].
 * UNMAP_BO: actual Client, handle=context,
 *   args=[BO, byte offset, GPUVA, page count, 0]. Atomic uncertain-MAP cleanup:
 *   only matching BO/page leaves are removed; empty/other-object leaves stay.
 *   A matching BO at an unexpected page offset rejects the entire batch.
 *   Success result=[processed range bytes, 0, 0, 0], not removed-page bytes.
 *   Inactive/no-task contexts only; does not cancel pending mapping grants.
 * TASK_PROGRESS: actual Client, handle=task, args=[channel, 0, 0, 0, 0].
 *   Fresh trusted STATUS_UPDATE and protected per-queue prefix observation.
 *   SUCCESS result=[member mask, member count, participating queue mask, 0].
 *   Bit i describes staged array member i, including duplicate queue members.
 *   INCOMPLETE returns [0, member count, queue mask, 0]: no fresh snapshot.
 *   Never STOPs, returns CPU cache ownership, retires or authorizes a fence.
 *   Even an all-members mask is not TASK_COMPLETE/RETURN/RETIRE success.
 * TASK_PUBLISH: actual Client, handle=task,
 *   args=[channel, cumulative member mask, 0, 0, 0]. Requires completed READY.
 *   A monotonic prefix on EACH queue; one queue need not wait for another.
 *   Publishes only the authorized INSERT prefixes before or after START.
 *   Exact replay checks live state without rewriting input or notifying.
 *   SUCCESS result=[published mask, member count, participating queue mask, 0].
 *   Publication/ACK is not task completion, CPU cache return or a fence.
 * TASK_HEAP_EVENT: actual Client, handle=task, args=[channel, 0, 0, 0, 0].
 *   SUCCESS=[event, heap GPUVA, in_flight | (pending_frag << 32), queue].
 *   All-zero SUCCESS means no pending event. No HPA or firmware pointer.
 * TASK_HEAP_GROW: actual Client, handle=task,
 *   args=[channel, exact event, fresh BO, GPUVA, 0]. BO=GPUVA=0 means native
 *   ENOMEM fallback. INCOMPLETE=[0,event,cumulative pages,queue] requires the
 *   same BO/VA; SUCCESS=[1,event,total pages,queue] means event acceptance,
 *   never task completion or CPU ownership. Errors retain uncertain mappings.
 * QUERY: handle=context, args=[GPUVA, 0, 0, 0, 0].
 *   result=[mapped pages, quarantined, activated, permanently revoked].
 * CONTEXT_ACTIVATE: service caller, handle=context, args=[AS slot, 0, 0, 0, 0].
 *   A trusted backend installs the root; the reply never contains its HPA.
 *   Requires SERVICE_ISOLATE first, a stopped MCU/GPU, and a nonzero AS slot.
 *   PT_INSTALL capability is separate from execution. Once installed, backing
 *   remains pinned until trusted RELEASE or RESET of the isolated service;
 *   no per-context stop yet.
 * DESTROY: handle=object/context, zero args. Status 4 requires another
 * BO_DESTROY call; no registered source pages may be freed prematurely.
 * Version capability bit 0=private registration, bit 1=PT construction.
 * These bits do not advertise secure GPU execution or hardware GPC support.
 * BO_INSPECT/CONTEXT_INSPECT: service caller, handle=authenticated channel,
 *   args=[object/context handle, 0, 0, 0, 0]; returns metadata, never addresses.
 * SERVICE_MAP: service caller, handle=context,
 *   args=[channel, authorization, byte offset, GPUVA, (page count << 8) | protection].
 *   Must consume the Client's exact authorization in sequential batches.
 * SERVICE_UNMAP: service caller, handle=context,
 *   args=[channel, GPUVA, page count, 0, 0].
 * MAP_AUTHORIZE: Client caller, handle=context,
 *   args=[BO, byte offset, GPUVA, page count, protection]; returns opaque grant.
 * MAP_CANCEL: Client caller, handle=authorization, zero args.
 * SERVICE_MAP_RELEASE: service caller, handle=context,
 *   args=[channel, authorization, 0, 0, 0]; releases unused authorization.
 * SERVICE_ISOLATE: actual GPU service caller, all inputs zero. Revoke its
 *   raw MMIO alias, verify GPU reset and retire old private contexts. Success
 *   returns result[0]=1; repeated calls preserve new contexts. This irreversible
 *   handoff retains metadata service identity, not GPU execution permission.
 *   Stop the native driver before invoking it: old MMIO accesses will fault.
 *   On failure the service stays quarantined and all data references remain.
 * FW_BEGIN: isolated service, handle=0, args=[image bytes, 0, 0, 0, 0].
 * FW_WRITE: isolated service, handle=0,
 *   args=[userspace bytes pointer, count (1..4096), sequential offset, 0, 0].
 *   Kernel copies to a private page, RMM copies again into its own snapshot.
 * FW_SEAL/FW_INSPECT: isolated service, all inputs zero. Results are
 *   [state, bytes, sections, mapped size]. States: 0 empty, 1 receiving,
 *   2 verified, 3 prepared, 4 installed, 5 booted, 6 quarantined, 7 configured.
 *   RMM checks a build-pinned SHA-256 and parses the sealed private image.
 *   A sealed image is immutable until trusted reset/revocation; this is NOT
 *   a firmware boot, device attestation or permission to execute GPU tasks.
 * FW_PREPARE: isolated service, all inputs zero. Allocate RMM-private runtime
 *   backing and build MCU tables from the verified image. No root is returned.
 * FW_BOOT: isolated service, all inputs zero. Install the prepared AS0 root,
 *   enable MCU, observe the real boot indication and check its global interface.
 *   Results have the FW_INSPECT layout. Does not start any Client group/stream.
 *   Ambiguous failures quarantine runtime backing until trusted device reset.
 * FW_CONFIGURE: isolated service, all inputs zero. RMM configures its private
 *   global interface using the hardware shader mask and fixed timer policy,
 *   rings only the global doorbell, and observes the real firmware ACK within
 *   a trusted deadline. No Client queue, performance counter or IRQ enabled.
 *   Results have the FW_INSPECT layout. A timeout requires trusted reset.
 * FW_PROPERTIES: isolated service, handle=0, args=[record, 0, 0, 0, 0].
 *   After boot, record 0 returns [version, features, groups, instr_features];
 *   record 1 returns [streams/group, stream_features, suspend_bytes,
 *   protected_suspend_bytes]. These are validated snapshots, never pointers.
 * CONTROL_CREATE: isolated service, handle=0, args=[bytes, 0, 0, 0, 0].
 *   Create a distinct internal-memory object, not a Client data BO.
 * CONTROL_APPEND: isolated service, same inputs as BO_APPEND. RMM removes
 *   each original CPU mapping, completes TLBI and clears backing. A failed
 *   donation remains retained and must be retired, never retried in place.
 * CONTROL_DESTROY: actual donor, handle=object, zero args. Denied while held
 *   by firmware. Otherwise scrub and restore CPU leaves in bounded batches;
 *   status 4 means retry, failure means backing must remain allocated.
 * FW_CONTROL_BIND: isolated service, handle=control object, zero args.
 *   Bind one fully donated arena to a fixed MCU VA before FW_BOOT; no address
 *   is returned. Results=[bytes, pages, 0, 0]. Hold persists until verified
 *   whole-device reset/revocation. Does not start Client queues or tasks.
 * GROUP_CREATE: actual Client, handle=context, args=[channel, streams, 0, 0, 0].
 *   Requires configured firmware and a donated arena. Returns opaque group,
 *   streams, ordinary suspend bytes and reserved pages. Pins the matching
 *   Client context; reserves only suspend and separate queue I/O backing.
 *   No hardware slot, ring or task is published. A clearing failure returns
 *   status 2 plus a quarantined cleanup handle in result[0].
 * GROUP_DESTROY: actual Client, handle=group, zero args. Scrubs reserved pages
 *   before reuse and then drops the context hold; status 4 requires retry.
 * GROUP_INSPECT: actual Client or isolated service, handle=group,
 *   args=[channel, 0, 0, 0, 0]. The channel authenticates the other endpoint.
 *   Returns [state (1 reserved, 2 closing, 3 quarantined, 4 prepared, 5 started,
 *   6 quiesced), streams,
 *   suspend bytes, remaining pages]. Never returns a data/interface address.
 * GROUP_VALIDATE: isolated service, handle=group,
 *   args=[channel, context, streams, 0, 0]. Authenticates the actual peer and
 *   requires its exact live context, stream count and reserved group state.
 *   Returns the same metadata as INSPECT; does not authorize task execution.
 *   Optional args[3]=queue index+1 and args[4]=(priority<<32)|ring bytes
 *   additionally require the immutable queue configuration to match.
 * GROUP_CONFIGURE: actual Client, handle=group,
 *   args=[queue-config snapshot pointer, channel, count, 0, 0]. Requires
 *   count==reserved stream count. Configures protected RO GPU rings and a
 *   private completion page; no hardware slot/ring publication or execution.
 *   Results=[count, ring/completion pages, 0, 0]. Failure can retain partial
 *   resources in the existing group; typed destruction is required.
 * Registration alone does not authorize a service mapping. Authorizations
 * TASK_STAGE_BATCH: actual Client, handle=group,
 *   args=[userspace command-array pointer, channel, count (1..6), flags, 0].
 *   flags=TASK_DEFERRED keeps INSERT zero until actual Client TASK_PUBLISH;
 *   flags=0 retains the diagnostic all-members publication path.
 *   TASK_MAPPING_VERSION (CAP_TASK_MAPPING_VERSION) returns the authoritative
 *   mapping version in result[3], under the acquired context mapping hold.
 *   Without this flag result[3] remains zero for existing diagnostic callers.
 *   Kernel copies array to a private page, RMM snapshots it once. Each member
 *   has 64-byte aligned start and 8-byte aligned size, or both zero for a
 *   fence-only member. The whole batch walks at most 512 command pages,
 *   including repeated pages, and takes ONE context mapping/cache reference.
 *   Returns [token, count, active queue mask, 0]. Existing task lifecycle
 *   operations apply to the entire batch; legacy queue return fields describe
 *   its first member. Same-queue order is preserved; all queues start together
 *   and every participating queue must complete before trusted retirement.
 * TASK_STAGE_HINT: optional CAP_TASK_STAGE_HINT, same snapshot as STAGE_BATCH,
 *   count=1, flags includes TASK_DEFERRED, args[4]=page-aligned hint GPU VA.
 *   RMM checks actual Client-owned single-page RW/XN/NC backing and unchanged
 *   original command ranges; adds an advisory write to its protected wrapper.
 *   Neither hint contents nor operation success prove task completion.
 * TASK_CANCEL: actual Client, handle=token, all args zero. Prelaunch only;
 *   drops mapping hold and invalidates token. Active/uncertain contexts retain.
 * TASK_VALIDATE: actual service, handle=token,
 *   args=[channel, context, group, 0, 0]. Checks actual Client and exact group/
 *   context; returns [queue_index, stream_bytes, latest_flush, 0], no addresses.
 * The experimental private DRM frontend uses the kernel typed wrappers for
 * ready queue-head slices. Raw diagnostic calls are not DRM submissions and
 * cannot mutate kernel-managed tokens. Full execution capability stays clear
 * pending implicit reservation integration and real Realm/GPU validation.
 * TASK_PREPARE: actual service, same inputs as TASK_VALIDATE. RMM chooses AS/
 *   CSG slots, installs its Client root with trusted MCU running, copies the
 *   private wrapper to a protected ring and configures STOP queue/group inputs.
 *   Results=[group state 4 (prepared), queue_index, 0, 0], no addresses/slots.
 *   Does not START, ring a doorbell, enable IRQs or authorize execution. Exact
 *   replay checks the installed root without republishing. Any partial work
 *   retains mappings/resources until trusted whole-device reset.
 * TASK_READY: actual Client, handle=token, args=[channel, 0, 0, 0, 0]. Only
 *   after TASK_PREPARE and all CPU writes are complete. For flags=0, all task
 *   dependencies must also be complete. Deferred tasks establish each member's
 *   device dependencies before its TASK_PUBLISH instead.
 *   RMM clean+invalidates private mapped data pages to PoC in bounded batches;
 *   internal control pages are excluded. Client must stop CPU writes until
 *   trusted cache return through TASK_RETURN. Returns
 *   [ready (0/1), queue, cumulative data pages, 0]; status 4 means repeat the
 *   same call. Cursor and task identity are private; no supplied PA or cursor.
 *   Exact ready replay performs no further page sync. Failures retain backing
 *   until trusted device reset. Does not START, ring a doorbell or prove GPU
 *   completion. The Client frontend establishes dependencies before this call.
 * TASK_START: actual isolated service, same inputs as TASK_VALIDATE. Requires
 *   the exact Client token to have completed PREPARE and READY. RMM publishes
 *   protected CS/CSG/global requests, rings the fixed global doorbell and
 *   checks real firmware ACKs. Returns [state 5 (started), queue, 0, 0]. This
 *   proves launch acceptance, not task completion or cache return. Exact
 *   replay checks state without republishing. A failed/ambiguous launch is
 *   retained until trusted reset; it cannot be retried as a fresh launch.
 * TASK_QUIESCE: actual isolated service, same inputs as TASK_VALIDATE. RMM
 *   issues CS STOP/CSG TERMINATE for the exact started token, checks actual
 *   firmware ACKs and then flushes/disables the matching Client AS. Returns
 *   [6 QUIESCED, queue, 0, 0]. This is abort/quiescence, NOT task success or
 *   permission to access/release data: backing, task and cache holds remain.
 *   Exact replay checks stopped/disabled hardware without repeating writes.
 *   Partial/failed stop or AS disable retains references until trusted reset.
 * TASK_RETURN: actual Client, handle=token, args=[channel, 0, 0, 0, 0].
 *   Requires successful TASK_QUIESCE. Every bounded batch rechecks actual
 *   firmware STOP ACKs and disabled AS, then invalidates owned private data
 *   pages for CPU access. Returns [returned (0/1), queue, cumulative pages, 0];
 *   INCOMPLETE requires the same Client/token to continue. Until full success
 *   Client must not access the data. Exact replay rechecks hardware without
 *   further data invalidation. No task success or resource retirement claim;
 *   all mappings, task/cache/backing and AS leases remain held. No new launch.
 * TASK_RETIRE: actual Client, same inputs as TASK_RETURN, after full return.
 *   Rechecks stopped/disabled hardware, scrubs protected group pages in bounded
 *   batches, clears old firmware inputs, then retires exact task/AS/CSG/cache
 *   holds. Returns [retired (0/1), queue, cumulative scrubbed pages, 0]; repeat
 *   INCOMPLETE with the same token. Success invalidates the token; a lost reply
 *   must not be treated as authority to replay a task. Group reservation and
 *   BO mappings remain; they can be reused or explicitly destroyed/unmapped.
 *   Does not assert successful execution. Failure retains refs until reset.
 * TASK_COMPLETE: original Client, handle=token, args=[channel, 0, 0, 0, 0].
 *   RMM requests fresh firmware STATUS_UPDATE, verifies its matching ACK,
 *   protected ring consumption, zero pending scoreboards/unblocked status,
 *   exact completion sequence and zero error. Counter alone is insufficient.
 *   Valid but unfinished snapshots return INCOMPLETE, [0, queue, 0, 0]. On
 *   completion evidence RMM stops/drains/disables the exact AS before returning
 *   SUCCESS, [1, queue, 0, 0]. Prior explicit abort cannot become success.
 *   Exact completed replay is check-only. CPU data access still requires
 *   TASK_RETURN; release/reuse requires TASK_RETIRE. Uncertain ACK/read/fault
 *   retains resources quarantined. The private frontend only signals successful
 *   task fences after COMPLETE plus full RETURN and RETIRE.
 * MAPPING_CHECK: actual Client, handle=context, args=[BO, byte offset,
 *   GPUVA, page count, protection]. For an unmapped-range check use BO=0,
 *   offset=0 and protection=0. At most 512 pages. RMM checks its actual PTEs,
 *   private object tags, exact backing/permissions/cache mode; rejects revoked
 *   or quarantined contexts. Returns [verified bytes, mapping epoch, 0, 0].
 *   Compare the non-wrapping epoch across all batches; no HPA is disclosed.
 *   Snapshot evidence only, not a mapping lease or GPU completion proof.
 * Mapping grants hold BO/context refs and do not authorize tasks or CPU sharing. UNMAP is
 * restricted to the actual Client's context but may deny service; launch
 * ordering, dependencies and completion integrity require the trusted backend.
 */
struct realm_gpu_call {
	__u64 operation;
	__u64 handle;
	__u64 args[5];
	__u64 status;
	__u64 result[4];
};

struct realm_gpu_task_command {
	__u64 start;
	__u32 bytes;
	__u32 queue;
	__u32 latest_flush;
	__u32 pad;
};

struct realm_gpu_queue_config {
	__u32 ring_bytes;
	__u32 priority;
};

#define REALM_GPU_CALL _IOWR('X', 0x03, struct realm_gpu_call)

/* Allocate zeroed Client-private pages and register them with RMM. The returned
 * fd supports shared, non-executable WB mmap; it is not a dma-buf and conveys
 * no mapping to Proxy. Closing the last reference requests trusted revocation.
 * Backing remains pinned if RMM cannot revoke it. Reserved/output inputs must
 * be zero. This interface alone does not authorize GPU execution.
 */
struct realm_gpu_alloc {
	__u64 channel;
	__u64 size;
	__u32 access;
	__u32 reserved;
	__u64 handle;
	__s32 fd;
	__u32 pad;
};

#define REALM_GPU_ALLOC _IOWR('X', 0x04, struct realm_gpu_alloc)

/* Same layout, channel/access and all output inputs must be zero. Isolated
 * Proxy allocates internal backing and donates CPU access to RMM. The fd
 * controls lifetime only: mmap/read/write never expose donated bytes.
 */
#define REALM_GPU_CONTROL_ALLOC _IOWR('X', 0x05, struct realm_gpu_alloc)

#endif
