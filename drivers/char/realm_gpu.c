// SPDX-License-Identifier: GPL-2.0-only
/*
 * OpenCCA normal-VM GPU sharing frontend.
 *
 * Replaces the RMM private-GPU interface of the 1170 client with local
 * Guest-RAM BOs, a single-step GPA VM_BIND RPC, a proxy GROUP_SUBMIT RPC and
 * a shared completion page. No RMM, no EL3 and no security checks.
 */
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/highmem.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/opencca_hvc.h>
#include <linux/panthor_vmshm.h>
#include <linux/realm_gpu.h>
#include <linux/refcount.h>
#include <linux/shrinker.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmshm_comm.h>
#include <linux/vmalloc.h>
#include <asm/cacheflush.h>

#define PRIVATE_MAX_PAGES	(512UL * 1024UL * 1024UL / PAGE_SIZE)
#define PRIVATE_GPU_VA_END	0x0000ffffff000000ULL

struct realm_gpu_bo_cache {
	refcount_t refs;
	struct list_head idle_lru, link;
	unsigned long idle_pages, max_pages, peak_pages;
	u32 idle_slots, max_slots;
	u64 hits, misses, rejected, evicted, pressure;
	u64 clear_ns, reused_bytes;
	u64 channel;
	u32 access;
	bool closing;
};

struct realm_gpu_bo {
	struct list_head link;
	struct list_head cache_link;
	struct page **pages;
	unsigned long nr_pages;
	u64 handle;
	struct realm_gpu_bo_cache *cache;
	refcount_t refs;
	bool control;
	void *clear_wc;
};

static DEFINE_MUTEX(gpu_lock);
static DEFINE_MUTEX(mapping_descriptor_lock);
static LIST_HEAD(private_bos);
static LIST_HEAD(private_bo_caches);
static atomic_long_t bo_cache_pages = ATOMIC_LONG_INIT(0);
static unsigned int bo_cache_slots = 16;
module_param(bo_cache_slots, uint, 0444);
MODULE_PARM_DESC(bo_cache_slots, "Per-DRM-file idle BO slots (0..64)");
static unsigned int bo_cache_mib = 256;
module_param(bo_cache_mib, uint, 0444);
MODULE_PARM_DESC(bo_cache_mib, "Per-DRM-file idle BO MiB (0..256)");
static LIST_HEAD(private_contexts);
static LIST_HEAD(private_groups);
static LIST_HEAD(private_tasks);
static LIST_HEAD(private_heaps);
static u64 next_bo_handle = 1;
static u64 next_context_handle = 1;
static u64 next_group_handle = 1;
static u64 next_task_handle = 1;
static bool clear_reused_bo = true;
static bool bo_stats;
module_param(bo_stats, bool, 0444);
module_param(clear_reused_bo, bool, 0444);
MODULE_PARM_DESC(clear_reused_bo, "Zero data BOs reused within the same DRM file");

struct realm_gpu_context {
	struct list_head link;
	u64 handle;
	u64 mapping_version;
	u64 va_split;
	u32 vm_id;
	u64 session_id;
};

struct realm_gpu_group {
	struct list_head link;
	u64 handle;
	u64 context;
	u64 session_id;
	u32 proxy_handle;
	u32 streams;
	struct realm_gpu_queue_config queues[REALM_GPU_MAX_GROUP_STREAMS];
};

struct realm_gpu_task {
	struct list_head link;
	u64 handle;
	u64 context;
	u64 mapping_version;
	u64 session_id;
	u32 proxy_group;
	u32 queue, count;
	bool submitted;
	bool completed;
	struct realm_gpu_task_command commands[REALM_GPU_TASK_BATCH_MAX];
};

struct realm_gpu_heap {
	struct list_head link;
	u64 context, base, bytes;
	u32 initial_chunks, chunk_size, max_chunks, target_in_flight;
	refcount_t refs;
	u64 session_id, first_chunk;
	u32 native_handle;
};

static struct realm_gpu_bo *bo_alloc_pages(u64 bytes, u32 access)
{
	struct realm_gpu_bo *bo;
	unsigned long nr_pages = PAGE_ALIGN(bytes) / PAGE_SIZE;
	unsigned long i;

	if (!bytes || nr_pages > PRIVATE_MAX_PAGES)
		return ERR_PTR(-EINVAL);

	bo = kzalloc(sizeof(*bo), GFP_KERNEL);
	if (!bo)
		return ERR_PTR(-ENOMEM);
	INIT_LIST_HEAD(&bo->cache_link);
	bo->pages = kvcalloc(nr_pages, sizeof(*bo->pages), GFP_KERNEL);
	if (!bo->pages) {
		kfree(bo);
		return ERR_PTR(-ENOMEM);
	}
	for (i = 0; i < nr_pages; i++) {
		bo->pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!bo->pages[i]) {
			while (i--)
				__free_page(bo->pages[i]);
			kvfree(bo->pages);
			kfree(bo);
			return ERR_PTR(-ENOMEM);
		}
		/* Remove dirty WB zeroing before exposing the page through WC. */
		dcache_clean_inval_poc((unsigned long)page_address(bo->pages[i]),
				       (unsigned long)page_address(bo->pages[i]) + PAGE_SIZE);
	}
	bo->nr_pages = nr_pages;
	refcount_set(&bo->refs, 1);
	mutex_lock(&gpu_lock);
	bo->handle = next_bo_handle++;
	list_add(&bo->link, &private_bos);
	mutex_unlock(&gpu_lock);
	return bo;
}

struct realm_gpu_bo *realm_gpu_bo_alloc(u64 channel, u64 bytes, u32 access)
{
	return bo_alloc_pages(bytes, access);
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_alloc);

struct realm_gpu_bo_cache *
realm_gpu_bo_cache_create(u64 channel, u32 access)
{
	struct realm_gpu_bo_cache *cache;

	cache = kzalloc(sizeof(*cache), GFP_KERNEL);
	if (!cache)
		return NULL;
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
	return cache;
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_cache_create);

static void bo_cache_put(struct realm_gpu_bo_cache *cache)
{
	if (cache && refcount_dec_and_test(&cache->refs))
		kfree(cache);
}

static void bo_cache_detach_locked(struct realm_gpu_bo_cache *cache,
				   struct realm_gpu_bo *bo)
{
	list_del_init(&bo->cache_link);
	cache->idle_slots--;
	cache->idle_pages -= bo->nr_pages;
	atomic_long_sub(bo->nr_pages, &bo_cache_pages);
}

static unsigned long bo_release_locked(struct realm_gpu_bo *bo)
{
	unsigned long i, pages = bo->nr_pages;

	if (bo->clear_wc) {
		vunmap(bo->clear_wc);
		bo->clear_wc = NULL;
	}
	list_del(&bo->link);
	for (i = 0; i < bo->nr_pages; i++)
		if (bo->pages[i])
			__free_page(bo->pages[i]);
	kvfree(bo->pages);
	kfree(bo);
	return pages;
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

static bool bo_cache_prepare_mapping(struct realm_gpu_bo *bo)
{
	if (!bo->clear_wc)
		bo->clear_wc = vmap(bo->pages, bo->nr_pages, VM_MAP,
				    pgprot_writecombine(PAGE_KERNEL));
	return bo->clear_wc != NULL;
}

void realm_gpu_bo_cache_close(struct realm_gpu_bo_cache *cache)
{
	if (!cache)
		return;
	mutex_lock(&gpu_lock);
	cache->closing = true;
	list_del_init(&cache->link);
	pr_info("normal-vm: BO_CACHE hits=%llu misses=%llu rejected=%llu evicted=%llu pressure=%llu clear_ns=%llu reused_bytes=%llu peak_pages=%lu slots=%u budget_pages=%lu\n",
		cache->hits, cache->misses, cache->rejected, cache->evicted,
		cache->pressure, cache->clear_ns, cache->reused_bytes,
		cache->peak_pages, cache->max_slots, cache->max_pages);
	while (!list_empty(&cache->idle_lru))
		bo_cache_evict_locked(cache);
	mutex_unlock(&gpu_lock);
	bo_cache_put(cache);
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_cache_close);

struct realm_gpu_bo *
realm_gpu_bo_alloc_cached(struct realm_gpu_bo_cache *cache, u64 bytes)
{
	struct realm_gpu_bo *bo = NULL, *candidate;
	struct realm_gpu_bo_cache *bo_cache = NULL;
	u64 started = 0, clear_ns = 0;

	if (!cache)
		return bo_alloc_pages(bytes, 0);
	if (!bytes || !PAGE_ALIGNED(bytes) ||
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
	if (bo && !bo_cache_prepare_mapping(bo)) {
		bo_cache = bo->cache;
		bo->cache = NULL;
		mutex_lock(&gpu_lock);
		refcount_set(&bo->refs, 0);
		bo_release_locked(bo);
		mutex_unlock(&gpu_lock);
		if (bo_cache)
			bo_cache_put(bo_cache);
		bo_cache_put(cache);
		return ERR_PTR(-ENOMEM);
	}
	mutex_lock(&gpu_lock);
	if (bo) {
		if (!cache->closing && !bo->control) {
			if (clear_reused_bo) {
				started = bo_stats ? ktime_get_ns() : 0;
				memset_io((void __iomem *)bo->clear_wc, 0,
					  bo->nr_pages * PAGE_SIZE);
				wmb();
				if (bo_stats)
					clear_ns = ktime_get_ns() - started;
			}
			if (bo_stats) {
				cache->clear_ns += clear_ns;
				cache->reused_bytes += bytes;
			}
			cache->hits++;
		} else {
			cache->rejected++;
			bo_cache = bo->cache;
			bo->cache = NULL;
			refcount_set(&bo->refs, 0);
			bo_release_locked(bo);
			bo = NULL;
		}
	}
	if (!bo)
		cache->misses++;
	mutex_unlock(&gpu_lock);
	if (bo_cache)
		bo_cache_put(bo_cache);
	if (!bo) {
		bo = bo_alloc_pages(bytes, cache->access);
		if (IS_ERR(bo)) {
			bo_cache_put(cache);
			return bo;
		}
	}
	mutex_lock(&gpu_lock);
	if (!bo->cache && !cache->closing && cache->max_slots &&
	    bytes >= SZ_1M &&
	    bo->nr_pages <= cache->max_pages) {
		refcount_inc(&cache->refs);
		bo->cache = cache;
	}
	mutex_unlock(&gpu_lock);
	bo_cache_put(cache);
	return bo;
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_alloc_cached);

int realm_gpu_bo_set_uncached(struct realm_gpu_bo *bo)
{
	/* Normal Guest RAM uses WC aliases; no BO_UNCACHED transition. */
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_set_uncached);

struct realm_gpu_bo *realm_gpu_control_alloc(u64 bytes)
{
	struct realm_gpu_bo *bo = bo_alloc_pages(bytes, 0);

	if (!IS_ERR(bo))
		bo->control = true;
	return bo;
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
	    bo->nr_pages <= cache->max_pages && !bo->control) {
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

	return pages ?: SHRINK_EMPTY;
}

static unsigned long bo_cache_scan(struct shrinker *shrinker,
				   struct shrink_control *sc)
{
	struct realm_gpu_bo_cache *cache;
	unsigned long freed = 0;
	unsigned int objects = 0;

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

	shrinker = shrinker_alloc(0, "normal-vm-bo-cache");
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
	return bo ? bo->handle : 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_handle);

static void realm_gpu_bo_vma_open(struct vm_area_struct *vma)
{
	struct realm_gpu_bo *bo = vma->vm_private_data;

	refcount_inc(&bo->refs);
}

static void realm_gpu_bo_vma_close(struct vm_area_struct *vma)
{
	realm_gpu_bo_put(vma->vm_private_data);
}

static const struct vm_operations_struct realm_gpu_bo_vm_ops = {
	.open = realm_gpu_bo_vma_open,
	.close = realm_gpu_bo_vma_close,
};

int realm_gpu_bo_mmap(struct realm_gpu_bo *bo, struct vm_area_struct *vma,
		      u64 offset)
{
	unsigned long pfn, i, nr = vma_pages(vma);

	if (!bo || !IS_ALIGNED(offset, PAGE_SIZE) ||
	    (offset >> PAGE_SHIFT) > bo->nr_pages ||
	    nr > bo->nr_pages - (offset >> PAGE_SHIFT))
		return -EINVAL;
	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	for (i = 0; i < nr; i++) {
		pfn = page_to_pfn(bo->pages[(offset >> PAGE_SHIFT) + i]);
		if (vm_insert_page(vma, vma->vm_start + (i << PAGE_SHIFT),
				   pfn_to_page(pfn)))
			return -EFAULT;
	}
	vma->vm_ops = &realm_gpu_bo_vm_ops;
	vma->vm_private_data = bo;
	realm_gpu_bo_vma_open(vma);
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_bo_mmap);

int realm_gpu_private_call(struct realm_gpu_call *call)
{
	return realm_gpu_private_call_checked(call);
}
EXPORT_SYMBOL_GPL(realm_gpu_private_call);

int realm_gpu_private_call_checked(struct realm_gpu_call *call)
{
	if (!call)
		return -EINVAL;
	/* The ordinary VM protocol has no RMM control service. */
	return -EOPNOTSUPP;
}
EXPORT_SYMBOL_GPL(realm_gpu_private_call_checked);

void realm_gpu_reap_private(void)
{
}
EXPORT_SYMBOL_GPL(realm_gpu_reap_private);

struct realm_gpu_context *realm_gpu_context_create(u64 channel)
{
	struct realm_gpu_context *context;

	context = kzalloc(sizeof(*context), GFP_KERNEL);
	if (!context)
		return ERR_PTR(-ENOMEM);
	mutex_lock(&gpu_lock);
	context->handle = next_context_handle++;
	list_add(&context->link, &private_contexts);
	mutex_unlock(&gpu_lock);
	context->mapping_version = 1;
	return context;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_create);

u64 realm_gpu_context_handle(const struct realm_gpu_context *context)
{
	return context ? context->handle : 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_handle);

void realm_gpu_context_set_vm_id(struct realm_gpu_context *context, u32 vm_id,
				 u64 session_id)
{
	if (context) {
		WRITE_ONCE(context->vm_id, vm_id);
		context->session_id = session_id;
	}
}
EXPORT_SYMBOL_GPL(realm_gpu_context_set_vm_id);

int realm_gpu_context_set_va_split(struct realm_gpu_context *context, u64 start)
{
	if (!context)
		return -EINVAL;
	context->va_split = start;
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_set_va_split);

u64 realm_gpu_context_user_va_range(const struct realm_gpu_context *context)
{
	return context && context->va_split ? context->va_split : PRIVATE_GPU_VA_END;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_user_va_range);

/*
 * Map a locally allocated BO range into the Proxy's GPU VM. The Proxy
 * resolves the Client GPA through the KVM client_gpa_to_hpa HVC and installs
 * real GPU PTEs; a NULL BO unmaps the range.
 */
int realm_gpu_context_map(struct realm_gpu_context *context,
			  struct realm_gpu_bo *bo, u64 offset, u64 va,
			  u64 bytes, u32 prot, u64 *version)
{
	struct panthor_vmshm_vm_bind_gpa_req req = { 0 };
	struct panthor_vmshm_vm_bind_gpa_rsp rsp = { 0 };
	u64 *gpas;
	struct vmshm_gpa_extent *extents;
	u32 extent_count = 0;
	unsigned long first = offset >> PAGE_SHIFT;
	unsigned long pages = bytes >> PAGE_SHIFT;
	unsigned long i;
	bool use_extents = true;
	int ret;

	if (!context || !version || !bytes ||
	    !IS_ALIGNED(va | bytes | offset, SZ_4K))
		return -EINVAL;

	if (bo && (first > bo->nr_pages || pages > bo->nr_pages - first ||
		   pages > VMSHM_GPA_LIST_BYTES / sizeof(u64)))
		return -EINVAL;
	req.session_id = context->session_id;
	req.client_vm_id = READ_ONCE(context->vm_id);
	req.flags = bo ? DRM_PANTHOR_VM_BIND_OP_TYPE_MAP :
			 DRM_PANTHOR_VM_BIND_OP_TYPE_UNMAP;
	if (bo && !(prot & REALM_GPU_WRITE))
		req.flags |= DRM_PANTHOR_VM_BIND_OP_MAP_READONLY;
	if (bo && !(prot & REALM_GPU_EXEC))
		req.flags |= DRM_PANTHOR_VM_BIND_OP_MAP_NOEXEC;
	req.va = va;
	req.size = bytes;
	req.allocation_id = bo ? bo->handle : 0;
	req.allocation_offset = offset;
	req.sequence = context->mapping_version + 1;
	req.mapping_version = req.sequence;

	mutex_lock(&mapping_descriptor_lock);
	if (bo) {
		gpas = client_comm_vmshm_gpa_list();
		if (!gpas) {
			mutex_unlock(&mapping_descriptor_lock);
			return -ENODEV;
		}
		extents = (struct vmshm_gpa_extent *)gpas;
		if (use_extents) {
			for (i = 0; i < pages; i++) {
				u64 gpa = page_to_phys(bo->pages[first + i]);
				u32 last = extent_count - 1;

				if (extent_count &&
				    extents[last].gpa +
				    ((u64)extents[last].count << PAGE_SHIFT) == gpa &&
				    extents[last].count < U32_MAX) {
					extents[last].count++;
					continue;
				}
				if (extent_count >= VMSHM_GPA_EXTENT_MAX) {
					use_extents = false;
					break;
				}
				extents[extent_count] = (struct vmshm_gpa_extent){
					.gpa = gpa,
					.count = 1,
				};
				extent_count++;
			}
		}
		if (!use_extents) {
			extent_count = 0;
			for (i = 0; i < pages; i++)
				WRITE_ONCE(gpas[i],
					   page_to_phys(bo->pages[first + i]));
		}
		/* Descriptor publication precedes the request ring's release store. */
		smp_wmb();
	}
	req.extent_count = use_extents ? extent_count : 0;
	ret = client_comm_vmshm_call(PANTHOR_VMSHM_MSG_VM_BIND_GPA_REQ,
				     0, &req, sizeof(req),
				     PANTHOR_VMSHM_MSG_VM_BIND_GPA_RSP,
				     &rsp, sizeof(rsp), NULL);
	mutex_unlock(&mapping_descriptor_lock);
	pr_debug("realm-gpu: VM_BIND_GPA va=0x%llx size=0x%llx allocation=%llu vm=%u ret=%d rsp.ret=%d\n",
		va, bytes, req.allocation_id, req.client_vm_id, ret, rsp.ret);
	if (ret)
		return ret;
	if (rsp.ret)
		return rsp.ret;
	context->mapping_version = req.mapping_version;
	*version = req.mapping_version;
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_map);

int realm_gpu_context_mapping_version(struct realm_gpu_context *context,
				      u64 *version)
{
	if (!context || !version)
		return -EINVAL;
	*version = context->mapping_version;
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_context_mapping_version);

int realm_gpu_task_mapping_version(struct realm_gpu_context *context,
				   struct realm_gpu_task *task, u64 *version)
{
	if (!context || !task || !version)
		return -EINVAL;
	*version = context->mapping_version;
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_mapping_version);

void realm_gpu_context_put(struct realm_gpu_context *context)
{
	if (!context)
		return;
	mutex_lock(&gpu_lock);
	list_del(&context->link);
	mutex_unlock(&gpu_lock);
	kfree(context);
}
EXPORT_SYMBOL_GPL(realm_gpu_context_put);

struct realm_gpu_heap *
realm_gpu_heap_create(struct realm_gpu_context *context, u64 channel,
		      u32 initial_chunks, u32 chunk_size, u32 max_chunks,
		      u32 target_in_flight)
{
	struct realm_gpu_heap *heap;
	struct panthor_vmshm_native_heap_req req = { 0 };
	struct panthor_vmshm_native_heap_rsp rsp = { 0 };
	int ret;

	if (!context)
		return ERR_PTR(-EINVAL);
	req.session_id = context->session_id;
	req.args.vm_id = context->vm_id;
	req.args.initial_chunk_count = initial_chunks;
	req.args.chunk_size = chunk_size;
	req.args.max_chunks = max_chunks;
	req.args.target_in_flight = target_in_flight;
	ret = client_comm_vmshm_call(PANTHOR_VMSHM_MSG_NATIVE_HEAP_REQ, 0,
		&req, sizeof(req), PANTHOR_VMSHM_MSG_NATIVE_HEAP_RSP,
		&rsp, sizeof(rsp), NULL);
	if (ret || rsp.ret)
		return ERR_PTR(ret ? ret : rsp.ret);

	heap = kzalloc(sizeof(*heap), GFP_KERNEL);
	if (!heap)
		return ERR_PTR(-ENOMEM);
	heap->context = context ? context->handle : 0;
	heap->base = rsp.args.tiler_heap_ctx_gpu_va;
	heap->first_chunk = rsp.args.first_heap_chunk_gpu_va;
	heap->native_handle = rsp.args.handle;
	heap->session_id = context->session_id;
	heap->initial_chunks = initial_chunks;
	heap->chunk_size = chunk_size;
	heap->max_chunks = max_chunks;
	heap->target_in_flight = target_in_flight;
	refcount_set(&heap->refs, 1);
	mutex_lock(&gpu_lock);
	list_add(&heap->link, &private_heaps);
	mutex_unlock(&gpu_lock);
	return heap;
}
EXPORT_SYMBOL_GPL(realm_gpu_heap_create);

u64 realm_gpu_heap_context_va(const struct realm_gpu_heap *heap)
{
	return heap ? heap->base : 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_heap_context_va);

u64 realm_gpu_heap_first_chunk_va(const struct realm_gpu_heap *heap)
{
	return heap ? heap->first_chunk : 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_heap_first_chunk_va);

void realm_gpu_heap_put(struct realm_gpu_heap *heap)
{
	struct panthor_vmshm_native_heap_req req = { 0 };
	struct panthor_vmshm_native_heap_rsp rsp;

	if (!heap || !refcount_dec_and_test(&heap->refs))
		return;
	req.session_id = heap->session_id;
	req.destroy = 1;
	req.handle = heap->native_handle;
	client_comm_vmshm_call(PANTHOR_VMSHM_MSG_NATIVE_HEAP_REQ, 0,
		&req, sizeof(req), PANTHOR_VMSHM_MSG_NATIVE_HEAP_RSP,
		&rsp, sizeof(rsp), NULL);
	mutex_lock(&gpu_lock);
	list_del(&heap->link);
	mutex_unlock(&gpu_lock);
	kfree(heap);
}
EXPORT_SYMBOL_GPL(realm_gpu_heap_put);

struct realm_gpu_group *
realm_gpu_group_create(struct realm_gpu_context *context, u64 channel,
		       u32 streams)
{
	struct realm_gpu_group *group;

	if (!context || !streams || streams > REALM_GPU_MAX_GROUP_STREAMS)
		return ERR_PTR(-EINVAL);
	group = kzalloc(sizeof(*group), GFP_KERNEL);
	if (!group)
		return ERR_PTR(-ENOMEM);
	group->context = context->handle;
	group->session_id = context->session_id;
	group->streams = streams;
	mutex_lock(&gpu_lock);
	group->handle = next_group_handle++;
	list_add(&group->link, &private_groups);
	mutex_unlock(&gpu_lock);
	return group;
}
EXPORT_SYMBOL_GPL(realm_gpu_group_create);

u64 realm_gpu_group_handle(const struct realm_gpu_group *group)
{
	return group ? group->handle : 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_group_handle);

void realm_gpu_group_set_proxy_handle(struct realm_gpu_group *group, u32 handle)
{
	if (group)
		group->proxy_handle = handle;
}
EXPORT_SYMBOL_GPL(realm_gpu_group_set_proxy_handle);

int realm_gpu_group_local_hint(struct realm_gpu_group *group,
			       struct realm_gpu_context *context, u64 channel)
{
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_group_local_hint);

int realm_gpu_group_configure(struct realm_gpu_group *group, u64 channel,
			      const struct realm_gpu_queue_config *queues,
			      u32 count)
{
	u32 i;

	if (!group || !queues || !count || count > group->streams)
		return -EINVAL;
	for (i = 0; i < count; i++)
		group->queues[i] = queues[i];
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_group_configure);

int realm_gpu_group_unusable(struct realm_gpu_group *group, u64 channel,
			     u32 streams, bool *unusable)
{
	if (!group || !unusable)
		return -EINVAL;
	*unusable = false;
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_group_unusable);

void realm_gpu_group_put(struct realm_gpu_group *group)
{
	if (!group)
		return;
	mutex_lock(&gpu_lock);
	list_del(&group->link);
	mutex_unlock(&gpu_lock);
	kfree(group);
}
EXPORT_SYMBOL_GPL(realm_gpu_group_put);

struct realm_gpu_task *
realm_gpu_task_stage(struct realm_gpu_group *group, u64 channel,
		     const struct realm_gpu_task_command *commands, u32 count,
		     bool delegate)
{
	struct realm_gpu_task *task;
	u32 i;

	if (!group || !commands || !count || count > REALM_GPU_TASK_BATCH_MAX)
		return ERR_PTR(-EINVAL);
	task = kzalloc(sizeof(*task), GFP_KERNEL);
	if (!task)
		return ERR_PTR(-ENOMEM);
	task->context = group->context;
	task->session_id = group->session_id;
	task->proxy_group = group->proxy_handle;
	task->queue = commands[0].queue;
	task->count = count;
	for (i = 0; i < count; i++)
		task->commands[i] = commands[i];
	task->mapping_version = 0;
	mutex_lock(&gpu_lock);
	task->handle = next_task_handle++;
	list_add(&task->link, &private_tasks);
	mutex_unlock(&gpu_lock);
	return task;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_stage);

u64 realm_gpu_task_handle(const struct realm_gpu_task *task)
{
	return task ? task->handle : 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_handle);

bool realm_gpu_task_has_hint(struct realm_gpu_task *task)
{
	return false;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_has_hint);

bool realm_gpu_task_hint_pending(struct realm_gpu_task *task)
{
	return false;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_hint_pending);

int realm_gpu_task_cancel_unprepared(struct realm_gpu_task *task)
{
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_cancel_unprepared);

#if IS_ENABLED(CONFIG_CLIENT_VMSHM_COMM)
static int task_completion_status(struct realm_gpu_task *task)
{
	struct panthor_vmshm_completion_page *page = client_comm_vmshm_completion_page();
	u32 i;

	if (!page)
		return false;
	for (i = 0; i < ARRAY_SIZE(page->slots); i++)
		if (smp_load_acquire(&page->slots[i].cookie) == task->handle)
			return READ_ONCE(page->slots[i].status);
	return false;
}

static int task_submit(struct realm_gpu_task *task, struct realm_gpu_call *result)
{
	struct panthor_vmshm_group_submit_req req = { 0 };
	struct panthor_vmshm_group_submit_rsp rsp = { 0 };
	u32 i;
	int ret;

	req.session_id = task->session_id;
	req.client_group_handle = task->proxy_group;
	req.job_count = task->count;
	req.sync_count = 0;
	req.pad = (u32)task->handle; /* completion cookie */
	for (i = 0; i < task->count; i++) {
		req.jobs[i].queue_index = task->commands[i].queue;
		req.jobs[i].stream_size = task->commands[i].bytes;
		req.jobs[i].stream_addr = task->commands[i].start;
		req.jobs[i].latest_flush = task->commands[i].latest_flush;
	}

	/* Complete WC writes to command/data pages before the GPU is kicked. */
	wmb();
	ret = client_comm_vmshm_call(PANTHOR_VMSHM_MSG_GROUP_SUBMIT_REQ,
				     0, &req, sizeof(req),
				     PANTHOR_VMSHM_MSG_GROUP_SUBMIT_RSP,
				     &rsp, sizeof(rsp), NULL);
	pr_debug("realm-gpu: GROUP_SUBMIT group=%u jobs=%u cookie=%u ret=%d rsp.ret=%d\n",
		task->proxy_group, task->count, (u32)task->handle, ret, rsp.ret);
	if (ret)
		return ret;
	if (rsp.ret)
		return rsp.ret;
	task->submitted = true;
	result->result[0] = 5; /* launch accepted */
	return 0;
}

int realm_gpu_task_call(struct realm_gpu_task *task, u32 operation,
			struct realm_gpu_call *result)
{
	int status;
	if (!task || !result)
		return -EINVAL;
	result->status = 0;
	memset(result->result, 0, sizeof(result->result));

	switch (operation) {
	case REALM_GPU_TASK_DISPATCH_LIVE:
	case REALM_GPU_TASK_DISPATCH_LEASE:
		return task_submit(task, result);
	case REALM_GPU_TASK_READY_LAUNCH:
	case REALM_GPU_TASK_READY_PUBLISH:
	case REALM_GPU_TASK_PUBLISH:
		return 0;
	case REALM_GPU_TASK_FINISH:
		if (!task->submitted)
			return -EINVAL;
		status = task_completion_status(task);
		if (status) {
			task->completed = true;
			return status < 0 ? status : 0;
		}
		return -EAGAIN;
	case REALM_GPU_TASK_HEAP_EVENT:
		return -EAGAIN;
	default:
		return 0;
	}
}
EXPORT_SYMBOL_GPL(realm_gpu_task_call);

int realm_gpu_task_publish(struct realm_gpu_task *task, u64 members,
			   struct realm_gpu_call *result)
{
	return 0;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_publish);

int realm_gpu_task_heap_service(struct realm_gpu_task *task)
{
	return -EAGAIN;
}
EXPORT_SYMBOL_GPL(realm_gpu_task_heap_service);
#endif

void realm_gpu_task_put(struct realm_gpu_task *task)
{
	if (!task)
		return;
	mutex_lock(&gpu_lock);
	list_del(&task->link);
	mutex_unlock(&gpu_lock);
	kfree(task);
}
EXPORT_SYMBOL_GPL(realm_gpu_task_put);

long realm_gpu_ioctl(unsigned int cmd, unsigned long arg)
{
	return -EOPNOTSUPP;
}
EXPORT_SYMBOL_GPL(realm_gpu_ioctl);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("OpenCCA normal-VM GPU sharing frontend");
