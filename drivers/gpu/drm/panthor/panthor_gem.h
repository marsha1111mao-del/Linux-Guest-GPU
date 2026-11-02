/* SPDX-License-Identifier: GPL-2.0 or MIT */
/* Copyright 2019 Linaro, Ltd, Rob Herring <robh@kernel.org> */
/* Copyright 2023 Collabora ltd. */

#ifndef __PANTHOR_GEM_H__
#define __PANTHOR_GEM_H__

#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_mm.h>

#include <linux/iosys-map.h>
#include <linux/rwsem.h>

struct panthor_vm;
struct proxy_vmshm_object;

/* Kernel-only initialization followed by exclusive GPU ownership. Never a
 * userspace BO flag. The creator must hand off caches before publishing it.
 */
#define PANTHOR_BO_GPU_ONLY BIT(31)

/**
 * struct panthor_gem_object - Driver specific GEM object.
 */
struct panthor_gem_object {
	/** @base: Inherit from drm_gem_shmem_object. */
	struct drm_gem_shmem_object base;

	/**
	 * @exclusive_vm_root_gem: Root GEM of the exclusive VM this GEM object
	 * is attached to.
	 *
	 * If @exclusive_vm_root_gem != NULL, any attempt to bind the GEM to a
	 * different VM will fail.
	 *
	 * All FW memory objects have this field set to the root GEM of the MCU
	 * VM.
	 */
	struct drm_gem_object *exclusive_vm_root_gem;

	/**
	 * @gpuva_list_lock: Custom GPUVA lock.
	 *
	 * Used to protect insertion of drm_gpuva elements to the
	 * drm_gem_object.gpuva.list list.
	 *
	 * We can't use the GEM resv for that, because drm_gpuva_link() is
	 * called in a dma-signaling path, where we're not allowed to take
	 * resv locks.
	 */
	struct mutex gpuva_list_lock;

	/** @flags: DRM BO flags and the private PANTHOR_BO_GPU_ONLY role. */
	u32 flags;

	/**
	 * @realm_gpu_shared: True when shmem pages are pinned for trusted local
	 * GPU access from a Realm. The pages stay private; Panthor receives
	 * RMM-validated HPA entries in its GPU page tables.
	 */
	bool realm_gpu_shared;

	/**
	 * @realm_gpu_shared_pages: Legacy conversion counter. Realm passthrough
	 * keeps it at zero because pages are no longer decrypted/shared.
	 */
	u32 realm_gpu_shared_pages;

	/**
	 * @realm_gpu_shared_pinned: True when the object holds a lifetime shmem
	 * pin for @realm_gpu_shared.
	 */
	bool realm_gpu_shared_pinned;

	/**
	 * @vmshm_payload: vmshm-object backing for shared GPU virtualization BOs.
	 *
	 * When set, VM_BIND maps this payload directly instead of using the shmem
	 * GEM page list. The object is pinned for the GEM lifetime.
	 */
	struct proxy_vmshm_object *vmshm_payload;
	struct drm_gem_object *vmshm_vm_root_gem;
	/* Metadata only: these Client pages never have Proxy shmem/CPU backing. */
	u64 rmm_private_handle;
	u64 rmm_channel;
};

/**
 * struct panthor_kernel_bo - Kernel buffer object.
 *
 * These objects are only manipulated by the kernel driver and not
 * directly exposed to the userspace. The GPU address of a kernel
 * BO might be passed to userspace though.
 */
struct panthor_kernel_bo {
	/**
	 * @obj: The GEM object backing this kernel buffer object.
	 */
	struct drm_gem_object *obj;

	/**
	 * @vm: VM this private buffer is attached to.
	 */
	struct panthor_vm *vm;

	/**
	 * @va_node: VA space allocated to this GEM.
	 */
	struct drm_mm_node va_node;

	/**
	 * @kmap: Kernel CPU mapping of @gem.
	 */
	void *kmap;

	/** @gpu_owned: CPU initialization has ended; further vmap is forbidden. */
	bool gpu_owned;
};

static inline
struct panthor_gem_object *to_panthor_bo(struct drm_gem_object *obj)
{
	return container_of(to_drm_gem_shmem_obj(obj), struct panthor_gem_object, base);
}

bool panthor_gem_realm_gpu_enabled(void);
bool panthor_gem_needs_realm_sync(struct panthor_gem_object *bo);
int panthor_gem_sync_realm_bo_for_device(struct panthor_gem_object *bo,
					 size_t offset, size_t len);
int panthor_gem_sync_realm_bo_for_cpu(struct panthor_gem_object *bo,
				      size_t offset, size_t len);

struct drm_gem_object *panthor_gem_create_object(struct drm_device *ddev, size_t size);

struct drm_gem_object *
panthor_gem_prime_import_sg_table(struct drm_device *ddev,
				  struct dma_buf_attachment *attach,
				  struct sg_table *sgt);

int
panthor_gem_create_with_handle(struct drm_file *file,
				       struct drm_device *ddev,
				       struct panthor_vm *exclusive_vm,
				       u64 *size, u32 flags, uint32_t *handle);
int
panthor_gem_create_vmshm_with_handle(struct drm_file *file,
				     struct drm_device *ddev,
				     struct panthor_vm *exclusive_vm,
				     u64 *size, u32 flags, uint32_t *handle,
				     struct proxy_vmshm_object *payload);
int panthor_gem_create_private_with_handle(struct drm_file *file,
		struct drm_device *ddev, struct panthor_vm *exclusive_vm,
		u64 *size, u32 flags, u32 *handle, u64 channel, u64 private_handle);

static inline bool panthor_gem_is_private(const struct panthor_gem_object *bo)
{
	return bo && bo->rmm_private_handle;
}

static inline bool
panthor_gem_is_vmshm_backed(const struct panthor_gem_object *bo)
{
	return bo && bo->vmshm_payload;
}

static inline u64
panthor_kernel_bo_gpuva(struct panthor_kernel_bo *bo)
{
	return bo->va_node.start;
}

static inline size_t
panthor_kernel_bo_size(struct panthor_kernel_bo *bo)
{
	return bo->obj->size;
}

static inline int
panthor_kernel_bo_vmap(struct panthor_kernel_bo *bo)
{
	struct iosys_map map;
	int ret;

	if (bo->kmap)
		return 0;
	if (bo->gpu_owned)
		return -EACCES;

	ret = drm_gem_vmap_unlocked(bo->obj, &map);
	if (ret)
		return ret;

	bo->kmap = map.vaddr;
	return 0;
}

static inline void
panthor_kernel_bo_vunmap(struct panthor_kernel_bo *bo)
{
	if (bo->kmap) {
		struct iosys_map map = IOSYS_MAP_INIT_VADDR(bo->kmap);

		drm_gem_vunmap_unlocked(bo->obj, &map);
		bo->kmap = NULL;
	}
}

struct panthor_kernel_bo *
panthor_kernel_bo_create(struct panthor_device *ptdev, struct panthor_vm *vm,
			 size_t size, u32 bo_flags, u32 vm_map_flags,
			 u64 gpu_va);

int panthor_kernel_bo_handoff_to_gpu(struct panthor_kernel_bo *bo);
int panthor_kernel_bo_sync_for_device(struct panthor_device *ptdev,
				      struct panthor_kernel_bo *bo,
				      size_t offset, size_t len);
int panthor_kernel_bo_sync_for_cpu(struct panthor_device *ptdev,
				   struct panthor_kernel_bo *bo,
				   size_t offset, size_t len);

void panthor_kernel_bo_destroy(struct panthor_kernel_bo *bo);

#endif /* __PANTHOR_GEM_H__ */
