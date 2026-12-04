// SPDX-License-Identifier: GPL-2.0 or MIT
/* Cooperative native-driver suspend. RMM independently validates stop/DMA,
 * revokes access and owns reset policy; Guest sysfs is never that authority.
 */
#include <linux/arm-smccc.h>
#include <linux/cc_platform.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/rwsem.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/wait.h>
#include <asm/rsi_smc.h>
#include <drm/drm_managed.h>

#include "panthor_device.h"
#include "panthor_devfreq.h"
#include "panthor_fw.h"
#include "panthor_gpu.h"
#include "panthor_mmu.h"
#include "panthor_native.h"
#include "panthor_regs.h"
#include "panthor_sched.h"

static bool native_handoff;
module_param(native_handoff, bool, 0400);
MODULE_PARM_DESC(native_handoff, "Opt in to retained native GPU handoff; requires epoch-authorized RMM context");

enum native_phase { NATIVE_ACTIVE, NATIVE_SAVING, NATIVE_PARKED,
	NATIVE_RESTORING, NATIVE_FAILED };

struct panthor_native_state {
	struct mutex control;
	struct rw_semaphore admission;
	wait_queue_head_t wait;
	enum native_phase phase;
	atomic_t faulted;
	atomic_t awaiting_first_run;
	u32 epoch;
	u64 saves;
	u64 gate_ns, queue_save_ns, fw_stop_ns, mmu_stop_ns, restore_ns;
	u64 stopped_rmm_ns;
	u64 granted_rmm_ns, ready_rmm_ns, suspend_request_rmm_ns;
	atomic64_t first_run_rmm_ns;
};

static int native_info(u32 *epoch, u64 *clock)
{
	struct arm_smccc_res result;

	arm_smccc_1_1_smc(SMC_RSI_OPENCCA_GPU_CONTROL, 3, 0, 0, 0, 0, 0, 0, &result);
	/* phase ACTIVE=2, no lost-state bit and no reserved bits. */
	if (result.a0 != RSI_SUCCESS || !result.a1 || result.a1 > U32_MAX ||
	    result.a2 != 2)
		return -EACCES;
	*epoch = result.a1;
	*clock = result.a3;
	return 0;
}

static int native_claim(void)
{
	struct arm_smccc_res result;

	/* RESUME grants MMIO in DESIGNATED state. Bind the retained endpoint
	 * again for this generation before firmware starts or address translation
	 * and pre-clear fault reporting require the RUNNING owner state.
	 */
	arm_smccc_1_1_smc(SMC_RSI_OPENCCA_GPU_CONTROL, 0, 0, 0, 0, 0, 0, 0, &result);
	return result.a0 == RSI_SUCCESS ? 0 : -EACCES;
}

int panthor_native_init(struct panthor_device *ptdev)
{
	struct panthor_native_state *native;
	u64 clock;
	int ret;

	if (!native_handoff)
		return 0;
	if (ptdev->rmm_service || !cc_platform_has(CC_ATTR_MEM_ENCRYPT))
		return -EOPNOTSUPP;
	/* DRM files can outlive platform unbind. Keep admission/wait state
	 * alive with the referenced DRM device, including the release tail.
	 */
	native = drmm_kzalloc(&ptdev->base, sizeof(*native), GFP_KERNEL);
	if (!native)
		return -ENOMEM;
	ret = native_info(&native->epoch, &clock);
	if (ret)
		return ret;
	mutex_init(&native->control);
	init_rwsem(&native->admission);
	init_waitqueue_head(&native->wait);
	native->phase = NATIVE_ACTIVE;
	ptdev->native = native;
	return 0;
}

int panthor_native_enter(struct panthor_device *ptdev)
{
	struct panthor_native_state *native = ptdev->native;
	int ret;

	if (!native)
		return 0;
	for (;;) {
		ret = wait_event_interruptible(native->wait,
			READ_ONCE(native->phase) == NATIVE_ACTIVE ||
			READ_ONCE(native->phase) == NATIVE_FAILED ||
			atomic_read(&native->faulted));
		if (ret)
			return ret;
		if (READ_ONCE(native->phase) == NATIVE_FAILED || atomic_read(&native->faulted))
			return -EIO;
		ret = down_read_interruptible(&native->admission);
		if (ret)
			return ret;
		if (READ_ONCE(native->phase) == NATIVE_ACTIVE && !atomic_read(&native->faulted))
			return 0;
		up_read(&native->admission);
	}
}

/* Release cannot abandon DRM object teardown on EINTR. If save/recovery
 * failed, the controller must destroy this Realm; teardown must not issue
 * unowned MMIO in an attempt to make a failed context appear reusable.
 */
void panthor_native_release_enter(struct panthor_device *ptdev)
{
	struct panthor_native_state *native = ptdev->native;

	if (!native)
		return;
	for (;;) {
		wait_event(native->wait, READ_ONCE(native->phase) == NATIVE_ACTIVE);
		down_read(&native->admission);
		if (READ_ONCE(native->phase) == NATIVE_ACTIVE)
			return;
		up_read(&native->admission);
	}
}

void panthor_native_exit(struct panthor_device *ptdev)
{
	if (ptdev->native)
		up_read(&ptdev->native->admission);
}

void panthor_native_save_failed(struct panthor_device *ptdev)
{
	if (ptdev->native) {
		atomic_set(&ptdev->native->faulted, 1);
		wake_up_all(&ptdev->native->wait);
	}
}

/* Native failures are terminal for the preserved application state. A local
 * reset worker must not touch a parked GPU or silently replace that state.
 */
bool panthor_native_reset_blocked(struct panthor_device *ptdev)
{
	if (!ptdev->native)
		return false;
	panthor_native_save_failed(ptdev);
	return true;
}

void panthor_native_fault_before_clear(struct panthor_device *ptdev,
				      u32 rawstat_reg, u32 status)
{
	struct arm_smccc_res result;

	if (!ptdev->native ||
	    !((rawstat_reg == GPU_INT_RAWSTAT &&
	       (status & (GPU_IRQ_FAULT | GPU_IRQ_PROTM_FAULT))) ||
	      (rawstat_reg == MMU_INT_RAWSTAT && (status & GENMASK(15, 0)))))
		return;
	panthor_native_save_failed(ptdev);
	/* This reports live hardware evidence before W1C. RMM checks caller,
	 * generation and physical fault; a Guest claim alone is insufficient.
	 */
	arm_smccc_1_1_smc(SMC_RSI_OPENCCA_GPU_CONTROL, 2,
		READ_ONCE(ptdev->native->epoch), 0, 0, 0, 0, 0, &result);
}

void panthor_native_first_run(struct panthor_device *ptdev)
{
	struct panthor_native_state *native = ptdev->native;
	u32 epoch;
	u64 clock;

	if (!native || !atomic_xchg(&native->awaiting_first_run, 0))
		return;
	if (!native_info(&epoch, &clock) && epoch == READ_ONCE(native->epoch))
		atomic64_set(&native->first_run_rmm_ns, clock);
}

static int native_suspend(struct panthor_device *ptdev, u32 expected)
{
	struct panthor_native_state *native = ptdev->native;
	u64 start, stage, clock;
	u32 epoch;
	int ret;

	if (native->phase != NATIVE_ACTIVE || expected != native->epoch)
		return -ESTALE;
	ret = native_info(&epoch, &clock);
	if (ret || epoch != expected)
		return ret ?: -ESTALE;
	native->suspend_request_rmm_ns = clock;
	start = ktime_get_ns();
	WRITE_ONCE(native->phase, NATIVE_SAVING);
	down_write(&native->admission);
	native->gate_ns = ktime_get_ns() - start;
	ret = panthor_devfreq_suspend(ptdev);
	if (ret)
		goto failed;
	/* Native mode never runs autonomous resets. Drain its bookkeeping
	 * before saving queues so a pending fault cannot be hidden.
	 */
	cancel_work_sync(&ptdev->reset.work);
	stage = ktime_get_ns();
	panthor_sched_pre_reset(ptdev);
	native->queue_save_ns = ktime_get_ns() - stage;
	if (atomic_read(&native->faulted)) {
		ret = -EIO;
		goto failed;
	}
	stage = ktime_get_ns();
	ret = panthor_fw_native_suspend(ptdev);
	native->fw_stop_ns = ktime_get_ns() - stage;
	if (ret)
		goto failed;
	if (!panthor_sched_native_quiesced(ptdev)) {
		ret = -EIO;
		goto failed;
	}
	stage = ktime_get_ns();
	panthor_mmu_pre_reset(ptdev);
	ret = panthor_mmu_native_suspend(ptdev);
	native->mmu_stop_ns = ktime_get_ns() - stage;
	if (ret)
		goto failed;
	ret = panthor_gpu_native_suspend(ptdev);
	if (ret)
		goto failed;
	ret = native_info(&epoch, &clock);
	if (ret || epoch != expected || atomic_read(&native->faulted)) {
		ret = ret ?: -EIO;
		goto failed;
	}
	native->stopped_rmm_ns = clock;
	native->saves++;
	WRITE_ONCE(native->phase, NATIVE_PARKED);
	up_write(&native->admission);
	return 0;
failed:
	panthor_native_save_failed(ptdev);
	WRITE_ONCE(native->phase, NATIVE_FAILED);
	up_write(&native->admission);
	wake_up_all(&native->wait);
	return ret;
}

static int native_resume(struct panthor_device *ptdev, u32 expected)
{
	struct panthor_native_state *native = ptdev->native;
	u64 start, clock;
	u32 epoch;
	int ret;

	if (native->phase != NATIVE_PARKED || expected <= native->epoch)
		return -ESTALE;
	/* No MMIO is touched until RMM authenticates the new active grant. */
	ret = native_info(&epoch, &clock);
	if (ret || epoch != expected || atomic_read(&native->faulted))
		return ret ?: -EIO;
	down_write(&native->admission);
	WRITE_ONCE(native->phase, NATIVE_RESTORING);
	WRITE_ONCE(native->epoch, epoch);
	native->granted_rmm_ns = clock;
	start = ktime_get_ns();
	ret = native_claim();
	if (ret)
		goto failed;
	panthor_gpu_resume(ptdev);
	panthor_mmu_post_reset(ptdev);
	ret = panthor_fw_post_reset(ptdev);
	if (ret)
		goto failed;
	ret = panthor_devfreq_resume(ptdev);
	if (ret)
		goto failed;
	atomic64_set(&native->first_run_rmm_ns, 0);
	atomic_set(&native->awaiting_first_run, 1);
	panthor_sched_post_reset(ptdev, false);
	native->restore_ns = ktime_get_ns() - start;
	ret = native_info(&epoch, &clock);
	if (ret || epoch != expected || clock < native->granted_rmm_ns) {
		ret = ret ?: -EIO;
		goto failed;
	}
	native->ready_rmm_ns = clock;
	WRITE_ONCE(native->phase, NATIVE_ACTIVE);
	up_write(&native->admission);
	wake_up_all(&native->wait);
	return 0;
failed:
	panthor_native_save_failed(ptdev);
	WRITE_ONCE(native->phase, NATIVE_FAILED);
	up_write(&native->admission);
	wake_up_all(&native->wait);
	return ret;
}

static ssize_t native_handoff_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct panthor_device *ptdev = dev_get_drvdata(dev);
	struct panthor_native_state *n = ptdev->native;
	ssize_t size;

	mutex_lock(&n->control);
	size = sysfs_emit(buf, "phase=%u epoch=%u faulted=%d saves=%llu gate_ns=%llu queue_save_ns=%llu fw_stop_ns=%llu mmu_stop_ns=%llu restore_ns=%llu stopped_rmm_ns=%llu first_csg_ack_rmm_ns=%llu granted_rmm_ns=%llu ready_rmm_ns=%llu suspend_request_rmm_ns=%llu\n",
		n->phase, n->epoch, atomic_read(&n->faulted), n->saves,
		n->gate_ns, n->queue_save_ns, n->fw_stop_ns, n->mmu_stop_ns,
		n->restore_ns, n->stopped_rmm_ns, (u64)atomic64_read(&n->first_run_rmm_ns),
		n->granted_rmm_ns, n->ready_rmm_ns, n->suspend_request_rmm_ns);
	mutex_unlock(&n->control);
	return size;
}

static ssize_t native_handoff_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct panthor_device *ptdev = dev_get_drvdata(dev);
	char command[8], extra;
	u32 epoch;
	int ret;

	if (sscanf(buf, "%7s %u %c", command, &epoch, &extra) != 2 || !epoch)
		return -EINVAL;
	mutex_lock(&ptdev->native->control);
	if (!strcmp(command, "suspend"))
		ret = native_suspend(ptdev, epoch);
	else if (!strcmp(command, "resume"))
		ret = native_resume(ptdev, epoch);
	else
		ret = -EINVAL;
	mutex_unlock(&ptdev->native->control);
	return ret ? ret : (ssize_t)count;
}
static DEVICE_ATTR_RW(native_handoff);
static struct attribute *native_attrs[] = { &dev_attr_native_handoff.attr, NULL };
static const struct attribute_group native_group = { .attrs = native_attrs };

int panthor_native_register(struct panthor_device *ptdev)
{
	if (!ptdev->native)
		return 0;
	return devm_device_add_group(ptdev->base.dev, &native_group);
}
