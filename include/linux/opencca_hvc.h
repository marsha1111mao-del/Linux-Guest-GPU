/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_OPENCCA_HVC_H
#define _LINUX_OPENCCA_HVC_H

#include <linux/arm-smccc.h>
#include <linux/kconfig.h>
#include <linux/io.h>
#include <linux/types.h>

/* True for the normal (non-Realm) KVM build that keeps the 1170 sharing
 * drivers but routes their transport through KVM vendor HVCs. */
static inline bool opencca_normal_vm(void)
{
	return IS_ENABLED(CONFIG_OPENCCA_NORMAL_VM);
}

/*
 * OpenCCA normal-VM coordination hypercalls. These mirror the host-side
 * definitions in arch/arm64/include/asm/kvm_opencca.h and replace the
 * RMM xshm/GPU SMCs with KVM vendor HVCs.
 */

#define ARM_SMCCC_KVM_FUNC_OPENCCA_XSHM		65
#define ARM_SMCCC_KVM_FUNC_OPENCCA_GPU		66
#define ARM_SMCCC_KVM_FUNC_OPENCCA_CLIENT_GPA_TO_HPA	67
#define ARM_SMCCC_KVM_FUNC_OPENCCA_CLIENT_GPA_EXTENTS	68

#define ARM_SMCCC_VENDOR_HYP_OPENCCA_XSHM_FUNC_ID			\
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64,	\
			   ARM_SMCCC_OWNER_VENDOR_HYP,			\
			   ARM_SMCCC_KVM_FUNC_OPENCCA_XSHM)

#define ARM_SMCCC_VENDOR_HYP_OPENCCA_GPU_FUNC_ID			\
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64,	\
			   ARM_SMCCC_OWNER_VENDOR_HYP,			\
			   ARM_SMCCC_KVM_FUNC_OPENCCA_GPU)

#define ARM_SMCCC_VENDOR_HYP_OPENCCA_CLIENT_GPA_TO_HPA_FUNC_ID		\
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64,	\
			   ARM_SMCCC_OWNER_VENDOR_HYP,			\
			   ARM_SMCCC_KVM_FUNC_OPENCCA_CLIENT_GPA_TO_HPA)

#define ARM_SMCCC_VENDOR_HYP_OPENCCA_CLIENT_GPA_EXTENTS_FUNC_ID		\
	ARM_SMCCC_CALL_VAL(ARM_SMCCC_FAST_CALL, ARM_SMCCC_SMC_64,		\
			   ARM_SMCCC_OWNER_VENDOR_HYP,			\
			   ARM_SMCCC_KVM_FUNC_OPENCCA_CLIENT_GPA_EXTENTS)

enum opencca_xshm_cmd {
	OPENCCA_XSHM_REGISTER		= 1,	/* a1 = vmid */
	OPENCCA_XSHM_IRQ_BIND		= 2,	/* a1 = vIRQ */
	OPENCCA_XSHM_NOTIFY		= 3,	/* a1 = channel, a2 = sequence */
	OPENCCA_XSHM_ACK_ARM		= 4,	/* a1 = channel */
	OPENCCA_XSHM_POOL_OFFER		= 5,	/* a1 = ipa, a2 = pages, a3 = channel */
	OPENCCA_XSHM_POOL_ATTACH	= 6,	/* a1 = channel, a2 = ipa, a3 = pages */
	OPENCCA_XSHM_POOL_RELEASE	= 7,	/* a1 = channel */
	OPENCCA_XSHM_POOL_STATUS	= 8,	/* a1 = channel */
};

#define OPENCCA_XSHM_CAP_MEMORY		(1U << 0)
#define OPENCCA_XSHM_CAP_EVENT_IRQ	(1U << 1)
#define OPENCCA_XSHM_CAP_ACK_ARM	(1U << 2)

static inline long opencca_xshm_call(unsigned long cmd, unsigned long a1,
				     unsigned long a2, unsigned long a3,
				     struct arm_smccc_1_2_regs *res)
{
	struct arm_smccc_1_2_regs in = {};

	in.a0 = ARM_SMCCC_VENDOR_HYP_OPENCCA_XSHM_FUNC_ID;
	in.a1 = cmd;
	in.a2 = a1;
	in.a3 = a2;
	in.a4 = a3;
	arm_smccc_1_2_hvc(&in, res);
	return (long)res->a0;
}

static inline long opencca_gpu_call(unsigned long op, unsigned long handle,
				    unsigned long a0, unsigned long a1,
				    unsigned long a2, unsigned long a3,
				    unsigned long a4,
				    struct arm_smccc_1_2_regs *res)
{
	struct arm_smccc_1_2_regs in = {};

	in.a0 = ARM_SMCCC_VENDOR_HYP_OPENCCA_GPU_FUNC_ID;
	in.a1 = op;
	in.a2 = handle;
	in.a3 = a0;
	in.a4 = a1;
	in.a5 = a2;
	in.a6 = a3;
	in.a7 = a4;
	arm_smccc_1_2_hvc(&in, res);
	return (long)res->a0;
}

/* Translate another VM's page-aligned GPA array into HPAs and pin the pages
 * in the caller's pmthor GPU session. @gpa_array must be a physically
 * contiguous page holding @count entries (max 512). */
static inline long opencca_client_gpa_to_hpa(u32 vmid, u64 *gpa_array,
					     u32 count)
{
	struct arm_smccc_1_2_regs in = {}, res;

	in.a0 = ARM_SMCCC_VENDOR_HYP_OPENCCA_CLIENT_GPA_TO_HPA_FUNC_ID;
	in.a1 = vmid;
	in.a2 = (unsigned long)virt_to_phys(gpa_array);
	in.a3 = count;
	arm_smccc_1_2_hvc(&in, &res);
	return (long)res.a0;
}

/* Translate a page-aligned array of contiguous GPA extents in one HVC. */
static inline long opencca_client_gpa_to_hpa_extents(u32 vmid, void *desc,
						     u32 extent_count)
{
	struct arm_smccc_1_2_regs in = {}, res;

	in.a0 = ARM_SMCCC_VENDOR_HYP_OPENCCA_CLIENT_GPA_EXTENTS_FUNC_ID;
	in.a1 = vmid;
	in.a2 = (unsigned long)virt_to_phys(desc);
	in.a3 = extent_count;
	arm_smccc_1_2_hvc(&in, &res);
	return (long)res.a0;
}

#endif /* _LINUX_OPENCCA_HVC_H */
