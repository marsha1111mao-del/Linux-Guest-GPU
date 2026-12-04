// SPDX-License-Identifier: GPL-2.0-only
/*
 * OpenCCA normal-VM xshm transport.
 *
 * Replaces the RMM endpoint/event service with KVM vendor HVCs. The provider
 * (Proxy) pins its shared pool pages and offers them; the borrower (Client)
 * attaches the same pool at a local window IPA. The host installs Normal-WB
 * Stage-2 mappings for the borrower and injects the peer's notify vIRQ.
 *
 * There is no ownership, generation or authorization model here: all
 * participating VMs are trusted and the host only provides the sharing
 * mechanics.
 */
#include <linux/arm-smccc.h>
#include <linux/capability.h>
#include <linux/dma-map-ops.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irqdomain.h>
#include <dt-bindings/interrupt-controller/arm-gic.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/realm_gpu.h>
#include <linux/realm_xshm.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmshm_comm.h>
#include <linux/opencca_hvc.h>
#include <asm/cacheflush.h>

/* Firecracker's GIC exposes INTIDs 0..127 (SPIs 0..95); stay clear of the
 * virtio/serial SPIs at the bottom of the range. */
#define OPENCCA_XSHM_VIRQ_BASE		120
#define OPENCCA_XSHM_MAX_CHANNELS	4
#define OPENCCA_XSHM_MIN_PAGES		256

static u32 opencca_vmid;
module_param_named(vmid, opencca_vmid, uint, 0444);
MODULE_PARM_DESC(vmid, "OpenCCA xshm VMID (0=Proxy, 1..N=Client)");

static u32 opencca_channel = 1;
module_param_named(channel, opencca_channel, uint, 0444);
MODULE_PARM_DESC(channel, "First xshm channel");

static bool opencca_provider;
module_param_named(provider, opencca_provider, bool, 0444);
MODULE_PARM_DESC(provider, "Provide shared pools instead of attaching one");

static u32 opencca_channels = 1;
module_param_named(channels, opencca_channels, uint, 0444);
MODULE_PARM_DESC(channels, "Number of channels to provide (Proxy only)");

static unsigned long opencca_window = 0x24000000;
module_param_named(window, opencca_window, ulong, 0444);
MODULE_PARM_DESC(window, "Borrower-side window IPA");

static u32 opencca_pages = 8192;
module_param_named(pages, opencca_pages, uint, 0444);
MODULE_PARM_DESC(pages, "Shared pool size in 4 KiB pages");

struct opencca_xshm_channel {
	struct platform_device *pdev;
	struct page *pages;
	u32 channel;
	u32 client_vmid;
	u64 ipa;
	u32 pages_count;
	bool provider;
	bool bound;
	void (*receive)(void *);
	void *receive_data;
};

static struct opencca_xshm_channel
	opencca_xshm_channels[OPENCCA_XSHM_MAX_CHANNELS];
static DEFINE_SPINLOCK(opencca_event_lock);
static unsigned int opencca_irq;
static bool opencca_irq_ready;

bool realm_xshm_trace_enabled(void)
{
	return false;
}
EXPORT_SYMBOL_GPL(realm_xshm_trace_enabled);

u64 realm_xshm_counter(void)
{
	isb();
	return read_sysreg(cntpct_el0);
}
EXPORT_SYMBOL_GPL(realm_xshm_counter);

void realm_xshm_trace_receive(u64 channel, u64 sequence, u32 type, u64 irq,
			      u64 work)
{
}
EXPORT_SYMBOL_GPL(realm_xshm_trace_receive);

static struct opencca_xshm_channel *opencca_channel_find(u64 channel)
{
	u32 i;

	for (i = 0; i < OPENCCA_XSHM_MAX_CHANNELS; i++)
		if (opencca_xshm_channels[i].bound &&
		    opencca_xshm_channels[i].channel == channel)
			return &opencca_xshm_channels[i];
	return NULL;
}

static void opencca_notify(u64 channel, u32 type, u64 sequence)
{
	struct arm_smccc_1_2_regs res;
	long ret;

	ret = opencca_xshm_call(OPENCCA_XSHM_NOTIFY, channel, sequence, 0, &res);
	if (ret)
		pr_warn_ratelimited("opencca-xshm: notify channel=%llu status=%ld\n",
				    channel, ret);
}

static int opencca_subscribe(u64 channel, void (*receive)(void *), void *data)
{
	struct opencca_xshm_channel *ch;
	unsigned long flags;
	int ret = -ENOENT;

	if (!opencca_irq_ready)
		return -EOPNOTSUPP;

	spin_lock_irqsave(&opencca_event_lock, flags);
	ch = opencca_channel_find(channel);
	if (ch) {
		if (ch->receive) {
			ret = -EBUSY;
		} else {
			ch->receive = receive;
			ch->receive_data = data;
			ret = 0;
		}
	}
	spin_unlock_irqrestore(&opencca_event_lock, flags);
	return ret;
}

static void opencca_unsubscribe(u64 channel)
{
	struct opencca_xshm_channel *ch;
	unsigned long flags;

	spin_lock_irqsave(&opencca_event_lock, flags);
	ch = opencca_channel_find(channel);
	if (ch) {
		ch->receive = NULL;
		ch->receive_data = NULL;
	}
	spin_unlock_irqrestore(&opencca_event_lock, flags);
}

static int opencca_arm(u64 channel)
{
	struct arm_smccc_1_2_regs res;
	long ret;

	ret = opencca_xshm_call(OPENCCA_XSHM_ACK_ARM, channel, 0, 0, &res);
	if (ret)
		return -ESTALE;
	/* Transport contract: 1 = armed, 0 = notification raced. */
	return res.a1 ? 0 : 1;
}

static irqreturn_t opencca_irq_handler(int irq, void *data)
{
	struct opencca_xshm_channel *ch;
	unsigned long flags;
	u32 i;

	spin_lock_irqsave(&opencca_event_lock, flags);
	for (i = 0; i < OPENCCA_XSHM_MAX_CHANNELS; i++) {
		ch = &opencca_xshm_channels[i];
		if (ch->bound && ch->receive)
			ch->receive(ch->receive_data);
	}
	spin_unlock_irqrestore(&opencca_event_lock, flags);
	return IRQ_HANDLED;
}

static const struct realm_xshm_transport opencca_transport = {
	.notify = opencca_notify,
	.subscribe = opencca_subscribe,
	.unsubscribe = opencca_unsubscribe,
	.arm = opencca_arm,
};

static int opencca_device_create(struct opencca_xshm_channel *ch, bool provider)
{
	struct realm_xshm_transport *data;
	struct platform_device_info info = {};
	struct resource *res;
	struct platform_device *pdev;
	int ret;

	data = kmemdup(&opencca_transport, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->channel = ch->channel;
	data->client_vmid = ch->client_vmid;

	res = kzalloc(sizeof(*res), GFP_KERNEL);
	if (!res) {
		kfree(data);
		return -ENOMEM;
	}
	res->flags = IORESOURCE_MEM;
	res->start = ch->ipa;
	res->end = ch->ipa + (u64)ch->pages_count * PAGE_SIZE - 1;

	info.name = provider ? "proxy_comm_vmshm" : "client_comm_vmshm";
	info.id = PLATFORM_DEVID_AUTO;
	info.res = res;
	info.num_res = 1;
	info.data = data;
	info.size_data = sizeof(*data);
	info.dma_mask = DMA_BIT_MASK(64);

	pdev = platform_device_register_full(&info);
	if (IS_ERR(pdev)) {
		ret = PTR_ERR(pdev);
		kfree(data);
		kfree(res);
		return ret;
	}
	if (!pdev->dev.driver) {
		platform_device_unregister(pdev);
		kfree(data);
		kfree(res);
		return -ENODEV;
	}
	ch->pdev = pdev;
	return 0;
}

static int opencca_pool_setup(void)
{
	struct arm_smccc_1_2_regs res;
	struct opencca_xshm_channel *ch;
	u32 i, channel;
	long ret;

	if (opencca_provider) {
		if (!opencca_channels || opencca_channels > OPENCCA_XSHM_MAX_CHANNELS)
			return -EINVAL;

		for (i = 0; i < opencca_channels; i++) {
			channel = opencca_channel + i;
			ch = &opencca_xshm_channels[i];
			ch->channel = channel;
			ch->client_vmid = channel;
			ch->provider = true;
			ch->pages_count = opencca_pages;

			ch->pages = dma_alloc_from_contiguous(NULL, opencca_pages,
							      0, false);
			if (!ch->pages)
				return -ENOMEM;
			ch->ipa = page_to_phys(ch->pages);
			memset(page_address(ch->pages), 0,
			       (u64)opencca_pages * PAGE_SIZE);
			dcache_clean_poc((unsigned long)page_address(ch->pages),
					 (unsigned long)page_address(ch->pages) +
					 (u64)opencca_pages * PAGE_SIZE);

			ret = opencca_xshm_call(OPENCCA_XSHM_POOL_OFFER, ch->ipa,
						opencca_pages, channel, &res);
			if (ret) {
				pr_err("opencca-xshm: pool offer failed channel=%u status=%ld\n",
				       channel, ret);
				return ret;
			}
			ch->bound = true;
			ret = opencca_device_create(ch, true);
			if (ret)
				return ret;
			pr_info("opencca-xshm: provider channel=%u ipa=0x%llx pages=%u\n",
				channel, ch->ipa, ch->pages_count);
		}
		return 0;
	}

	ch = &opencca_xshm_channels[0];
	/* The Client's channel number matches the Proxy channel dedicated to
	 * this Client (channel = Client VMID). It must be non-zero because the
	 * 1170 comm drivers reject a zero channel. */
	ch->channel = opencca_vmid;
	ch->client_vmid = opencca_vmid;
	ch->provider = false;
	ch->pages_count = opencca_pages;
	ch->ipa = opencca_window;

	ret = opencca_xshm_call(OPENCCA_XSHM_POOL_ATTACH, 0, opencca_window,
				opencca_pages, &res);
	if (ret) {
		pr_err("opencca-xshm: pool attach failed status=%ld\n", ret);
		return ret;
	}
	ch->bound = true;
	ret = opencca_device_create(ch, false);
	if (ret)
		return ret;
	pr_info("opencca-xshm: borrower channel=0 ipa=0x%llx pages=%u\n",
		ch->ipa, ch->pages_count);
	return 0;
}

static int opencca_irq_init(void)
{
	struct arm_smccc_1_2_regs res;
	struct irq_fwspec spec = { .param_count = 3 };
	struct device_node *node;
	unsigned int virq = OPENCCA_XSHM_VIRQ_BASE + opencca_vmid;
	long ret;
	int irq;

	ret = opencca_xshm_call(OPENCCA_XSHM_IRQ_BIND, virq, 0, 0, &res);
	if (ret) {
		pr_err("opencca-xshm: IRQ bind failed status=%ld\n", ret);
		return ret;
	}

	node = of_find_compatible_node(NULL, NULL, "arm,gic-v3");
	if (!node)
		return -ENODEV;
	spec.fwnode = of_node_to_fwnode(node);
	spec.param[0] = GIC_SPI;
	spec.param[1] = virq - 32;
	spec.param[2] = IRQ_TYPE_EDGE_RISING;
	irq = irq_create_fwspec_mapping(&spec);
	of_node_put(node);
	if (!irq)
		return -EINVAL;

	ret = request_irq(irq, opencca_irq_handler, 0, "opencca-xshm", NULL);
	if (ret) {
		irq_dispose_mapping(irq);
		return ret;
	}
	opencca_irq = irq;
	opencca_irq_ready = true;
	pr_info("opencca-xshm: notify vIRQ=%u irq=%u\n", virq, irq);
	return 0;
}

static long opencca_xshm_ioctl(struct file *file, unsigned int cmd,
			       unsigned long arg)
{
	struct arm_smccc_1_2_regs res;
	struct realm_xshm_call call;
	long ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (cmd == REALM_GPU_CALL || cmd == REALM_GPU_ALLOC ||
	    cmd == REALM_GPU_CONTROL_ALLOC)
		return realm_gpu_ioctl(cmd, arg);
	if (cmd != REALM_XSHM_CALL)
		return -ENOTTY;
	if (copy_from_user(&call, (void __user *)arg, sizeof(call)))
		return -EFAULT;
	if (call.command > OPENCCA_XSHM_POOL_STATUS)
		return -EINVAL;

	ret = opencca_xshm_call(call.command, call.id, call.sequence, call.size,
				&res);
	call.status = ret;
	call.result[0] = res.a1;
	call.result[1] = res.a2;
	call.result[2] = res.a3;
	call.result[3] = res.a4;
	if (copy_to_user((void __user *)arg, &call, sizeof(call)))
		return -EFAULT;
	return ret ? -EIO : 0;
}

static const struct file_operations opencca_xshm_fops = {
	.owner = THIS_MODULE,
	.open = nonseekable_open,
	.unlocked_ioctl = opencca_xshm_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice opencca_xshm_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "realm-xshm",
	.fops = &opencca_xshm_fops,
	.mode = 0600,
};

static int __init opencca_xshm_init(void)
{
	struct arm_smccc_1_2_regs res;
	long ret;

	if (opencca_pages < OPENCCA_XSHM_MIN_PAGES ||
	    opencca_window & ~PAGE_MASK)
		return -EINVAL;

	ret = opencca_xshm_call(OPENCCA_XSHM_REGISTER, opencca_vmid, 0, 0, &res);
	if (ret) {
		pr_err("opencca-xshm: register failed status=%ld\n", ret);
		return -ENODEV;
	}
	if (!(res.a1 & OPENCCA_XSHM_CAP_EVENT_IRQ))
		return -ENODEV;

	ret = opencca_irq_init();
	if (ret)
		return ret;

	ret = opencca_pool_setup();
	if (ret)
		return ret;

	return misc_register(&opencca_xshm_device);
}
module_init(opencca_xshm_init);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("OpenCCA normal-VM cross-VM shared memory transport");
