#ifndef PANTHOR_PROXY_FENCE_H
#define PANTHOR_PROXY_FENCE_H

#include <linux/dma-fence-chain.h>

static inline struct dma_fence *
panthor_proxy_fence_callback_get(struct dma_fence *fence)
{
	struct dma_fence_chain *chain = to_dma_fence_chain(fence);
	struct dma_fence *previous;

	if (chain) {
		previous = dma_fence_chain_walk(dma_fence_get(fence));
		if (!previous)
			return dma_fence_get(chain->fence);
		dma_fence_put(previous);
	}
	return dma_fence_get(fence);
}

#endif
