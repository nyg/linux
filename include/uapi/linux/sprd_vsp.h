/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_SPRD_VSP_H
#define _UAPI_LINUX_SPRD_VSP_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* SCX35 userspace ABI, including the original ACQUAIRE spelling. */
#define SPRD_VSP_MAP_SIZE 0xa000
#define VSP_CONFIG_FREQ _IOW('m', 1, unsigned int)
#define VSP_GET_FREQ _IOR('m', 2, unsigned int)
#define VSP_ENABLE _IO('m', 3)
#define VSP_DISABLE _IO('m', 4)
#define VSP_ACQUAIRE _IO('m', 5)
#define VSP_RELEASE _IO('m', 6)
/* Despite _IO, COMPLETE, HW_INFO and CAPABILITY take a __u32 pointer. */
#define VSP_COMPLETE _IO('m', 7)
#define VSP_RESET _IO('m', 8)
#define VSP_HW_INFO _IO('m', 9)
#define VSP_CAPABILITY _IO('m', 10)

/* Local bring-up extension: coherent CMA buffers, owned by this open file.
 * mmap at mmap_offset; buffers live until the file and its VMAs are gone.
 * No arbitrary physical addresses or foreign DMA buffers can be imported.
 */
struct sprd_vsp_buffer {
	__u32 size;
	__u32 dma_addr;
	__u32 mmap_offset;
	__u32 reserved;
};
#define VSP_ALLOC_BUFFER _IOWR('m', 32, struct sprd_vsp_buffer)

#endif
