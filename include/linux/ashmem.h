/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_ASHMEM_MMAP_H
#define _LINUX_ASHMEM_MMAP_H

#include <linux/mm_types.h>

struct file;

#ifdef CONFIG_ASHMEM
int ashmem_check_mmap(struct file *file, vma_flags_t *vma_flags);
#else
static inline int ashmem_check_mmap(struct file *file, vma_flags_t *vma_flags)
{
	return 0;
}
#endif

#endif /* _LINUX_ASHMEM_MMAP_H */
