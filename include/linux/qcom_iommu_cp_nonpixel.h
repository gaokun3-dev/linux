/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qualcomm SMMU content-protection non-pixel context (SC8280XP).
 *
 * The iris hardware video encoder's firmware reaches its ARP (auto-register
 * programming) PERSIST buffer through the CP non-pixel stream SID 0x2a04,
 * which must translate through a stage-1 context bank whose CBAR VMID is 0xb
 * (CP_NON_PIXEL). arm-smmu-qcom owns that bank; the iris driver picks an IOVA
 * in the content-protection window for each encoder session's ARP, maps the ARP
 * there with these helpers and hands that IOVA to the firmware. All sessions
 * share the bank's one page table, so several disjoint mappings may coexist.
 */
#ifndef __QCOM_IOMMU_CP_NONPIXEL_H
#define __QCOM_IOMMU_CP_NONPIXEL_H

#include <linux/types.h>

#if IS_ENABLED(CONFIG_ARM_SMMU_QCOM)
/* True once the platform's CP non-pixel context bank is set up (SC8280XP). */
bool qcom_iommu_cp_nonpixel_available(void);
/*
 * Map @size bytes of @pa at @iova in the CP non-pixel bank. @iova, @pa and
 * @size must be 4 KiB aligned, the range must lie in the TZ content-protection
 * window 0x01000000..0x25800000 and must not overlap another live mapping. The
 * caller must have assigned the backing pages to VMID 0xb (CP_NON_PIXEL) first.
 * Returns 0, -ENODEV when the platform has no CP non-pixel context, -EINVAL for
 * a misaligned or out-of-window range, or another negative errno (for example
 * -EEXIST when the range is already mapped).
 */
int qcom_iommu_cp_nonpixel_map(unsigned long iova, phys_addr_t pa, size_t size);
/* Remove a mapping made by qcom_iommu_cp_nonpixel_map() with the same range. */
void qcom_iommu_cp_nonpixel_unmap(unsigned long iova, size_t size);
#else
static inline bool qcom_iommu_cp_nonpixel_available(void)
{
	return false;
}
static inline int qcom_iommu_cp_nonpixel_map(unsigned long iova, phys_addr_t pa,
					     size_t size)
{
	return -ENODEV;
}
static inline void qcom_iommu_cp_nonpixel_unmap(unsigned long iova, size_t size)
{
}
#endif

#endif /* __QCOM_IOMMU_CP_NONPIXEL_H */
