/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qualcomm SMMU content-protection non-pixel context (SC8280XP).
 *
 * The iris hardware video encoder's firmware reaches its ARP (auto-register
 * programming) PERSIST buffer through the CP non-pixel stream SID 0x2a04,
 * which must translate through a stage-1 context bank whose CBAR VMID is 0xb
 * (CP_NON_PIXEL). arm-smmu-qcom owns that bank; the iris driver maps the ARP
 * into it with these helpers and hands the firmware the returned IOVA.
 */
#ifndef __QCOM_IOMMU_CP_NONPIXEL_H
#define __QCOM_IOMMU_CP_NONPIXEL_H

#include <linux/types.h>

#if IS_ENABLED(CONFIG_ARM_SMMU_QCOM)
/* True once the platform's CP non-pixel context bank is set up (SC8280XP). */
bool qcom_iommu_cp_nonpixel_available(void);
/*
 * Map @size bytes of @pa at @iova in the CP non-pixel bank. @iova must lie in
 * the TZ content-protection window 0x01000000..0x25800000. The caller must
 * have assigned the backing pages to VMID 0xb (CP_NON_PIXEL) first. Returns 0,
 * or -ENODEV when the platform has no CP non-pixel context.
 */
int qcom_iommu_cp_nonpixel_map(unsigned long iova, phys_addr_t pa, size_t size);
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
