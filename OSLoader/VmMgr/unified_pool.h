#ifndef __UNIFIED_POOL_H__
#define __UNIFIED_POOL_H__

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UPOOL_PAGE_SIZE         (1024U)
#define UPOOL_TOTAL_FRAMES      (300U)
#define UPOOL_L2_SIB_SLOTS      (10U)
#define UPOOL_VROM_PINNED       (16U)  /* Boot-pinned first 16 KB of VROM */
#define UPOOL_MAX_PINNED_FRAMES (48U)  /* Hard cap (boot + dynamic pins) to prevent pool starvation */
#define UPOOL_MIN_VROM_FRAMES   (64U)
#define UPOOL_MIN_VRAM_FRAMES   (32U)
#define UPOOL_VROM_PAGES        (4096U) /* 4 MB / 1 KB */
#define UPOOL_VRAM_PAGES        (1024U) /* 1 MB / 1 KB */
#define UPOOL_IDX_NONE          (0xFFFFU)

typedef enum {
    FRAME_FREE = 0,
    FRAME_VROM_ACTIVE,
    FRAME_VRAM_ACTIVE,
    FRAME_ZRAM_ZBUD,
} upool_role_t;

typedef struct {
    uint32_t vrom_hard_faults;
    uint32_t vrom_soft_faults;
    uint32_t vrom_fast_soft_faults;
    uint32_t vrom_l2_hits;
    uint32_t vrom_nand_reads;
    uint32_t vram_hard_faults;
    uint32_t vram_soft_faults;
    uint32_t zram_compressions;
    uint32_t zram_decompressions;
    uint32_t zram_zero_elisions;
    uint32_t zram_raw_stores;
    uint32_t zram_raw_skipped;
    uint32_t oom_events;
    uint32_t pinned_frames;
    uint32_t zbud_frames_in_use;
    uint32_t zbud_frames_peak;
    uint32_t vrom_frames_in_use;
    uint32_t vram_frames_in_use;
    uint32_t free_frames;
} upool_stats_t;

/* Platform callbacks injected by vmMgr or unit test harness */
typedef int (*upool_nand_read_2k_fn)(uint32_t sector_2k, uint8_t *buf_2k);
typedef void (*upool_mmu_map_fn)(uint32_t va, uint8_t *pa, bool writable, bool is_new_load);
typedef void (*upool_mmu_unmap_fn)(uint32_t va, bool is_vrom);
typedef void (*upool_mmu_demote_fn)(uint32_t va);
typedef bool (*upool_mmu_fast_remap_fn)(uint32_t va, uint8_t *pa);

void upool_init(upool_nand_read_2k_fn nand_read_2k,
                upool_mmu_map_fn mmu_map,
                upool_mmu_unmap_fn mmu_unmap);
void upool_set_fast_hooks(upool_mmu_demote_fn mmu_demote,
                          upool_mmu_fast_remap_fn mmu_fast_remap);

/* ABT-safe fast path for CLOCK second-chance VROM soft faults (returns true if handled in-place) */
bool upool_try_fast_vrom_soft_fault(uint32_t va);

/* Fault handlers: return pointer to resident 1 KB physical frame, or NULL on OOM/IO error */
uint8_t *upool_fault_vrom(uint32_t page_idx);
uint8_t *upool_fault_vram(uint32_t page_idx, bool is_write);

/* Dynamic page pinning (faults page in if needed, bounded by UPOOL_MAX_PINNED_FRAMES) */
bool upool_pin_vrom(uint32_t page_idx);
bool upool_unpin_vrom(uint32_t page_idx);
bool upool_pin_vram(uint32_t page_idx);
bool upool_unpin_vram(uint32_t page_idx);

/* Query stats, backing pool base address, and exact static metadata footprint */
void upool_get_stats(upool_stats_t *out);
uint8_t *upool_get_frames_base(void);
size_t upool_metadata_bytes(void);

#endif /* __UNIFIED_POOL_H__ */
