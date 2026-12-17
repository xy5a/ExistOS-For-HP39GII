#include "unified_pool.h"
#include "minilzo.h"
#include <string.h>

#define FRAME_FLAG_DIRTY          (1U << 0)
#define FRAME_FLAG_PINNED         (1U << 1)
#define FRAME_FLAG_BOOT_PIN       (1U << 2)
#define FRAME_FLAG_INCOMPRESSIBLE (1U << 3)
#define FRAME_FLAG_REF            (1U << 4) /* CLOCK second-chance ref bit (1=mapped, 0=unmapped) */
#define ZBUD_SIDE_LEFT            (0U)
#define ZBUD_SIDE_RIGHT           (1U)
#define ZFLAG_RAW                 (0x8000U)
#define ZLEN_MASK                 (0x7FFFU)

#define VROM_BASE_VA              (0x00100000U)
#define VRAM_BASE_VA              (0x02000000U)
#define EVICT_RING_CAP            (1024U) /* Power-of-two CLOCK/FIFO ring (> 2x UPOOL_TOTAL_FRAMES) */

#define UPOOL_BUSY_ENTER()        do { g_upool_busy = 1U; __asm__ volatile("" ::: "memory"); } while (0)
#define UPOOL_BUSY_EXIT()         do { __asm__ volatile("" ::: "memory"); g_upool_busy = 0U; } while (0)

typedef enum {
    ZSTORE_OK = 0,
    ZSTORE_RAW_UNCOMPRESSIBLE,
    ZSTORE_OOM,
} zstore_res_t;

typedef struct {
    uint16_t page_idx; /* VROM or VRAM 1 KB page index */
    uint8_t  role;     /* upool_role_t */
    uint8_t  flags;
} frame_meta_t; /* 4 bytes */

typedef struct {
    uint16_t left_vram;   /* VRAM page index at offset 0, or UPOOL_IDX_NONE */
    uint16_t right_vram;  /* VRAM page index packed at tail, or UPOOL_IDX_NONE */
    uint16_t left_len;    /* bytes used from front */
    uint16_t right_len;   /* bytes used from back */
} zbud_meta_t; /* 8 bytes */

/* Compact 32-bit ZRAM entry (4 bytes, saves 2 KB SRAM):
 * bits [0..8]  : frame_idx (0..510, 0x1FF = NONE)
 * bit  [9]     : side (0 = LEFT, 1 = RIGHT)
 * bits [10..20]: byte_len (0..1024)
 * bit  [21]    : raw_flag */
#define ZENT_NONE           (0x1FFU)
#define ZENT_FRAME(e)       ((uint16_t)((e) & 0x1FFU))
#define ZENT_SIDE(e)        ((uint8_t)(((e) >> 9U) & 1U))
#define ZENT_LEN(e)         ((uint16_t)(((e) >> 10U) & 0x7FFU))
#define ZENT_IS_RAW(e)      ((((e) >> 21U) & 1U) != 0U)
#define ZENT_PACK(f, s, l, r) \
    (((uint32_t)(f) & 0x1FFU) | (((uint32_t)(s) & 1U) << 9U) | \
     (((uint32_t)(l) & 0x7FFU) << 10U) | (((uint32_t)(r) & 1U) << 21U))
typedef uint32_t zram_entry_t; /* 4 bytes */

#if defined(__arm__) && !defined(VM_HOST_TEST)
#define UPOOL_SEC_NOCACHE   __attribute__((section(".vm_nocache_bss"), aligned(4096)))
#define UPOOL_SEC_DMA       __attribute__((section(".vm_dma_bss"), aligned(32)))
#define UPOOL_SEC_CACHED(a) __attribute__((section(".cached_bss"), aligned(a)))
#else
#define UPOOL_SEC_NOCACHE   __attribute__((aligned(4096)))
#define UPOOL_SEC_DMA       __attribute__((aligned(32)))
#define UPOOL_SEC_CACHED(a) __attribute__((aligned(a)))
#endif

/* 300 x 1 KB physically aligned frames (shared by VROM, VRAM, and zbud ZRAM) */
static uint8_t g_frames[UPOOL_TOTAL_FRAMES][UPOOL_PAGE_SIZE] UPOOL_SEC_NOCACHE;
static uint8_t g_dma_2k[2048U] UPOOL_SEC_DMA;

/* Cached scratch buffers for MiniLZO (avoids running LZO directly on uncached frames;
 * ExistOS minilzo.c uses D_BITS=10 with uint16_t dict entries -> 2048 B work buffer). */
static uint8_t g_lzo_staging[UPOOL_PAGE_SIZE] UPOOL_SEC_CACHED(8);
static uint8_t g_lzo_out[UPOOL_PAGE_SIZE + (UPOOL_PAGE_SIZE / 16U) + 64U + 8U] UPOOL_SEC_CACHED(8);
static uint32_t g_lzo_wrk[2048U / sizeof(uint32_t)] UPOOL_SEC_CACHED(8);

/* 10 KB exclusive VROM L2 victim / 2 KB sibling read-ahead cache */
static uint8_t  g_sib_data[UPOOL_L2_SIB_SLOTS][UPOOL_PAGE_SIZE] UPOOL_SEC_CACHED(32);
static uint16_t g_sib_page[UPOOL_L2_SIB_SLOTS] UPOOL_SEC_CACHED(4);
static uint8_t  g_sib_prev[UPOOL_L2_SIB_SLOTS] UPOOL_SEC_CACHED(4);
static uint8_t  g_sib_next[UPOOL_L2_SIB_SLOTS] UPOOL_SEC_CACHED(4);
static uint8_t  g_sib_head;
static uint8_t  g_sib_tail;

/* Compact metadata & VA->frame lookup tables */
static frame_meta_t g_meta[UPOOL_TOTAL_FRAMES] UPOOL_SEC_CACHED(4);
static zbud_meta_t  g_zbud[UPOOL_TOTAL_FRAMES] UPOOL_SEC_CACHED(4);
static zram_entry_t g_zram[UPOOL_VRAM_PAGES] UPOOL_SEC_CACHED(4);
static uint16_t     g_vrom_map[UPOOL_VROM_PAGES] UPOOL_SEC_CACHED(4);
static uint16_t     g_vram_map[UPOOL_VRAM_PAGES] UPOOL_SEC_CACHED(4);

/* Free stack (reuses g_meta[idx].page_idx as intrusive next pointer when FRAME_FREE) */
static uint16_t g_free_head;

/* Zero-soft-fault FIFO eviction ring for all resident evictable VROM/VRAM frames (1024 bytes).
 * Frames remain mapped until actually evicted (1:1 unmap-to-hard-fault ratio, eliminating
 * ARM926 VIVT soft-fault storms and premature D/I-cache invalidation). */
static uint16_t g_evict_ring[EVICT_RING_CAP] UPOOL_SEC_CACHED(4);
static uint16_t g_evict_head;
static uint16_t g_evict_tail;
static uint16_t g_evict_ring_len;

static upool_stats_t           g_stats;
static upool_nand_read_2k_fn   g_nand_read_2k;
static upool_mmu_map_fn        g_mmu_map;
static upool_mmu_unmap_fn      g_mmu_unmap;
static upool_mmu_demote_fn     g_mmu_demote;
static upool_mmu_fast_remap_fn g_mmu_fast_remap;
static volatile uint32_t       g_upool_busy;

/* --- Free frame stack (zero extra storage) --- */
static void free_push(uint16_t idx)
{
    g_meta[idx].role = FRAME_FREE;
    g_meta[idx].flags = 0U;
    g_meta[idx].page_idx = g_free_head;
    g_free_head = idx;
    g_stats.free_frames++;
}

static uint16_t free_pop(void)
{
    if (g_free_head == UPOOL_IDX_NONE) return UPOOL_IDX_NONE;
    uint16_t idx = g_free_head;
    g_free_head = g_meta[idx].page_idx;
    g_meta[idx].page_idx = UPOOL_IDX_NONE;
    g_stats.free_frames--;
    return idx;
}

/* --- Zero-soft-fault FIFO eviction ring helpers --- */
static void evict_compact(void)
{
    uint16_t n = 0U;
    for (uint16_t i = 0U; i < g_evict_ring_len; ++i) {
        uint16_t f = g_evict_ring[(g_evict_head + i) & (EVICT_RING_CAP - 1U)];
        if (f != UPOOL_IDX_NONE &&
            (g_meta[f].role == FRAME_VROM_ACTIVE || g_meta[f].role == FRAME_VRAM_ACTIVE) &&
            (g_meta[f].flags & (FRAME_FLAG_PINNED | FRAME_FLAG_INCOMPRESSIBLE)) == 0U) {
            g_evict_ring[(g_evict_head + n) & (EVICT_RING_CAP - 1U)] = f;
            n++;
        }
    }
    g_evict_tail = (uint16_t)((g_evict_head + n) & (EVICT_RING_CAP - 1U));
    g_evict_ring_len = n;
}

static void evict_push(uint16_t idx)
{
    if (g_evict_ring_len >= EVICT_RING_CAP) {
        evict_compact();
    }
    g_evict_ring[g_evict_tail] = idx;
    g_evict_tail = (uint16_t)((g_evict_tail + 1U) & (EVICT_RING_CAP - 1U));
    g_evict_ring_len++;
}

/* --- 10 KB exclusive VROM L2 sibling/victim cache --- */
static void sib_init(void)
{
    for (uint8_t i = 0U; i < UPOOL_L2_SIB_SLOTS; ++i) {
        g_sib_page[i] = UPOOL_IDX_NONE;
        g_sib_prev[i] = (i > 0U) ? (uint8_t)(i - 1U) : 0xFFU;
        g_sib_next[i] = ((i + 1U) < UPOOL_L2_SIB_SLOTS) ? (uint8_t)(i + 1U) : 0xFFU;
    }
    g_sib_head = 0U;
    g_sib_tail = (uint8_t)(UPOOL_L2_SIB_SLOTS - 1U);
}

static uint8_t sib_find(uint16_t page_idx)
{
    for (uint8_t i = 0U; i < UPOOL_L2_SIB_SLOTS; ++i) {
        if (g_sib_page[i] == page_idx) return i;
    }
    return 0xFFU;
}

static void sib_unlink(uint8_t s)
{
    uint8_t p = g_sib_prev[s], n = g_sib_next[s];
    if (p != 0xFFU) g_sib_next[p] = n; else g_sib_head = n;
    if (n != 0xFFU) g_sib_prev[n] = p; else g_sib_tail = p;
    g_sib_prev[s] = g_sib_next[s] = 0xFFU;
}

static void sib_touch_mru(uint8_t s)
{
    if (s == g_sib_tail) return;
    sib_unlink(s);
    g_sib_prev[s] = g_sib_tail;
    if (g_sib_tail != 0xFFU) g_sib_next[g_sib_tail] = s; else g_sib_head = s;
    g_sib_tail = s;
}

static void sib_insert(uint16_t page_idx, const uint8_t *src)
{
    uint8_t ex = sib_find(page_idx);
    if (ex != 0xFFU) {
        sib_touch_mru(ex);
        return;
    }
    uint8_t s = g_sib_head;
    sib_touch_mru(s);
    g_sib_page[s] = page_idx;
    memcpy(g_sib_data[s], src, UPOOL_PAGE_SIZE);
}

/* --- zbud zero-fragmentation ZRAM manager (borrows/returns whole 1 KB frames) --- */
static bool is_zero_page(const uint8_t *buf)
{
    const uint32_t *w = (const uint32_t *)buf;
    for (size_t i = 0; i < UPOOL_PAGE_SIZE / sizeof(uint32_t); ++i) {
        if (w[i] != 0U) return false;
    }
    return true;
}

static void zram_free_entry(uint16_t vram_page)
{
    zram_entry_t e = g_zram[vram_page];
    uint16_t f = ZENT_FRAME(e);
    if (f == ZENT_NONE) return;
    if (ZENT_SIDE(e) == ZBUD_SIDE_LEFT) {
        g_zbud[f].left_vram = UPOOL_IDX_NONE;
        g_zbud[f].left_len = 0U;
    } else {
        g_zbud[f].right_vram = UPOOL_IDX_NONE;
        g_zbud[f].right_len = 0U;
    }
    g_zram[vram_page] = ZENT_NONE;
    if (g_zbud[f].left_vram == UPOOL_IDX_NONE && g_zbud[f].right_vram == UPOOL_IDX_NONE) {
        g_stats.zbud_frames_in_use--;
        free_push(f);
    }
}

static uint16_t alloc_frame_for_zbud(void);

static zstore_res_t zram_store_page(uint16_t vram_page, const uint8_t *src_uncached)
{
    zram_free_entry(vram_page);
    memcpy(g_lzo_staging, src_uncached, UPOOL_PAGE_SIZE);
    if (is_zero_page(g_lzo_staging)) {
        g_stats.zram_zero_elisions++;
        return ZSTORE_OK;
    }

    lzo_uint comp_len = sizeof(g_lzo_out);
    int r = lzo1x_1_compress(g_lzo_staging, UPOOL_PAGE_SIZE, g_lzo_out, &comp_len, g_lzo_wrk);
    if (r != LZO_E_OK || comp_len >= UPOOL_PAGE_SIZE) {
        /* Uncompressible page saves 0 bytes in a dedicated zbud frame:
         * keep it resident and let caller evict a clean VROM frame instead. */
        return ZSTORE_RAW_UNCOMPRESSIBLE;
    }

    const uint8_t *payload = g_lzo_out;
    uint16_t store_len = (uint16_t)comp_len;

    uint16_t chosen = UPOOL_IDX_NONE;
    uint8_t side = ZBUD_SIDE_LEFT;
    uint16_t best_slack = UPOOL_PAGE_SIZE + 1U;
    for (uint16_t f = 0U; f < UPOOL_TOTAL_FRAMES; ++f) {
        if (g_meta[f].role != FRAME_ZRAM_ZBUD) continue;
        if (g_zbud[f].left_vram == UPOOL_IDX_NONE && g_zbud[f].right_vram != UPOOL_IDX_NONE) {
            if ((uint32_t)store_len + g_zbud[f].right_len <= UPOOL_PAGE_SIZE) {
                uint16_t slack = (uint16_t)(UPOOL_PAGE_SIZE - store_len - g_zbud[f].right_len);
                if (slack < best_slack) { best_slack = slack; chosen = f; side = ZBUD_SIDE_LEFT; }
            }
        } else if (g_zbud[f].right_vram == UPOOL_IDX_NONE && g_zbud[f].left_vram != UPOOL_IDX_NONE) {
            if ((uint32_t)g_zbud[f].left_len + store_len <= UPOOL_PAGE_SIZE) {
                uint16_t slack = (uint16_t)(UPOOL_PAGE_SIZE - g_zbud[f].left_len - store_len);
                if (slack < best_slack) { best_slack = slack; chosen = f; side = ZBUD_SIDE_RIGHT; }
            }
        }
    }

    if (chosen == UPOOL_IDX_NONE) {
        chosen = alloc_frame_for_zbud();
        if (chosen == UPOOL_IDX_NONE) return ZSTORE_OOM;
        g_meta[chosen].role = FRAME_ZRAM_ZBUD;
        g_zbud[chosen].left_vram = UPOOL_IDX_NONE;
        g_zbud[chosen].right_vram = UPOOL_IDX_NONE;
        g_zbud[chosen].left_len = 0U;
        g_zbud[chosen].right_len = 0U;
        g_stats.zbud_frames_in_use++;
        if (g_stats.zbud_frames_in_use > g_stats.zbud_frames_peak)
            g_stats.zbud_frames_peak = g_stats.zbud_frames_in_use;
        side = ZBUD_SIDE_LEFT;
    }

    g_stats.zram_compressions++;
    if (side == ZBUD_SIDE_LEFT) {
        memcpy(g_frames[chosen], payload, store_len);
        g_zbud[chosen].left_vram = vram_page;
        g_zbud[chosen].left_len = store_len;
    } else {
        memcpy(g_frames[chosen] + (UPOOL_PAGE_SIZE - store_len), payload, store_len);
        g_zbud[chosen].right_vram = vram_page;
        g_zbud[chosen].right_len = store_len;
    }
    g_zram[vram_page] = ZENT_PACK(chosen, side, store_len, 0U);
    return ZSTORE_OK;
}

static bool zram_load_page(uint16_t vram_page, uint8_t *dst_uncached, bool *was_stored_out)
{
    zram_entry_t e = g_zram[vram_page];
    uint16_t f = ZENT_FRAME(e);
    if (f == ZENT_NONE) {
        memset(dst_uncached, 0, UPOOL_PAGE_SIZE);
        if (was_stored_out) *was_stored_out = false;
        return true;
    }
    uint16_t len = ZENT_LEN(e);
    const uint8_t *src = (ZENT_SIDE(e) == ZBUD_SIDE_LEFT)
                             ? g_frames[f]
                             : (g_frames[f] + (UPOOL_PAGE_SIZE - len));
    if (ZENT_IS_RAW(e)) {
        memcpy(dst_uncached, src, UPOOL_PAGE_SIZE);
    } else {
        memcpy(g_lzo_out, src, len);
        lzo_uint out_len = UPOOL_PAGE_SIZE;
        int r = lzo1x_decompress_safe(g_lzo_out, len, g_lzo_staging, &out_len, NULL);
        if (r != LZO_E_OK || out_len != UPOOL_PAGE_SIZE) return false;
        memcpy(dst_uncached, g_lzo_staging, UPOOL_PAGE_SIZE);
        g_stats.zram_decompressions++;
    }
    zram_free_entry(vram_page);
    if (was_stored_out) *was_stored_out = true;
    return true;
}

/* --- CLOCK (Second-Chance) for VROM + FIFO for VRAM (respects watermarks) --- */
static uint16_t pop_clock_candidate(bool prefer_vrom_only, bool enforce_watermark)
{
    for (uint8_t pass = 0U; pass < 2U; ++pass) {
        if (g_evict_ring_len > (EVICT_RING_CAP / 2U)) {
            evict_compact();
        }
        uint16_t scan_len = g_evict_ring_len;
        for (uint16_t i = 0U; i < scan_len; ++i) {
            uint16_t slot = (uint16_t)((g_evict_head + i) & (EVICT_RING_CAP - 1U));
            uint16_t f = g_evict_ring[slot];
            if (f == UPOOL_IDX_NONE) continue;
            uint8_t role = g_meta[f].role;
            if ((role != FRAME_VROM_ACTIVE && role != FRAME_VRAM_ACTIVE) ||
                (g_meta[f].flags & (FRAME_FLAG_PINNED | FRAME_FLAG_INCOMPRESSIBLE)) != 0U) {
                g_evict_ring[slot] = UPOOL_IDX_NONE;
                continue;
            }
            bool is_vrom = (role == FRAME_VROM_ACTIVE);
            bool ok = true;
            if (prefer_vrom_only) {
                ok = is_vrom;
            } else if (enforce_watermark) {
                ok = is_vrom ? (g_stats.vrom_frames_in_use > UPOOL_MIN_VROM_FRAMES)
                             : (g_stats.vram_frames_in_use > UPOOL_MIN_VRAM_FRAMES);
            }
            if (!ok) continue;

            if (is_vrom && (g_meta[f].flags & FRAME_FLAG_REF) != 0U) {
                /* Second chance: clear REF, unmap PTE only (VIVT cache stays warm), move to tail */
                g_meta[f].flags &= (uint8_t)(~FRAME_FLAG_REF);
                g_evict_ring[slot] = UPOOL_IDX_NONE;
                uint32_t va = VROM_BASE_VA + (uint32_t)g_meta[f].page_idx * UPOOL_PAGE_SIZE;
                if (g_mmu_demote) {
                    g_mmu_demote(va);
                } else if (g_mmu_unmap) {
                    g_mmu_unmap(va, true);
                }
                evict_push(f);
                continue;
            }

            g_evict_ring[slot] = UPOOL_IDX_NONE;
            while (g_evict_ring_len > 0U && g_evict_ring[g_evict_head] == UPOOL_IDX_NONE) {
                g_evict_head = (uint16_t)((g_evict_head + 1U) & (EVICT_RING_CAP - 1U));
                g_evict_ring_len--;
            }
            return f;
        }
        while (g_evict_ring_len > 0U && g_evict_ring[g_evict_head] == UPOOL_IDX_NONE) {
            g_evict_head = (uint16_t)((g_evict_head + 1U) & (EVICT_RING_CAP - 1U));
            g_evict_ring_len--;
        }
    }
    return UPOOL_IDX_NONE;
}

static uint16_t evict_one_frame(bool prefer_vrom_only)
{
    uint16_t idx = pop_clock_candidate(prefer_vrom_only, true);
    if (idx == UPOOL_IDX_NONE && !prefer_vrom_only) {
        idx = pop_clock_candidate(false, false);
    }
    if (idx == UPOOL_IDX_NONE) return UPOOL_IDX_NONE;

    uint8_t role = g_meta[idx].role;
    bool is_vrom = (role == FRAME_VROM_ACTIVE);
    uint16_t p = g_meta[idx].page_idx;

    if (is_vrom) {
        if (g_mmu_unmap) g_mmu_unmap(VROM_BASE_VA + (uint32_t)p * UPOOL_PAGE_SIZE, true);
        sib_insert(p, g_frames[idx]);
        g_vrom_map[p] = UPOOL_IDX_NONE;
        g_stats.vrom_frames_in_use--;
        g_meta[idx].role = FRAME_FREE;
        g_meta[idx].flags = 0U;
        g_meta[idx].page_idx = UPOOL_IDX_NONE;
        return idx;
    }

    /* VRAM eviction: flush+unmap active VIVT D-cache BEFORE reading g_frames[idx] for LZO.
     * If ZRAM store fails (incompressible or OOM), re-map and roll back losslessly. */
    uint32_t vram_va = VRAM_BASE_VA + (uint32_t)p * UPOOL_PAGE_SIZE;
    if (g_mmu_unmap) g_mmu_unmap(vram_va, false);

    bool dirty = (g_meta[idx].flags & FRAME_FLAG_DIRTY) != 0U;
    if (dirty) {
        zstore_res_t zres = zram_store_page(p, g_frames[idx]);
        if (zres != ZSTORE_OK) {
            /* Roll back VRAM frame so dirty data is never silently dropped */
            if (g_mmu_map) {
                g_mmu_map(vram_va, g_frames[idx], true, false);
            }
            if (zres == ZSTORE_RAW_UNCOMPRESSIBLE) {
                /* Mark incompressible to avoid repeated MiniLZO probes; evict a clean VROM frame instead */
                g_meta[idx].flags |= FRAME_FLAG_INCOMPRESSIBLE;
                uint16_t vrom_idx = evict_one_frame(true);
                if (vrom_idx != UPOOL_IDX_NONE) {
                    g_stats.zram_raw_skipped++;
                    return vrom_idx;
                }
            } else {
                evict_push(idx);
            }
            g_stats.oom_events++;
            return UPOOL_IDX_NONE;
        }
    }

    g_vram_map[p] = UPOOL_IDX_NONE;
    g_stats.vram_frames_in_use--;
    g_meta[idx].role = FRAME_FREE;
    g_meta[idx].flags = 0U;
    g_meta[idx].page_idx = UPOOL_IDX_NONE;
    return idx;
}

/* Known boundary: bootstrapping a new zbud container requires >= 1 free or evictable VROM frame.
 * Normal workloads always have resident VROM code, so only a synthetic >300 KB pure-VRAM fill
 * with 0 VROM frames hits OOM here. */
static uint16_t alloc_frame_for_zbud(void)
{
    uint16_t idx = free_pop();
    if (idx != UPOOL_IDX_NONE) return idx;
    return evict_one_frame(true);
}

static uint16_t alloc_frame(void)
{
    uint16_t idx = free_pop();
    if (idx != UPOOL_IDX_NONE) return idx;
    return evict_one_frame(false);
}

/* --- Public API --- */
void upool_init(upool_nand_read_2k_fn nand_read_2k,
                upool_mmu_map_fn mmu_map,
                upool_mmu_unmap_fn mmu_unmap)
{
    UPOOL_BUSY_ENTER();
    lzo_init();
    memset(g_frames, 0, sizeof(g_frames));
    memset(&g_stats, 0, sizeof(g_stats));
    g_nand_read_2k = nand_read_2k;
    g_mmu_map = mmu_map;
    g_mmu_unmap = mmu_unmap;
    g_mmu_demote = NULL;
    g_mmu_fast_remap = NULL;

    g_free_head = UPOOL_IDX_NONE;
    g_evict_head = g_evict_tail = g_evict_ring_len = 0U;

    for (uint32_t i = 0U; i < EVICT_RING_CAP; ++i) g_evict_ring[i] = UPOOL_IDX_NONE;
    for (uint32_t i = 0U; i < UPOOL_VROM_PAGES; ++i) g_vrom_map[i] = UPOOL_IDX_NONE;
    for (uint32_t i = 0U; i < UPOOL_VRAM_PAGES; ++i) {
        g_vram_map[i] = UPOOL_IDX_NONE;
        g_zram[i] = ZENT_NONE;
    }
    for (int i = (int)UPOOL_TOTAL_FRAMES - 1; i >= 0; --i) {
        g_zbud[i].left_vram = UPOOL_IDX_NONE;
        g_zbud[i].right_vram = UPOOL_IDX_NONE;
        g_zbud[i].left_len = g_zbud[i].right_len = 0U;
        free_push((uint16_t)i);
    }
    sib_init();
    UPOOL_BUSY_EXIT();
}

void upool_set_fast_hooks(upool_mmu_demote_fn mmu_demote,
                          upool_mmu_fast_remap_fn mmu_fast_remap)
{
    UPOOL_BUSY_ENTER();
    g_mmu_demote = mmu_demote;
    g_mmu_fast_remap = mmu_fast_remap;
    UPOOL_BUSY_EXIT();
}

bool upool_try_fast_vrom_soft_fault(uint32_t va)
{
    if (g_upool_busy != 0U || g_mmu_fast_remap == NULL) return false;
    if (va < VROM_BASE_VA || (va - VROM_BASE_VA) >= (UPOOL_VROM_PAGES * UPOOL_PAGE_SIZE)) {
        return false;
    }
    uint32_t page_idx = (va - VROM_BASE_VA) >> 10U;
    uint16_t f = g_vrom_map[page_idx];
    if (f == UPOOL_IDX_NONE) return false;
    if (g_meta[f].role != FRAME_VROM_ACTIVE || g_meta[f].page_idx != (uint16_t)page_idx) return false;
    if ((g_meta[f].flags & FRAME_FLAG_REF) != 0U) return false;

    uint32_t page_va = VROM_BASE_VA + (page_idx << 10U);
    if (!g_mmu_fast_remap(page_va, g_frames[f])) return false;

    g_meta[f].flags |= FRAME_FLAG_REF;
    g_stats.vrom_soft_faults++;
    g_stats.vrom_fast_soft_faults++;
    return true;
}

uint8_t *upool_fault_vrom(uint32_t page_idx)
{
    if (page_idx >= UPOOL_VROM_PAGES) return NULL;
    UPOOL_BUSY_ENTER();
    uint16_t ex = g_vrom_map[page_idx];
    if (ex != UPOOL_IDX_NONE) {
        /* Slow-path CLOCK soft fault or duplicate queued fault on an already-resident page */
        if ((g_meta[ex].flags & FRAME_FLAG_REF) == 0U &&
            (g_meta[ex].flags & FRAME_FLAG_PINNED) == 0U) {
            g_meta[ex].flags |= FRAME_FLAG_REF;
            g_stats.vrom_soft_faults++;
        }
        if (g_mmu_map) g_mmu_map(VROM_BASE_VA + page_idx * UPOOL_PAGE_SIZE, g_frames[ex], false, false);
        UPOOL_BUSY_EXIT();
        return g_frames[ex];
    }

    g_stats.vrom_hard_faults++;
    uint16_t idx = alloc_frame();
    if (idx == UPOOL_IDX_NONE) {
        UPOOL_BUSY_EXIT();
        return NULL;
    }

    uint8_t sib = sib_find((uint16_t)page_idx);
    if (sib != 0xFFU) {
        g_stats.vrom_l2_hits++;
        memcpy(g_frames[idx], g_sib_data[sib], UPOOL_PAGE_SIZE);
        g_sib_page[sib] = UPOOL_IDX_NONE;
    } else {
        if (!g_nand_read_2k || g_nand_read_2k(page_idx >> 1U, g_dma_2k) < 0) {
            free_push(idx);
            UPOOL_BUSY_EXIT();
            return NULL;
        }
        g_stats.vrom_nand_reads++;
        uint32_t half_off = (page_idx & 1U) ? 1024U : 0U;
        memcpy(g_frames[idx], g_dma_2k + half_off, UPOOL_PAGE_SIZE);
        uint16_t sib_p = (uint16_t)(page_idx ^ 1U);
        if (sib_p < UPOOL_VROM_PAGES && g_vrom_map[sib_p] == UPOOL_IDX_NONE) {
            sib_insert(sib_p, g_dma_2k + (half_off ^ 1024U));
        }
    }

    g_meta[idx].page_idx = (uint16_t)page_idx;
    g_meta[idx].role = FRAME_VROM_ACTIVE;
    g_vrom_map[page_idx] = idx;
    g_stats.vrom_frames_in_use++;
    if (page_idx < UPOOL_VROM_PINNED) {
        g_meta[idx].flags = FRAME_FLAG_PINNED | FRAME_FLAG_BOOT_PIN;
        g_stats.pinned_frames++;
    } else {
        g_meta[idx].flags = FRAME_FLAG_REF;
        evict_push(idx);
    }
    if (g_mmu_map) g_mmu_map(VROM_BASE_VA + page_idx * UPOOL_PAGE_SIZE, g_frames[idx], false, true);
    UPOOL_BUSY_EXIT();
    return g_frames[idx];
}

uint8_t *upool_fault_vram(uint32_t page_idx, bool is_write)
{
    if (page_idx >= UPOOL_VRAM_PAGES) return NULL;
    UPOOL_BUSY_ENTER();
    uint16_t ex = g_vram_map[page_idx];
    if (ex != UPOOL_IDX_NONE) {
        bool was_incomp = (g_meta[ex].flags & FRAME_FLAG_INCOMPRESSIBLE) != 0U;
        if (is_write) {
            g_meta[ex].flags = (uint8_t)((g_meta[ex].flags | FRAME_FLAG_DIRTY) & ~FRAME_FLAG_INCOMPRESSIBLE);
            if (was_incomp && (g_meta[ex].flags & FRAME_FLAG_PINNED) == 0U) {
                evict_push(ex);
            }
        }
        if (g_mmu_map) {
            g_mmu_map(VRAM_BASE_VA + page_idx * UPOOL_PAGE_SIZE, g_frames[ex],
                      (g_meta[ex].flags & FRAME_FLAG_DIRTY) != 0U, false);
        }
        UPOOL_BUSY_EXIT();
        return g_frames[ex];
    }

    g_stats.vram_hard_faults++;
    uint16_t idx = alloc_frame();
    if (idx == UPOOL_IDX_NONE) {
        UPOOL_BUSY_EXIT();
        return NULL;
    }

    bool was_stored = false;
    if (!zram_load_page((uint16_t)page_idx, g_frames[idx], &was_stored)) {
        free_push(idx);
        UPOOL_BUSY_EXIT();
        return NULL;
    }

    /* zram_load_page freed the ZRAM backing copy, so any decompressed page is now
     * the sole authoritative copy and must remain DIRTY until re-compressed. */
    bool mark_dirty = is_write || was_stored;
    g_meta[idx].page_idx = (uint16_t)page_idx;
    g_meta[idx].role = FRAME_VRAM_ACTIVE;
    g_meta[idx].flags = mark_dirty ? FRAME_FLAG_DIRTY : 0U;
    g_vram_map[page_idx] = idx;
    g_stats.vram_frames_in_use++;
    evict_push(idx);
    if (g_mmu_map) g_mmu_map(VRAM_BASE_VA + page_idx * UPOOL_PAGE_SIZE, g_frames[idx], mark_dirty, true);
    UPOOL_BUSY_EXIT();
    return g_frames[idx];
}

bool upool_pin_vrom(uint32_t page_idx)
{
    if (page_idx >= UPOOL_VROM_PAGES) return false;
    uint16_t ex = g_vrom_map[page_idx];
    if (ex != UPOOL_IDX_NONE && (g_meta[ex].flags & FRAME_FLAG_PINNED) != 0U) {
        return true;
    }
    if (g_stats.pinned_frames >= UPOOL_MAX_PINNED_FRAMES) return false;
    if (!upool_fault_vrom(page_idx)) return false;
    ex = g_vrom_map[page_idx];
    if ((g_meta[ex].flags & FRAME_FLAG_PINNED) == 0U) {
        g_meta[ex].flags |= FRAME_FLAG_PINNED;
        g_stats.pinned_frames++;
    }
    return true;
}

bool upool_unpin_vrom(uint32_t page_idx)
{
    if (page_idx >= UPOOL_VROM_PAGES) return false;
    UPOOL_BUSY_ENTER();
    uint16_t ex = g_vrom_map[page_idx];
    if (ex == UPOOL_IDX_NONE ||
        (g_meta[ex].flags & FRAME_FLAG_PINNED) == 0U ||
        (g_meta[ex].flags & FRAME_FLAG_BOOT_PIN) != 0U) {
        UPOOL_BUSY_EXIT();
        return false;
    }
    g_meta[ex].flags = (uint8_t)((g_meta[ex].flags & ~FRAME_FLAG_PINNED) | FRAME_FLAG_REF);
    g_stats.pinned_frames--;
    evict_push(ex);
    UPOOL_BUSY_EXIT();
    return true;
}

bool upool_pin_vram(uint32_t page_idx)
{
    if (page_idx >= UPOOL_VRAM_PAGES) return false;
    uint16_t ex = g_vram_map[page_idx];
    if (ex != UPOOL_IDX_NONE && (g_meta[ex].flags & FRAME_FLAG_PINNED) != 0U) {
        return true;
    }
    if (g_stats.pinned_frames >= UPOOL_MAX_PINNED_FRAMES) return false;
    if (!upool_fault_vram(page_idx, false)) return false;
    ex = g_vram_map[page_idx];
    if ((g_meta[ex].flags & FRAME_FLAG_PINNED) == 0U) {
        g_meta[ex].flags |= FRAME_FLAG_PINNED;
        g_stats.pinned_frames++;
    }
    return true;
}

bool upool_unpin_vram(uint32_t page_idx)
{
    if (page_idx >= UPOOL_VRAM_PAGES) return false;
    uint16_t ex = g_vram_map[page_idx];
    if (ex == UPOOL_IDX_NONE) return false;
    if ((g_meta[ex].flags & FRAME_FLAG_PINNED) == 0U) return false;
    g_meta[ex].flags &= (uint8_t)(~FRAME_FLAG_PINNED);
    g_stats.pinned_frames--;
    if ((g_meta[ex].flags & FRAME_FLAG_INCOMPRESSIBLE) == 0U) {
        evict_push(ex);
    }
    return true;
}

void upool_get_stats(upool_stats_t *out)
{
    *out = g_stats;
}

uint8_t *upool_get_frames_base(void)
{
    return &g_frames[0][0];
}

size_t upool_metadata_bytes(void)
{
    return sizeof(g_meta) + sizeof(g_zbud) + sizeof(g_zram) +
           sizeof(g_vrom_map) + sizeof(g_vram_map) +
           sizeof(g_evict_ring) +
           sizeof(g_sib_page) + sizeof(g_sib_prev) + sizeof(g_sib_next);
}
