#ifndef __VM_BENCH_H__
#define __VM_BENCH_H__

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bitmask selecting which benchmark stages to run. */
#define VMBENCH_STAGE_MICRO   (1U << 0)
#define VMBENCH_STAGE_COLD    (1U << 1)
#define VMBENCH_STAGE_WARM    (1U << 2)
#define VMBENCH_STAGE_STRESS  (1U << 3)
#define VMBENCH_STAGE_ALL     (VMBENCH_STAGE_MICRO | VMBENCH_STAGE_COLD | \
                               VMBENCH_STAGE_WARM  | VMBENCH_STAGE_STRESS)

typedef void (*VmBenchUiPutsFn)(void *ctx, const char *text);
typedef void (*VmBenchUiFlushFn)(void *ctx);

typedef struct {
    uint32_t cpu_mhz;
    uint32_t flash_page_bytes;
    uint32_t swap_kb;
    uint32_t nand_seq_us_per_page;
    uint32_t nand_strided_us_per_page;
    uint32_t memcpy_1k_us_x100;   /* us per 1 KiB * 100 (e.g. 425 = 4.25 us) */
    uint32_t vram_sweep_us;
    uint32_t cold_total_us;
    uint32_t cold_crc32;
    uint32_t warm_total_us;
    uint32_t warm_crc32;
    uint32_t stress_total_us;
    uint32_t stress_crc32;
    uint32_t stress_verify_us;
    uint32_t stress_mismatches;
    uint16_t jobs_total;
    uint16_t jobs_ok;
    uint8_t  csv_saved;
    uint8_t  reserved[3];
} VmBenchSummary;

/*
 * Interactive / on-device entry point (called from Term `bench [arg]`).
 * `arg` may be "", "all", "micro", "cold", "warm", or "stress".
 * Returns 0 on full PASS, non-zero on any failure or mismatch.
 */
int VmBenchRun(const char *arg,
               VmBenchUiPutsFn ui_puts,
               VmBenchUiFlushFn ui_flush,
               void *ui_ctx,
               VmBenchSummary *out_summary);

/*
 * Headless C entry point for automated Unicorn / CI execution.
 * `existing_engine` may be NULL (allocates/starts/stops CalcEngine) or a
 * pre-started `CalcEngine*`. Returns 0 on full PASS.
 */
int vm_bench_run_headless(uint32_t stage_mask,
                          void *existing_engine,
                          VmBenchSummary *out_summary);

#ifdef __cplusplus
}
#endif

#endif /* __VM_BENCH_H__ */
