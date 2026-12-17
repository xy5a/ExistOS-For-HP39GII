#include "VmBench.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <new>

#include "FreeRTOS.h"
#include "task.h"

#include "SysConf.h"
#include "SystemFs.h"
#include "UI_build_stamp.h"
#include "applications/user/calc/CalcEngine.h"
#include "sys_llapi.h"

#if FS_TYPE == FS_FATFS
#include "ff.h"
#endif

extern "C" {
uint32_t getHeapAllocateSize(void);
extern uint32_t TotalAllocatableSize;
}

namespace {

/* --------------------------------------------------------------------------
 * Curated CAS benchmark suites (shared verbatim across baseline & optimized)
 * -------------------------------------------------------------------------- */

static const char *const kColdJobs[] = {
    "x+x",
    "factor(x^4-1)",
    "diff(sin(x)^2,x)",
    "int(sqrt(1-x^2),x,0,1)",
    "rref([[1,2,3],[3,4,5]])",
};

static const char *const kWarmJobs[] = {
    "expand((x+y)^6)",
    "solve(x^2-5*x+6,x)",
    "100!",
    "factor(x^6-1)",
    "diff(exp(x)*cos(x),x)",
    "int(1/(1+x^2),x)",
    "limit(sin(x)/x,x,0)",
    "sum(k^2,k,1,20)",
    "det([[1,2,3],[3,5,1],[1,2,1]])",
    "inv([[1,2],[3,5]])",
    "gcd(123456,654321)",
    "rref([[sqrt(2),sqrt(3),sqrt(6)],[1,2,3]])",
    "int(x*exp(x),x)",
    "solve(2*x^2+7*x+3,x)",
    "limit((1-cos(x))/x^2,x,0)",
    "simplify((x^2-1)/(x-1))",
    "diff(x*ln(x),x)",
    "expand((2*x-3*y)^5)",
    "sum(k^3,k,1,15)",
    "diff(sqrt(x^3+1),x)",
};

static const char *const kStressJobs[] = {
    "factor(x^4+2*x^2+1)",
    "solve(x^3-x,x)",
    "int(1/sqrt(1-x^2),x)",
    "rref([[1,2,4],[2,-1,0]])",
    "det([[1,2,3],[4,5,6],[1,0,1]])",
    "limit((exp(x)-1)/x,x,0)",
    "70!",
    "simplify((x^3-1)/(x-1))",
};

static constexpr size_t kStressBufBytes = 128U * 1024U;
static constexpr size_t kPageBytes = 1024U;

/* --------------------------------------------------------------------------
 * Bitwise IEEE 802.3 CRC32 (no 1 KB lookup table -> zero SRAM/ROM bloat)
 * -------------------------------------------------------------------------- */
static uint32_t crc32Update(uint32_t crc, const uint8_t *data, size_t len) {
    crc = ~crc;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            uint32_t mask = -(crc & 1U);
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

static uint32_t crc32Str(const char *s) {
    if (s == nullptr) return 0U;
    return crc32Update(0U, reinterpret_cast<const uint8_t *>(s), strlen(s));
}

static inline uint32_t elapsedUs(uint32_t t0, uint32_t t1) {
    return static_cast<uint32_t>(t1 - t0);
}

/* --------------------------------------------------------------------------
 * Output sink: printf (USB CDC / UART) + optional FatFS /vm_bench.csv + UI
 * -------------------------------------------------------------------------- */
struct BenchLogger {
    VmBenchUiPutsFn ui_puts;
    VmBenchUiFlushFn ui_flush;
    void *ui_ctx;
#if FS_TYPE == FS_FATFS
    FIL file;
    bool file_open;
#endif

    void openCsv(const char *path) {
#if FS_TYPE == FS_FATFS
        file_open = false;
        if (SystemFSIsMounted() && path != nullptr && path[0] != '\0') {
            if (f_open(&file, path, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK) {
                file_open = true;
            }
        }
#else
        (void)path;
#endif
    }

    bool closeCsv() {
#if FS_TYPE == FS_FATFS
        if (file_open) {
            f_sync(&file);
            f_close(&file);
            file_open = false;
            return true;
        }
#endif
        return false;
    }

    void csv(const char *fmt, ...) {
        char buf[256];
        va_list ap;
        va_start(ap, fmt);
        int n = vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        if (n <= 0) return;
        size_t len = static_cast<size_t>(n);
        if (len >= sizeof(buf)) len = sizeof(buf) - 1U;
        printf("%s", buf);
#if FS_TYPE == FS_FATFS
        if (file_open) {
            UINT bw = 0;
            (void)f_write(&file, buf, static_cast<UINT>(len), &bw);
        }
#endif
    }

    void ui(const char *fmt, ...) {
        if (ui_puts == nullptr) return;
        char buf[160];
        va_list ap;
        va_start(ap, fmt);
        int n = vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        if (n > 0) {
            ui_puts(ui_ctx, buf);
            if (ui_flush != nullptr) ui_flush(ui_ctx);
        }
    }
};

/* Deterministic compressible 1 KiB page pattern (realistic ~2.5-3.5x LZO ratio) */
static inline uint8_t stressPatternByte(size_t page_idx, size_t off) {
    if (off < 8U) {
        /* Unique per-page header */
        uint32_t tag = static_cast<uint32_t>(page_idx * 2654435761U) ^ 0x5A3C96E1U;
        return static_cast<uint8_t>((tag >> ((off & 3U) * 8U)) ^ (off * 17U));
    }
    /* Repeating structured runs with periodic page-dependent markers */
    if ((off & 31U) == 0U) {
        return static_cast<uint8_t>((page_idx + (off >> 5)) & 0xFFU);
    }
    return static_cast<uint8_t>(((off >> 2) + (page_idx & 7U)) & 0x0FU);
}

static void fillStressBuffer(uint8_t *buf, size_t bytes) {
    size_t pages = bytes / kPageBytes;
    for (size_t p = 0; p < pages; ++p) {
        uint8_t *dst = buf + p * kPageBytes;
        for (size_t off = 0; off < kPageBytes; ++off) {
            dst[off] = stressPatternByte(p, off);
        }
    }
}

static uint32_t verifyStressBuffer(const uint8_t *buf, size_t bytes) {
    uint32_t mismatches = 0U;
    size_t pages = bytes / kPageBytes;
    for (size_t p = 0; p < pages; ++p) {
        const uint8_t *src = buf + p * kPageBytes;
        for (size_t off = 0; off < kPageBytes; ++off) {
            if (src[off] != stressPatternByte(p, off)) {
                ++mismatches;
            }
        }
    }
    return mismatches;
}

static void getZramStats(uint32_t *used_kb, uint32_t *comprate_x100) {
    uint32_t zfree = 0U, ztot = 0U;
    (void)ll_mem_phy_info(&zfree, &ztot);
    uint32_t tot_k = ztot / 1024U;
    uint32_t free_k = zfree / 1024U;
    *used_kb = (tot_k >= free_k) ? (tot_k - free_k) : 0U;
    float cr = ll_mem_comprate();
    if (cr < 0.0f) cr = 0.0f;
    if (cr > 99.99f) cr = 99.99f;
    *comprate_x100 = static_cast<uint32_t>(cr * 100.0f + 0.5f);
}

/* --------------------------------------------------------------------------
 * Stage 0: Hardware calibration micro-benchmarks
 * -------------------------------------------------------------------------- */
static void runMicroBench(BenchLogger &log, VmBenchSummary &sum) {
    log.ui("[1/4] Micro-bench...\n");

    /* 1. Timer call overhead (256 calls to ll_get_time_us) */
    uint32_t t0 = ll_get_time_us();
    volatile uint32_t tsink = 0U;
    for (uint32_t i = 0; i < 256U; ++i) {
        tsink = tsink ^ ll_get_time_us();
    }
    uint32_t t_timer = elapsedUs(t0, ll_get_time_us());
    (void)tsink;
    log.csv("VMBENCH,MICRO,timer_us,256,%lu,%lu,0\n",
            static_cast<unsigned long>(t_timer),
            static_cast<unsigned long>(t_timer / 256U));

    /* 2. 1 KiB SRAM memcpy throughput (1024 iterations = 1 MiB) */
    uint8_t *src = static_cast<uint8_t *>(malloc(kPageBytes));
    uint8_t *dst = static_cast<uint8_t *>(malloc(kPageBytes));
    if (src != nullptr && dst != nullptr) {
        for (size_t i = 0; i < kPageBytes; ++i) src[i] = static_cast<uint8_t>(i * 3U + 1U);
        constexpr uint32_t kIters = 1024U;
        t0 = ll_get_time_us();
        volatile uint32_t csink = 0U;
        for (uint32_t i = 0; i < kIters; ++i) {
            memcpy(dst, src, kPageBytes);
            csink = csink + dst[i & (kPageBytes - 1U)];
            src[i & (kPageBytes - 1U)] = static_cast<uint8_t>(i);
        }
        uint32_t dt = elapsedUs(t0, ll_get_time_us());
        (void)csink;
        sum.memcpy_1k_us_x100 = (dt * 100U) / kIters;
        log.csv("VMBENCH,MICRO,memcpy_1k,%lu,%lu,%lu.%02lu,0\n",
                static_cast<unsigned long>(kIters),
                static_cast<unsigned long>(dt),
                static_cast<unsigned long>(sum.memcpy_1k_us_x100 / 100U),
                static_cast<unsigned long>(sum.memcpy_1k_us_x100 % 100U));
    }
    free(src);
    free(dst);

    /* 3. Read-only 2 KiB NAND Flash page read latency (sequential + strided) */
    uint32_t pg_size = ll_flash_get_page_size();
    if (pg_size == 0U || pg_size > 4096U) pg_size = 2048U;
    sum.flash_page_bytes = pg_size;
    uint32_t total_pages = ll_flash_get_pages();
    if (total_pages < 64U) total_pages = 256U;

    uint8_t *fbuf = static_cast<uint8_t *>(malloc(pg_size));
    if (fbuf != nullptr) {
        constexpr uint32_t kFlashReads = 64U;
        volatile uint32_t fsink = 0U;
        int rc_ok = 0;

        t0 = ll_get_time_us();
        for (uint32_t i = 0; i < kFlashReads; ++i) {
            if (ll_flash_page_read(i % total_pages, 1U, fbuf) == 0) ++rc_ok;
            fsink = fsink ^ fbuf[0] ^ fbuf[pg_size - 1U];
        }
        uint32_t dt_seq = elapsedUs(t0, ll_get_time_us());
        sum.nand_seq_us_per_page = dt_seq / kFlashReads;
        log.csv("VMBENCH,MICRO,nand_read_seq,%lu,%lu,%lu,%d\n",
                static_cast<unsigned long>(kFlashReads),
                static_cast<unsigned long>(dt_seq),
                static_cast<unsigned long>(sum.nand_seq_us_per_page),
                rc_ok);

        rc_ok = 0;
        t0 = ll_get_time_us();
        for (uint32_t i = 0; i < kFlashReads; ++i) {
            uint32_t pg = (i * 17U + 3U) % total_pages;
            if (ll_flash_page_read(pg, 1U, fbuf) == 0) ++rc_ok;
            fsink = fsink ^ fbuf[0] ^ fbuf[pg_size - 1U];
        }
        uint32_t dt_str = elapsedUs(t0, ll_get_time_us());
        (void)fsink;
        sum.nand_strided_us_per_page = dt_str / kFlashReads;
        log.csv("VMBENCH,MICRO,nand_read_strided,%lu,%lu,%lu,%d\n",
                static_cast<unsigned long>(kFlashReads),
                static_cast<unsigned long>(dt_str),
                static_cast<unsigned long>(sum.nand_strided_us_per_page),
                rc_ok);
        free(fbuf);
    }

    /* 4. 128 KiB VRAM/ZRAM sweep (allocate, fill, verify, free) */
    uint8_t *vbuf = static_cast<uint8_t *>(malloc(kStressBufBytes));
    if (vbuf != nullptr) {
        t0 = ll_get_time_us();
        fillStressBuffer(vbuf, kStressBufBytes);
        uint32_t mm = verifyStressBuffer(vbuf, kStressBufBytes);
        uint32_t dt = elapsedUs(t0, ll_get_time_us());
        uint32_t zused = 0U, cr100 = 0U;
        getZramStats(&zused, &cr100);
        sum.vram_sweep_us = dt;
        log.csv("VMBENCH,MICRO,vram_sweep_128k,128,%lu,%lu,mm=%lu;zram=%luK;cr=%lu.%02lu\n",
                static_cast<unsigned long>(dt),
                static_cast<unsigned long>(dt / 128U),
                static_cast<unsigned long>(mm),
                static_cast<unsigned long>(zused),
                static_cast<unsigned long>(cr100 / 100U),
                static_cast<unsigned long>(cr100 % 100U));
        free(vbuf);
    }

    log.ui("  NAND:%lu/%luus/2K MEM:%lu.%02luus/K\n",
           static_cast<unsigned long>(sum.nand_seq_us_per_page),
           static_cast<unsigned long>(sum.nand_strided_us_per_page),
           static_cast<unsigned long>(sum.memcpy_1k_us_x100 / 100U),
           static_cast<unsigned long>(sum.memcpy_1k_us_x100 % 100U));
}

} /* anonymous namespace */

/* Exposed C helper so Unicorn can cleanly step CalcEngine::workerLoop on vTaskDelay */
extern "C" __attribute__((noinline))
bool vm_bench_eval_one(CalcEngine *eng, const char *expr, CalcEvalResult *out) {
    if (eng == nullptr || expr == nullptr || out == nullptr) return false;
    if (!eng->beginEval(expr, false, false)) return false;
    while (!eng->takeEvalResult(out)) {
        vTaskDelay(1);
    }
    return true;
}

namespace {

/* --------------------------------------------------------------------------
 * External FatFS config loader (/vm_bench.cfg or custom path)
 * -------------------------------------------------------------------------- */
static constexpr size_t   kMaxCfgBytes  = 16U * 1024U;
static constexpr size_t   kMaxTierJobs  = 64U;
static constexpr uint32_t kMaxStressKb  = 256U;

struct BenchConfig {
    char suite_name[32];
    char cfg_path[64];
    char out_path[64];
    uint32_t stress_kb;
    bool run_micro;
    bool from_file;
    char *arena;
    const char *cold_jobs[kMaxTierJobs];
    size_t cold_count;
    const char *warm_jobs[kMaxTierJobs];
    size_t warm_count;
    const char *stress_jobs[kMaxTierJobs];
    size_t stress_count;
};

static inline char asciiLower(char c) {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

static bool eqCaseInsensitive(const char *a, const char *b) {
    while (*a != '\0' && *b != '\0') {
        if (asciiLower(*a++) != asciiLower(*b++)) return false;
    }
    return (*a == '\0' && *b == '\0');
}

static char *trimInPlace(char *s) {
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') ++s;
    size_t len = strlen(s);
    while (len > 0U && (s[len - 1U] == ' ' || s[len - 1U] == '\t' ||
                        s[len - 1U] == '\r' || s[len - 1U] == '\n')) {
        s[--len] = '\0';
    }
    return s;
}

static void copyStrBounded(char *dst, size_t dst_sz, const char *src) {
    if (dst == nullptr || dst_sz == 0U) return;
    if (src == nullptr) { dst[0] = '\0'; return; }
    strncpy(dst, src, dst_sz - 1U);
    dst[dst_sz - 1U] = '\0';
}

static void initBuiltinConfig(BenchConfig *cfg) {
    memset(cfg, 0, sizeof(*cfg));
    copyStrBounded(cfg->suite_name, sizeof(cfg->suite_name), "builtin_v1");
    copyStrBounded(cfg->out_path, sizeof(cfg->out_path), "/vm_bench.csv");
    cfg->stress_kb = static_cast<uint32_t>(kStressBufBytes / 1024U);
    cfg->run_micro = true;
    cfg->from_file = false;

    size_t nc = sizeof(kColdJobs) / sizeof(kColdJobs[0]);
    for (size_t i = 0; i < nc && i < kMaxTierJobs; ++i) cfg->cold_jobs[i] = kColdJobs[i];
    cfg->cold_count = (nc < kMaxTierJobs) ? nc : kMaxTierJobs;

    size_t nw = sizeof(kWarmJobs) / sizeof(kWarmJobs[0]);
    for (size_t i = 0; i < nw && i < kMaxTierJobs; ++i) cfg->warm_jobs[i] = kWarmJobs[i];
    cfg->warm_count = (nw < kMaxTierJobs) ? nw : kMaxTierJobs;

    size_t ns = sizeof(kStressJobs) / sizeof(kStressJobs[0]);
    for (size_t i = 0; i < ns && i < kMaxTierJobs; ++i) cfg->stress_jobs[i] = kStressJobs[i];
    cfg->stress_count = (ns < kMaxTierJobs) ? ns : kMaxTierJobs;
}

static void parseConfigArena(BenchConfig *cfg, const char *path) {
    cfg->cold_count = 0U;
    cfg->warm_count = 0U;
    cfg->stress_count = 0U;
    cfg->from_file = true;
    copyStrBounded(cfg->suite_name, sizeof(cfg->suite_name), "custom");
    copyStrBounded(cfg->cfg_path, sizeof(cfg->cfg_path), path);

    char *p = cfg->arena;
    /* Strip UTF-8 BOM if present */
    if (static_cast<unsigned char>(p[0]) == 0xEFU &&
        static_cast<unsigned char>(p[1]) == 0xBBU &&
        static_cast<unsigned char>(p[2]) == 0xBFU) {
        p += 3;
    }

    int section = 0; /* 0=header, 1=cold, 2=warm, 3=stress */
    while (*p != '\0') {
        char *line = p;
        while (*p != '\0' && *p != '\n') ++p;
        if (*p == '\n') *p++ = '\0';

        line = trimInPlace(line);
        if (line[0] == '\0' || line[0] == '#' || line[0] == ';') continue;

        size_t len = strlen(line);
        if (line[0] == '[' && line[len - 1U] == ']') {
            line[len - 1U] = '\0';
            char *sec = trimInPlace(line + 1);
            if (eqCaseInsensitive(sec, "cold"))        section = 1;
            else if (eqCaseInsensitive(sec, "warm"))   section = 2;
            else if (eqCaseInsensitive(sec, "stress")) section = 3;
            else                                       section = 0;
            continue;
        }

        if (section == 0) {
            char *eq = strchr(line, '=');
            if (eq == nullptr) continue;
            *eq = '\0';
            char *key = trimInPlace(line);
            char *val = trimInPlace(eq + 1);
            if (val[0] == '\0') continue;

            if (eqCaseInsensitive(key, "suite")) {
                copyStrBounded(cfg->suite_name, sizeof(cfg->suite_name), val);
            } else if (eqCaseInsensitive(key, "out")) {
                if (val[0] == '/') {
                    copyStrBounded(cfg->out_path, sizeof(cfg->out_path), val);
                } else {
                    snprintf(cfg->out_path, sizeof(cfg->out_path), "/%s", val);
                }
            } else if (eqCaseInsensitive(key, "stress_kb")) {
                unsigned long kb = strtoul(val, nullptr, 10);
                if (kb > kMaxStressKb) kb = kMaxStressKb;
                cfg->stress_kb = static_cast<uint32_t>(kb);
            } else if (eqCaseInsensitive(key, "micro")) {
                cfg->run_micro = !(eqCaseInsensitive(val, "0") ||
                                   eqCaseInsensitive(val, "false") ||
                                   eqCaseInsensitive(val, "off"));
            }
        } else if (section == 1 && cfg->cold_count < kMaxTierJobs) {
            cfg->cold_jobs[cfg->cold_count++] = line;
        } else if (section == 2 && cfg->warm_count < kMaxTierJobs) {
            cfg->warm_jobs[cfg->warm_count++] = line;
        } else if (section == 3 && cfg->stress_count < kMaxTierJobs) {
            cfg->stress_jobs[cfg->stress_count++] = line;
        }
    }
}

/* Returns 0 on success (file loaded or auto-fallback to builtin), <0 if explicit path failed. */
static int loadBenchConfig(BenchConfig *cfg, const char *req_path, bool force_builtin) {
    initBuiltinConfig(cfg);
    if (force_builtin) return 0;

    const bool explicit_path = (req_path != nullptr && req_path[0] != '\0');
    const char *path = explicit_path ? req_path : "/vm_bench.cfg";

#if FS_TYPE == FS_FATFS
    if (!SystemFSIsMounted()) {
        return explicit_path ? -10 : 0;
    }
    FIL *fp = static_cast<FIL *>(malloc(sizeof(FIL)));
    if (fp == nullptr) return explicit_path ? -11 : 0;

    if (f_open(fp, path, FA_READ) != FR_OK) {
        free(fp);
        return explicit_path ? -10 : 0;
    }

    FSIZE_t fsz = f_size(fp);
    size_t to_read = (fsz > kMaxCfgBytes) ? kMaxCfgBytes : static_cast<size_t>(fsz);
    cfg->arena = static_cast<char *>(malloc(to_read + 1U));
    if (cfg->arena == nullptr) {
        (void)f_close(fp);
        free(fp);
        return explicit_path ? -11 : 0;
    }

    UINT br = 0U;
    FRESULT fr = (to_read > 0U) ? f_read(fp, cfg->arena, static_cast<UINT>(to_read), &br) : FR_OK;
    (void)f_close(fp);
    free(fp);

    if (fr != FR_OK) {
        free(cfg->arena);
        cfg->arena = nullptr;
        return explicit_path ? -12 : 0;
    }
    cfg->arena[br] = '\0';
    parseConfigArena(cfg, path);
    return 0;
#else
    (void)path;
    return explicit_path ? -10 : 0;
#endif
}

static uint16_t runCasTier(BenchLogger &log,
                           CalcEngine *eng,
                           const char *tier_name,
                           const char *const *jobs,
                           size_t count,
                           uint32_t *out_total_us,
                           uint32_t *out_tier_crc,
                           uint16_t *io_jobs_total,
                           uint16_t *io_jobs_ok) {
    CalcEvalResult res;
    uint32_t total_us = 0U;
    uint32_t tier_crc = 0U;
    uint16_t ok_cnt = 0U;

    for (size_t i = 0; i < count; ++i) {
        memset(&res, 0, sizeof(res));
        uint32_t t0 = ll_get_time_us();
        bool dispatched = vm_bench_eval_one(eng, jobs[i], &res);
        uint32_t dt = elapsedUs(t0, ll_get_time_us());
        total_us += dt;

        uint32_t job_crc = dispatched ? crc32Str(res.output) : 0U;
        tier_crc = crc32Update(tier_crc,
                               reinterpret_cast<const uint8_t *>(&job_crc),
                               sizeof(job_crc));

        bool ok = dispatched && (res.status == CALC_OK) && (res.output[0] != '\0');
        if (ok) ++ok_cnt;

        uint32_t zused = 0U, cr100 = 0U;
        getZramStats(&zused, &cr100);
        log.csv("VMBENCH,CAS,%s,%u,\"%s\",%lu,%d,%08lx,%lu,%lu.%02lu\n",
                tier_name,
                static_cast<unsigned>(i + 1U),
                jobs[i],
                static_cast<unsigned long>(dt),
                dispatched ? static_cast<int>(res.status) : -1,
                static_cast<unsigned long>(job_crc),
                static_cast<unsigned long>(zused),
                static_cast<unsigned long>(cr100 / 100U),
                static_cast<unsigned long>(cr100 % 100U));
    }

    *out_total_us = total_us;
    *out_tier_crc = tier_crc;
    *io_jobs_total = static_cast<uint16_t>(*io_jobs_total + count);
    *io_jobs_ok = static_cast<uint16_t>(*io_jobs_ok + ok_cnt);
    return ok_cnt;
}

static int runBenchInternal(uint32_t stage_mask,
                            bool explicit_micro,
                            const char *cfg_path,
                            bool force_builtin,
                            CalcEngine *existing_engine,
                            VmBenchUiPutsFn ui_puts,
                            VmBenchUiFlushFn ui_flush,
                            void *ui_ctx,
                            VmBenchSummary *out_summary) {
    VmBenchSummary sum;
    memset(&sum, 0, sizeof(sum));

    BenchConfig *cfg = static_cast<BenchConfig *>(malloc(sizeof(BenchConfig)));
    if (cfg == nullptr) {
        if (ui_puts != nullptr) {
            ui_puts(ui_ctx, "ERR: BenchConfig OOM\n");
            if (ui_flush != nullptr) ui_flush(ui_ctx);
        }
        return -11;
    }

    int cfg_rc = loadBenchConfig(cfg, cfg_path, force_builtin);
    if (cfg_rc != 0) {
        if (ui_puts != nullptr) {
            char ebuf[96];
            snprintf(ebuf, sizeof(ebuf), "ERR: cfg %s (%d)\n",
                     (cfg_path != nullptr) ? cfg_path : "/vm_bench.cfg", cfg_rc);
            ui_puts(ui_ctx, ebuf);
            if (ui_flush != nullptr) ui_flush(ui_ctx);
        }
        free(cfg->arena);
        free(cfg);
        return cfg_rc;
    }

    /* Lock CPU frequency high during benchmark so A/B wall-clock is stable. */
    (void)ll_cpu_slowdown_enable(0);

    BenchLogger log;
    log.ui_puts = ui_puts;
    log.ui_flush = ui_flush;
    log.ui_ctx = ui_ctx;
    log.openCsv(cfg->out_path);

    sum.cpu_mhz = ll_get_cur_freq();
    sum.flash_page_bytes = ll_flash_get_page_size();
    sum.swap_kb = ll_mem_swap_size() / 1024U;
    uint32_t heap_used_kb = getHeapAllocateSize() / 1024U;
    uint32_t heap_tot_kb = TotalAllocatableSize / 1024U;

    log.csv("VMBENCH,INFO,build,%s,cpu_mhz,%lu,flash_page_b,%lu,swap_kb,%lu,heap_kb,%lu/%lu\n",
            BUILD_STAMP,
            static_cast<unsigned long>(sum.cpu_mhz),
            static_cast<unsigned long>(sum.flash_page_bytes),
            static_cast<unsigned long>(sum.swap_kb),
            static_cast<unsigned long>(heap_used_kb),
            static_cast<unsigned long>(heap_tot_kb));
    log.csv("VMBENCH,CONFIG,suite,%s,src,%s,stress_kb,%lu,jobs,%u/%u/%u,out,%s\n",
            cfg->suite_name,
            cfg->from_file ? cfg->cfg_path : "builtin",
            static_cast<unsigned long>(cfg->stress_kb),
            static_cast<unsigned>(cfg->cold_count),
            static_cast<unsigned>(cfg->warm_count),
            static_cast<unsigned>(cfg->stress_count),
            cfg->out_path);

    log.ui("VmBench %s (%luMHz)\n",
           cfg->suite_name,
           static_cast<unsigned long>(sum.cpu_mhz));
    if (cfg->from_file) {
        log.ui("  cfg:%s (%u/%u/%u,%luK)\n",
               cfg->cfg_path,
               static_cast<unsigned>(cfg->cold_count),
               static_cast<unsigned>(cfg->warm_count),
               static_cast<unsigned>(cfg->stress_count),
               static_cast<unsigned long>(cfg->stress_kb));
    }

    int err = 0;

    if ((stage_mask & VMBENCH_STAGE_MICRO) != 0U && (explicit_micro || cfg->run_micro)) {
        runMicroBench(log, sum);
    }

    bool do_cold   = ((stage_mask & VMBENCH_STAGE_COLD) != 0U)   && (cfg->cold_count > 0U);
    bool do_warm   = ((stage_mask & VMBENCH_STAGE_WARM) != 0U)   && (cfg->warm_count > 0U);
    bool do_stress = ((stage_mask & VMBENCH_STAGE_STRESS) != 0U) && (cfg->stress_count > 0U);
    bool need_cas  = do_cold || do_warm || do_stress;
    CalcEngine *eng = existing_engine;
    bool owned_eng = false;

    if (need_cas && eng == nullptr) {
        uint32_t init_t0 = ll_get_time_us();
        eng = new (std::nothrow) CalcEngine();
        if (eng == nullptr || !eng->start()) {
            log.ui("ERR: CalcEngine start failed\n");
            log.csv("VMBENCH,ERROR,calc_engine_start_failed\n");
            delete eng;
            eng = nullptr;
            err = -1;
        } else {
            while (eng->isRunning() && !eng->isReady()) {
                vTaskDelay(1);
            }
            uint32_t init_us = elapsedUs(init_t0, ll_get_time_us());
            log.csv("VMBENCH,MICRO,cas_init,1,%lu,%lu,%d\n",
                    static_cast<unsigned long>(init_us),
                    static_cast<unsigned long>(init_us),
                    eng->isReady() ? 1 : 0);
            if (!eng->isReady()) {
                log.ui("ERR: CalcEngine not ready\n");
                log.csv("VMBENCH,ERROR,calc_engine_not_ready\n");
                eng->stop();
                delete eng;
                eng = nullptr;
                err = -1;
            } else {
                owned_eng = true;
            }
        }
    }

    if (eng != nullptr) {
        if (do_cold) {
            log.ui("[2/4] Cold CAS (%u)...\n", static_cast<unsigned>(cfg->cold_count));
            uint16_t ok_cnt = runCasTier(log, eng, "cold", cfg->cold_jobs,
                                         cfg->cold_count,
                                         &sum.cold_total_us, &sum.cold_crc32,
                                         &sum.jobs_total, &sum.jobs_ok);
            if (ok_cnt != cfg->cold_count) err = -2;
            log.csv("VMBENCH,SUMMARY,cold,%u,%u,%lu,%08lx,0\n",
                    static_cast<unsigned>(cfg->cold_count),
                    static_cast<unsigned>(ok_cnt),
                    static_cast<unsigned long>(sum.cold_total_us),
                    static_cast<unsigned long>(sum.cold_crc32));
            log.ui("  Cold: %lums crc=%08lx\n",
                   static_cast<unsigned long>(sum.cold_total_us / 1000U),
                   static_cast<unsigned long>(sum.cold_crc32));
        }

        if (do_warm) {
            log.ui("[3/4] Warm CAS (%u)...\n", static_cast<unsigned>(cfg->warm_count));
            uint16_t ok_cnt = runCasTier(log, eng, "warm", cfg->warm_jobs,
                                         cfg->warm_count,
                                         &sum.warm_total_us, &sum.warm_crc32,
                                         &sum.jobs_total, &sum.jobs_ok);
            if (ok_cnt != cfg->warm_count) err = -3;
            log.csv("VMBENCH,SUMMARY,warm,%u,%u,%lu,%08lx,0\n",
                    static_cast<unsigned>(cfg->warm_count),
                    static_cast<unsigned>(ok_cnt),
                    static_cast<unsigned long>(sum.warm_total_us),
                    static_cast<unsigned long>(sum.warm_crc32));
            log.ui("  Warm: %lums crc=%08lx\n",
                   static_cast<unsigned long>(sum.warm_total_us / 1000U),
                   static_cast<unsigned long>(sum.warm_crc32));
        }

        if (do_stress) {
            size_t stress_bytes = static_cast<size_t>(cfg->stress_kb) * 1024U;
            log.ui("[4/4] Stress %luK+%u...\n",
                   static_cast<unsigned long>(cfg->stress_kb),
                   static_cast<unsigned>(cfg->stress_count));
            uint8_t *pressure = (stress_bytes > 0U) ? static_cast<uint8_t *>(malloc(stress_bytes)) : nullptr;
            if (stress_bytes > 0U && pressure == nullptr) {
                log.ui("  ERR: %luK malloc failed\n", static_cast<unsigned long>(cfg->stress_kb));
                log.csv("VMBENCH,ERROR,stress_malloc_%luK_failed\n",
                        static_cast<unsigned long>(cfg->stress_kb));
                err = -4;
            } else {
                if (pressure != nullptr) {
                    fillStressBuffer(pressure, stress_bytes);
                }
                uint16_t ok_cnt = runCasTier(log, eng, "stress", cfg->stress_jobs,
                                             cfg->stress_count,
                                             &sum.stress_total_us, &sum.stress_crc32,
                                             &sum.jobs_total, &sum.jobs_ok);
                if (pressure != nullptr) {
                    uint32_t vt0 = ll_get_time_us();
                    sum.stress_mismatches = verifyStressBuffer(pressure, stress_bytes);
                    sum.stress_verify_us = elapsedUs(vt0, ll_get_time_us());
                    free(pressure);
                }

                if (ok_cnt != cfg->stress_count || sum.stress_mismatches != 0U) err = -5;
                log.csv("VMBENCH,SUMMARY,stress,%u,%u,%lu,%08lx,%lu\n",
                        static_cast<unsigned>(cfg->stress_count),
                        static_cast<unsigned>(ok_cnt),
                        static_cast<unsigned long>(sum.stress_total_us),
                        static_cast<unsigned long>(sum.stress_crc32),
                        static_cast<unsigned long>(sum.stress_mismatches));
                log.ui("  Stress: %lums mm=%lu\n",
                       static_cast<unsigned long>(sum.stress_total_us / 1000U),
                       static_cast<unsigned long>(sum.stress_mismatches));
            }
        }

        if (owned_eng) {
            eng->stop();
            delete eng;
        }
    }

    sum.csv_saved = log.closeCsv() ? 1U : 0U;
    log.csv("VMBENCH,DONE,rc=%d,jobs=%u/%u,csv=%u\n",
            err,
            static_cast<unsigned>(sum.jobs_ok),
            static_cast<unsigned>(sum.jobs_total),
            static_cast<unsigned>(sum.csv_saved));
    log.ui("DONE %s (%u/%u)%s%s\n",
           (err == 0) ? "PASS" : "FAIL",
           static_cast<unsigned>(sum.jobs_ok),
           static_cast<unsigned>(sum.jobs_total),
           sum.csv_saved ? " ->" : "",
           sum.csv_saved ? cfg->out_path : "");

    free(cfg->arena);
    free(cfg);

    /* Restore default CPU slowdown policy. */
    (void)ll_cpu_slowdown_enable(1);

    if (out_summary != nullptr) {
        *out_summary = sum;
    }
    return err;
}

} /* anonymous namespace */

extern "C" int VmBenchRun(const char *arg,
                          VmBenchUiPutsFn ui_puts,
                          VmBenchUiFlushFn ui_flush,
                          void *ui_ctx,
                          VmBenchSummary *out_summary) {
    uint32_t mask = VMBENCH_STAGE_ALL;
    bool explicit_micro = false;
    bool force_builtin = false;
    char cfg_path[64];
    cfg_path[0] = '\0';

    if (arg != nullptr && arg[0] != '\0') {
        /* Parse up to 2 whitespace-separated tokens: [stage] [cfg_path|builtin] */
        const char *p = arg;
        while (*p != '\0') {
            while (*p == ' ' || *p == '\t') ++p;
            if (*p == '\0') break;
            const char *start = p;
            while (*p != '\0' && *p != ' ' && *p != '\t') ++p;
            size_t len = static_cast<size_t>(p - start);
            char tok[64];
            if (len >= sizeof(tok)) len = sizeof(tok) - 1U;
            memcpy(tok, start, len);
            tok[len] = '\0';

            if (strcmp(tok, "all") == 0) {
                mask = VMBENCH_STAGE_ALL;
            } else if (strcmp(tok, "micro") == 0) {
                mask = VMBENCH_STAGE_MICRO;
                explicit_micro = true;
            } else if (strcmp(tok, "cold") == 0) {
                mask = VMBENCH_STAGE_COLD;
            } else if (strcmp(tok, "warm") == 0) {
                mask = VMBENCH_STAGE_WARM;
            } else if (strcmp(tok, "stress") == 0) {
                mask = VMBENCH_STAGE_STRESS;
            } else if (strcmp(tok, "cas") == 0) {
                mask = VMBENCH_STAGE_COLD | VMBENCH_STAGE_WARM | VMBENCH_STAGE_STRESS;
            } else if (strcmp(tok, "builtin") == 0 || strcmp(tok, "default") == 0) {
                force_builtin = true;
            } else {
                if (tok[0] == '/') {
                    copyStrBounded(cfg_path, sizeof(cfg_path), tok);
                } else {
                    snprintf(cfg_path, sizeof(cfg_path), "/%s", tok);
                }
            }
        }
    }

    return runBenchInternal(mask, explicit_micro,
                            (cfg_path[0] != '\0') ? cfg_path : nullptr,
                            force_builtin,
                            nullptr, ui_puts, ui_flush, ui_ctx, out_summary);
}

extern "C" int vm_bench_run_headless(uint32_t stage_mask,
                                     void *existing_engine,
                                     VmBenchSummary *out_summary) {
    if (stage_mask == 0U) stage_mask = VMBENCH_STAGE_ALL;
    return runBenchInternal(stage_mask, true, nullptr, true,
                            static_cast<CalcEngine *>(existing_engine),
                            nullptr, nullptr, nullptr, out_summary);
}
