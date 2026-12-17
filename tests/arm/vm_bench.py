"""Run the compiled ARM926 VmBench suite (or external .cfg) in Unicorn, or compare two CSV logs.

Usage:
    # 1. Run compiled sys.elf built-in suite in Unicorn ARM926 (calibrated to HP 39gII 432 MHz FIFO):
    python3 tests/arm/vm_bench.py build_fw/System/sys.elf [--stages 0xf] [--save-csv out.csv]

    # 2. Run an external VmBench .cfg suite (e.g. tests/vm/vm_bench_v2.cfg) in Unicorn:
    python3 tests/arm/vm_bench.py build_fw/System/sys.elf --cfg tests/vm/vm_bench_v2.cfg --save-csv out.csv

    # 3. Compare two captured VmBench CSV logs (e.g. real hardware vs simulator, or OLD vs NEW):
    python3 tests/arm/vm_bench.py --compare baseline.csv optimized.csv
"""
import argparse
from collections import OrderedDict
import csv
import io
import struct
import sys
import zlib
from pathlib import Path

SUMMARY_FMT = "<15I2H4B"

# Real-hardware calibrated defaults (HP 39gII @ 432 MHz, zero-soft-fault FIFO unified pool):
# Fit on v1 (33 jobs): R^2=0.9992; out-of-sample on v2 (34 jobs): R^2=0.9860, median |err|=2.9%.
DEFAULT_CPU_MHZ = 432.0
DEFAULT_CPI = 2.72
DEFAULT_NAND_US = 383.0
DEFAULT_VROM_CAP = 176


def parse_vmbench_csv(text):
    info = {}
    config = {}
    micro = {}
    cas = []
    summary = {}
    for line in text.splitlines():
        if not line.startswith("VMBENCH,"):
            continue
        row = next(csv.reader(io.StringIO(line)))
        kind = row[1]
        if kind == "INFO":
            for i in range(2, len(row) - 1, 2):
                info[row[i]] = row[i + 1]
        elif kind == "CONFIG":
            for i in range(2, len(row) - 1, 2):
                config[row[i]] = row[i + 1]
        elif kind == "MICRO":
            micro[row[2]] = {
                "iters": int(row[3]),
                "total_us": int(row[4]),
                "per_op": row[5],
                "extra": row[6] if len(row) > 6 else "",
            }
        elif kind == "CAS":
            cas.append({
                "tier": row[2],
                "idx": int(row[3]),
                "expr": row[4],
                "us": int(row[5]),
                "status": int(row[6]),
                "crc32": row[7],
                "zram_kb": int(row[8]),
                "comprate": row[9],
            })
        elif kind == "SUMMARY":
            summary[row[2]] = {
                "jobs": int(row[3]),
                "ok": int(row[4]),
                "total_us": int(row[5]),
                "crc32": row[6],
                "mismatches": int(row[7]),
            }
    return {"info": info, "config": config, "micro": micro, "cas": cas, "summary": summary}


def parse_bench_cfg(path):
    text = Path(path).read_text(encoding="utf-8-sig")
    cfg = {
        "suite": "custom",
        "stress_kb": 128,
        "micro": True,
        "out": "/vm_bench.csv",
        "cold": [],
        "warm": [],
        "stress": [],
    }
    section = None
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or line.startswith(";"):
            continue
        if line.startswith("[") and line.endswith("]"):
            sec = line[1:-1].strip().lower()
            section = sec if sec in ("cold", "warm", "stress") else None
            continue
        if section is None:
            if "=" not in line:
                continue
            k, v = [p.strip() for p in line.split("=", 1)]
            kl = k.lower()
            if kl == "suite" and v:
                cfg["suite"] = v
            elif kl == "out" and v:
                cfg["out"] = v if v.startswith("/") else "/" + v
            elif kl == "stress_kb" and v:
                cfg["stress_kb"] = max(0, min(256, int(v)))
            elif kl == "micro" and v:
                cfg["micro"] = v.lower() not in ("0", "false", "off")
        else:
            cfg[section].append(line)
    return cfg


def compare_csv_files(base_path, opt_path):
    base = parse_vmbench_csv(Path(base_path).read_text())
    opt = parse_vmbench_csv(Path(opt_path).read_text())

    print(f"=== VmBench A/B Comparison: {base_path} vs {opt_path} ===")
    for name in ("nand_read_seq", "nand_read_strided", "memcpy_1k", "vram_sweep_128k"):
        if name in base["micro"] and name in opt["micro"]:
            b = base["micro"][name]
            o = opt["micro"][name]
            print(f"  MICRO {name:18s}: base={b['per_op']} us/op  opt={o['per_op']} us/op")

    crc_ok = True
    tot_b = tot_o = 0
    for tier in ("cold", "warm", "stress"):
        if tier in base["summary"] and tier in opt["summary"]:
            sb, so = base["summary"][tier], opt["summary"][tier]
            tot_b += sb["total_us"]
            tot_o += so["total_us"]
            sp = sb["total_us"] / so["total_us"] if so["total_us"] else 0.0
            diff_pct = ((so["total_us"] - sb["total_us"]) / sb["total_us"] * 100.0) if sb["total_us"] else 0.0
            match = sb["crc32"] == so["crc32"]
            if not match:
                crc_ok = False
            print(
                f"  TIER  {tier:8s}: base={sb['total_us']/1000:8.1f} ms  "
                f"opt={so['total_us']/1000:8.1f} ms  ratio={sp:5.2f}x ({diff_pct:+5.1f}%)  "
                f"crc={'MATCH' if match else 'DIFF!'} ({sb['crc32']} vs {so['crc32']})  "
                f"mm={sb['mismatches']}/{so['mismatches']}"
            )
    if tot_b and tot_o:
        diff_pct = (tot_o - tot_b) / tot_b * 100.0
        print(f"  TOTAL CAS     : base={tot_b/1000:8.1f} ms  opt={tot_o/1000:8.1f} ms  "
              f"ratio={tot_b/tot_o:5.2f}x ({diff_pct:+5.1f}%)")
    assert crc_ok, "CRC32 mismatch between baseline and candidate!"


class VirtualClock:
    def __init__(self, mhz=DEFAULT_CPU_MHZ, cpi_per_instr=DEFAULT_CPI):
        self.us_float = 1000.0
        # 1 Thumb instruction = 2 bytes -> us/byte = CPI / (MHz * 2)
        self.us_per_byte = cpi_per_instr / (mhz * 2.0)
        self.nand_us_total = 0.0
        self.cpu_us_total = 0.0

    def add_block(self, size_bytes):
        dt = size_bytes * self.us_per_byte
        self.cpu_us_total += dt
        self.us_float += dt

    def add_us(self, us):
        self.nand_us_total += us
        self.us_float += us

    def now_us(self):
        return int(self.us_float) & 0xFFFFFFFF


class UpoolFifoPager:
    """Calibrated model of unified_pool.c zero-soft-fault FIFO + 16 KB boot-pin + 10 KB exclusive L2."""

    def __init__(self, clock, nand_us=DEFAULT_NAND_US, cap=DEFAULT_VROM_CAP, l2_slots=10, pin_pages=16):
        self.clock = clock
        self.nand_us = nand_us
        self.cap = max(64, cap)
        self.l2_slots = l2_slots
        self.pin_pages = pin_pages
        self.ring = OrderedDict()
        self.l2 = OrderedDict()
        self.faults = 0
        self.reads = 0
        self.l2_hits = 0

    def set_cap(self, cap):
        self.cap = max(64, cap)
        max_unpinned = self.cap - self.pin_pages
        while len(self.ring) > max_unpinned:
            ev, _ = self.ring.popitem(last=False)
            self._l2_put(ev)

    def _l2_put(self, page):
        if page in self.l2:
            self.l2.move_to_end(page)
        else:
            if len(self.l2) >= self.l2_slots:
                self.l2.popitem(last=False)
            self.l2[page] = True

    def touch(self, page):
        if page < self.pin_pages or page in self.ring:
            return
        self.faults += 1
        max_unpinned = self.cap - self.pin_pages
        if len(self.ring) >= max_unpinned:
            ev, _ = self.ring.popitem(last=False)
            self._l2_put(ev)
        if page in self.l2:
            del self.l2[page]
            self.l2_hits += 1
            self.ring[page] = True
            return
        self.reads += 1
        self.clock.add_us(self.nand_us)
        self.ring[page] = True
        sib = page ^ 1
        if sib >= self.pin_pages and sib not in self.ring:
            self._l2_put(sib)

    def span(self, uc, addr, size, user_data):
        p0 = (addr - 0x100000) >> 10
        p1 = (addr + size - 1 - 0x100000) >> 10
        for p in range(p0, p1 + 1):
            self.touch(p)

    def read(self, uc, access, addr, size, value, user_data):
        self.span(uc, addr, size, user_data)


def _make_pager(pager_mode, clock, nand_us, vrom_cap):
    if pager_mode == "legacy":
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from vrom import Pager

        class LegacyCalibratedPager(Pager):
            def __init__(self):
                super().__init__()
                self.l2_hits = 0

            def set_cap(self, cap):
                pass

            def touch(self, page):
                prev_reads = self.reads
                super().touch(page)
                if self.reads > prev_reads:
                    clock.add_us((self.reads - prev_reads) * nand_us)

        return LegacyCalibratedPager()
    return UpoolFifoPager(clock, nand_us=nand_us, cap=vrom_cap)


def run_cfg_bench(elf_path, cfg_path, stage_mask=0xF,
                  nand_read_us=DEFAULT_NAND_US, cpu_mhz=DEFAULT_CPU_MHZ,
                  cpi=DEFAULT_CPI, pager_mode="fifo", vrom_cap=DEFAULT_VROM_CAP):
    from unicorn import UC_HOOK_BLOCK, UC_HOOK_MEM_READ

    sys.dont_write_bytecode = True
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from calc import Calc

    cfg = parse_bench_cfg(cfg_path)
    calc = Calc(elf_path)
    u = calc.u
    clock = VirtualClock(mhz=cpu_mhz, cpi_per_instr=cpi)
    pager = _make_pager(pager_mode, clock, nand_read_us, vrom_cap)
    active = {"on": False}

    def on_block(uc, addr, size, user_data):
        if not active["on"]:
            return
        clock.add_block(size)
        if 0x100000 <= addr <= 0x4FFFFF:
            pager.span(uc, addr, size, user_data)

    def on_read(uc, access, addr, size, val, user_data):
        if not active["on"]:
            return
        pager.read(uc, access, addr, size, val, user_data)

    u.hook_add(UC_HOOK_BLOCK, on_block)
    u.hook_add(UC_HOOK_MEM_READ, on_read, begin=0x100000, end=0x4FFFFF)
    u.ctl_flush_tb()

    lines = [
        f"VMBENCH,INFO,build,Unicorn-{pager_mode},cpu_mhz,{int(cpu_mhz)},flash_page_b,2048,swap_kb,0,heap_kb,8/336",
        f"VMBENCH,CONFIG,suite,{cfg['suite']},src,{cfg_path},stress_kb,{cfg['stress_kb']},"
        f"jobs,{len(cfg['cold'])}/{len(cfg['warm'])}/{len(cfg['stress'])},out,{cfg['out']}",
    ]

    summary = {
        "rc": 0,
        "cpu_mhz": int(cpu_mhz),
        "pager": pager_mode,
        "cpi": cpi,
        "nand_us": nand_read_us,
        "jobs_total": 0,
        "jobs_ok": 0,
        "stress_mismatches": 0,
    }

    tier_defs = [
        ("cold", VMBENCH_STAGE_COLD, cfg["cold"], vrom_cap),
        ("warm", VMBENCH_STAGE_WARM, cfg["warm"], vrom_cap),
        # Empirical LZO stress pressure (~6x compression on VmBench pattern -> ~stress_kb/6 frames)
        ("stress", VMBENCH_STAGE_STRESS, cfg["stress"], max(64, vrom_cap - cfg["stress_kb"] // 6)),
    ]

    for tier, bit, jobs, cap in tier_defs:
        if (stage_mask & bit) == 0 or not jobs:
            continue
        pager.set_cap(cap)
        tier_us = 0
        tier_crc = 0
        tier_ok = 0
        zram_kb = max(0, 300 - cap)

        for idx, expr in enumerate(jobs, 1):
            t0 = clock.now_us()
            active["on"] = True
            res = calc.evaluate(expr)
            active["on"] = False
            dt = (clock.now_us() - t0) & 0xFFFFFFFF
            tier_us += dt

            out_str = res if isinstance(res, str) else str(res)
            ok = bool(out_str)
            if ok:
                tier_ok += 1
            job_crc = zlib.crc32(out_str.encode("utf-8")) & 0xFFFFFFFF
            tier_crc = zlib.crc32(struct.pack("<I", job_crc), tier_crc) & 0xFFFFFFFF
            lines.append(
                f'VMBENCH,CAS,{tier},{idx},"{expr}",{dt},{0 if ok else -1},{job_crc:08x},{zram_kb},0.00'
            )

        summary["jobs_total"] += len(jobs)
        summary["jobs_ok"] += tier_ok
        summary[f"{tier}_total_us"] = tier_us
        summary[f"{tier}_crc32"] = f"{tier_crc:08x}"
        if tier_ok != len(jobs):
            summary["rc"] = -1
        lines.append(f"VMBENCH,SUMMARY,{tier},{len(jobs)},{tier_ok},{tier_us},{tier_crc:08x},0")

    lines.append(f"VMBENCH,DONE,rc={summary['rc']},jobs={summary['jobs_ok']}/{summary['jobs_total']},csv=0")
    summary["vrom_faults"] = pager.faults
    summary["vrom_sector_reads"] = pager.reads
    summary["vrom_l2_hits"] = pager.l2_hits
    summary["sim_cpu_ms"] = round(clock.cpu_us_total / 1000.0, 2)
    summary["sim_nand_ms"] = round(clock.nand_us_total / 1000.0, 2)
    return summary, "\n".join(lines) + "\n"


VMBENCH_STAGE_MICRO = 1 << 0
VMBENCH_STAGE_COLD = 1 << 1
VMBENCH_STAGE_WARM = 1 << 2
VMBENCH_STAGE_STRESS = 1 << 3


def run_vm_bench(elf_path, stage_mask=0xF,
                 nand_read_us=DEFAULT_NAND_US, cpu_mhz=DEFAULT_CPU_MHZ,
                 cpi=DEFAULT_CPI, pager_mode="fifo", vrom_cap=DEFAULT_VROM_CAP):
    from unicorn import UC_HOOK_BLOCK, UC_HOOK_CODE, UC_HOOK_MEM_READ
    from unicorn.arm_const import (
        UC_ARM_REG_LR,
        UC_ARM_REG_PC,
        UC_ARM_REG_R0,
        UC_ARM_REG_R1,
        UC_ARM_REG_R2,
        UC_ARM_REG_SP,
    )

    sys.dont_write_bytecode = True
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from calc import Calc, ENGINE, RETURN, SP, word

    SUMMARY_ADDR = ENGINE + 0x5400

    def patch_ret_r0(u, addr, val=0):
        if addr & 1:
            u.mem_write(addr & ~1, struct.pack("<HH", 0x2000 | (val & 0xFF), 0x4770))
        else:
            u.mem_write(addr, struct.pack("<II", 0xE3A00000 | (val & 0xFF), 0xE12FFF1E))

    calc = Calc(elf_path)
    u = calc.u
    sym = calc.sym

    clock = VirtualClock(mhz=cpu_mhz, cpi_per_instr=cpi)
    pager = _make_pager(pager_mode, clock, nand_read_us, vrom_cap)
    stdout_chunks = []
    state = {"yielded": False}

    def hook_fn(name, cb):
        if name not in sym:
            return
        addr = sym[name]
        patch_ret_r0(u, addr, 0)
        pc = addr & ~1
        u.hook_add(UC_HOOK_CODE, cb, begin=pc, end=pc)

    def on_get_time_us(uc, address, size, user_data):
        uc.reg_write(UC_ARM_REG_R0, clock.now_us())
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_get_time_ms(uc, address, size, user_data):
        uc.reg_write(UC_ARM_REG_R0, (clock.now_us() // 1000) & 0xFFFFFFFF)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_get_cur_freq(uc, address, size, user_data):
        uc.reg_write(UC_ARM_REG_R0, int(cpu_mhz))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_cpu_slowdown(uc, address, size, user_data):
        uc.reg_write(UC_ARM_REG_R0, 0)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_flash_page_size(uc, address, size, user_data):
        uc.reg_write(UC_ARM_REG_R0, 2048)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_flash_pages(uc, address, size, user_data):
        uc.reg_write(UC_ARM_REG_R0, 16384)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_flash_page_read(uc, address, size, user_data):
        start_pg = uc.reg_read(UC_ARM_REG_R0)
        pages = uc.reg_read(UC_ARM_REG_R1)
        buf = uc.reg_read(UC_ARM_REG_R2)
        if buf and pages > 0:
            payload = bytes(((start_pg + i) & 0xFF) for i in range(pages * 2048))
            uc.mem_write(buf, payload)
        clock.add_us(pages * nand_read_us)
        uc.reg_write(UC_ARM_REG_R0, 0)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_mem_phy_info(uc, address, size, user_data):
        free_ptr = uc.reg_read(UC_ARM_REG_R0)
        tot_ptr = uc.reg_read(UC_ARM_REG_R1)
        if free_ptr:
            uc.mem_write(free_ptr, word(vrom_cap * 1024))
        if tot_ptr:
            uc.mem_write(tot_ptr, word(300 * 1024))
        uc.reg_write(UC_ARM_REG_R0, 0)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_mem_comprate(uc, address, size, user_data):
        bits = struct.unpack("<I", struct.pack("<f", 0.0))[0]
        uc.reg_write(UC_ARM_REG_R0, bits)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_mem_swap_size(uc, address, size, user_data):
        uc.reg_write(UC_ARM_REG_R0, 0)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_put_str2(uc, address, size, user_data):
        ptr = uc.reg_read(UC_ARM_REG_R0)
        length = uc.reg_read(UC_ARM_REG_R1)
        if ptr and length:
            stdout_chunks.append(bytes(uc.mem_read(ptr, length)).decode("utf-8", "replace"))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_put_str(uc, address, size, user_data):
        ptr = uc.reg_read(UC_ARM_REG_R0)
        if ptr:
            raw = bytes(uc.mem_read(ptr, 512)).split(b"\0", 1)[0]
            stdout_chunks.append(raw.decode("utf-8", "replace"))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_put_ch(uc, address, size, user_data):
        ch = uc.reg_read(UC_ARM_REG_R0) & 0xFF
        stdout_chunks.append(chr(ch))
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_write(uc, address, size, user_data):
        ptr = uc.reg_read(UC_ARM_REG_R1)
        length = uc.reg_read(UC_ARM_REG_R2)
        if ptr and length:
            stdout_chunks.append(bytes(uc.mem_read(ptr, length)).decode("utf-8", "replace"))
        uc.reg_write(UC_ARM_REG_R0, length)
        uc.reg_write(UC_ARM_REG_PC, uc.reg_read(UC_ARM_REG_LR))

    def on_vtask_delay(uc, address, size, user_data):
        state["yielded"] = True
        uc.emu_stop()

    hook_fn("ll_get_time_us", on_get_time_us)
    hook_fn("ll_get_time_ms", on_get_time_ms)
    hook_fn("ll_get_cur_freq", on_get_cur_freq)
    hook_fn("ll_cpu_slowdown_enable", on_cpu_slowdown)
    hook_fn("ll_flash_get_page_size", on_flash_page_size)
    hook_fn("ll_flash_get_pages", on_flash_pages)
    hook_fn("ll_flash_page_read", on_flash_page_read)
    hook_fn("ll_mem_phy_info", on_mem_phy_info)
    hook_fn("ll_mem_comprate", on_mem_comprate)
    hook_fn("ll_mem_swap_size", on_mem_swap_size)
    hook_fn("ll_put_str2", on_put_str2)
    hook_fn("ll_put_str", on_put_str)
    hook_fn("ll_put_ch", on_put_ch)
    hook_fn("_write", on_write)

    vtd_pc = sym["vTaskDelay"] & ~1
    u.hook_add(UC_HOOK_CODE, on_vtask_delay, begin=vtd_pc, end=vtd_pc)

    if "TotalAllocatableSize" in sym:
        u.mem_write(sym["TotalAllocatableSize"], word(336 * 1024))

    def on_block(uc, addr, size, user_data):
        clock.add_block(size)
        if 0x100000 <= addr <= 0x4FFFFF:
            pager.span(uc, addr, size, user_data)

    u.hook_add(UC_HOOK_BLOCK, on_block)
    u.hook_add(UC_HOOK_MEM_READ, pager.read, begin=0x100000, end=0x4FFFFF)
    u.ctl_flush_tb()

    u.mem_write(SUMMARY_ADDR, b"\0" * struct.calcsize(SUMMARY_FMT))
    u.reg_write(UC_ARM_REG_SP, SP - 128)
    u.reg_write(UC_ARM_REG_R0, stage_mask)
    u.reg_write(UC_ARM_REG_R1, ENGINE)
    u.reg_write(UC_ARM_REG_R2, SUMMARY_ADDR)
    u.reg_write(UC_ARM_REG_LR, RETURN)

    entry = sym["vm_bench_run_headless"]
    while True:
        state["yielded"] = False
        u.emu_start(entry, RETURN, timeout=60_000_000)
        if state["yielded"]:
            bench_ctx = u.context_save()
            resume_lr = u.reg_read(UC_ARM_REG_LR)
            calc.worker()
            u.context_restore(bench_ctx)
            entry = resume_lr
            continue
        pc = u.reg_read(UC_ARM_REG_PC)
        assert pc == RETURN, f"Unexpected stop at PC={hex(pc)}"
        break

    rc = u.reg_read(UC_ARM_REG_R0)
    if rc >= 0x80000000:
        rc -= 0x100000000
    raw = u.mem_read(SUMMARY_ADDR, struct.calcsize(SUMMARY_FMT))
    fields = struct.unpack(SUMMARY_FMT, raw)
    summary = {
        "rc": rc,
        "cpu_mhz": fields[0],
        "pager": pager_mode,
        "cpi": cpi,
        "nand_us": nand_read_us,
        "flash_page_bytes": fields[1],
        "swap_kb": fields[2],
        "nand_seq_us": fields[3],
        "nand_strided_us": fields[4],
        "memcpy_1k_us": fields[5] / 100.0,
        "vram_sweep_us": fields[6],
        "cold_total_us": fields[7],
        "cold_crc32": f"{fields[8]:08x}",
        "warm_total_us": fields[9],
        "warm_crc32": f"{fields[10]:08x}",
        "stress_total_us": fields[11],
        "stress_crc32": f"{fields[12]:08x}",
        "stress_verify_us": fields[13],
        "stress_mismatches": fields[14],
        "jobs_total": fields[15],
        "jobs_ok": fields[16],
        "csv_saved": fields[17],
        "vrom_faults": pager.faults,
        "vrom_sector_reads": pager.reads,
        "vrom_l2_hits": pager.l2_hits,
        "sim_cpu_ms": round(clock.cpu_us_total / 1000.0, 2),
        "sim_nand_ms": round(clock.nand_us_total / 1000.0, 2),
    }
    return summary, "".join(stdout_chunks)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("elf", nargs="?", help="Path to built sys.elf")
    ap.add_argument("--compare", nargs=2, metavar=("BASE_CSV", "OPT_CSV"),
                    help="Compare two VmBench CSV files (baseline vs optimized or HW vs SIM)")
    ap.add_argument("--cfg", type=str, default="",
                    help="Run an external VmBench .cfg suite (e.g. tests/vm/vm_bench_v2.cfg)")
    ap.add_argument("--pager", choices=("fifo", "legacy"), default="fifo",
                    help="VROM pager model: calibrated unified-pool FIFO (default) or legacy 128p")
    ap.add_argument("--vrom-cap", type=int, default=DEFAULT_VROM_CAP,
                    help=f"Effective VROM frame budget in FIFO mode (default: {DEFAULT_VROM_CAP})")
    ap.add_argument("--nand-us", type=float, default=DEFAULT_NAND_US,
                    help=f"Simulated 2 KiB NAND read latency in us (default: {DEFAULT_NAND_US})")
    ap.add_argument("--cpu-mhz", type=float, default=DEFAULT_CPU_MHZ,
                    help=f"Simulated CPU MHz (default: {DEFAULT_CPU_MHZ})")
    ap.add_argument("--cpi", type=float, default=DEFAULT_CPI,
                    help=f"Effective ARM926 Thumb CPI (default: {DEFAULT_CPI})")
    ap.add_argument("--stages", type=lambda s: int(s, 0), default=0xF,
                    help="Stage bitmask: 1=micro, 2=cold, 4=warm, 8=stress, 0xf=all")
    ap.add_argument("--save-csv", type=str, default="", help="Optional path to save captured CSV")
    args = ap.parse_args()

    if args.compare:
        compare_csv_files(args.compare[0], args.compare[1])
        return

    if not args.elf:
        ap.error("provide sys.elf or --compare BASE_CSV OPT_CSV")

    if args.cfg:
        summary, csv_text = run_cfg_bench(
            args.elf, args.cfg, stage_mask=args.stages,
            nand_read_us=args.nand_us, cpu_mhz=args.cpu_mhz,
            cpi=args.cpi, pager_mode=args.pager, vrom_cap=args.vrom_cap,
        )
    else:
        summary, csv_text = run_vm_bench(
            args.elf, stage_mask=args.stages,
            nand_read_us=args.nand_us, cpu_mhz=args.cpu_mhz,
            cpi=args.cpi, pager_mode=args.pager, vrom_cap=args.vrom_cap,
        )

    print(csv_text, end="")
    if args.save_csv:
        Path(args.save_csv).write_text(csv_text)
    print("=== Unicorn ARM926 VmBench Summary ===")
    for k, v in summary.items():
        print(f"  {k}: {v}")
    assert summary["rc"] == 0, f"VmBench failed with rc={summary['rc']}"
    assert summary["jobs_ok"] == summary["jobs_total"], summary
    assert summary["stress_mismatches"] == 0, summary
    print(f"PASS: VmBench ({summary['jobs_ok']}/{summary['jobs_total']} CAS jobs, "
          f"pager={args.pager}, VROM NAND reads={summary['vrom_sector_reads']}, "
          f"L2 hits={summary['vrom_l2_hits']})")


if __name__ == "__main__":
    main()
