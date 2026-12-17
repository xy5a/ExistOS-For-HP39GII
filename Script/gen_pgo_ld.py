import argparse
import bisect
import math
from pathlib import Path
import re
import sys
from collections import defaultdict, deque

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / 'tests' / 'arm'))
from unicorn import UC_HOOK_BLOCK, UC_HOOK_MEM_READ
from calc import Calc
import vrom

_ap = argparse.ArgumentParser(description='Generate C3 page-tree PGO linker script from Unicorn trace.')
_ap.add_argument('--build-dir', type=Path, default=REPO_ROOT / 'build',
                 help='CMake build directory containing System/sys.elf and System/sys.map')
_ap.add_argument('--base-ld', type=Path, default=REPO_ROOT / 'Script' / 'sys_ld_pgo.script',
                 help='Template PGO linker script with PGO marker comments')
_ap.add_argument('--out-ld', type=Path, default=REPO_ROOT / 'Script' / 'sys_ld_pgo.script',
                 help='Output path for generated PGO linker script')
_args = _ap.parse_args()

MAP_PATH = str(_args.build_dir / 'System' / 'sys.map')
ELF_PATH = str(_args.build_dir / 'System' / 'sys.elf')
BASE_LD  = str(_args.base_ld)
OUT_LD   = str(_args.out_ld)

# 1. Parse sys.map for exact input sections (.text.* and .rodata.*) in vmROM
def parse_map(path):
    secs = [] # (addr, end, sec_name, kind)
    # Match lines like:
    #  .text._ZN4giac3genD2Ev
    #                 0x00104120       0x24 ...
    # or single-line:
    #  .text.foo      0x00104120       0x24 ...
    re_single = re.compile(r'^\s+(\.(?:text|rodata)\.\S+)\s+(0x[0-9a-fA-F]+)\s+(0x[0-9a-fA-F]+)\s+')
    re_name   = re.compile(r'^\s+(\.(?:text|rodata)\.\S+)\s*$')
    re_addr   = re.compile(r'^\s+(0x[0-9a-fA-F]+)\s+(0x[0-9a-fA-F]+)\s+')
    pending = None
    in_mem = False
    with open(path, 'r', errors='ignore') as f:
        for line in f:
            if line.startswith('Linker script and memory map'):
                in_mem = True
                continue
            if not in_mem:
                continue
            m = re_single.match(line)
            if m:
                name, a, sz = m.group(1), int(m.group(2), 16), int(m.group(3), 16)
                pending = None
            else:
                m2 = re_name.match(line)
                if m2:
                    pending = m2.group(1)
                    continue
                if pending:
                    m3 = re_addr.match(line)
                    if m3:
                        name, a, sz = pending, int(m3.group(1), 16), int(m3.group(2), 16)
                        pending = None
                    else:
                        pending = None
                        continue
                else:
                    continue
            if sz == 0 or a < 0x00104000 or a >= 0x00480000:
                continue
            if name.endswith('.__stub') or '.glue_' in name:
                continue
            kind = 'text' if name.startswith('.text.') else 'rodata'
            # Skip generic merged string sections that aren't unique symbols? Keep str1.1/str1.4 if named
            if name in ('.rodata.str1.1', '.rodata.str1.4', '.text.startup', '.text.unlikely'):
                continue
            secs.append((a, a + sz, name, kind, sz))
    secs.sort(key=lambda x: x[0])
    # Deduplicate overlapping/same-name sections
    uniq = []
    seen_names = set()
    for s in secs:
        if s[2] in seen_names:
            continue
        seen_names.add(s[2])
        uniq.append(s)
    return uniq

secs = parse_map(MAP_PATH)
starts = [s[0] for s in secs]
print(f"Parsed {len(secs)} vmROM input sections from sys.map")

# 2. Trace JOBS + SUPPLEMENT + ALGEBRA (73 training jobs; hold out PRACTICE!)
train_jobs = vrom.JOBS + vrom.SUPPLEMENT + vrom.ALGEBRA
calc = Calc(ELF_PATH)

text_hits = defaultdict(int)
rodata_hits = defaultdict(int)
text_jobs = defaultdict(int)   # bitmask
rodata_jobs = defaultdict(int) # bitmask
text_edges = defaultdict(float)
rodata_edges = defaultdict(float)

cur_job_bit = 0
last_text = deque(maxlen=4)
last_rodata = deque(maxlen=4)

def lookup(addr):
    i = bisect.bisect_right(starts, addr) - 1
    if i >= 0 and addr < secs[i][1]:
        return i
    return -1

def on_block(uc, addr, size, user):
    idx = lookup(addr)
    if idx < 0 or secs[idx][3] != 'text':
        return
    text_hits[idx] += 1
    text_jobs[idx] |= cur_job_bit
    if not last_text or last_text[-1] != idx:
        # Weighted transition from recent nodes (page-tree parent + siblings)
        w = 1.0
        for prev in reversed(last_text):
            if prev != idx:
                text_edges[(prev, idx)] += w
            w *= 0.45
        last_text.append(idx)

def on_read(uc, kind, addr, size, value, user):
    idx = lookup(addr)
    if idx < 0 or secs[idx][3] != 'rodata':
        return
    rodata_hits[idx] += 1
    rodata_jobs[idx] |= cur_job_bit
    if not last_rodata or last_rodata[-1] != idx:
        w = 1.0
        for prev in reversed(last_rodata):
            if prev != idx:
                rodata_edges[(prev, idx)] += w
            w *= 0.5
        last_rodata.append(idx)

calc.u.hook_add(UC_HOOK_BLOCK, on_block, begin=0x104000, end=0x3fd188)
calc.u.hook_add(UC_HOOK_MEM_READ, on_read, begin=0x3fd188, end=0x480000)
calc.u.ctl_flush_tb()

for jid, expr in enumerate(train_jobs):
    cur_job_bit = 1 << jid
    last_text.clear()
    last_rodata.clear()
    calc.evaluate(expr)

print(f"Touched text sections: {len(text_hits)}, rodata sections: {len(rodata_hits)}")
print(f"Text transition edges: {len(text_edges)}, rodata edges: {len(rodata_edges)}")

# 3. C3 (Call-Chain / Page-Tree Clustering) + Co-access Jaccard affinity
def cluster_sections(hits, job_masks, edges, max_cluster_bytes=16384):
    nodes = list(hits.keys())
    if not nodes:
        return []
    # Undirected affinity = directed transitions + job co-occurrence bonus
    adj = defaultdict(lambda: defaultdict(float))
    for (u, v), w in edges.items():
        if u == v:
            continue
        # Combine transition count with log damping so one hot loop doesn't drown cross-function tree edges
        val = math.log1p(w) * 10.0 + (w ** 0.35)
        adj[u][v] += val
        adj[v][u] += val

    # Sort nodes by job coverage + log(hits) descending (C3 order)
    def node_score(n):
        jc = job_masks[n].bit_count()
        return (jc * 100.0 + math.log1p(hits[n]) * 5.0) / (secs[n][4] ** 0.15)

    ordered = sorted(nodes, key=node_score, reverse=True)

    # Disjoint clusters: cid -> list of node indices
    cid_of = {n: n for n in nodes}
    clusters = {n: [n] for n in nodes}
    csize = {n: secs[n][4] for n in nodes}

    # Greedy C3 merging: attach each node's cluster to its highest-affinity neighbor cluster
    for n in ordered:
        cn = cid_of[n]
        best_target = None
        best_gain = 0.0
        for nb, w in adj[n].items():
            cnb = cid_of[nb]
            if cnb == cn:
                continue
            new_sz = csize[cn] + csize[cnb]
            if new_sz > max_cluster_bytes:
                continue
            # Bonus if they share similar job sets (keeps feature subtrees together!)
            inter = (job_masks[n] & job_masks[nb]).bit_count()
            union = (job_masks[n] | job_masks[nb]).bit_count() or 1
            jacc = inter / union
            gain = w * (0.5 + jacc) / math.sqrt(new_sz / 1024.0 + 0.25)
            if gain > best_gain:
                best_gain = gain
                best_target = cnb
        if best_target is not None and best_gain > 0.5:
            # Merge cn into best_target; pick boundary orientation
            A = clusters[best_target]
            B = clusters[cn]
            # Compare A+B vs B+A boundary affinity
            ab = adj[A[-1]].get(B[0], 0.0)
            ba = adj[B[-1]].get(A[0], 0.0)
            merged = (A + B) if ab >= ba else (B + A)
            clusters[best_target] = merged
            csize[best_target] += csize[cn]
            for x in B:
                cid_of[x] = best_target
            del clusters[cn]
            del csize[cn]

    # Order clusters by job-coverage density (universal hot core first, then feature subtrees)
    def cluster_priority(cid):
        members = clusters[cid]
        total_jc = sum(job_masks[x].bit_count() for x in members)
        max_jc = max(job_masks[x].bit_count() for x in members)
        total_hits = sum(math.log1p(hits[x]) for x in members)
        sz_kb = csize[cid] / 1024.0
        # High density + high max_jc first
        return (total_jc + max_jc * 2.0 + total_hits * 0.5) / (sz_kb + 0.5)

    sorted_cids = sorted(clusters.keys(), key=cluster_priority, reverse=True)
    result = []
    for cid in sorted_cids:
        result.extend(clusters[cid])
    return [secs[x][2] for x in result]

text_order = cluster_sections(text_hits, text_jobs, text_edges, max_cluster_bytes=16384)
rodata_order = cluster_sections(rodata_hits, rodata_jobs, rodata_edges, max_cluster_bytes=8192)
print(f"Clustered {len(text_order)} text sections, {len(rodata_order)} rodata sections")

# 4. Patch sys_ld_pgo.script cleanly into OUT_LD
with open(BASE_LD, 'r') as f:
    ld_txt = f.read()

t_start_marker = '\t\t/* PGO + Call-Chain Packed Hot Functions */\n\t\t. = ALIGN(1024);\n'
t_end_marker   = '\n\n\t\t/* High-frequency small Giac wrappers'
r_start_marker = '\t\t/* PGO Packed Hot Rodata */\n'
r_end_marker   = '\n\n\t\t*(.rodata._ZN4giac*at_restartE'

ts = ld_txt.index(t_start_marker) + len(t_start_marker)
te = ld_txt.index(t_end_marker, ts)
rs = ld_txt.index(r_start_marker, te) + len(r_start_marker)
re_pos = ld_txt.index(r_end_marker, rs)

text_lines = '\n'.join(f'\t\t*({name})' for name in text_order)
rodata_lines = '\n'.join(f'\t\t*({name})' for name in rodata_order)

new_ld = ld_txt[:ts] + text_lines + ld_txt[te:rs] + rodata_lines + ld_txt[re_pos:]
with open(OUT_LD, 'w') as f:
    f.write(new_ld)
print(f"Wrote {OUT_LD} ({len(new_ld)} bytes)")
