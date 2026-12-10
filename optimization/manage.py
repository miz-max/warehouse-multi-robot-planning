#!/usr/bin/env python3
"""Reproducible experiments. All seeds, failures and repetitions are retained."""
import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import platform
import random
import statistics
import subprocess
import sys
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs"
VARIANTS = {
    "baseline": ("manhattan", "pairwise"),
    "bfs_only": ("bfs", "pairwise"),
    "hash_only": ("manhattan", "hash"),
    "combined": ("bfs", "hash"),
}
LABELS = {"baseline": "基线", "bfs_only": "仅 BFS", "hash_only": "仅哈希", "combined": "BFS + 哈希"}


def build():
    bundled = ROOT / ".local/python-tools/cmake/data/bin/cmake"
    cmake = str(bundled) if bundled.exists() else "cmake"
    subprocess.run([cmake, "-S", str(ROOT), "-B", str(ROOT / "build"),
                    "-DCMAKE_BUILD_TYPE=Release", "-DCMAKE_PREFIX_PATH=" + str(ROOT / ".local"),
                    "-DBOOST_ROOT=" + str(ROOT / ".local"), "-DBoost_NO_BOOST_CMAKE=ON"], check=True)
    subprocess.run([cmake, "--build", str(ROOT / "build"), "--target",
                    "cbs", "cbs_optimized", "test_optimized_conflicts", "-j", "4"], check=True)


def solve(case_path, output_path, variant="combined", timeout=3, disappear=False, extra=()):
    heuristic, detector = VARIANTS[variant]
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    # Never allow a stale output to masquerade as a successful run.
    if output_path.exists():
        output_path.unlink()
    command = [str(ROOT / "build/cbs_optimized"), "-i", str(case_path), "-o", str(output_path),
               "--heuristic", heuristic, "--conflict", detector, "--timeout", str(timeout)]
    if disappear:
        command.append("--disappear-at-goal")
    command.extend(extra)
    try:
        process = subprocess.run(command, capture_output=True, text=True, timeout=max(2, timeout + 2))
    except subprocess.TimeoutExpired:
        result = {"status": "external_timeout", "statistics": {"runtime": timeout + 2}, "schedule": {}}
        output_path.write_text(yaml.safe_dump(result), encoding="utf-8")
        return result
    if not output_path.exists():
        raise RuntimeError("Solver did not write a result: " + process.stderr[-2000:])
    result = yaml.safe_load(output_path.read_text())
    if process.returncode not in (0, 2):
        raise RuntimeError("Solver failed: " + process.stderr[-2000:])
    if process.returncode == 2 and result.get("status") != "invalid_input":
        raise RuntimeError("Unexpected solver exit status")
    return result


def validate(case, result, disappear=False):
    """Independent Python checker: no calls to the C++ collision detector."""
    if result.get("status", "success") != "success":
        raise AssertionError("Cannot validate an unsuccessful plan")
    width, height = case["map"]["dimensions"]
    blocked = {tuple(p) for p in case["map"]["obstacles"]}
    agents = case["agents"]
    schedule = result["schedule"]
    assert set(schedule) == {"agent%d" % i for i in range(len(agents))}, "Wrong agent set"
    paths = []
    for i, agent in enumerate(agents):
        path = schedule["agent%d" % i]
        assert path, "Empty path"
        coords = []
        for t, step in enumerate(path):
            assert all(type(step[k]) is int for k in ("t", "x", "y")), "Non-integer state"
            assert step["t"] == t, "Non-contiguous timestamps"
            x, y = step["x"], step["y"]
            assert 0 <= x < width and 0 <= y < height and (x, y) not in blocked, "Blocked state"
            if coords:
                assert abs(coords[-1][0]-x) + abs(coords[-1][1]-y) <= 1, "Invalid move"
            coords.append((x, y))
        assert coords[0] == tuple(agent["start"]), "Wrong start"
        assert coords[-1] == tuple(agent["goal"]), "Wrong goal"
        paths.append(coords)
    def at(i, t):
        if t < len(paths[i]):
            return paths[i][t]
        return None if disappear else paths[i][-1]
    for t in range(max(map(len, paths))):
        for i in range(len(paths)):
            for j in range(i+1, len(paths)):
                a, b = at(i, t), at(j, t)
                assert a is None or b is None or a != b, "Vertex collision"
                na, nb = at(i, t+1), at(j, t+1)
                assert None in (a, b, na, nb) or not (a == nb and b == na), "Edge swap"
    stats = result["statistics"]
    assert stats["cost"] == sum(len(p)-1 for p in paths), "Wrong sum of costs"
    assert stats["makespan"] == max(len(p)-1 for p in paths), "Wrong makespan"
    return True


def make_case(width, height, blocked, starts, goals):
    return {"map": {"dimensions": [width, height], "obstacles": sorted(map(list, blocked))},
            "agents": [{"name": "agent%d" % i, "start": list(s), "goal": list(g)}
                       for i, (s, g) in enumerate(zip(starts, goals))]}


def generate_cases():
    directory = ROOT / "optimization/scenarios"
    directory.mkdir(exist_ok=True)
    cases = []
    def save(name, group, seed, case):
        path = directory / (name + ".json")
        path.write_text(json.dumps(case, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        cases.append({"name": name, "group": group, "seed": seed, "path": path, "case": case})
    # Deliberate detour isolates a weakness of Manhattan distance, not a claim
    # that BFS is always faster. Three fixed seeds shift the same wall opening.
    for seed in (17, 42, 73):
        gap = 25 + seed % 5
        wall = {(15, y) for y in range(32) if y != gap}
        save("detour_s%d" % seed, "detour", seed,
             make_case(32, 32, wall, [(1, 1)], [(30, 1)]))
    for seed in (17, 42, 73):
        for group in ("open", "warehouse", "corridor"):
            rng = random.Random(seed)
            w = h = 20
            if group == "open":
                blocked = set()
            elif group == "warehouse":
                blocked = {(x,y) for x in range(3,18) if x%4 in (0,1)
                           for y in range(2,18) if y%5 not in (0,1)}
            else:
                blocked = {(9,y) for y in range(20) if y not in (4,5,14,15)}
            free = [(x,y) for x in range(w) for y in range(h) if (x,y) not in blocked]
            # Fixed starts and goals remain prefixes as agent count grows.
            starts = rng.sample(free, 16)
            goals = rng.sample(free, 16)
            for count in (4, 8, 16):
                save("%s_n%d_s%d" % (group, count, seed), group, seed,
                     make_case(w, h, blocked, starts[:count], goals[:count]))
    return cases


def benchmark(repeats=3, timeout=2):
    OUT.mkdir(exist_ok=True)
    cases = generate_cases()
    rows, demos = [], []
    binary = ROOT / "build/cbs_optimized"
    metadata = {"seed_policy": [17,42,73], "repeats": repeats, "timeout_seconds": timeout,
                "platform": platform.platform(), "python": sys.version, "cpu": platform.processor(),
                "upstream_commit": "4c75fa20c435c440d8b6bd6dc81668ddc7296ba0",
                "binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
                "compiler": subprocess.check_output(["clang++", "--version"], text=True).splitlines()[0],
                "timing": "C++ steady_clock; includes YAML parsing and preprocessing, excludes process startup and output-file writing",
                "variant_order": "fixed seed shuffle per case and repetition; all variants run sequentially"}
    (OUT / "environment.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
    rng = random.Random(20261209)
    print("Running %d cases × %d variants × %d repetitions" % (len(cases),len(VARIANTS),repeats), flush=True)
    for item in cases:
        results = {}
        for rep in range(repeats):
            order = list(VARIANTS)
            rng.shuffle(order)
            for variant in order:
                path = OUT / "runs" / item["name"] / ("%s_%d.yaml" % (variant, rep))
                result = solve(item["path"], path, variant, timeout)
                if result["status"] == "success":
                    validate(item["case"], result)
                stats = result.get("statistics", {})
                row = {"case": item["name"], "group": item["group"], "seed": item["seed"],
                       "agents": len(item["case"]["agents"]), "variant": variant,
                       "repetition": rep, "status": result["status"], "validated": result["status"] == "success"}
                row.update({key: stats.get(key, "") for key in (
                    "runtime", "preprocessing_runtime", "search_runtime", "conflict_detection_runtime",
                    "cost", "makespan", "highLevelExpanded", "lowLevelExpanded", "pair_checks", "hash_lookups")})
                rows.append(row)
                results[(variant, rep)] = result
        # Hashing must preserve first conflict and therefore the entire search
        # trajectory for each fixed low-level heuristic, not just its cost.
        for rep in range(repeats):
            for a, b in (("baseline", "hash_only"), ("bfs_only", "combined")):
                ra, rb = results[(a,rep)], results[(b,rep)]
                if ra["status"] == rb["status"] == "success":
                    assert ra["schedule"] == rb["schedule"], "Hash detector changed conflict tie order"
                    assert ra["statistics"]["highLevelExpanded"] == rb["statistics"]["highLevelExpanded"]
        successful_costs = {r["statistics"]["cost"] for r in results.values() if r["status"] == "success"}
        assert len(successful_costs) <= 1, "CBS optimal costs differ across variants"
        demo_results = {v: results[(v,0)] for v in VARIANTS}
        demos.append({"name": item["name"], "group": item["group"], "case": item["case"], "results": demo_results})
        print(item["name"] + ": " + ", ".join(v+"="+demo_results[v]["status"] for v in VARIANTS), flush=True)
        # Keep completed measurements even if a later run is interrupted.
        with (OUT / "benchmark.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0]))
            writer.writeheader(); writer.writerows(rows)
    micro = subprocess.check_output([str(ROOT / "build/test_optimized_conflicts"), "--micro"], text=True)
    (OUT / "detector_micro.csv").write_text(micro, encoding="utf-8")
    (OUT / "demo_data.json").write_text(json.dumps(demos, ensure_ascii=False), encoding="utf-8")
    report()


def report():
    with (OUT / "benchmark.csv").open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    demos = json.loads((OUT / "demo_data.json").read_text())
    summaries = []
    paired = []
    for variant in VARIANTS:
        all_rows = [r for r in rows if r["variant"] == variant]
        good = [r for r in all_rows if r["status"] == "success"]
        summaries.append({"variant": variant, "label": LABELS[variant], "runs": len(all_rows), "successes": len(good),
                          "median_ms": statistics.median(float(r["runtime"])*1000 for r in good) if good else None})
    names = sorted({r["case"] for r in rows})
    for name in names:
        entries = [r for r in rows if r["case"] == name]
        # Only compare cases where every repetition of both variants succeeded.
        base = [r for r in entries if r["variant"] == "baseline"]
        combined = [r for r in entries if r["variant"] == "combined"]
        if base and combined and all(r["status"] == "success" for r in base+combined):
            bt = statistics.median(float(r["runtime"]) for r in base)
            ct = statistics.median(float(r["runtime"]) for r in combined)
            paired.append({"case": name, "speedup": bt/ct, "baseline_ms": bt*1000, "combined_ms": ct*1000,
                           "baseline_low": int(base[0]["lowLevelExpanded"]),
                           "combined_low": int(combined[0]["lowLevelExpanded"])})
    micro = list(csv.DictReader((OUT / "detector_micro.csv").open()))
    summary = {"variants": summaries, "paired": paired, "detector_micro": micro,
               "all_successful_plans_validated": True, "total_runs": len(rows)}
    (OUT / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    payload = json.dumps({"summary": summary, "demos": demos}, ensure_ascii=False).replace("<", "\\u003c")
    template = (ROOT / "optimization/report.html").read_text(encoding="utf-8")
    (OUT / "index.html").write_text(template.replace("__EXPERIMENT_DATA__", payload), encoding="utf-8")
    lines = ["# 多机器人路径规划实验结果", "", "基于 libMultiRobotPlanning 的原版 CBS/A*；四组实验共享输入检查、预算保护和确定的冲突选择规则。", "",
             "| 配置 | 成功运行 / 总运行 | 成功运行耗时中位数（ms） |", "|---|---:|---:|"]
    for s in summaries:
        lines.append("| %s | %d / %d | %.3f |" % (s["label"], s["successes"], s["runs"], s["median_ms"] or 0))
    lines += ["", "各组成功样本可能不同，不能直接把上表两列中位数相除当作加速比。下面仅统计所有重复运行均成功的同一案例。", "",
              "| 案例 | 基线（ms） | 组合（ms） | 基线 / 组合 | 基线 / 组合低层扩展数 |", "|---|---:|---:|---:|---:|"]
    for p in paired:
        lines.append("| %s | %.3f | %.3f | %.2f× | %d / %d |" % (
            p["case"], p["baseline_ms"], p["combined_ms"], p["speedup"], p["baseline_low"], p["combined_low"]))
    lines += ["", "## 如何解释结果", "", "- runtime 包含输入解析、静态可达性检查和 BFS 预处理，不包含启动子进程与输出文件写入。",
              "- 哈希检测只改变检测开销；同一启发函数下已核对路径与高层扩展数一致。",
              "- BFS 在绕障碍地图上更有机会减少搜索；开放地图或小规模问题可能因预处理和哈希开销变慢。",
              "- 超时不等于无解；node_limit 表示预算耗尽。失败运行完整保留在 benchmark.csv 中。",
              "- 每个成功结果均经过独立 Python 检查器验证；成功运行的最优总代价在四配置之间一致。",
              "- 内置 30 个自建小型案例（固定种子、单机测试），结果不能代表所有 MAPF 基准或真实机器人性能。",
              "", "打开同目录 index.html 可离线查看路径动画、各配置数据和冲突检测微基准。", ""]
    (OUT / "实验结果.md").write_text("\n".join(lines), encoding="utf-8")
    print("Report: " + str(OUT / "index.html"), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=("build", "test", "benchmark", "report", "all"))
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--timeout", type=float, default=2)
    args = parser.parse_args()
    if args.repeats < 1 or not (0 < args.timeout < float("inf")):
        parser.error("repeats and timeout must be positive and finite")
    if args.command in ("build", "all"):
        build()
    if args.command in ("test", "all"):
        subprocess.run([sys.executable, "-m", "unittest", "discover", "-s", str(ROOT / "optimization"),
                        "-p", "test_*.py", "-v"], cwd=ROOT, check=True)
    if args.command in ("benchmark", "all"):
        benchmark(args.repeats, args.timeout)
    if args.command == "report":
        report()


if __name__ == "__main__":
    main()
