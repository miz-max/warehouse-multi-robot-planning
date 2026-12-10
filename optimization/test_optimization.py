import heapq
import itertools
import json
from pathlib import Path
import random
import shutil
import subprocess
import tempfile
import unittest

import yaml

from manage import ROOT, VARIANTS, make_case, solve, validate


def optimal_joint_cost(case):
    """Small-map oracle: joint-state Dijkstra, independent of CBS and A*.

    An agent may irreversibly finish at its goal for zero cost. It then stays
    there. Each simultaneous step costs the number of unfinished agents, so
    the terminal cost equals the sum of final arrival times, not makespan.
    """
    w, h = case["map"]["dimensions"]
    blocked = set(map(tuple, case["map"]["obstacles"]))
    start = tuple(tuple(a["start"]) for a in case["agents"])
    goals = tuple(tuple(a["goal"]) for a in case["agents"])
    n = len(start)
    initial = (start, 0)
    distances = {initial: 0}
    queue = [(0, initial)]
    while queue:
        cost, state = heapq.heappop(queue)
        if distances[state] != cost:
            continue
        positions, finished = state
        if finished == (1 << n) - 1:
            return cost
        successors = []
        for i in range(n):
            if not (finished >> i & 1) and positions[i] == goals[i]:
                successors.append(((positions, finished | (1 << i)), 0))
        choices = []
        for i, (x, y) in enumerate(positions):
            if finished >> i & 1:
                choices.append([(x,y)])
            else:
                choices.append([(nx,ny) for nx,ny in ((x,y),(x-1,y),(x+1,y),(x,y-1),(x,y+1))
                                if 0 <= nx < w and 0 <= ny < h and (nx,ny) not in blocked])
        step_cost = n - bin(finished).count("1")
        for nxt in itertools.product(*choices):
            if len(set(nxt)) < n:
                continue
            if any(positions[i] == nxt[j] and positions[j] == nxt[i]
                   for i in range(n) for j in range(i+1,n)):
                continue
            successors.append(((nxt, finished), step_cost))
        for nxt, delta in successors:
            new_cost = cost + delta
            if new_cost < distances.get(nxt, float("inf")):
                distances[nxt] = new_cost
                heapq.heappush(queue, (new_cost,nxt))
    return None


class OptimizationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.dir = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def run_case(self, case, variant="combined", **kwargs):
        path = self.dir / "case.json"
        path.write_text(json.dumps(case))
        return solve(path, self.dir / "output.yaml", variant, timeout=kwargs.pop("timeout",5), **kwargs)

    def test_detector_equivalence_and_bfs(self):
        subprocess.run([str(ROOT / "build/test_optimized_conflicts")], check=True)

    def test_upstream_reference_costs_and_paths(self):
        examples = [("mapf_simple1.yaml",8,False), ("mapf_circle.yaml",4,False),
                    ("mapf_atGoal.yaml",0,False), ("mapf_someAtGoal.yaml",1,True),
                    ("issue28.yaml",8,True)]
        for name, expected, disappear in examples:
            with self.subTest(case=name):
                case_path = ROOT / "test" / name
                case = yaml.safe_load(case_path.read_text())
                command = [str(ROOT / "build/cbs"), "-i", str(case_path), "-o", str(self.dir / "original.yaml")]
                if disappear:
                    command.append("--disappear-at-goal")
                subprocess.run(command, capture_output=True, check=True, timeout=5)
                original = yaml.safe_load((self.dir / "original.yaml").read_text())
                self.assertEqual(original["statistics"]["cost"], expected)
                validate(case, original, disappear)
                results = {}
                for variant in VARIANTS:
                    result = solve(case_path, self.dir / (variant+".yaml"), variant, timeout=5, disappear=disappear)
                    self.assertEqual(result["status"], "success")
                    self.assertEqual(result["statistics"]["cost"], expected)
                    validate(case, result, disappear)
                    results[variant] = result
                self.assertEqual(results["baseline"]["schedule"], results["hash_only"]["schedule"])
                self.assertEqual(results["bfs_only"]["schedule"], results["combined"]["schedule"])
                self.assertEqual(original["schedule"], results["baseline"]["schedule"])

    def test_twelve_cases_against_joint_dijkstra(self):
        rng = random.Random(20261209)
        verified = 0
        for _ in range(100):
            cells = list(itertools.product(range(3), repeat=2))
            blocked = set(rng.sample(cells, rng.randrange(3)))
            free = sorted(set(cells)-blocked)
            case = make_case(3,3,blocked,rng.sample(free,2),rng.sample(free,2))
            optimum = optimal_joint_cost(case)
            if optimum is None:
                continue
            results = {}
            for variant in VARIANTS:
                result = self.run_case(case, variant)
                self.assertEqual(result["status"], "success", case)
                self.assertEqual(result["statistics"]["cost"], optimum, case)
                validate(case, result)
                results[variant] = result
            self.assertEqual(results["baseline"]["schedule"], results["hash_only"]["schedule"])
            self.assertEqual(results["bfs_only"]["schedule"], results["combined"]["schedule"])
            verified += 1
            if verified == 12:
                break
        self.assertEqual(verified,12)

    def test_no_solution_checks(self):
        cases = [make_case(3,3,{(1,0),(1,1),(1,2)},[(0,0)],[(2,0)]),
                 make_case(3,3,set(),[(0,0),(2,0)],[(1,1),(1,1)]),
                 make_case(3,3,set(),[(0,0),(0,0)],[(1,1),(2,1)])]
        for case in cases:
            for variant in VARIANTS:
                result = self.run_case(case, variant)
                self.assertEqual(result["status"], "no_solution")
                self.assertFalse(result["schedule"])

    def test_input_errors(self):
        cases = [make_case(0,3,set(),[(0,0)],[(0,1)]),
                 make_case(3,3,{(0,0)},[(0,0)],[(2,2)]),
                 make_case(3,3,set(),[(-1,0)],[(2,2)])]
        for case in cases:
            self.assertEqual(self.run_case(case)["status"], "invalid_input")

    def test_timeout_and_node_limit(self):
        case = make_case(20,20,set(),[(0,0)],[(19,19)])
        result = self.run_case(case, timeout=0.000001)
        self.assertEqual(result["status"], "timeout")
        result = self.run_case(case, extra=("--max-low-level","1"))
        self.assertEqual(result["status"], "node_limit")
        self.assertFalse(result["schedule"])

    def test_checker_rejects_collisions_and_wrong_cost(self):
        case = make_case(2,2,set(),[(0,0),(1,0)],[(1,0),(0,0)])
        result = {"status":"success", "statistics":{"cost":2,"makespan":1}, "schedule":{
            "agent0":[{"x":0,"y":0,"t":0},{"x":1,"y":0,"t":1}],
            "agent1":[{"x":1,"y":0,"t":0},{"x":0,"y":0,"t":1}]}}
        with self.assertRaisesRegex(AssertionError,"Edge swap"):
            validate(case,result)
        valid_case = make_case(2,2,set(),[(0,0)],[(1,0)])
        del result["schedule"]["agent1"]
        with self.assertRaisesRegex(AssertionError,"Wrong sum"):
            validate(valid_case,result)

    def test_report_script_smoke(self):
        node = shutil.which("node")
        if not node or not (ROOT / "outputs/index.html").exists():
            self.skipTest("Node or generated report unavailable")
        subprocess.run([node,str(ROOT / "optimization/test_report.js")], check=True)


if __name__ == "__main__":
    unittest.main()
