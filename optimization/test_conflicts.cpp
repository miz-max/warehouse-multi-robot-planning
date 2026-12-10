#define MAPF_TESTING
#include "../example/cbs_optimized.cpp"
#include <random>
#include <iomanip>

using Plans = std::vector<PlanResult<State, Action, int>>;

static void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

static void compare(Environment& env, const Plans& plans) {
  Conflict a{}, b{};
  bool fa = env.getPairwiseConflict(plans, a);
  bool fb = env.getHashConflict(plans, b);
  require(fa == fb, "Detectors disagree on conflict existence");
  if (!fa) return;
  require(std::tie(a.time, a.agent1, a.agent2, a.type, a.x1, a.y1) ==
          std::tie(b.time, b.agent1, b.agent2, b.type, b.x1, b.y1),
          "Detectors disagree on first conflict");
  if (a.type == Conflict::Edge)
    require(a.x2 == b.x2 && a.y2 == b.y2, "Edge orientation differs");
}

static Plans paths(std::initializer_list<std::vector<Location>> input) {
  Plans plans(input.size());
  size_t i = 0;
  for (const auto& path : input) {
    int t = 0;
    for (const auto& p : path) {
      plans[i].states.emplace_back(State(t, p.x, p.y), t);
      ++t;
    }
    ++i;
  }
  return plans;
}

int main(int argc, char** argv) {
  try {
    if (argc > 1 && std::string(argv[1]) == "--micro") {
      std::cout << "agents,horizon,detector,median_seconds,pair_checks,hash_lookups\n";
      for (int n : {16, 64, 256}) {
        Plans plans(n);
        for (int i = 0; i < n; ++i)
          for (int t = 0; t <= 80; ++t)
            plans[i].states.emplace_back(State(t, t, i), t);
        for (bool hash : {false, true}) {
          std::vector<double> times;
          Environment env(100, n, {}, {}, false, false, hash, 60,
                          1000000, 1000000, std::chrono::steady_clock::now());
          size_t checks = 0, lookups = 0;
          for (int rep = 0; rep < 11; ++rep) {
            env.metrics = {};
            Conflict c{};
            auto begin = std::chrono::steady_clock::now();
            bool found = hash ? env.getHashConflict(plans, c)
                              : env.getPairwiseConflict(plans, c);
            require(!found, "Microbenchmark paths should be conflict-free");
            times.push_back(std::chrono::duration<double>(
                std::chrono::steady_clock::now() - begin).count());
            checks = env.metrics.pairChecks;
            lookups = env.metrics.hashLookups;
          }
          std::sort(times.begin(), times.end());
          std::cout << n << ",80," << (hash ? "hash" : "pairwise") << ","
                    << std::setprecision(10) << times[times.size()/2] << ","
                    << checks << "," << lookups << "\n";
        }
      }
      return 0;
    }
    std::mt19937 rng(20261209);
    for (bool disappear : {false, true}) {
      Environment env(8, 8, {}, {}, disappear, false, true, 120,
                      1000000, 1000000, std::chrono::steady_clock::now());
      // Explicit swap and vertex-priority cases, followed by random schedules.
      compare(env, paths({{{0,0},{1,0}}, {{1,0},{0,0}}}));
      compare(env, paths({{{0,0},{1,0}}, {{1,0},{0,0}}, {{0,0},{0,1}}}));
      compare(env, paths({{{0,0}}, {{2,0},{1,0},{0,0}}}));
      for (int trial = 0; trial < 10000; ++trial) {
        Plans plans(1 + rng() % 16);
        for (auto& plan : plans) {
          int length = 1 + rng() % 9;
          for (int t = 0; t < length; ++t)
            plan.states.emplace_back(State(t, rng()%5, rng()%5), t);
        }
        compare(env, plans);
      }
    }
    std::unordered_set<Location> wall;
    for (int y = 0; y < 4; ++y) wall.emplace(2, y);
    Environment env(5, 5, wall, {{4,0}}, false, true, true, 10,
                    1000000, 1000000, std::chrono::steady_clock::now());
    env.prepare({State(0,0,0)});
    Constraints empty;
    env.setLowLevelContext(0, &empty);
    require(env.admissibleHeuristic(State(0,0,0)) == 12,
            "BFS heuristic must account for wall detour");
    require(env.admissibleHeuristic(State(0,4,0)) == 0,
            "Goal heuristic must be zero");
    std::cout << "Passed: 20000 random detector comparisons, explicit conflicts, BFS detour\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << "\n";
    return 1;
  }
}
