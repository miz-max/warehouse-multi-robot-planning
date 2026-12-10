// Adapted from example/cbs.cpp in whoenig/libMultiRobotPlanning (MIT).
// Upstream CBS/A* headers are reused unchanged; see optimization/README.md.
#include <chrono>
#include <cmath>
#include <queue>
#include <stdexcept>
#include <limits>
#include <tuple>
#include <unordered_map>
#include <cstdint>

#include <fstream>
#include <iostream>

#include <boost/functional/hash.hpp>
#include <boost/program_options.hpp>

#include <yaml-cpp/yaml.h>

#include <libMultiRobotPlanning/cbs.hpp>
#include "timer.hpp"

using libMultiRobotPlanning::CBS;
using libMultiRobotPlanning::Neighbor;
using libMultiRobotPlanning::PlanResult;

struct State {
  State(int time, int x, int y) : time(time), x(x), y(y) {}

  bool operator==(const State& s) const {
    return time == s.time && x == s.x && y == s.y;
  }

  bool equalExceptTime(const State& s) const { return x == s.x && y == s.y; }

  friend std::ostream& operator<<(std::ostream& os, const State& s) {
    return os << s.time << ": (" << s.x << "," << s.y << ")";
    // return os << "(" << s.x << "," << s.y << ")";
  }

  int time;
  int x;
  int y;
};

namespace std {
template <>
struct hash<State> {
  size_t operator()(const State& s) const {
    size_t seed = 0;
    boost::hash_combine(seed, s.time);
    boost::hash_combine(seed, s.x);
    boost::hash_combine(seed, s.y);
    return seed;
  }
};
}  // namespace std

///
enum class Action {
  Up,
  Down,
  Left,
  Right,
  Wait,
};

std::ostream& operator<<(std::ostream& os, const Action& a) {
  switch (a) {
    case Action::Up:
      os << "Up";
      break;
    case Action::Down:
      os << "Down";
      break;
    case Action::Left:
      os << "Left";
      break;
    case Action::Right:
      os << "Right";
      break;
    case Action::Wait:
      os << "Wait";
      break;
  }
  return os;
}

///

struct Conflict {
  enum Type {
    Vertex,
    Edge,
  };

  int time;
  size_t agent1;
  size_t agent2;
  Type type;

  int x1;
  int y1;
  int x2;
  int y2;

  friend std::ostream& operator<<(std::ostream& os, const Conflict& c) {
    switch (c.type) {
      case Vertex:
        return os << c.time << ": Vertex(" << c.x1 << "," << c.y1 << ")";
      case Edge:
        return os << c.time << ": Edge(" << c.x1 << "," << c.y1 << "," << c.x2
                  << "," << c.y2 << ")";
    }
    return os;
  }
};

struct VertexConstraint {
  VertexConstraint(int time, int x, int y) : time(time), x(x), y(y) {}
  int time;
  int x;
  int y;

  bool operator<(const VertexConstraint& other) const {
    return std::tie(time, x, y) < std::tie(other.time, other.x, other.y);
  }

  bool operator==(const VertexConstraint& other) const {
    return std::tie(time, x, y) == std::tie(other.time, other.x, other.y);
  }

  friend std::ostream& operator<<(std::ostream& os, const VertexConstraint& c) {
    return os << "VC(" << c.time << "," << c.x << "," << c.y << ")";
  }
};

namespace std {
template <>
struct hash<VertexConstraint> {
  size_t operator()(const VertexConstraint& s) const {
    size_t seed = 0;
    boost::hash_combine(seed, s.time);
    boost::hash_combine(seed, s.x);
    boost::hash_combine(seed, s.y);
    return seed;
  }
};
}  // namespace std

struct EdgeConstraint {
  EdgeConstraint(int time, int x1, int y1, int x2, int y2)
      : time(time), x1(x1), y1(y1), x2(x2), y2(y2) {}
  int time;
  int x1;
  int y1;
  int x2;
  int y2;

  bool operator<(const EdgeConstraint& other) const {
    return std::tie(time, x1, y1, x2, y2) <
           std::tie(other.time, other.x1, other.y1, other.x2, other.y2);
  }

  bool operator==(const EdgeConstraint& other) const {
    return std::tie(time, x1, y1, x2, y2) ==
           std::tie(other.time, other.x1, other.y1, other.x2, other.y2);
  }

  friend std::ostream& operator<<(std::ostream& os, const EdgeConstraint& c) {
    return os << "EC(" << c.time << "," << c.x1 << "," << c.y1 << "," << c.x2
              << "," << c.y2 << ")";
  }
};

namespace std {
template <>
struct hash<EdgeConstraint> {
  size_t operator()(const EdgeConstraint& s) const {
    size_t seed = 0;
    boost::hash_combine(seed, s.time);
    boost::hash_combine(seed, s.x1);
    boost::hash_combine(seed, s.y1);
    boost::hash_combine(seed, s.x2);
    boost::hash_combine(seed, s.y2);
    return seed;
  }
};
}  // namespace std

struct Constraints {
  std::unordered_set<VertexConstraint> vertexConstraints;
  std::unordered_set<EdgeConstraint> edgeConstraints;

  void add(const Constraints& other) {
    vertexConstraints.insert(other.vertexConstraints.begin(),
                             other.vertexConstraints.end());
    edgeConstraints.insert(other.edgeConstraints.begin(),
                           other.edgeConstraints.end());
  }

  bool overlap(const Constraints& other) const {
    for (const auto& vc : vertexConstraints) {
      if (other.vertexConstraints.count(vc) > 0) {
        return true;
      }
    }
    for (const auto& ec : edgeConstraints) {
      if (other.edgeConstraints.count(ec) > 0) {
        return true;
      }
    }
    return false;
  }

  friend std::ostream& operator<<(std::ostream& os, const Constraints& c) {
    for (const auto& vc : c.vertexConstraints) {
      os << vc << std::endl;
    }
    for (const auto& ec : c.edgeConstraints) {
      os << ec << std::endl;
    }
    return os;
  }
};

struct Location {
  Location(int x, int y) : x(x), y(y) {}
  int x;
  int y;

  bool operator<(const Location& other) const {
    return std::tie(x, y) < std::tie(other.x, other.y);
  }

  bool operator==(const Location& other) const {
    return std::tie(x, y) == std::tie(other.x, other.y);
  }

  friend std::ostream& operator<<(std::ostream& os, const Location& c) {
    return os << "(" << c.x << "," << c.y << ")";
  }
};

namespace std {
template <>
struct hash<Location> {
  size_t operator()(const Location& s) const {
    size_t seed = 0;
    boost::hash_combine(seed, s.x);
    boost::hash_combine(seed, s.y);
    return seed;
  }
};
}  // namespace std

struct SearchStop : std::runtime_error {
  std::string status;
  SearchStop(std::string status, std::string message)
      : std::runtime_error(message), status(std::move(status)) {}
};

// A reusable open-addressed table. Generation stamps clear a timestep in O(1)
// without allocating a hash node for every agent on every timestep.
class ConflictIndex {
 public:
  static constexpr size_t missing = std::numeric_limits<size_t>::max();

  void reserve(size_t agents) {
    size_t capacity = 8;
    while (capacity < agents * 4) capacity *= 2;
    if (m_slots.size() < capacity) {
      m_slots.assign(capacity, Slot{});
      m_generation = 0;
    }
  }

  void clear() {
    if (++m_generation == 0) {
      for (auto& slot : m_slots) slot.generation = 0;
      m_generation = 1;
    }
  }

  size_t find(uint64_t from, uint64_t to) const {
    size_t i = hash(from, to) & (m_slots.size() - 1);
    while (m_slots[i].generation == m_generation) {
      const auto& slot = m_slots[i];
      if (slot.from == from && slot.to == to) return slot.agent;
      i = (i + 1) & (m_slots.size() - 1);
    }
    return missing;
  }

  // Returns the first agent already stored for this key, or missing.
  size_t insert(uint64_t from, uint64_t to, size_t agent) {
    size_t i = hash(from, to) & (m_slots.size() - 1);
    while (m_slots[i].generation == m_generation) {
      const auto& slot = m_slots[i];
      if (slot.from == from && slot.to == to) return slot.agent;
      i = (i + 1) & (m_slots.size() - 1);
    }
    m_slots[i] = Slot{from, to, m_generation, agent};
    return missing;
  }

 private:
  struct Slot {
    uint64_t from = 0, to = 0, generation = 0;
    size_t agent = 0;
  };
  static uint64_t hash(uint64_t a, uint64_t b) {
    uint64_t x = (a * 0x9e3779b97f4a7c15ULL) ^
                 (b * 0xbf58476d1ce4e5b9ULL);
    x ^= x >> 30;
    x *= 0xbf58476d1ce4e5b9ULL;
    x ^= x >> 27;
    return x ^ (x >> 31);
  }
  std::vector<Slot> m_slots;
  uint64_t m_generation = 0;
};

///
class Environment {
 public:
  Environment(size_t dimx, size_t dimy, std::unordered_set<Location> obstacles,
              std::vector<Location> goals, bool disappearAtGoal,
              bool useBfs, bool useHash, double timeoutSeconds,
              size_t maxHigh, size_t maxLow,
              std::chrono::steady_clock::time_point started)
      : m_dimx(dimx),
        m_dimy(dimy),
        m_obstacles(std::move(obstacles)),
        m_goals(std::move(goals)),
        m_agentIdx(0),
        m_constraints(nullptr),
        m_lastGoalConstraint(-1),
        m_highLevelExpanded(0),
        m_lowLevelExpanded(0),
        m_disappearAtGoal(disappearAtGoal),
        m_useBfs(useBfs), m_useHash(useHash), m_timeout(timeoutSeconds),
        m_maxHigh(maxHigh), m_maxLow(maxLow), m_started(started) {}

  struct Metrics {
    double preprocessing = 0;
    double conflictSeconds = 0;
    size_t conflictCalls = 0;
    size_t pairChecks = 0;
    size_t hashLookups = 0;
  } metrics;

  void checkBudget() const {
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                     m_started).count() >= m_timeout) {
      throw SearchStop("timeout", "Planning time limit reached");
    }
  }

  // Shared feasibility checks are used in every ablation variant.
  void prepare(const std::vector<State>& starts) {
    const auto begin = std::chrono::steady_clock::now();
    std::vector<int> component(m_dimx * m_dimy, -1);
    int label = 0;
    const int dx[] = {-1, 1, 0, 0}, dy[] = {0, 0, 1, -1};
    for (int y = 0; y < m_dimy; ++y) {
      checkBudget();
      for (int x = 0; x < m_dimx; ++x) {
        if (!staticFree(x, y) || component[x + m_dimx * y] >= 0) continue;
        std::queue<Location> q;
        q.emplace(x, y);
        component[x + m_dimx * y] = label;
        size_t processed = 0;
        while (!q.empty()) {
          if ((++processed & 255) == 0) checkBudget();
          Location v = q.front(); q.pop();
          for (int k = 0; k < 4; ++k) {
            int nx = v.x + dx[k], ny = v.y + dy[k];
            if (staticFree(nx, ny) && component[nx + m_dimx * ny] < 0) {
              component[nx + m_dimx * ny] = label;
              q.emplace(nx, ny);
            }
          }
        }
        ++label;
      }
    }
    for (size_t i = 0; i < starts.size(); ++i) {
      if (component[starts[i].x + m_dimx * starts[i].y] !=
          component[m_goals[i].x + m_dimx * m_goals[i].y]) {
        throw SearchStop("no_solution", "An agent cannot reach its goal through static obstacles");
      }
    }
    if (m_useBfs) {
      std::unordered_map<Location, size_t> goalTables;
      for (const auto& goal : m_goals) {
        checkBudget();
        auto found = goalTables.find(goal);
        if (found != goalTables.end()) {
          m_agentTable.push_back(found->second);
          continue;
        }
        size_t idx = m_distances.size();
        goalTables.emplace(goal, idx);
        m_agentTable.push_back(idx);
        m_distances.emplace_back(m_dimx * m_dimy, -1);
        auto& distances = m_distances.back();
        std::queue<Location> q;
        q.push(goal);
        distances[goal.x + m_dimx * goal.y] = 0;
        size_t processed = 0;
        while (!q.empty()) {
          if ((++processed & 255) == 0) checkBudget();
          Location v = q.front(); q.pop();
          for (int k = 0; k < 4; ++k) {
            int nx = v.x + dx[k], ny = v.y + dy[k];
            if (staticFree(nx, ny) && distances[nx + m_dimx * ny] < 0) {
              distances[nx + m_dimx * ny] = distances[v.x + m_dimx * v.y] + 1;
              q.emplace(nx, ny);
            }
          }
        }
      }
    }
    checkBudget();
    metrics.preprocessing = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - begin).count();
  }

  Environment(const Environment&) = delete;
  Environment& operator=(const Environment&) = delete;

  void setLowLevelContext(size_t agentIdx, const Constraints* constraints) {
    assert(constraints);  // NOLINT
    m_agentIdx = agentIdx;
    m_constraints = constraints;
    m_lastGoalConstraint = -1;
    for (const auto& vc : constraints->vertexConstraints) {
      if (vc.x == m_goals[m_agentIdx].x && vc.y == m_goals[m_agentIdx].y) {
        m_lastGoalConstraint = std::max(m_lastGoalConstraint, vc.time);
      }
    }
  }

  int admissibleHeuristic(const State& s) {
    if (m_useBfs) {
      return m_distances[m_agentTable[m_agentIdx]][s.x + m_dimx * s.y];
    }
    return std::abs(s.x - m_goals[m_agentIdx].x) +
           std::abs(s.y - m_goals[m_agentIdx].y);
  }

  bool isSolution(const State& s) {
    return s.x == m_goals[m_agentIdx].x && s.y == m_goals[m_agentIdx].y &&
           s.time > m_lastGoalConstraint;
  }

  void getNeighbors(const State& s,
                    std::vector<Neighbor<State, Action, int> >& neighbors) {
    // std::cout << "#VC " << constraints.vertexConstraints.size() << std::endl;
    // for(const auto& vc : constraints.vertexConstraints) {
    //   std::cout << "  " << vc.time << "," << vc.x << "," << vc.y <<
    //   std::endl;
    // }
    neighbors.clear();
    {
      State n(s.time + 1, s.x, s.y);
      if (stateValid(n) && transitionValid(s, n)) {
        neighbors.emplace_back(
            Neighbor<State, Action, int>(n, Action::Wait, 1));
      }
    }
    {
      State n(s.time + 1, s.x - 1, s.y);
      if (stateValid(n) && transitionValid(s, n)) {
        neighbors.emplace_back(
            Neighbor<State, Action, int>(n, Action::Left, 1));
      }
    }
    {
      State n(s.time + 1, s.x + 1, s.y);
      if (stateValid(n) && transitionValid(s, n)) {
        neighbors.emplace_back(
            Neighbor<State, Action, int>(n, Action::Right, 1));
      }
    }
    {
      State n(s.time + 1, s.x, s.y + 1);
      if (stateValid(n) && transitionValid(s, n)) {
        neighbors.emplace_back(Neighbor<State, Action, int>(n, Action::Up, 1));
      }
    }
    {
      State n(s.time + 1, s.x, s.y - 1);
      if (stateValid(n) && transitionValid(s, n)) {
        neighbors.emplace_back(
            Neighbor<State, Action, int>(n, Action::Down, 1));
      }
    }
  }

  bool getPairwiseConflict(
      const std::vector<PlanResult<State, Action, int> >& solution,
      Conflict& result) {
    int max_t = 0;
    for (const auto& sol : solution) {
      max_t = std::max<int>(max_t, sol.states.size() - 1);
    }

    for (int t = 0; t <= max_t; ++t) {
      checkBudget();
      // check drive-drive vertex collisions
      for (size_t i = 0; i < solution.size(); ++i) {
        State state1 = getState(i, solution, t);
        for (size_t j = i + 1; j < solution.size(); ++j) {
          ++metrics.pairChecks;
          State state2 = getState(j, solution, t);
          if (state1.equalExceptTime(state2)) {
            result.time = t;
            result.agent1 = i;
            result.agent2 = j;
            result.type = Conflict::Vertex;
            result.x1 = state1.x;
            result.y1 = state1.y;
            // std::cout << "VC " << t << "," << state1.x << "," << state1.y <<
            // std::endl;
            return true;
          }
        }
      }
      // drive-drive edge (swap)
      for (size_t i = 0; i < solution.size(); ++i) {
        State state1a = getState(i, solution, t);
        State state1b = getState(i, solution, t + 1);
        for (size_t j = i + 1; j < solution.size(); ++j) {
          ++metrics.pairChecks;
          State state2a = getState(j, solution, t);
          State state2b = getState(j, solution, t + 1);
          if (state1a.equalExceptTime(state2b) &&
              state1b.equalExceptTime(state2a)) {
            result.time = t;
            result.agent1 = i;
            result.agent2 = j;
            result.type = Conflict::Edge;
            result.x1 = state1a.x;
            result.y1 = state1a.y;
            result.x2 = state1b.x;
            result.y2 = state1b.y;
            return true;
          }
        }
      }
    }

    return false;
  }

  // Keep the original detector's tie order: earliest time, vertex before
  // edge, then lexicographically smallest (agent1, agent2). This prevents
  // conflict selection changes from confounding the detection benchmark.
  bool getHashConflict(
      const std::vector<PlanResult<State, Action, int>>& solution,
      Conflict& result) {
    int maxT = 0;
    for (const auto& p : solution)
      maxT = std::max(maxT, static_cast<int>(p.states.size()) - 1);
    m_occupied.reserve(solution.size());
    m_edges.reserve(solution.size());
    auto key = [](const State& s) {
      return (static_cast<uint64_t>(static_cast<uint32_t>(s.x)) << 32) |
              static_cast<uint32_t>(s.y);
    };
    for (int t = 0; t <= maxT; ++t) {
      checkBudget();
      m_occupied.clear();
      bool found = false;
      std::pair<size_t, size_t> best;
      for (size_t j = 0; j < solution.size(); ++j) {
        State s = getState(j, solution, t);
        ++metrics.hashLookups;
        size_t previous = m_occupied.insert(key(s), 0, j);
        if (previous != ConflictIndex::missing) {
          auto candidate = std::make_pair(previous, j);
          if (!found || candidate < best) {
            found = true; best = candidate;
            result.time = t; result.agent1 = best.first;
            result.agent2 = best.second; result.type = Conflict::Vertex;
            result.x1 = s.x; result.y1 = s.y;
          }
        }
      }
      if (found) return true;
      m_edges.clear();
      for (size_t j = 0; j < solution.size(); ++j) {
        State a = getState(j, solution, t);
        State b = getState(j, solution, t + 1);
        ++metrics.hashLookups;
        size_t previous = m_edges.find(key(b), key(a));
        if (previous != ConflictIndex::missing) {
          auto candidate = std::make_pair(previous, j);
          if (!found || candidate < best) {
            found = true; best = candidate;
            result.time = t; result.agent1 = best.first;
            result.agent2 = best.second; result.type = Conflict::Edge;
            result.x1 = b.x; result.y1 = b.y;
            result.x2 = a.x; result.y2 = a.y;
          }
        }
        ++metrics.hashLookups;
        m_edges.insert(key(a), key(b), j);
      }
      if (found) return true;
    }
    return false;
  }

  bool getFirstConflict(
      const std::vector<PlanResult<State, Action, int>>& solution,
      Conflict& result) {
    checkBudget();
    const auto begin = std::chrono::steady_clock::now();
    ++metrics.conflictCalls;
    bool found = m_useHash ? getHashConflict(solution, result)
                          : getPairwiseConflict(solution, result);
    metrics.conflictSeconds += std::chrono::duration<double>(
        std::chrono::steady_clock::now() - begin).count();
    checkBudget();
    return found;
  }

  void createConstraintsFromConflict(
      const Conflict& conflict, std::map<size_t, Constraints>& constraints) {
    if (conflict.type == Conflict::Vertex) {
      Constraints c1;
      c1.vertexConstraints.emplace(
          VertexConstraint(conflict.time, conflict.x1, conflict.y1));
      constraints[conflict.agent1] = c1;
      constraints[conflict.agent2] = c1;
    } else if (conflict.type == Conflict::Edge) {
      Constraints c1;
      c1.edgeConstraints.emplace(EdgeConstraint(
          conflict.time, conflict.x1, conflict.y1, conflict.x2, conflict.y2));
      constraints[conflict.agent1] = c1;
      Constraints c2;
      c2.edgeConstraints.emplace(EdgeConstraint(
          conflict.time, conflict.x2, conflict.y2, conflict.x1, conflict.y1));
      constraints[conflict.agent2] = c2;
    }
  }

  void onExpandHighLevelNode(int /*cost*/) {
    checkBudget();
    if (static_cast<size_t>(m_highLevelExpanded) >= m_maxHigh)
      throw SearchStop("node_limit", "High-level expansion limit reached");
    ++m_highLevelExpanded;
  }

  void onExpandLowLevelNode(const State& /*s*/, int /*fScore*/,
                            int /*gScore*/) {
    if (static_cast<size_t>(m_lowLevelExpanded) >= m_maxLow)
      throw SearchStop("node_limit", "Low-level expansion limit reached");
    if ((m_lowLevelExpanded & 255) == 0) checkBudget();
    ++m_lowLevelExpanded;
  }

  int highLevelExpanded() { return m_highLevelExpanded; }

  int lowLevelExpanded() const { return m_lowLevelExpanded; }

 private:
  State getState(size_t agentIdx,
                 const std::vector<PlanResult<State, Action, int> >& solution,
                 size_t t) {
    assert(agentIdx < solution.size());
    if (t < solution[agentIdx].states.size()) {
      return solution[agentIdx].states[t].first;
    }
    assert(!solution[agentIdx].states.empty());
    if (m_disappearAtGoal) {
      // This is a trick to avoid changing the rest of the code significantly
      // After an agent disappeared, put it at a unique but invalid position
      // This will cause all calls to equalExceptTime(.) to return false.
      return State(-1, -1 * (agentIdx + 1), -1);
    }
    return solution[agentIdx].states.back().first;
  }

  bool stateValid(const State& s) {
    assert(m_constraints);
    const auto& con = m_constraints->vertexConstraints;
    return s.x >= 0 && s.x < m_dimx && s.y >= 0 && s.y < m_dimy &&
           m_obstacles.find(Location(s.x, s.y)) == m_obstacles.end() &&
           con.find(VertexConstraint(s.time, s.x, s.y)) == con.end();
  }

  bool transitionValid(const State& s1, const State& s2) {
    assert(m_constraints);
    const auto& con = m_constraints->edgeConstraints;
    return con.find(EdgeConstraint(s1.time, s1.x, s1.y, s2.x, s2.y)) ==
           con.end();
  }
  bool staticFree(int x, int y) const {
    return x >= 0 && x < m_dimx && y >= 0 && y < m_dimy &&
           m_obstacles.count(Location(x, y)) == 0;
  }

 private:
  int m_dimx;
  int m_dimy;
  std::unordered_set<Location> m_obstacles;
  std::vector<Location> m_goals;
  // std::vector< std::vector<int> > m_heuristic;
  size_t m_agentIdx;
  const Constraints* m_constraints;
  int m_lastGoalConstraint;
  int m_highLevelExpanded;
  int m_lowLevelExpanded;
  bool m_disappearAtGoal;
  bool m_useBfs, m_useHash;
  double m_timeout;
  size_t m_maxHigh, m_maxLow;
  std::chrono::steady_clock::time_point m_started;
  std::vector<std::vector<int>> m_distances;
  std::vector<size_t> m_agentTable;
  ConflictIndex m_occupied, m_edges;
};

#ifndef MAPF_TESTING
int main(int argc, char* argv[]) {
  namespace po = boost::program_options;
  po::options_description desc("Warehouse MAPF: CBS optimization experiment");
  std::string inputFile, outputFile, heuristic, detector;
  bool disappearAtGoal = false;
  double timeoutSeconds;
  size_t maxHigh, maxLow;
  desc.add_options()
    ("help,h", "show help")
    ("input,i", po::value<std::string>(&inputFile)->required(), "input YAML or JSON")
    ("output,o", po::value<std::string>(&outputFile)->required(), "output YAML")
    ("heuristic", po::value<std::string>(&heuristic)->default_value("bfs"), "manhattan | bfs")
    ("conflict", po::value<std::string>(&detector)->default_value("hash"), "pairwise | hash")
    ("timeout", po::value<double>(&timeoutSeconds)->default_value(10), "total planning seconds including preprocessing")
    ("max-high-level", po::value<size_t>(&maxHigh)->default_value(100000), "high-level expansion limit")
    ("max-low-level", po::value<size_t>(&maxLow)->default_value(5000000), "low-level expansion limit")
    ("disappear-at-goal", po::bool_switch(&disappearAtGoal), "agents disappear after their final state");
  try {
    po::variables_map vm;
    po::store(po::parse_command_line(argc, argv, desc), vm);
    if (vm.count("help")) { std::cout << desc << "\n"; return 0; }
    po::notify(vm);
  } catch (const std::exception& e) {
    std::cerr << e.what() << "\n" << desc << "\n"; return 2;
  }
  YAML::Node output;
  output["configuration"]["heuristic"] = heuristic;
  output["configuration"]["conflict"] = detector;
  output["configuration"]["disappear_at_goal"] = disappearAtGoal;
  output["configuration"]["timeout"] = timeoutSeconds;
  output["configuration"]["max_high_level"] = maxHigh;
  output["configuration"]["max_low_level"] = maxLow;
  output["schedule"] = YAML::Node(YAML::NodeType::Map);
  const auto started = std::chrono::steady_clock::now();
  int exitCode = 0;
  try {
    if (heuristic != "bfs" && heuristic != "manhattan")
      throw SearchStop("invalid_input", "Unknown heuristic");
    if (detector != "hash" && detector != "pairwise")
      throw SearchStop("invalid_input", "Unknown conflict detector");
    if (!(timeoutSeconds > 0) || !std::isfinite(timeoutSeconds) || !maxHigh || !maxLow)
      throw SearchStop("invalid_input", "Limits must be positive and finite");
    const YAML::Node config = YAML::LoadFile(inputFile);
    int dimx = config["map"]["dimensions"][0].as<int>();
    int dimy = config["map"]["dimensions"][1].as<int>();
    if (dimx <= 0 || dimy <= 0 || static_cast<long long>(dimx) * dimy > 1000000)
      throw SearchStop("invalid_input", "Map dimensions must be positive with at most 1000000 cells");
    std::unordered_set<Location> obstacles;
    std::vector<Location> goals;
    std::vector<State> starts;
    auto inMap = [=](int x, int y) { return x >= 0 && x < dimx && y >= 0 && y < dimy; };
    if (!config["map"]["obstacles"].IsSequence() || !config["agents"].IsSequence())
      throw SearchStop("invalid_input", "obstacles and agents must be sequences");
    for (const auto& node : config["map"]["obstacles"]) {
      int x = node[0].as<int>(), y = node[1].as<int>();
      if (!inMap(x, y)) throw SearchStop("invalid_input", "Obstacle outside map");
      obstacles.emplace(x, y);
    }
    std::unordered_set<Location> uniqueStarts, uniqueGoals;
    bool duplicatedGoals = false;
    for (const auto& node : config["agents"]) {
      int sx = node["start"][0].as<int>(), sy = node["start"][1].as<int>();
      int gx = node["goal"][0].as<int>(), gy = node["goal"][1].as<int>();
      if (!inMap(sx, sy) || !inMap(gx, gy) ||
          obstacles.count(Location(sx, sy)) || obstacles.count(Location(gx, gy)))
        throw SearchStop("invalid_input", "Start or goal is blocked or outside map");
      if (!uniqueStarts.emplace(sx, sy).second)
        throw SearchStop("no_solution", "Agents share a start location");
      if (!uniqueGoals.emplace(gx, gy).second) duplicatedGoals = true;
      starts.emplace_back(0, sx, sy);
      goals.emplace_back(gx, gy);
    }
    if (starts.empty()) throw SearchStop("invalid_input", "At least one agent is required");
    if (!disappearAtGoal && duplicatedGoals)
      throw SearchStop("no_solution", "Agents staying at goal cannot share a goal");
    // Bound the distance-table allocation before starting preprocessing.
    if (heuristic == "bfs" && static_cast<long long>(uniqueGoals.size()) * dimx * dimy > 25000000)
      throw SearchStop("invalid_input", "BFS distance tables exceed 25000000 entries");
    Environment env(dimx, dimy, obstacles, goals, disappearAtGoal,
                    heuristic == "bfs", detector == "hash", timeoutSeconds,
                    maxHigh, maxLow, started);
    auto exportMetrics = [&]() {
      output["statistics"]["preprocessing_runtime"] = env.metrics.preprocessing;
      output["statistics"]["conflict_detection_runtime"] = env.metrics.conflictSeconds;
      output["statistics"]["conflict_calls"] = env.metrics.conflictCalls;
      output["statistics"]["pair_checks"] = env.metrics.pairChecks;
      output["statistics"]["hash_lookups"] = env.metrics.hashLookups;
      output["statistics"]["highLevelExpanded"] = env.highLevelExpanded();
      output["statistics"]["lowLevelExpanded"] = env.lowLevelExpanded();
    };
    const auto preprocessingStarted = std::chrono::steady_clock::now();
    auto searchStarted = preprocessingStarted;
    bool prepared = false;
    try {
      env.prepare(starts);
      prepared = true;
      searchStarted = std::chrono::steady_clock::now();
      CBS<State, Action, int, Conflict, Constraints, Environment> cbs(env);
      std::vector<PlanResult<State, Action, int>> solution;
      bool success = cbs.search(starts, solution);
      env.checkBudget();
      output["status"] = success ? "success" : "no_solution";
      if (success) {
        int cost = 0, makespan = 0;
        for (size_t i = 0; i < solution.size(); ++i) {
          cost += solution[i].cost;
          makespan = std::max(makespan, solution[i].cost);
          for (const auto& state : solution[i].states) {
            YAML::Node step;
            step["x"] = state.first.x; step["y"] = state.first.y;
            step["t"] = state.first.time;
            output["schedule"]["agent" + std::to_string(i)].push_back(step);
          }
        }
        output["statistics"]["cost"] = cost;
        output["statistics"]["makespan"] = makespan;
      }
    } catch (const SearchStop& e) {
      output["status"] = e.status; output["message"] = e.what();
      if (!prepared) env.metrics.preprocessing = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - preprocessingStarted).count();
    }
    output["statistics"]["search_runtime"] = prepared ? std::chrono::duration<double>(
        std::chrono::steady_clock::now() - searchStarted).count() : 0;
    exportMetrics();
  } catch (const SearchStop& e) {
    output["status"] = e.status; output["message"] = e.what();
  } catch (const std::exception& e) {
    output["status"] = "invalid_input"; output["message"] = e.what();
  }
  output["statistics"]["runtime"] = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started).count();
  if (output["status"].as<std::string>() == "invalid_input") exitCode = 2;
  std::ofstream out(outputFile);
  if (!out) { std::cerr << "Cannot write output: " << outputFile << "\n"; return 2; }
  out << output << "\n";
  if (!out) { std::cerr << "Output write failed\n"; return 2; }
  std::cout << "status: " << output["status"].as<std::string>() << "\n";
  return exitCode;
}
#endif
