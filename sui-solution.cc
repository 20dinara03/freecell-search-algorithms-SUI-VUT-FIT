#include "search-strategies.h"
#include "memusage.h"  // For memory usage tracking
#include <queue>
#include <stack>
#include <set>
#include <map>
#include <unordered_map>
#include <algorithm>
#include <sstream>

#define MEM_LIMIT_RESERVE 50 * 1000 * 1000

// bool operator==(const SearchState &a, const SearchState &b) {
//   return a.state_ == b.state_;
// }

// Create integer hash from SearchState
size_t hash(const SearchState &state) {
    std::stringstream state_stream;
    state_stream << state;
    std::string state_str = state_stream.str();
    return std::hash<std::string>{}(state_str);
}

struct ParentNode {
  std::shared_ptr<ParentNode> parent;
  std::shared_ptr<SearchAction> action;
};

std::vector<SearchAction> BreadthFirstSearch::solve(const SearchState &init_state) {
  std::queue<std::pair<SearchState, std::shared_ptr<ParentNode>>> frontier;
  std::set<size_t> explored;
  size_t state_hash;

  ParentNode init_parent = {nullptr, nullptr};
  frontier.push({init_state, std::make_shared<ParentNode>(init_parent)});

  while (!frontier.empty()) {
    auto [current_state, parent] = frontier.front();
    frontier.pop();
    state_hash = hash(current_state);

    // Check if first state is final
    if (current_state.isFinal()) {
      return {};
    }

    // Add first state to explored list
    explored.insert(state_hash);

    for (const auto& action : current_state.actions()) {
      if (getCurrentRSS() > mem_limit_ - MEM_LIMIT_RESERVE) {
        return {};
      }

      SearchState next_state = action.execute(current_state);
      state_hash = hash(next_state);

      if (next_state.isFinal()) {
        // Construct path of actions to final state
        std::vector<SearchAction> solution;
        solution.push_back(action);

        auto tmp = parent;
        while (tmp->parent) {
          solution.push_back(*(tmp->action));
          tmp = tmp->parent;
        }

        std::reverse(solution.begin(), solution.end());
        return solution;
      }

      // Check if next state is not explored
      if (explored.find(state_hash) != explored.end()) {
        continue;
      }

      // Add state to explored and queue
      explored.insert(state_hash);
      std::shared_ptr<SearchAction> action_ptr = std::make_shared<SearchAction>(action);
      ParentNode next_parent = {parent, action_ptr};
      frontier.push({next_state, std::make_shared<ParentNode>(next_parent)});
    }
  }

  return {};
}


// Depth-First Search (DFS) with depth limit
std::vector<SearchAction> DepthFirstSearch::solve(const SearchState &init_state) {
	std::stack<std::pair<SearchState, std::vector<SearchAction>>> frontier;

  frontier.push({init_state, {}});

  while (!frontier.empty()) {
    auto [state, path] = frontier.top();
    frontier.pop();

    // Return if goal state is reached
    if (state.isFinal()) {
      return path;
    }

    // Depth limit check
    if (path.size() >= static_cast<size_t>(depth_limit_)) {
      continue;
    }

    // Expand to next states
    for (const auto &action : state.actions()) {
        // Early exit if memory usage exceeds the limit
        if (getCurrentRSS() > mem_limit_ - MEM_LIMIT_RESERVE) {
          return {};
        }

        SearchState next_state = action.execute(state);  
        auto new_path = path;
        new_path.push_back(action);
        frontier.push({next_state, new_path});
    }
  }

  return {};  // Return empty if no solution is found
}

// Heuristic to calculate lower bound on the distance
// This method is left unchanged as per the project instructions
double StudentHeuristic::distanceLowerBound(const GameState &state) const {
  int not_home = 0;

  for (const auto &stack : state.stacks) {
    for (const auto &card : stack.storage()) {
      if (!cardIsHome(state, card)) {
        not_home++;
      }
    }
  }

  return static_cast<double>(not_home);
}

struct SearchActionComparator {
  bool operator()(const std::tuple<double, SearchState, std::vector<SearchAction>>& a,
                  const std::tuple<double, SearchState, std::vector<SearchAction>>& b) const {
    return std::get<0>(a) > std::get<0>(b);  
  }
};

// A* Search implementation
std::vector<SearchAction> AStarSearch::solve(const SearchState &init_state) {
  std::priority_queue<
    std::tuple<double, SearchState, std::vector<SearchAction>>,
    std::vector<std::tuple<double, SearchState, std::vector<SearchAction>>>,
    SearchActionComparator
  > frontier;

  std::map<size_t, double> cost_so_far;
  std::set<size_t> explored;
  size_t state_hash;
  size_t next_state_hash;

  // Start with the initial state with priority 0
  frontier.push({0, init_state, {}});
  state_hash = hash(init_state);
  cost_so_far[state_hash] = 0;

  while (!frontier.empty()) {
    auto [_, state, path] = frontier.top();
    frontier.pop();
    state_hash = hash(state);

    // Check for goal state
    if (state.isFinal()) {
      return path;
    }

    // Mark the state as explored
    explored.insert(state_hash);

    // Expand to next states
    for (const auto &action : state.actions()) {
      // Early exit if memory usage exceeds the limit
      if (getCurrentRSS() > mem_limit_ - MEM_LIMIT_RESERVE) {
        return {};
      }

      SearchState next_state = action.execute(state);
      next_state_hash = hash(next_state);

      double new_cost = cost_so_far[state_hash] + 1;
      
      // Calculate heuristic
      double heuristic_value = compute_heuristic(next_state, *heuristic_);
        

      // Update cost if not visited or new path is cheaper
      if (!cost_so_far.count(next_state_hash) || new_cost < cost_so_far[next_state_hash]) {
        cost_so_far[next_state_hash] = new_cost;
        double priority = new_cost + heuristic_value;

        auto new_entry = std::make_tuple(priority, next_state, path);
        std::get<2>(new_entry).push_back(action);  // Add action to the path
        frontier.push(new_entry);
      }
    }
  }

  return {};  // Return empty if no solution is found
}
