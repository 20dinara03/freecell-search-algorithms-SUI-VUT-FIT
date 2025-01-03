#include "search-strategies.h"
#include "memusage.h"  // For memory usage tracking
#include <queue>
#include <stack>
#include <unordered_set>
#include <map>
#include <unordered_map>
#include <tuple>
#include <functional>

const size_t MEMORY_LIMIT = 50000000;  // 50 MB limit

namespace std {
    template<> struct hash<SearchState> {
        size_t operator()(const SearchState &state) const {
            return std::hash<const void*>()(&state);
        }
    };
}



bool operator==(const SearchState &a, const SearchState &b) {
    return a.state_ == b.state_;
}

// Breadth-First Search (BFS) implementation
std::vector<SearchAction> BreadthFirstSearch::solve(const SearchState &init_state) {
	std::queue<std::pair<SearchState, std::vector<SearchAction>>> frontier;
    std::unordered_set<SearchState> explored;

    frontier.push({init_state, {}});

    while (!frontier.empty()) {
        auto [state, path] = frontier.front();
        frontier.pop();

        // Early exit if memory usage exceeds the limit
        if (getCurrentRSS() > MEMORY_LIMIT) {
            return {};
        }

        // Check for goal state immediately after dequeuing
        if (state.isFinal()) {
            return path;
        }

        if (explored.count(state)) {
            continue;
        }

        explored.insert(state);

        // Expand to next states
        for (const auto &action : state.actions()) {
            SearchState next_state = state;
            next_state.execute(action);
            auto new_path = path;
            new_path.push_back(action);
            frontier.push({next_state, new_path});
        }
    }

    return {};  // Return empty if no solution is found
}

// Depth-First Search (DFS) with depth limit
std::vector<SearchAction> DepthFirstSearch::solve(const SearchState &init_state) {
	std::stack<std::pair<SearchState, std::vector<SearchAction>>> frontier;

    frontier.push({init_state, {}});

    while (!frontier.empty()) {
        auto [state, path] = frontier.top();
        frontier.pop();

        // Early exit if memory usage exceeds the limit
        if (getCurrentRSS() > MEMORY_LIMIT) {
            return {};
        }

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
            SearchState next_state = state;
            next_state.execute(action);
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


    std::unordered_map<SearchState, double> cost_so_far;
    std::unordered_set<SearchState> explored;

    // Start with the initial state with priority 0
    frontier.push({0, init_state, {}});
    cost_so_far[init_state] = 0;

    while (!frontier.empty()) {
        auto [_, state, path] = frontier.top();
        frontier.pop();

        // Early exit if memory usage exceeds the limit
        if (getCurrentRSS() > MEMORY_LIMIT) {
            return {};
        }

        // Check for goal state
        if (state.isFinal()) {
            return path;
        }

        // Mark the state as explored
        explored.insert(state);

        // Expand to next states
        for (const auto &action : state.actions()) {
            SearchState next_state = state;
            next_state.execute(action);
            double new_cost = cost_so_far[state] + 1;
            
            // Calculate heuristic
            double heuristic_value = compute_heuristic(next_state, *heuristic_);
            
            // Update cost if not visited or new path is cheaper
            if (!cost_so_far.count(next_state) || new_cost < cost_so_far[next_state]) {
                cost_so_far[next_state] = new_cost;
                double priority = new_cost + heuristic_value;

                auto new_entry = std::make_tuple(priority, next_state, path);
                std::get<2>(new_entry).push_back(action);  // Add action to the path
                frontier.push(new_entry);
            }
        }
    }

    return {};  // Return empty if no solution is found
}
