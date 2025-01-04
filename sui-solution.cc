#include "search-strategies.h"
#include "memusage.h"
#include <queue>
#include <set>
#include <algorithm>

bool operator==(const SearchState &a, const SearchState &b) {
    return a.state_ == b.state_;
}

struct StateBFS {
    std::shared_ptr<SearchState> state;
    std::shared_ptr<StateBFS> parent;
    std::shared_ptr<SearchAction> action;
};

std::vector<SearchAction> BreadthFirstSearch::solve(const SearchState &init_state) {
	std::queue<std::shared_ptr<StateBFS>> frontier;
    std::set<SearchState> explored;

	auto init_state_ptr = std::make_shared<SearchState>(init_state);
	frontier.push(std::make_shared<StateBFS>(StateBFS{init_state_ptr, nullptr, nullptr}));

    while (!frontier.empty()) {
		if (getCurrentRSS() > mem_limit_ - 50 * 1024 * 1024) {
			return {};
		}

		auto current = frontier.front();
		frontier.pop();
		auto state = current->state;

        if (state->isFinal()) {
			std::vector<SearchAction> solution;
            auto node = current;
            while (node->parent) {
                solution.push_back(*node->action);
                node = node->parent;
            }
            std::reverse(solution.begin(), solution.end());
            return solution;
        }

		if (explored.find(*state) != explored.end()) {
			continue;
		}

        explored.insert(*state);

        for (const auto &action : state->actions()) {
			auto next_state = std::make_shared<SearchState>(action.execute(*state));
			frontier.push(std::make_shared<StateBFS>(StateBFS{next_state, current, std::make_shared<SearchAction>(action)}));
        }
    }

    return {};
}

std::vector<SearchAction> DepthFirstSearch::solve(const SearchState &init_state) {
	return {};
}

double StudentHeuristic::distanceLowerBound(const GameState &state) const {
    return 0;
}

std::vector<SearchAction> AStarSearch::solve(const SearchState &init_state) {
	return {};
}
