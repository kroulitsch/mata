/** @file
 * @brief Methods for Hybrid Shared-Forest BDDs.
 */

#include <functional>
#include <ostream>
#include <string>
#include <utility>
#include <vector>

#include "../bdd/bdd-internal.hh"
#include "mata/bdd-hybrid/bdd-hybrid.hh"
#include "mata/utils/assert.hh"

using mata::Symbol;
using mata::bdd::internal::position_of;

namespace mata::bdd_hybrid {

const std::string TYPE_BDD_HYBRID = "BDD-HYBRID";

BddForest*& active_forest() {
	static BddForest* forest = nullptr;
	return forest;
}

Node operator~(const Node f) {
	return active_forest()->apply_not(f);
}

Node operator&(const Node f, const Node g) {
	return active_forest()->apply(BoolOp::And, f, g);
}

Node operator|(const Node f, const Node g) {
	return active_forest()->apply(BoolOp::Or, f, g);
}

Node operator^(const Node f, const Node g) {
	return active_forest()->apply(BoolOp::Xor, f, g);
}

Node operator-(const Node f, const Node g) {
	return active_forest()->apply(BoolOp::Diff, f, g);
}

Node& operator&=(Node& f, const Node g) {
	f = f & g;
	return f;
}

Node& operator|=(Node& f, const Node g) {
	f = f | g;
	return f;
}

Node& operator^=(Node& f, const Node g) {
	f = f ^ g;
	return f;
}

Node& operator-=(Node& f, const Node g) {
	f = f - g;
	return f;
}

void BddForest::init_terminals_() {
	false_node_ = storage_.add_state_with_level(Level{0});
	true_node_  = storage_.add_state_with_level(Level{0});
	storage_.final.insert(true_node_);

	low_child_  = {false_node_, true_node_};
	high_child_ = {false_node_, true_node_};
}

BddForest::BddForest(const size_t num_vars)
	: num_vars_(num_vars), storage_(num_vars + 1) {
	MATA_ASSERT(num_vars > 0, "BddForest: number of variables must be greater than 0.");
	init_terminals_();
}

bool BddForest::is_valid() const {
	const size_t num_of_states = storage_.num_of_states();
	const size_t num_of_levels = storage_.num_of_levels();
	if (num_of_levels != num_vars_ + 1 || storage_.levels.size() < num_of_states) {
		return false;
	}
	if (storage_.levels[false_node_] != 0 || storage_.levels[true_node_] != 0) {
		return false;
	}

	for (State state = 0; state < num_of_states; ++state) {
		const Level source_level = storage_.levels[state];
		if (source_level >= num_of_levels) {
			return false;
		}
		if (is_terminal(state)) {
			continue;
		}
		if (source_level == 0) {
			return false;
		}

		for (const mata::SymbolPost& symbol_post : storage_.delta[state]) {
			if (symbol_post.symbol != ZERO && symbol_post.symbol != ONE) {
				return false;
			}
			if (symbol_post.num_of_targets() != 1) {
				return false;
			}
			for (const State target : symbol_post.targets) {
				if (position_of(storage_.levels[target], num_of_levels) <= source_level) {
					return false;
				}
			}
		}
	}
	return true;
}

Node BddForest::mk(const size_t var, const Node low, const Node high) {
	MATA_ASSERT(var < num_vars_, "BddForest::mk: variable index is out of range.");
	if (low == high) {
		return low;
	}

	const Level lvl = static_cast<Level>(var + 1);
	MATA_ASSERT(
		position_of(storage_.levels[low], storage_.num_of_levels()) > lvl &&
		position_of(storage_.levels[high], storage_.num_of_levels()) > lvl,
		"BddForest::mk: child level violates strict variable ordering."
	);

	const NodeKey key{lvl, low, high};
	const auto it = unique_table_.find(key);
	if (it != unique_table_.end()) {
		return it->second;
	}

	const Node created = storage_.add_state_with_level(lvl);
	storage_.delta.add(created, ZERO, low);
	storage_.delta.add(created, ONE, high);

	if (created >= low_child_.size()) {
		low_child_.resize(created + 1, false_node_);
		high_child_.resize(created + 1, false_node_);
	}
	low_child_[created]  = low;
	high_child_[created] = high;

	unique_table_.emplace(key, created);
	return created;
}

Node BddForest::ithvar(const size_t var, const bool polarity) {
	return polarity ? mk(var, false_node_, true_node_) : mk(var, true_node_, false_node_);
}

Node BddForest::apply_not(const Node u) {
	if (u == false_node_) {
		return true_node_;
	}
	if (u == true_node_) {
		return false_node_;
	}

	const auto it = not_cache_.find(u);
	if (it != not_cache_.end()) {
		return it->second;
	}

	const Node res = mk(var_of(u), apply_not(low(u)), apply_not(high(u)));
	not_cache_.emplace(u, res);
	return res;
}

Node BddForest::eval_terminal_(const BoolOp op, const Node u, const Node v) const noexcept {
	switch (op) {
		case BoolOp::And:
			if (u == false_node_ || v == false_node_) return false_node_;
			if (u == true_node_) return v;
			if (v == true_node_) return u;
			if (u == v) return u;
			return INVALID_STATE;
		case BoolOp::Or:
			if (u == true_node_ || v == true_node_) return true_node_;
			if (u == false_node_) return v;
			if (v == false_node_) return u;
			if (u == v) return u;
			return INVALID_STATE;
		case BoolOp::Xor:
			if (u == v) return false_node_;
			if (u == false_node_) return v;
			if (v == false_node_) return u;
			return INVALID_STATE;
		case BoolOp::Diff:
			if (u == false_node_ || v == true_node_ || u == v) return false_node_;
			if (v == false_node_) return u;
			return INVALID_STATE;
		case BoolOp::Imp:
			if (u == false_node_ || v == true_node_ || u == v) return true_node_;
			if (u == true_node_) return v;
			return INVALID_STATE;
		case BoolOp::Xnor:
			if (u == v) return true_node_;
			return INVALID_STATE;
	}
	return INVALID_STATE;
}

Node BddForest::apply(const BoolOp op, const Node u, const Node v) {
	const Node term = eval_terminal_(op, u, v);
	if (term != INVALID_STATE) {
		return term;
	}

	Node lhs = u;
	Node rhs = v;
	if ((op == BoolOp::And || op == BoolOp::Or || op == BoolOp::Xor || op == BoolOp::Xnor) && lhs > rhs) {
		std::swap(lhs, rhs);
	}

	const OpKey key{op, lhs, rhs};
	const auto it = apply_cache_.find(key);
	if (it != apply_cache_.end()) {
		return it->second;
	}

	const Level lu = level_of(lhs);
	const Level lv = level_of(rhs);
	const Level top_lvl = (lu != 0 && (lv == 0 || lu < lv)) ? lu : lv;

	const Node u_low  = (lu == top_lvl) ? low(lhs)  : lhs;
	const Node u_high = (lu == top_lvl) ? high(lhs) : lhs;
	const Node v_low  = (lv == top_lvl) ? low(rhs)  : rhs;
	const Node v_high = (lv == top_lvl) ? high(rhs) : rhs;

	const Node res_low  = apply(op, u_low, v_low);
	const Node res_high = apply(op, u_high, v_high);
	const Node res = mk(static_cast<size_t>(top_lvl) - 1, res_low, res_high);

	apply_cache_.emplace(key, res);
	return res;
}

Node BddForest::ite(const Node f, const Node g, const Node h) {
	if (f == true_node_) return g;
	if (f == false_node_) return h;
	if (g == h) return g;
	if (g == true_node_ && h == false_node_) return f;
	if (g == false_node_ && h == true_node_) return apply_not(f);

	return apply(BoolOp::Or, apply(BoolOp::And, f, g), apply(BoolOp::And, apply_not(f), h));
}

Node BddForest::exists(const Node u, const size_t var) {
	std::unordered_map<State, Node> cache;
	std::function<Node(Node)> rec = [&](const Node cur) -> Node {
		if (is_terminal(cur)) {
			return cur;
		}
		const size_t cur_var = var_of(cur);
		if (cur_var > var) {
			return cur;
		}
		if (cur_var == var) {
			return apply(BoolOp::Or, low(cur), high(cur));
		}
		const auto it = cache.find(cur);
		if (it != cache.end()) {
			return it->second;
		}
		const Node res = mk(cur_var, rec(low(cur)), rec(high(cur)));
		cache.emplace(cur, res);
		return res;
	};
	return rec(u);
}

Node BddForest::exists(const Node u, const std::function<bool(size_t)>& pred) {
	std::unordered_map<State, Node> cache;
	std::function<Node(Node)> rec = [&](const Node cur) -> Node {
		if (is_terminal(cur)) {
			return cur;
		}
		const auto it = cache.find(cur);
		if (it != cache.end()) {
			return it->second;
		}
		const size_t cur_var = var_of(cur);
		const Node l = rec(low(cur));
		const Node h = rec(high(cur));
		const Node res = pred(cur_var) ? apply(BoolOp::Or, l, h) : mk(cur_var, l, h);
		cache.emplace(cur, res);
		return res;
	};
	return rec(u);
}

size_t BddForest::subgraph_nodecount(const Node root) const {
	std::vector<bool> visited(storage_.num_of_states(), false);
	std::vector<Node> stack{root};
	visited[root] = true;
	size_t count = 0;

	while (!stack.empty()) {
		const Node cur = stack.back();
		stack.pop_back();
		++count;
		if (!is_terminal(cur)) {
			const Node l = low_child_[cur];
			const Node h = high_child_[cur];
			if (!visited[l]) {
				visited[l] = true;
				stack.push_back(l);
			}
			if (!visited[h]) {
				visited[h] = true;
				stack.push_back(h);
			}
		}
	}
	return count;
}

mata::bdd::Bdd BddForest::export_bdd(const Node root) const {
	mata::bdd::Bdd out(num_of_levels());
	if (root == false_node_) {
		const State init = out.add_state_with_level(Level{0});
		out.initial.insert(init);
		return out;
	}

	std::vector<State> remap(storage_.num_of_states(), INVALID_STATE);
	std::vector<Node> stack{root};
	remap[root] = out.add_state_with_level(level_of(root));

	while (!stack.empty()) {
		const Node cur = stack.back();
		stack.pop_back();
		const State mapped_cur = remap[cur];

		if (cur == true_node_) {
			out.final.insert(mapped_cur);
			continue;
		}
		if (cur == false_node_) {
			continue;
		}

		for (const auto& [sym, dst] : {std::make_pair(ZERO, low_child_[cur]), std::make_pair(ONE, high_child_[cur])}) {
			if (dst == false_node_) {
				continue;
			}
			if (remap[dst] == INVALID_STATE) {
				remap[dst] = out.add_state_with_level(level_of(dst));
				stack.push_back(dst);
			}
			out.delta.add(mapped_cur, sym, remap[dst]);
		}
	}

	const State init = out.add_state_with_level(Level{0});
	out.initial.insert(init);
	if (root == true_node_) {
		out.final.insert(remap[true_node_]);
	}
	out.delta.add(init, ZERO, remap[root]);
	out.delta.add(init, ONE, remap[root]);
	out.trim();
	return out;
}

mata::nft::Nft BddForest::to_nft(const Node root) const {
	return export_bdd(root).to_nft();
}

std::string BddForest::print_to_dot(const Node root) const {
	return export_bdd(root).print_to_dot();
}

void BddForest::print_to_dot(const Node root, std::ostream& output) const {
	export_bdd(root).print_to_dot(output);
}

void BddForest::clear() {
	storage_.clear();
	unique_table_.clear();
	apply_cache_.clear();
	not_cache_.clear();
	init_terminals_();
}

} // namespace mata::bdd_hybrid