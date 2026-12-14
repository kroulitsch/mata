/** @file
 * @brief Hybrid Shared-Forest BDD built on top of @c mata::bdd structures.
 */

#ifndef MATA_BDD_HYBRID_HH_
#define MATA_BDD_HYBRID_HH_

#include <cstdint>
#include <functional>
#include <ostream>
#include <string>
#include <unordered_map>
#include <vector>

#include "mata/bdd/bdd.hh"
#include "mata/bdd/delta.hh"
#include "mata/bdd/types.hh"
#include "mata/nft/nft.hh"

namespace mata::bdd_hybrid {

using State  = mata::bdd::State;
using Level  = mata::bdd::Level;
using Levels = mata::bdd::Levels;
using Delta  = mata::bdd::Delta;
using Symbol = mata::Symbol;

constexpr Symbol ZERO = mata::bdd::ZERO;
constexpr Symbol ONE  = mata::bdd::ONE;

extern const std::string TYPE_BDD_HYBRID;

/**
 * @brief Lightweight handle to a node in @c BddForest.
 *
 * Wrapped in a struct so boolean operators (~, &, |, ^, -) can be overloaded in C++.
 */
struct Node {
	State id{0};

	constexpr Node() = default;
	constexpr Node(State state_id) noexcept : id(state_id) {}
	constexpr operator State() const noexcept { return id; }
};

struct NodeKey {
	Level level;
	State low;
	State high;

	bool operator==(const NodeKey& other) const noexcept {
		return level == other.level && low == other.low && high == other.high;
	}
};

struct NodeKeyHash {
	size_t operator()(const NodeKey& k) const noexcept {
		uint64_t h = static_cast<uint64_t>(k.level) * 1099511628211ULL;
		h ^= static_cast<uint64_t>(k.low)  + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
		h ^= static_cast<uint64_t>(k.high) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
		return static_cast<size_t>(h);
	}
};

enum class BoolOp : uint8_t {
	And,
	Or,
	Xor,
	Diff,
	Imp,
	Xnor
};

struct OpKey {
	BoolOp op;
	State lhs;
	State rhs;

	bool operator==(const OpKey& other) const noexcept {
		return op == other.op && lhs == other.lhs && rhs == other.rhs;
	}
};

struct OpKeyHash {
	size_t operator()(const OpKey& k) const noexcept {
		uint64_t h = static_cast<uint64_t>(k.op) * 14695981039346656037ULL;
		h ^= static_cast<uint64_t>(k.lhs) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
		h ^= static_cast<uint64_t>(k.rhs) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
		return static_cast<size_t>(h);
	}
};

class BddForest {
  public:
	using Node = mata::bdd_hybrid::Node;

  private:
	size_t num_vars_;
	mata::bdd::Bdd storage_;

	Node false_node_{0};
	Node true_node_{0};

	std::vector<Node> low_child_{};
	std::vector<Node> high_child_{};

	std::unordered_map<NodeKey, Node, NodeKeyHash> unique_table_{};
	std::unordered_map<OpKey, Node, OpKeyHash> apply_cache_{};
	std::unordered_map<State, Node> not_cache_{};

  public:
	explicit BddForest(size_t num_vars = 1);

	BddForest(const BddForest&) = default;
	BddForest(BddForest&&) noexcept = default;
	BddForest& operator=(const BddForest&) = default;
	BddForest& operator=(BddForest&&) noexcept = default;

	size_t num_of_vars() const noexcept { return num_vars_; }
	size_t num_of_levels() const noexcept { return storage_.num_of_levels(); }
	size_t num_of_nodes() const noexcept { return storage_.num_of_states(); }

	Node false_node() const noexcept { return false_node_; }
	Node true_node() const noexcept { return true_node_; }

	bool is_terminal(Node u) const noexcept { return u == false_node_ || u == true_node_; }

	Level level_of(Node u) const noexcept { return storage_.levels[u]; }
	size_t var_of(Node u) const noexcept { return static_cast<size_t>(storage_.levels[u]) - 1; }

	Node low(Node u) const noexcept { return low_child_[u]; }
	Node high(Node u) const noexcept { return high_child_[u]; }

	const mata::bdd::Bdd& raw_bdd() const noexcept { return storage_; }

	bool is_valid() const;

	Node mk(size_t var, Node low, Node high);
	Node ithvar(size_t var, bool polarity = true);

	Node apply_not(Node u);
	Node apply(BoolOp op, Node u, Node v);
	Node ite(Node f, Node g, Node h);

	Node exists(Node u, size_t var);
	Node exists(Node u, const std::function<bool(size_t)>& pred);

	size_t subgraph_nodecount(Node root) const;

	mata::bdd::Bdd export_bdd(Node root) const;
	mata::nft::Nft to_nft(Node root) const;

	std::string print_to_dot(Node root) const;
	void print_to_dot(Node root, std::ostream& output) const;

	void clear();

  private:
	static constexpr State INVALID_STATE = static_cast<State>(-1);

	void init_terminals_();
	Node eval_terminal_(BoolOp op, Node u, Node v) const noexcept;
};

BddForest*& active_forest();

Node operator~(Node f);
Node operator&(Node f, Node g);
Node operator|(Node f, Node g);
Node operator^(Node f, Node g);
Node operator-(Node f, Node g);

Node& operator&=(Node& f, Node g);
Node& operator|=(Node& f, Node g);
Node& operator^=(Node& f, Node g);
Node& operator-=(Node& f, Node g);

} // namespace mata::bdd_hybrid

namespace std {
template <>
struct hash<mata::bdd_hybrid::Node> {
	size_t operator()(mata::bdd_hybrid::Node n) const noexcept {
		return std::hash<mata::bdd::State>{}(n.id);
	}
};
} // namespace std

#endif // MATA_BDD_HYBRID_HH_