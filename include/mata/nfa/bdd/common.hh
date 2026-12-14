#ifndef MATA_BDD_COMMON
#define MATA_BDD_COMMON

#include <mata/nfa/nfa.hh>

namespace mata::nfa {

inline uint64_t time_product_ns = 0;
inline uint64_t time_reduced_ns = 0;

#ifndef MATA_SAVE_ENABLE
#define MATA_SAVE_ENABLE true
#endif
constexpr bool SAVE_ENABLE = MATA_SAVE_ENABLE;

struct Timer {
    uint64_t& acc;
    std::chrono::high_resolution_clock::time_point start = std::chrono::high_resolution_clock::now();
    explicit Timer(uint64_t& a) : acc(a) {}
    ~Timer() {
        acc += std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::high_resolution_clock::now() - start).count();
    }
};

    inline int nfa_varcount = 0;
    inline Nfa nfa_top;
    inline int productcount = 0;
    inline constexpr State MAX_STATE = std::numeric_limits<State>::max();
    inline constexpr State FIN = 0;

    inline uint32_t to32(State s) { return static_cast<uint32_t>(s); }
    inline State from32(uint32_t v) { return v == UINT32_MAX ? MAX_STATE : static_cast<State>(v); }
    inline uint64_t pair_key(State a, State b) { return (static_cast<uint64_t>(to32(a)) << 32) | to32(b); }

    inline uint64_t hash_uint64_fast(uint64_t x) {
        x ^= x >> 30; x *= 0xbf58476d1ce4e5b9ULL;
        x ^= x >> 27; x *= 0x94d049bb133111ebULL;
        x ^= x >> 31;
        return x;
    }

    struct VecHash {
        size_t operator()(const std::vector<uint64_t>& v) const noexcept {
            uint64_t h = 0x9e3779b97f4a7c15ULL ^ v.size();
            for (uint64_t x : v) h ^= hash_uint64_fast(x) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
            return static_cast<size_t>(h);
        }
    };

    template <class T>
    inline void sort_unique(std::vector<T>& v) {
        std::sort(v.begin(), v.end());
        v.erase(std::unique(v.begin(), v.end()), v.end());
    }

    inline Symbol edge_sym(int bit, int tgt_level) {
        return (static_cast<Symbol>(tgt_level) << 1) | static_cast<Symbol>(bit);
    }

    struct Succ {
        State lo = MAX_STATE, hi = MAX_STATE;
        int llo = nfa_varcount, lhi = nfa_varcount;
    };

    inline Succ get_succs(const Nfa& f, State s) {
        Succ r;
        if (s == MAX_STATE) return r;
        for (const auto& sp : f.delta[s]) {
            const State t = *sp.targets.begin();
            const int lt = static_cast<int>(sp.symbol >> 1);
            if (sp.symbol & 1) { r.hi = t; r.lhi = lt; }
            else               { r.lo = t; r.llo = lt; }
        }
        return r;
    }

    inline Succ expand(const Nfa& f, State s, int ls, int m) {
        if (ls == m) return get_succs(f, s);
        Succ r;
        r.lo = r.hi = s;
        r.llo = r.lhi = ls;
        return r;
    }

    struct H { State s; int l; };

    inline bool is_bot(const Nfa& f) { return f.initial.empty(); }

    inline H root_of(const Nfa& f) {
        if (is_bot(f)) return {MAX_STATE, nfa_varcount};
        const State s = *f.initial.begin();
        if (s == FIN) return {s, nfa_varcount};
        const Succ r = get_succs(f, s);
        if (r.lo != MAX_STATE && r.lo == r.hi) return {r.lo, r.llo};
        return {s, 0};
    }

    inline void layout(const Nfa& f, const H& r, std::vector<int>& lev, std::vector<State>& order) {
        const size_t N = f.num_of_states();
        lev.assign(N, -1);
        for (size_t s = 1; s < N; ++s)
            for (const auto& sp : f.delta[s])
                for (State t : sp.targets) lev[t] = static_cast<int>(sp.symbol >> 1);
        lev[r.s] = r.l;
        order.clear();
        for (size_t s = 0; s < N; ++s) if (lev[s] >= 0) order.push_back(s);
        std::sort(order.begin(), order.end(), [&](State a, State b) { return lev[a] > lev[b]; });
    }
};
#endif