#ifndef MATA_BDD_PLAIN
#define MATA_BDD_PLAIN

#include "mata/nfa/bdd/common.hh"

namespace mata::nfa {

    inline Nfa to_plain_nfa(const Nfa& f) {
        const H r = root_of(f);
        if (r.s == MAX_STATE) return Nfa();
        std::vector<int> lev;
        std::vector<State> order;
        layout(f, r, lev, order);

        Nfa P;
        std::vector<State> map(f.num_of_states(), MAX_STATE);
        for (State s : order) {
            map[s] = P.add_state();
            if (s == FIN) P.final.insert(map[s]);
        }

        std::unordered_map<uint64_t, State> chain;
        std::function<State(State, int)> reach = [&](State t, int from) -> State {
            if (from == lev[t]) return map[t];
            const uint64_t key = (static_cast<uint64_t>(t) << 32) | static_cast<uint32_t>(from);
            if (auto it = chain.find(key); it != chain.end()) return it->second;
            const State next = reach(t, from + 1);
            const State c = P.add_state();
            P.delta.add(c, 0, next);
            P.delta.add(c, 1, next);
            return chain.emplace(key, c).first->second;
        };

        for (State s : order) {
            if (s == FIN) continue;
            for (const auto& sp : f.delta[s])
                for (State t : sp.targets)
                    P.delta.add(map[s], static_cast<Symbol>(sp.symbol & 1), reach(t, lev[s] + 1));
        }
        P.initial.insert(reach(r.s, 0));
        return P;
    }
};
#endif