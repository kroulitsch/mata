#ifndef MATA_BDD_BUILDER
#define MATA_BDD_BUILDER

#include "mata/nfa/bdd/common.hh"
#include "mata/nfa/bdd/tables.hh"

namespace mata::nfa {

    struct Builder {
        static constexpr State fin = FIN;
        int n;
        Nfa out;
        std::vector<int> lv;

        explicit Builder(int n_) : n(n_) {
            g_computed.clear(); g_mux.clear(); g_unique.clear();
            out.add_state();
            out.final.insert(FIN);
            lv.push_back(n);
        }

        int lvl(State s) const { return s == MAX_STATE ? n : lv[s]; }

        State mk(State lo, State hi, int d) {
            if (lo == hi) return lo;
            const uint32_t ka = static_cast<uint32_t>(lo + 1), kb = static_cast<uint32_t>(hi + 1), kc = static_cast<uint32_t>(d);
            State cached;
            if (g_unique.find(ka, kb, kc, cached)) return cached;

            const State s = out.add_state();
            lv.push_back(d);
            auto& sp = out.delta.mutable_state_post(s);
            const Symbol s0 = edge_sym(0, lvl(lo)), s1 = edge_sym(1, lvl(hi));
            if (lo != MAX_STATE && hi != MAX_STATE) {
                if (s0 < s1) { sp.push_back({s0, lo}); sp.push_back({s1, hi}); }
                else         { sp.push_back({s1, hi}); sp.push_back({s0, lo}); }
            } else if (lo != MAX_STATE) sp.push_back({s0, lo});
            else                        sp.push_back({s1, hi});
            g_unique.insert(ka, kb, kc, s);
            return s;
        }

        Nfa finish(State root) {
            if (root == MAX_STATE) return Nfa();
            State init = root;
            const int l = lvl(root);
            if (l > 0) {
                init = out.add_state();
                lv.push_back(0);
                auto& sp = out.delta.mutable_state_post(init);
                sp.push_back({edge_sym(0, l), root});
                sp.push_back({edge_sym(1, l), root});
            }
            out.initial.insert(init);
            return std::move(out);
        }
    };
};
#endif