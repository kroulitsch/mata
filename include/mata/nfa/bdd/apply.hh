#ifndef MATA_BDD_APPLY
#define MATA_BDD_APPLY

#include "mata/nfa/bdd/builder.hh"

namespace mata::nfa {

    enum class Op { AND, OR, XOR, DIFF, IMP, XNOR };

    template <Op OP>
    constexpr bool truth(bool a, bool b) {
        if constexpr (OP == Op::AND) return a && b;
        else if constexpr (OP == Op::OR) return a || b;
        else if constexpr (OP == Op::XOR) return a != b;
        else if constexpr (OP == Op::DIFF) return a && !b;
        else if constexpr (OP == Op::IMP) return !a || b;
        else return a == b;
    }

    template <Op OP>
    struct Applier : Builder {
        const Nfa& f;
        const Nfa& g;
        static constexpr bool Z00 = truth<OP>(false, false);
        static constexpr bool Z01 = truth<OP>(false, true);
        static constexpr bool Z10 = truth<OP>(true, false);

        Applier(const Nfa& f_, const Nfa& g_) : Builder(nfa_varcount), f(f_), g(g_) {}

        State rec(State a, int la, State b, int lb) {
            if (la == n && lb == n) return truth<OP>(a == FIN, b == FIN) ? fin : MAX_STATE;

            if (a == MAX_STATE) { if constexpr (Z00 == Z01) return Z00 ? fin : MAX_STATE; }
            else if (b == MAX_STATE) { if constexpr (Z00 == Z10) return Z00 ? fin : MAX_STATE; }

            const uint64_t key = pair_key(a, b);
            if (const State* c = g_computed.find(key)) return *c;

            const int m = std::min(la, lb);
            const Succ A = expand(f, a, la, m), B = expand(g, b, lb, m);
            const State res = mk(rec(A.lo, A.llo, B.lo, B.llo), rec(A.hi, A.lhi, B.hi, B.lhi), m);
            g_computed.insert(key, res);
            return res;
        }

        State mux(State a, int la, State b, int lb, int l) {
            if (a == MAX_STATE && b == MAX_STATE) return MAX_STATE;
            const uint64_t key = pair_key(a, b);
            if (const State* c = g_mux.find(key)) return *c;

            const int m = std::min(la, lb);
            State res;
            if (m > l) {
                res = mk(rec(MAX_STATE, n, b, lb), rec(a, la, MAX_STATE, n), l);
            } else {
                const Succ A = expand(f, a, la, m), B = expand(g, b, lb, m);
                if (m == l) res = mk(rec(MAX_STATE, n, B.lo, B.llo), rec(A.hi, A.lhi, MAX_STATE, n), l);
                else        res = mk(mux(A.lo, A.llo, B.lo, B.llo, l), mux(A.hi, A.lhi, B.hi, B.lhi, l), m);
            }
            g_mux.insert(key, res);
            return res;
        }
    };

    template <Op OP>
    inline Nfa run_apply(const Nfa& l, const Nfa& r) {
        ++productcount;
        Timer t(time_product_ns);
        const H a = root_of(l), b = root_of(r);
        Applier<OP> ap(l, r);
        return ap.finish(ap.rec(a.s, a.l, b.s, b.l));
    }

    inline Nfa operator&(const Nfa& a, const Nfa& b) { return (is_bot(a) || is_bot(b)) ? Nfa() : run_apply<Op::AND>(a, b); }
    inline Nfa operator|(const Nfa& a, const Nfa& b) { return is_bot(a) ? b : is_bot(b) ? a : run_apply<Op::OR>(a, b); }
    inline Nfa operator-(const Nfa& a, const Nfa& b) { return is_bot(a) ? Nfa() : is_bot(b) ? a : run_apply<Op::DIFF>(a, b); }
    inline Nfa operator^(const Nfa& a, const Nfa& b) { return is_bot(a) ? b : is_bot(b) ? a : run_apply<Op::XOR>(a, b); }
    inline Nfa operator~(const Nfa& f) { return nfa_top ^ f; }
    inline Nfa imp(const Nfa& a, const Nfa& b) { return run_apply<Op::IMP>(a, b); }
    inline Nfa xnor(const Nfa& a, const Nfa& b) { return run_apply<Op::XNOR>(a, b); }
    inline Nfa& operator&=(Nfa& a, const Nfa& b) { return a = a & b; }
    inline Nfa& operator|=(Nfa& a, const Nfa& b) { return a = a | b; }

    inline bool operator==(const Nfa& l, const Nfa& r) {
        const H ha = root_of(l), hb = root_of(r);
        if (ha.s == MAX_STATE || hb.s == MAX_STATE) return ha.s == hb.s;
        if (ha.l != hb.l) return false;

        g_computed.clear();
        std::vector<std::pair<State, State>> st{{ha.s, hb.s}};
        g_computed.insert(pair_key(ha.s, hb.s), 0);
        auto visit = [&](State a, State b) {
            bool seen;
            g_computed.lookup(pair_key(a, b), seen);
            if (!seen) st.emplace_back(a, b);
        };
        while (!st.empty()) {
            const auto [a, b] = st.back();
            st.pop_back();
            if ((a == FIN) != (b == FIN)) return false;
            if (a == FIN) continue;
            const Succ A = get_succs(l, a), B = get_succs(r, b);
            if ((A.lo == MAX_STATE) != (B.lo == MAX_STATE) || (A.hi == MAX_STATE) != (B.hi == MAX_STATE)) return false;
            if (A.lo != MAX_STATE) { if (A.llo != B.llo) return false; visit(A.lo, B.lo); }
            if (A.hi != MAX_STATE) { if (A.lhi != B.lhi) return false; visit(A.hi, B.hi); }
        }
        return true;
    }
    inline bool operator!=(const Nfa& a, const Nfa& b) { return !(a == b); }

};
#endif