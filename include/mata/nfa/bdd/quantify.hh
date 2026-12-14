#ifndef MATA_BDD_QUANTIFY
#define MATA_BDD_QUANTIFY

#include "mata/nfa/nfa.hh"
#include "mata/nfa/bdd/builder.hh"

namespace mata::nfa {

    struct ExistsOp : Builder {
        const Nfa& f;
        const std::vector<char>& q;
        std::unordered_map<std::vector<uint64_t>, State, VecHash> memo;

        ExistsOp(const Nfa& f_, const std::vector<char>& q_) : Builder(nfa_varcount), f(f_), q(q_) {}

        static uint64_t pack(State s, int l) { return (static_cast<uint64_t>(l) << 32) | to32(s); }

        State rec(std::vector<uint64_t>& S) {
            const int m = static_cast<int>(S[0] >> 32);
            if (m >= n) return fin;
            if (auto it = memo.find(S); it != memo.end()) return it->second;

            std::vector<uint64_t> L, Hi;
            for (uint64_t e : S) {
                if (static_cast<int>(e >> 32) == m) {
                    const Succ r = get_succs(f, from32(static_cast<uint32_t>(e)));
                    if (r.lo != MAX_STATE) L.push_back(pack(r.lo, r.llo));
                    if (r.hi != MAX_STATE) Hi.push_back(pack(r.hi, r.lhi));
                } else { L.push_back(e); Hi.push_back(e); }
            }

            State res;
            if (q[m]) {
                L.insert(L.end(), Hi.begin(), Hi.end());
                sort_unique(L);
                res = L.empty() ? MAX_STATE : rec(L);
            } else {
                sort_unique(L); sort_unique(Hi);
                const State c0 = L.empty() ? MAX_STATE : rec(L);
                const State c1 = Hi.empty() ? MAX_STATE : rec(Hi);
                res = mk(c0, c1, m);
            }
            memo.emplace(S, res);
            return res;
        }
    };

    struct P {
        uint32_t a, b;
        int32_t la, lb;
        bool operator<(const P& o) const {
            if (a != o.a) return a < o.a;
            if (b != o.b) return b < o.b;
            if (la != o.la) return la < o.la;
            return lb < o.lb;
        }
        bool operator==(const P& o) const { return a == o.a && b == o.b && la == o.la && lb == o.lb; }
    };

    struct PVecHash {
        size_t operator()(const std::vector<P>& v) const noexcept {
            uint64_t h = 0x9e3779b97f4a7c15ULL ^ v.size();
            for (const P& p : v)
                h ^= hash_uint64_fast((static_cast<uint64_t>(p.a) << 32) | p.b) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
            return static_cast<size_t>(h);
        }
    };

    struct RelProd : Builder {
        const Nfa& A;
        const Nfa& B;
        const bool next;
        std::unordered_map<std::vector<P>, State, PVecHash> memo;

        RelProd(const Nfa& a, const Nfa& b, bool next_) : Builder(nfa_varcount), A(a), B(b), next(next_) {}

        int effA(int l) const { return std::min(l + (next ? 0 : 1), n); }

        State rec(std::vector<P>& S) {
            int m = n;
            for (const P& p : S) m = std::min(m, std::min(p.la, p.lb));

            if (m >= n) {
                for (const P& p : S) {
                    if (from32(p.b) != FIN) continue;
                    if (from32(p.a) == FIN) return fin;
                    if (!next) {
                        const Succ r = get_succs(A, from32(p.a));
                        if (r.lo == FIN || r.hi == FIN) return fin;
                    }
                }
                return MAX_STATE;
            }
            if (auto it = memo.find(S); it != memo.end()) return it->second;

            std::vector<P> S0, S1;
            for (const P& p : S) {
                if (std::min(p.la, p.lb) > m) { S0.push_back(p); S1.push_back(p); continue; }

                State fl, fh, gl, gh;
                int lfl, lfh, lgl, lgh;
                if (p.la == m) { const Succ x = get_succs(A, from32(p.a)); fl = x.lo; fh = x.hi; lfl = effA(x.llo); lfh = effA(x.lhi); }
                else           { fl = fh = from32(p.a); lfl = lfh = p.la; }
                if (p.lb == m) { const Succ y = get_succs(B, from32(p.b)); gl = y.lo; gh = y.hi; lgl = y.llo; lgh = y.lhi; }
                else           { gl = gh = from32(p.b); lgl = lgh = p.lb; }
                if (fl != MAX_STATE && gl != MAX_STATE) S0.push_back(P{to32(fl), to32(gl), lfl, lgl});
                if (fh != MAX_STATE && gh != MAX_STATE) S1.push_back(P{to32(fh), to32(gh), lfh, lgh});
            }

            const bool quant = next ? (m % 2 == 0) : (m % 2 == 1);
            State res;
            if (quant) {
                S0.insert(S0.end(), S1.begin(), S1.end());
                sort_unique(S0);
                res = S0.empty() ? MAX_STATE : rec(S0);
            } else {
                sort_unique(S0); sort_unique(S1);
                const State c0 = S0.empty() ? MAX_STATE : rec(S0);
                const State c1 = S1.empty() ? MAX_STATE : rec(S1);
                res = mk(c0, c1, next ? m - 1 : m);
            }
            memo.emplace(S, res);
            return res;
        }
    };
};
#endif