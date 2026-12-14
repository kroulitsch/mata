#ifndef MATA_BDD_TABLES
#define MATA_BDD_TABLES

#include "mata/nfa/nfa.hh"

namespace mata::nfa {

    class FastMap64 {
    public:
        static constexpr uint64_t EMPTY = UINT64_MAX;
        struct Entry { uint64_t key = EMPTY; State val = MAX_STATE; };

        FastMap64() { reserve(1u << 16); }

        void reserve(size_t capacity) {
            size_t cap = 64;
            while (cap < capacity) cap <<= 1;
            table_.assign(cap, Entry{});
            mask_ = cap - 1;
            occupied_.clear();
        }
        void clear() {
            if (table_.size() > (size_t{1} << 22) && occupied_.size() * 64 < table_.size()) { reserve(1u << 16); return; }
            if (occupied_.size() * 4 > table_.size()) std::fill(table_.begin(), table_.end(), Entry{});
            else for (uint32_t i : occupied_) table_[i].key = EMPTY;
            occupied_.clear();
        }
        const State* find(uint64_t key) const {
            size_t i = hash_uint64_fast(key) & mask_;
            while (true) {
                if (table_[i].key == EMPTY) return nullptr;
                if (table_[i].key == key) return &table_[i].val;
                i = (i + 1) & mask_;
            }
        }
        State& lookup(uint64_t key, bool& found) {
            if (occupied_.size() * 2 >= table_.size()) grow();
            size_t i = hash_uint64_fast(key) & mask_;
            while (table_[i].key != EMPTY) {
                if (table_[i].key == key) { found = true; return table_[i].val; }
                i = (i + 1) & mask_;
            }
            found = false;
            table_[i] = Entry{key, MAX_STATE};
            occupied_.push_back(static_cast<uint32_t>(i));
            return table_[i].val;
        }
        void insert(uint64_t key, State v) { bool f; lookup(key, f) = v; }

    private:
        void grow() {
            std::vector<Entry> old = std::move(table_);
            reserve(old.size() * 2);
            for (const Entry& e : old) {
                if (e.key == EMPTY) continue;
                size_t i = hash_uint64_fast(e.key) & mask_;
                while (table_[i].key != EMPTY) i = (i + 1) & mask_;
                table_[i] = e;
                occupied_.push_back(static_cast<uint32_t>(i));
            }
        }
        std::vector<Entry> table_;
        std::vector<uint32_t> occupied_;
        size_t mask_ = 0;
    };

    class FastTripleTable {
    public:
        static constexpr uint32_t U = UINT32_MAX;
        struct Entry { uint32_t a = U, b = U, c = U, v = U; };

        FastTripleTable() { reserve(1u << 14); }

        void reserve(size_t capacity) {
            size_t cap = 64;
            while (cap < capacity) cap <<= 1;
            table_.assign(cap, Entry{});
            mask_ = cap - 1;
            occupied_.clear();
        }
        void clear() {
            if (occupied_.size() * 4 > table_.size()) std::fill(table_.begin(), table_.end(), Entry{});
            else for (uint32_t i : occupied_) table_[i] = Entry{};
            occupied_.clear();
        }
        bool find(uint32_t a, uint32_t b, uint32_t c, State& out) const {
            size_t i = h(a, b, c) & mask_;
            while (!empty(table_[i])) {
                const Entry& e = table_[i];
                if (e.a == a && e.b == b && e.c == c) { out = from32(e.v); return true; }
                i = (i + 1) & mask_;
            }
            return false;
        }
        void insert(uint32_t a, uint32_t b, uint32_t c, State v) {
            if (occupied_.size() * 2 >= table_.size()) grow();
            size_t i = h(a, b, c) & mask_;
            while (!empty(table_[i])) i = (i + 1) & mask_;
            table_[i] = Entry{a, b, c, to32(v)};
            occupied_.push_back(static_cast<uint32_t>(i));
        }

    private:
        static bool empty(const Entry& e) { return e.a == U && e.b == U && e.c == U; }
        static uint64_t h(uint32_t a, uint32_t b, uint32_t c) {
            return hash_uint64_fast(((static_cast<uint64_t>(a) << 32) | b) ^ (static_cast<uint64_t>(c) * 0x9E3779B97F4A7C15ULL));
        }
        void grow() {
            std::vector<Entry> old = std::move(table_);
            reserve(old.size() * 2);
            for (const Entry& e : old) {
                if (empty(e)) continue;
                size_t i = h(e.a, e.b, e.c) & mask_;
                while (!empty(table_[i])) i = (i + 1) & mask_;
                table_[i] = e;
                occupied_.push_back(static_cast<uint32_t>(i));
            }
        }
        std::vector<Entry> table_;
        std::vector<uint32_t> occupied_;
        size_t mask_ = 0;
    };

    inline FastMap64 g_computed;
    inline FastMap64 g_mux;
    inline FastTripleTable g_unique;
};
#endif