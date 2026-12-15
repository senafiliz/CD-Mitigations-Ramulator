#include <vector>
#include <string>
#include <cstdio>
#include <cstdint>
#include <algorithm>

#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram_controller/plugin.h"
#include "dram_controller/impl/pluginutil/device_config.h"
#include "dram_controller/impl/plugin/prac.h"

#include "frontend/frontend.h"

namespace Ramulator {

class CDCBT : public IControllerPlugin, public Implementation {
    RAMULATOR_REGISTER_IMPLEMENTATION(IControllerPlugin, CDCBT, "CDCBT",
        "CD-CBT: adaptive subarray counter tree for ColumnDisturb (ALERT + RFMab, Chronus back-off).")

    private:
        IDRAM* m_dram = nullptr;
        DeviceConfig m_cfg;
        IPRAC* m_prac = nullptr;
        IFrontEnd* m_frontend = nullptr;

        int m_row_level = -1;
        int m_RFMab_id = -1;

        // ---- parameters ----
        int m_n_cd = -1;                 // ColumnDisturb threshold N_CD
        int m_M = -1;                    // counter entries per bank (decisions 11, 16)
        int m_S = -1;                    // rows per SA
        int m_bundle = 7;                // rows refreshed per RFM
        int m_m = 1;                     // trigger = m * drain (decision 3): 1 = ColumnKeeper form, 2 = SALT-C form
        int m_max_leaf_sa = 0;           // 0 = single root over the whole bank (decision 7)
        int m_abo_act_ns = 180;          // ALERT -> first RFM
        int m_reset_period_us = 32000;   // tree reset period = tREFW (decision 5)
        int m_chronus_max_rounds = 100000;
        bool m_is_debug = false;

        // ---- derived in setup ----
        int m_num_sa = -1;
        int m_root_level = -1;           // a leaf of level L covers 2^L SAs
        int m_alert_acts = -1;           // ACTs that fit in the ALERT window
        int m_allowance = -1;            // alert_acts + 2*bundle: how far a counter may pass its trigger
        int m_budget = -1;
        std::vector<int> m_R, m_drain, m_trigger;   // per level
        int m_abo_cycles = -1;
        Clk_t m_reset_cycles = 0;

        // ---- tree state ----
        // One counter entry (decision 17: valid 1 + start 7 + level 3 + counter 8 + pointer 15 + critical 1 = 35 bits).
        // No "clean" flag is needed (decision 14): a leaf only gets an RFM while it cannot split,
        // and with no merges inside a window it stays unsplittable until the reset.
        struct Entry {
            bool valid = false;
            int start = 0;               // first SA of the leaf
            int level = 0;               // leaf covers 2^level SAs
            int counter = 0;
            int ptr = 0;                 // next 7-row bundle, 0 .. R_level - 1
            bool critical = false;       // at/above trigger, cannot split, waiting for an RFM
        };
        struct Bank {
            std::vector<Entry> e;        // M entries
            std::vector<int> sa2e;       // SA -> entry. Simulation shortcut: finds the same leaf as the
                                         // masked-equality search (decision 20), so results do not depend on it.
            int used = 0;                // valid entries; a free one exists iff used < M
            int num_critical = 0;        // this bank's OR gate
            int rr = 0;                  // round-robin index: entry that got the last RFM (decision 6)
        };
        std::vector<Bank> m_banks;
        int m_total_critical = 0;        // critical leaves over all banks (the OR gate of decision 6)
        int m_last_critical_bank = -1;   // reported with the ALERT

        Clk_t m_clk = 0;
        Clk_t m_window_start = 0;
        bool m_warmup = false;

        bool m_shadow_wait = false;      // warmup: ALERT window running
        Clk_t m_shadow_start = 0;

        // current Chronus recovery (for the recovery stats)
        uint64_t m_rec_rfms = 0;
        int m_rec_max_level = -1;
        bool m_abo_was_active = false;
        bool m_excess_warned = false;

        // ---- stats (C4). Events are counted after warmup only. ----
        uint64_t s_alerts = 0;
        uint64_t s_rfm_commands = 0;
        uint64_t s_rfm_critical = 0;
        uint64_t s_rfm_opportunistic = 0;
        uint64_t s_rfm_unused = 0;
        uint64_t s_row_refreshes = 0;
        uint64_t s_splits = 0;
        uint64_t s_exhaustions = 0;             // bank-windows in which all M entries got used
        uint64_t s_exhaustion_offset_sum = 0;   // cycles from window start to exhaustion, summed
        uint64_t s_recoveries = 0;
        uint64_t s_recovery_rfm_sum = 0;
        uint64_t s_recovery_rfm_max = 0;
        int s_recovery_max_leaf_sa = 0;         // largest leaf served in the longest recovery
        int s_max_excess = 0;                   // max (counter - trigger) of a critical leaf; proof: <= allowance
        uint64_t s_excess_violations = 0;
        uint64_t s_windows = 0;
        std::vector<uint64_t> s_rfm_critical_lvl;   // critical RFMs by target leaf size
        std::vector<uint64_t> s_leaves_now_lvl;     // current leaves by size, all banks
        std::vector<uint64_t> s_window_leaves_lvl;  // leaves by size at each window end, summed over bank-windows

    public:
        void init() override {
            m_n_cd = param<int>("n_cd").desc("ColumnDisturb threshold N_CD").required();
            m_M = param<int>("num_counters").desc("Counter entries per bank (M)").required();
            m_S = param<int>("subarray_size").desc("Rows per subarray").default_val(1024);
            m_bundle = param<int>("bundle").desc("Rows refreshed per RFM").default_val(7);
            m_m = param<int>("m").desc("trigger = m * drain (1: ColumnKeeper form, 2: SALT-C form)").default_val(1);
            m_max_leaf_sa = param<int>("max_leaf_sa").desc("Largest leaf in SAs (power of 2); 0 = whole bank").default_val(0);
            m_abo_act_ns = param<int>("abo_act_ns").default_val(180);
            m_reset_period_us = param<int>("reset_period_us").desc("Tree reset period (tREFW)").default_val(32000);
            m_chronus_max_rounds = param<int>("chronus_max_rounds").desc("Warmup cap on RFM rounds per shadow back-off").default_val(100000);
            m_is_debug = param<bool>("debug").default_val(false);
        }

        void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
            m_ctrl = cast_parent<IDRAMController>();
            m_dram = m_ctrl->m_dram;
            m_cfg.set_device(m_ctrl);
            m_frontend = frontend;

            m_row_level = m_dram->m_levels("row");
            m_RFMab_id = m_dram->m_commands("RFMab");

            // (a) Geometry. Leaves are aligned powers of 2, so the bank must be one too.
            int rows_per_bank = m_dram->get_level_size("row");
            m_num_sa = rows_per_bank / m_S;
            if (m_num_sa * m_S != rows_per_bank || !is_pow2(m_num_sa))
                throw ConfigurationError("[CDCBT] rows per bank ({}) must be a power-of-2 multiple of subarray_size ({})", rows_per_bank, m_S);
            if (m_max_leaf_sa == 0) m_max_leaf_sa = m_num_sa;
            if (!is_pow2(m_max_leaf_sa) || m_max_leaf_sa > m_num_sa)
                throw ConfigurationError("[CDCBT] max_leaf_sa must be a power of 2 <= {}, got {}", m_num_sa, m_max_leaf_sa);
            m_root_level = log2i(m_max_leaf_sa);
            int roots = m_num_sa / m_max_leaf_sa;
            if (m_M < roots)
                throw ConfigurationError("[CDCBT] num_counters ({}) < number of roots ({} = {} SA / max_leaf_sa {})", m_M, roots, m_num_sa, m_max_leaf_sa);
            if (m_m < 1)
                throw ConfigurationError("[CDCBT] m must be >= 1, got {}", m_m);

            // (b) Chronus back-off (decision 12): RFMs continue while any leaf is critical.
            for (auto* plugin : m_ctrl->m_plugins) {
                if (auto* p = dynamic_cast<IPRAC*>(plugin)) { m_prac = p; break; }
            }
            if (!m_prac || dynamic_cast<Implementation*>(m_prac)->get_name() != "Chronus")
                throw ConfigurationError("[CDCBT] requires the Chronus plugin (placed after CDCBT) for ALERT/RFM back-off.");
            m_prac->set_pending_work_fn([this]() -> bool { return m_total_critical > 0; });

            // (c) Thresholds (decision 3).
            //   budget    = N_CD - 2S - (alert_acts + 2*bundle + (bundle-1))
            //   drain_L   = floor(budget / (R_L + m - 1)),  R_L = ceil(S * 2^L / bundle)
            //   trigger_L = split_L = m * drain_L
            float tck_ns = (float)m_dram->m_timing_vals("tCK_ps") / 1000.0f;
            float trc_ns = m_dram->m_timing_vals("nRC") * tck_ns;
            m_abo_cycles = (int)(m_abo_act_ns / tck_ns);
            m_alert_acts = (int)(m_abo_act_ns / trc_ns);
            m_allowance = m_alert_acts + 2 * m_bundle;
            m_budget = m_n_cd - 2 * m_S - (m_allowance + (m_bundle - 1));
            if (m_budget <= 0)
                throw ConfigurationError("[CDCBT] budget N_CD - 2S - {} = {} <= 0 for N_CD = {}", m_allowance + m_bundle - 1, m_budget, m_n_cd);
            m_R.resize(m_root_level + 1);
            m_drain.resize(m_root_level + 1);
            m_trigger.resize(m_root_level + 1);
            for (int L = 0; L <= m_root_level; L++) {
                long rows = (long)m_S << L;
                m_R[L] = (int)((rows + m_bundle - 1) / m_bundle);
                m_drain[L] = m_budget / (m_R[L] + m_m - 1);
                m_trigger[L] = m_m * m_drain[L];
            }
            m_reset_cycles = (Clk_t)((double)m_reset_period_us * 1000.0 / tck_ns);

            s_rfm_critical_lvl.assign(m_root_level + 1, 0);
            s_leaves_now_lvl.assign(m_root_level + 1, 0);
            s_window_leaves_lvl.assign(m_root_level + 1, 0);

            m_banks.resize(m_cfg.m_num_banks);
            for (int b = 0; b < m_cfg.m_num_banks; b++) reset_bank(b);

            print_level_table();

            register_stat(s_alerts).name("cdcbt_alerts");
            register_stat(s_rfm_commands).name("cdcbt_rfm_commands");
            register_stat(s_rfm_critical).name("cdcbt_rfm_critical");
            register_stat(s_rfm_opportunistic).name("cdcbt_rfm_opportunistic");
            register_stat(s_rfm_unused).name("cdcbt_rfm_unused");
            register_stat(s_row_refreshes).name("cdcbt_row_refreshes");
            register_stat(s_splits).name("cdcbt_splits");
            register_stat(s_exhaustions).name("cdcbt_counter_exhaustions");
            register_stat(s_exhaustion_offset_sum).name("cdcbt_exhaustion_offset_cycles_sum");
            register_stat(s_recoveries).name("cdcbt_recoveries");
            register_stat(s_recovery_rfm_sum).name("cdcbt_recovery_rfms_sum");
            register_stat(s_recovery_rfm_max).name("cdcbt_recovery_rfms_max");
            register_stat(s_recovery_max_leaf_sa).name("cdcbt_longest_recovery_max_leaf_sa");
            register_stat(s_max_excess).name("cdcbt_max_excess_over_trigger");
            register_stat(s_excess_violations).name("cdcbt_excess_violations");
            register_stat(s_windows).name("cdcbt_windows");
            for (int L = 0; L <= m_root_level; L++) {
                int k = 1 << L;
                register_stat(s_rfm_critical_lvl[L]).name(fmt::format("cdcbt_rfm_critical_leaf{}sa", k));
                register_stat(s_leaves_now_lvl[L]).name(fmt::format("cdcbt_leaves_now_{}sa", k));
                register_stat(s_window_leaves_lvl[L]).name(fmt::format("cdcbt_window_end_leaves_{}sa", k));
            }
        }

        void update(bool request_found, ReqBuffer::iterator& req_it) override {
            m_clk++;
            m_warmup = m_frontend && !m_frontend->is_warmup_done();

            if (m_clk - m_window_start >= m_reset_cycles) reset_window();

            // Warmup: Chronus asserts no real ALERT, so the back-off is emulated in the shadow
            // (same as SALT-C and ColumnKeeper-D in this repo).
            if (!m_warmup) m_shadow_wait = false;
            else if (m_shadow_wait && m_clk >= m_shadow_start) shadow_recovery();

            // A recovery ends when Chronus leaves the back-off (read from its state, so that one
            // recovery with RFMabs to several ranks is counted once).
            bool abo_active = m_prac->is_abo_active();
            if (m_abo_was_active && !abo_active && !m_warmup) end_recovery();
            m_abo_was_active = abo_active;

            if (request_found) process(*req_it);

            if (m_total_critical > 0) {
                if (m_warmup) {
                    if (!m_shadow_wait) {
                        m_shadow_wait = true;
                        m_shadow_start = m_clk + m_abo_cycles;
                    }
                } else if (!m_prac->is_abo_active()) {
                    // Checked every cycle, not only when a bit turns on: a leaf left critical at the
                    // end of warmup must still raise an ALERT.
                    s_alerts++;
                    m_prac->set_abo_needed(true, IPRAC::ABOTrigger::SALTC, m_last_critical_bank);
                    if (m_is_debug) std::printf("[CDCBT] ALERT clk=%lu bank=%d\n", (unsigned long)m_clk, m_last_critical_bank);
                }
            }
        }

        // Stats are zeroed at the end of warmup. The live leaf histogram is state, not an event
        // count, so it is rebuilt from the tree afterwards (same pattern as silver_bullet.cpp).
        void reset_stats() override {
            Implementation::reset_stats();
            for (auto& bk : m_banks)
                for (auto& x : bk.e) if (x.valid) s_leaves_now_lvl[x.level]++;
            m_rec_rfms = 0;
            m_rec_max_level = -1;
        }

    private:
        static bool is_pow2(int x) { return x > 0 && (x & (x - 1)) == 0; }
        static int log2i(int x) { int l = 0; while ((1 << l) < x) l++; return l; }

        // Usability rule (thresholds page, "Livelock"): during a Chronus recovery an RFM must
        // lower its target's counter despite its own +bundle and the neighbor feed.
        // k >= 2: drain >= 2*bundle + 1 (= 15); k = 1 feeds both neighbors: drain >= 3*bundle + 1 (= 22).
        int safe_min_drain(int L) const {
            return L == 0 ? 3 * m_bundle + 1 : 2 * m_bundle + 1;
        }

        void print_level_table() const {
            static bool printed = false;   // once per run, not once per channel
            if (printed) return;
            printed = true;
            std::printf("[CDCBT] N_CD=%d S=%d bundle=%d m=%d M=%d max_leaf_sa=%d%s\n",
                        m_n_cd, m_S, m_bundle, m_m, m_M, m_max_leaf_sa,
                        m_max_leaf_sa == m_num_sa ? " (default: single root)" : "");
            std::printf("[CDCBT] budget = N_CD - 2S - (alert %d + neighbor feed %d + same bundle %d) = %d\n",
                        m_alert_acts, 2 * m_bundle, m_bundle - 1, m_budget);
            std::printf("[CDCBT] %8s %8s %8s %8s %6s\n", "leaf_SA", "R_k", "drain", "trigger", "safe");
            int largest_safe = 0;
            bool any_zero = false;
            for (int L = 0; L <= m_root_level; L++) {
                bool safe = m_drain[L] >= safe_min_drain(L);
                if (safe) largest_safe = 1 << L;
                if (m_drain[L] == 0) any_zero = true;
                std::printf("[CDCBT] %8d %8d %8d %8d %6s\n", 1 << L, m_R[L], m_drain[L], m_trigger[L], safe ? "yes" : "no");
            }
            int max_counter = m_trigger[0] + m_allowance;
            std::printf("[CDCBT] largest safe leaf = %d SA; counter field needs %d bits (max %d)\n",
                        largest_safe, log2i(max_counter + 1), max_counter);
            if (m_drain[m_root_level] < safe_min_drain(m_root_level)) {
                if (m_max_leaf_sa == m_num_sa)
                    std::printf("[CDCBT] note: root (%d SA) is above the safe size; lockup possible if counters run out (accepted, decision 7)\n", m_max_leaf_sa);
                else
                    std::printf("[CDCBT] WARNING: max_leaf_sa = %d is above the safe size (%d SA)\n", m_max_leaf_sa, largest_safe);
            }
            if (any_zero)
                std::printf("[CDCBT] WARNING: some leaf sizes have drain 0: they split on their first ACT; if one cannot split, RFMs cannot drain it\n");
        }

        // ---------------- tree ----------------

        // Start of a window: 128 / max_leaf_sa roots (one 128-SA root by default, decision 7),
        // all counters and pointers 0, no critical leaf.
        void reset_bank(int b) {
            Bank& bk = m_banks[b];
            for (auto& x : bk.e) if (x.valid) s_leaves_now_lvl[x.level]--;
            bk.e.assign(m_M, Entry());
            bk.sa2e.assign(m_num_sa, -1);
            int roots = m_num_sa >> m_root_level;
            for (int i = 0; i < roots; i++) {
                Entry& x = bk.e[i];
                x.valid = true;
                x.start = i << m_root_level;
                x.level = m_root_level;
                for (int s = x.start; s < x.start + (1 << m_root_level); s++) bk.sa2e[s] = i;
                s_leaves_now_lvl[m_root_level]++;
            }
            bk.used = roots;
            m_total_critical -= bk.num_critical;
            bk.num_critical = 0;
            bk.rr = m_M - 1;             // the first search starts at entry 0
        }

        // Every tREFW (decision 5). The window-boundary problem is deliberately not handled here.
        void reset_window() {
            if (!m_warmup) {
                s_windows++;
                for (auto& bk : m_banks)
                    for (auto& x : bk.e) if (x.valid) s_window_leaves_lvl[x.level]++;
            }
            for (int b = 0; b < m_cfg.m_num_banks; b++) reset_bank(b);
            m_window_start = m_clk;
            if (m_is_debug) std::printf("[CDCBT] RESET clk=%lu\n", (unsigned long)m_clk);
        }

        bool splittable(const Bank& bk, const Entry& x) const {
            return x.level > 0 && bk.used < m_M;
        }

        // Rule B (decision 1): an activation of a row in SA t damages t-1, t, t+1, so every leaf
        // holding one of them counts it, once. Ranges are clipped at the bank edge (decision 19).
        void count_sa(int b, int t, std::vector<int>& touched) {
            Bank& bk = m_banks[b];
            int seen[3];
            int n = 0;
            for (int s = t - 1; s <= t + 1; s++) {
                if (s < 0 || s >= m_num_sa) continue;
                int i = bk.sa2e[s];
                bool dup = false;
                for (int k = 0; k < n; k++) dup |= (seen[k] == i);
                if (dup) continue;
                seen[n++] = i;
                bk.e[i].counter++;
                touched.push_back(i);
            }
        }

        // Split entry i in two (decision 8). The left half stays in entry i, the right half takes
        // the first free entry. Both children inherit the counter losslessly: the leaf is clean
        // (decision 14), so it carries no unpaid debt D. Children's pointers start at their first row.
        int split(int b, int i) {
            Bank& bk = m_banks[b];
            int j = 0;
            while (bk.e[j].valid) j++;
            Entry& p = bk.e[i];
            int L = p.level - 1;
            int half = 1 << L;
            Entry& c = bk.e[j];
            c.valid = true;
            c.start = p.start + half;
            c.level = L;
            c.counter = p.counter;
            c.ptr = 0;
            c.critical = false;
            p.level = L;
            p.ptr = 0;
            for (int s = c.start; s < c.start + half; s++) bk.sa2e[s] = j;
            bk.used++;
            s_leaves_now_lvl[L + 1]--;
            s_leaves_now_lvl[L] += 2;
            if (!m_warmup) {
                s_splits++;
                if (bk.used == m_M) {
                    s_exhaustions++;
                    s_exhaustion_offset_sum += m_clk - m_window_start;
                }
            }
            if (m_is_debug)
                std::printf("[CDCBT] SPLIT bank=%d [%d,%d) -> e%d [%d,%d) + e%d [%d,%d) counter=%d used=%d/%d\n",
                            b, p.start, p.start + 2 * half, i, p.start, p.start + half, j, c.start, c.start + half,
                            c.counter, bk.used, m_M);
            return j;
        }

        void set_critical(int b, int i, bool crit) {
            Bank& bk = m_banks[b];
            Entry& x = bk.e[i];
            if (x.critical == crit) return;
            x.critical = crit;
            int d = crit ? 1 : -1;
            bk.num_critical += d;
            m_total_critical += d;
            if (crit) m_last_critical_bank = b;
        }

        // Re-evaluate the entries whose counters changed: at the trigger, split if a free entry
        // exists (decision 8), otherwise set the critical bit (decision 6); below it, clear the bit.
        // Children go back on the list: a child may already be at its own trigger.
        void check(int b, std::vector<int>& work) {
            Bank& bk = m_banks[b];
            while (!work.empty()) {
                int i = work.back();
                work.pop_back();
                Entry& x = bk.e[i];
                if (!x.valid) continue;
                bool at = x.counter >= m_trigger[x.level];
                if (at && splittable(bk, x)) {
                    int j = split(b, i);
                    work.push_back(i);
                    work.push_back(j);
                    continue;
                }
                set_critical(b, i, at);
                if (at) check_excess(b, x);
            }
        }

        // The proof assumes a critical counter never passes trigger + allowance (17): ALERT window
        // ACTs + neighbor feed. This also sizes the counter field (decision 17). Measured, not assumed.
        void check_excess(int b, const Entry& x) {
            int excess = x.counter - m_trigger[x.level];
            if (excess > s_max_excess) s_max_excess = excess;
            if (excess <= m_allowance) return;
            s_excess_violations++;
            if (!m_excess_warned) {
                m_excess_warned = true;
                std::printf("[CDCBT] WARNING: counter passed trigger + %d (proof allowance): bank=%d leaf=[%d,%d) counter=%d trigger=%d clk=%lu\n",
                            m_allowance, b, x.start, x.start + (1 << x.level), x.counter, m_trigger[x.level], (unsigned long)m_clk);
            }
        }

        // ---------------- commands ----------------

        // ACT: count by rule B and decide. RFMab: one RFM slot in every bank of the rank.
        // REF is ignored on purpose (decision 9: no REF drain; periodic refresh is covered by 2S in the budget).
        void process(Request& req) {
            if (m_dram->m_command_meta(req.command).is_opening &&
                m_dram->m_command_scopes(req.command) == m_row_level) {
                int b = m_cfg.get_flat_bank_id(req);
                int sa = req.addr_vec[m_row_level] / m_S;
                std::vector<int> touched;
                count_sa(b, sa, touched);
                if (m_is_debug) {
                    std::printf("[CDCBT] ACT bank=%d sa=%d", b, sa);
                    for (int i : touched) std::printf(" e%d=%d", i, m_banks[b].e[i].counter);
                    std::printf("\n");
                }
                check(b, touched);
            }
            else if (req.command == m_RFMab_id) {
                int bpr = m_cfg.m_num_banks_per_rank;
                int rank = req.addr_vec[m_cfg.m_rank_level];
                for (int k = 0; k < bpr; k++) rfm_bank(rank * bpr + k);
                if (!m_warmup) {
                    s_rfm_commands++;
                    m_rec_rfms++;
                }
            }
        }

        void end_recovery() {
            s_recoveries++;
            s_recovery_rfm_sum += m_rec_rfms;
            if (m_rec_rfms > s_recovery_rfm_max) {
                s_recovery_rfm_max = m_rec_rfms;
                s_recovery_max_leaf_sa = m_rec_max_level >= 0 ? (1 << m_rec_max_level) : 0;
            }
            m_rec_rfms = 0;
            m_rec_max_level = -1;
        }

        // Priority encoder (decision 6): the first matching entry after rr, wrapping around.
        //   critical mask:      critical bit set
        //   opportunistic mask: cannot split and counter > 0 (decision 15)
        int find_next(const Bank& bk, bool critical_mask) const {
            for (int n = 1; n <= m_M; n++) {
                int i = (bk.rr + n) % m_M;
                const Entry& x = bk.e[i];
                if (!x.valid) continue;
                if (critical_mask ? x.critical
                                  : (!splittable(bk, x) && x.counter > 0)) return i;
            }
            return -1;
        }

        // One RFM slot in bank b: the next critical leaf round-robin; if none, an opportunistic RFM.
        void rfm_bank(int b) {
            Bank& bk = m_banks[b];
            bool critical = true;
            int i = find_next(bk, true);
            if (i < 0) {
                critical = false;
                i = find_next(bk, false);
            }
            if (i < 0) {                 // nothing to do: the slot is unused
                if (!m_warmup) s_rfm_unused++;
                return;
            }

            Entry& x = bk.e[i];
            int L = x.level;
            long rows = (long)m_S << L;
            int c0 = x.counter;

            // Subtract drain. Clamping at 0 subtracts less, so the proof's D only gets smaller.
            x.counter = std::max(0, x.counter - m_drain[L]);

            // The bundle's own refreshes are activations too (decision 13), counted by rule B:
            // +1 per row to this leaf, and to the neighbor leaf when the row is in an edge SA.
            std::vector<int> touched;
            long r0 = (long)x.ptr * m_bundle;
            long r1 = std::min(r0 + m_bundle, rows);
            for (long r = r0; r < r1; r++) count_sa(b, x.start + (int)(r / m_S), touched);
            x.ptr = (x.ptr + 1) % m_R[L];
            bk.rr = i;

            if (!m_warmup) {
                s_row_refreshes += (uint64_t)(r1 - r0);
                if (critical) {
                    s_rfm_critical++;
                    s_rfm_critical_lvl[L]++;
                    if (L > m_rec_max_level) m_rec_max_level = L;
                } else {
                    s_rfm_opportunistic++;
                }
            }

            if (m_is_debug)
                std::printf("[CDCBT] RFM bank=%d %s e%d [%d,%d) rows %ld-%ld counter %d->%d\n",
                            b, critical ? "crit" : "opp", i, x.start, x.start + (1 << L), r0, r1 - 1, c0, x.counter);

            touched.push_back(i);
            std::sort(touched.begin(), touched.end());
            touched.erase(std::unique(touched.begin(), touched.end()), touched.end());
            check(b, touched);
        }

        // Warmup only: what Chronus would do, at no time cost: RFM rounds until nothing is critical.
        void shadow_recovery() {
            for (int round = 0; round < m_chronus_max_rounds && m_total_critical > 0; round++)
                for (int b = 0; b < m_cfg.m_num_banks; b++) rfm_bank(b);
            m_shadow_wait = false;
            if (m_is_debug) std::printf("[CDCBT] SHADOW-RECOVERY clk=%lu critical_left=%d\n", (unsigned long)m_clk, m_total_critical);
        }
};

}   // namespace Ramulator
