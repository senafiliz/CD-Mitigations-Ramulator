#include <map>
#include <vector>

#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram_controller/scheduler.h"

namespace Ramulator {

class FRFCFS : public IScheduler, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IScheduler, FRFCFS, "FRFCFS", "FRFCFS DRAM Scheduler.")
  private:
    IDRAM* m_dram;

  public:
    void init() override { };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_dram = cast_parent<IDRAMController>()->m_dram;
    };

    ReqBuffer::iterator compare(ReqBuffer::iterator req1, ReqBuffer::iterator req2) override {
      bool ready1 = m_dram->check_ready(req1->command, req1->addr_vec);
      bool ready2 = m_dram->check_ready(req2->command, req2->addr_vec);

      if (ready1 ^ ready2) {
        if (ready1) {
          return req1;
        } else {
          return req2;
        }
      }

      // Fallback to FCFS
      if (req1->arrive <= req2->arrive) {
        return req1;
      } else {
        return req2;
      } 
    }

    ReqBuffer::iterator get_best_request(ReqBuffer& buffer) override {
      return get_best_request(buffer, nullptr);
    }

    ReqBuffer::iterator get_best_request(ReqBuffer& buffer, const ReqFilter& filter) override {
      if (buffer.size() == 0) {
        return buffer.end();
      }

      for (auto& req : buffer) {
        req.command = m_dram->get_preq_command(req.final_command, req.addr_vec);
      }

      auto candidate = buffer.end();
      for (auto next = buffer.begin(); next != buffer.end(); next++) {
        if (filter && !filter(*next)) {
          continue;
        }
        candidate = (candidate == buffer.end()) ? next : compare(candidate, next);
      }
      return candidate;
    }
};

// True FR-FCFS that PRIORITIZES row-buffer hits (port of Ramulator 1.0's
// FRFCFS_PriorHit).  The plain FRFCFS above only checks check_ready() (command
// timing) and therefore does NOT prioritize hits — a row miss whose ACT is
// timing-ready looks just as "ready" as a row hit, so among ready requests it
// behaves like FCFS.  Here a request only "wins" the readiness test if it is
// BOTH timing-ready AND a row-buffer hit (check_rowbuffer_hit) — exactly the
// 1.0 condition (is_ready && is_row_hit).
class FRFCFS_PriorHit : public IScheduler, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IScheduler, FRFCFS_PriorHit, "FRFCFS_PriorHit", "True FR-FCFS: prioritizes row-buffer hits, then readiness, then FCFS.")
  private:
    IDRAM* m_dram;
    int m_bankgroup_level = -1;
    int m_bank_level = -1;
    size_t s_num_rowhit_protections = 0;

  public:
    void init() override { };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_dram = cast_parent<IDRAMController>()->m_dram;
      m_bankgroup_level = m_dram->m_levels("bankgroup");
      m_bank_level = m_dram->m_levels("bank");
      register_stat(s_num_rowhit_protections).name("num_rowhit_protections");
    };

    ReqBuffer::iterator compare(ReqBuffer::iterator req1, ReqBuffer::iterator req2) override {
      bool hit1 = m_dram->check_ready(req1->command, req1->addr_vec)
               && m_dram->check_rowbuffer_hit(req1->final_command, req1->addr_vec);
      bool hit2 = m_dram->check_ready(req2->command, req2->addr_vec)
               && m_dram->check_rowbuffer_hit(req2->final_command, req2->addr_vec);

      if (hit1 ^ hit2) {
        return hit1 ? req1 : req2;
      }

      // Fallback to FCFS
      if (req1->arrive <= req2->arrive) {
        return req1;
      } else {
        return req2;
      }
    }

    ReqBuffer::iterator get_best_request(ReqBuffer& buffer) override {
      return get_best_request(buffer, nullptr);
    }

    ReqBuffer::iterator get_best_request(ReqBuffer& buffer, const ReqFilter& filter) override {
      if (buffer.size() == 0) {
        return buffer.end();
      }

      for (auto& req : buffer) {
        req.command = m_dram->get_preq_command(req.final_command, req.addr_vec);
      }

      // Pass 1: prefer the OLDEST request that is a ready ROW HIT.
      auto best_hit = buffer.end();
      for (auto it = buffer.begin(); it != buffer.end(); it++) {
        if (filter && !filter(*it)) {
          continue;
        }
        bool ready_hit = m_dram->check_ready(it->command, it->addr_vec)
                      && m_dram->check_rowbuffer_hit(it->final_command, it->addr_vec);
        if (ready_hit && (best_hit == buffer.end() || it->arrive < best_hit->arrive)) {
          best_hit = it;
        }
      }
      if (best_hit != buffer.end()) {
        return best_hit;
      }

      std::map<AddrVec_t, Clk_t> oldest_hit;
      for (auto it = buffer.begin(); it != buffer.end(); it++) {
        if (m_dram->check_rowbuffer_hit(it->final_command, it->addr_vec)) {
          AddrVec_t bank(it->addr_vec.begin(), it->addr_vec.begin() + m_bank_level + 1);
          auto h = oldest_hit.find(bank);
          if (h == oldest_hit.end() || it->arrive < h->second) {
            oldest_hit[bank] = it->arrive;
          }
        }
      }
      auto would_preempt_rowhit = [&](const Request& req) {
        if (!m_dram->m_command_meta(req.command).is_closing) return false;
        if (req.command == req.final_command) return false;
        if (req.addr_vec[m_bankgroup_level] < 0 || req.addr_vec[m_bank_level] < 0) return false;
        AddrVec_t bank(req.addr_vec.begin(), req.addr_vec.begin() + m_bank_level + 1);
        auto h = oldest_hit.find(bank);
        return h != oldest_hit.end() && h->second <= req.arrive;
      };

      // Pass 2: no schedulable row hit — fall back to plain FRFCFS (ready-first,
      // then FCFS) so a ready miss/conflict is still issued instead of stalling.
      auto candidate = buffer.end();
      for (auto next = buffer.begin(); next != buffer.end(); next++) {
        if (filter && !filter(*next)) {
          continue;
        }
        if (would_preempt_rowhit(*next)) {
          s_num_rowhit_protections++;
          continue;
        }
        if (candidate == buffer.end()) {
          candidate = next;
          continue;
        }
        bool r_cand = m_dram->check_ready(candidate->command, candidate->addr_vec);
        bool r_next = m_dram->check_ready(next->command, next->addr_vec);
        if (r_cand ^ r_next) {
          candidate = r_cand ? candidate : next;
        } else if (next->arrive < candidate->arrive) {
          candidate = next;
        }
      }
      return candidate;
    }
};

class FRFCFS_RowHit : public IScheduler, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IScheduler, FRFCFS_RowHit, "FRFCFS_RowHit", "Ramulator 2.1 FRFCFS-RowHit: FRFCFS that does not let a row-closing PRE preempt an older pending row hit.")
  private:
    IDRAM* m_dram;
    int m_bankgroup_level = -1;
    int m_bank_level = -1;
    size_t s_num_rowhit_protections = 0;

  public:
    void init() override { };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_dram = cast_parent<IDRAMController>()->m_dram;
      m_bankgroup_level = m_dram->m_levels("bankgroup");
      m_bank_level = m_dram->m_levels("bank");
      register_stat(s_num_rowhit_protections).name("num_rowhit_protections");
    };

    ReqBuffer::iterator compare(ReqBuffer::iterator req1, ReqBuffer::iterator req2) override {
      bool ready1 = m_dram->check_ready(req1->command, req1->addr_vec);
      bool ready2 = m_dram->check_ready(req2->command, req2->addr_vec);
      if (ready1 ^ ready2) {
        return ready1 ? req1 : req2;
      }
      return (req1->arrive <= req2->arrive) ? req1 : req2;
    }

    ReqBuffer::iterator get_best_request(ReqBuffer& buffer) override {
      return get_best_request(buffer, nullptr);
    }

    ReqBuffer::iterator get_best_request(ReqBuffer& buffer, const ReqFilter& filter) override {
      if (buffer.size() == 0) {
        return buffer.end();
      }

      std::map<AddrVec_t, Clk_t> oldest_hit;
      for (auto it = buffer.begin(); it != buffer.end(); it++) {
        it->command = m_dram->get_preq_command(it->final_command, it->addr_vec);
        if (m_dram->check_rowbuffer_hit(it->final_command, it->addr_vec)) {
          AddrVec_t bank(it->addr_vec.begin(), it->addr_vec.begin() + m_bank_level + 1);
          auto h = oldest_hit.find(bank);
          if (h == oldest_hit.end() || it->arrive < h->second) {
            oldest_hit[bank] = it->arrive;
          }
        }
      }
      auto would_preempt_rowhit = [&](const Request& req) {
        if (!m_dram->m_command_meta(req.command).is_closing) return false;
        if (req.command == req.final_command) return false;
        if (req.addr_vec[m_bankgroup_level] < 0 || req.addr_vec[m_bank_level] < 0) return false;
        AddrVec_t bank(req.addr_vec.begin(), req.addr_vec.begin() + m_bank_level + 1);
        auto h = oldest_hit.find(bank);
        return h != oldest_hit.end() && h->second <= req.arrive;
      };

      auto candidate = buffer.end();
      bool cand_ready = false;
      for (auto it = buffer.begin(); it != buffer.end(); it++) {
        if (filter && !filter(*it)) {
          continue;
        }
        if (would_preempt_rowhit(*it)) {
          s_num_rowhit_protections++;
          continue;
        }
        if (candidate == buffer.end()) {
          candidate = it;
          cand_ready = m_dram->check_ready(it->command, it->addr_vec);
          continue;
        }
        bool it_ready = m_dram->check_ready(it->command, it->addr_vec);
        if (cand_ready != it_ready) {
          if (it_ready) {
            candidate = it;
            cand_ready = true;
          }
        } else if (it->arrive < candidate->arrive) {
          candidate = it;
        }
      }
      return candidate;
    }
};

}       // namespace Ramulator