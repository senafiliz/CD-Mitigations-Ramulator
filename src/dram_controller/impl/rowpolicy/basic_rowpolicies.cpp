#include <vector>

#include "base/base.h"
#include "dram_controller/controller.h"
#include "dram_controller/scheduler.h"
#include "dram_controller/rowpolicy.h"

namespace Ramulator {

class OpenRowPolicy : public IRowPolicy, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IRowPolicy, OpenRowPolicy, "OpenRowPolicy", "Open Row Policy.")
  private:
    
  public:
    void init() override { };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override { };

    void update(bool request_found, ReqBuffer::iterator& req_it) override { 
      // OpenRowPolicy does not need to take any actions
    };


};

class CloseRowPolicy : public IRowPolicy, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IRowPolicy, CloseRowPolicy, "CloseRowPolicy", "Close Row Policy.")
  private:
    IDRAM* m_dram;
    
    int m_PRE_req_id = -1;
    
    int m_cap = -1;
    int m_aqua_copy_read_id =-1;
    int m_aqua_copy_write_id =-1;
    
    int m_rank_level = -1;
    int m_bankgroup_level = -1;
    int m_bank_level = -1;
    int m_row_level = -1;
    int m_num_ranks = -1;
    int m_num_bankgroups = -1;
    int m_num_banks = -1;

    int s_num_close_reqs = 0;

    std::vector<uint64_t> m_col_accesses;

  public:
    void init() override { };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_ctrl = cast_parent<IDRAMController>();
      m_dram = m_ctrl->m_dram;

      m_cap = param<int>("cap").default_val(10000000); // TODO

      // m_rank_level = m_dram->m_levels("pseudochannel");
      m_rank_level = m_dram->m_levels("rank");
      m_bankgroup_level = m_dram->m_levels("bankgroup");
      m_bank_level = m_dram->m_levels("bank");
      m_row_level = m_dram->m_levels("row");

      m_PRE_req_id = m_dram->m_requests("close-row");
      m_aqua_copy_read_id = m_dram->m_requests("aqua-copy-read");
      m_aqua_copy_write_id = m_dram->m_requests("aqua-copy-write");


      // m_num_ranks = m_dram->get_level_size("pseudochannel");
      m_num_ranks = m_dram->get_level_size("rank");
      m_num_bankgroups = m_dram->get_level_size("bankgroup");
      m_num_banks = m_dram->get_level_size("bank");
      
      m_col_accesses.resize(m_num_banks * m_num_bankgroups * m_num_ranks, 0);

      register_stat(s_num_close_reqs).name("num_close_reqs");
    };

    void update(bool request_found, ReqBuffer::iterator& req_it) override {

      if (!request_found)
        return;

      if (m_dram->m_command_meta(req_it->command).is_closing ||
          m_dram->m_command_meta(req_it->command).is_refreshing)  // PRE or REF 
      {  

        if (req_it->addr_vec[m_bankgroup_level] == -1 && req_it->addr_vec[m_bank_level] == -1) {  // all bank closes
          for (int b = 0; b < m_num_banks; b++) {
            for (int bg = 0; bg < m_num_bankgroups; bg++) {
              int rank_id = req_it->addr_vec[m_rank_level];
              int flat_bank_id = b + bg * m_num_banks + rank_id * m_num_banks * m_num_bankgroups;
              m_col_accesses[flat_bank_id] = 0;
            }
          }
        } else if (req_it->addr_vec[m_bankgroup_level] == -1) {  // same bank closes
          for (int bg = 0; bg < m_num_bankgroups; bg++) {
            int bank_id = req_it->addr_vec[m_bank_level];
            int rank_id = req_it->addr_vec[m_rank_level];
            int flat_bank_id = bank_id + bg * m_num_banks + rank_id * m_num_banks * m_num_bankgroups;
            m_col_accesses[flat_bank_id] = 0;
          }
        } else {  // single bank closes  (PRE, VRR, RDA, WRA)
          int flat_bank_id = req_it->addr_vec[m_bank_level] + 
                             req_it->addr_vec[m_bankgroup_level] * m_num_banks + 
                             req_it->addr_vec[m_rank_level] * m_num_banks * m_num_bankgroups;

          m_col_accesses[flat_bank_id] = 0;
        }
      } else if (m_dram->m_command_meta(req_it->command).is_accessing)  // RD or WR
      {
        if (req_it->type_id == m_aqua_copy_read_id || req_it->type_id == m_aqua_copy_write_id)
          return;
        
        int flat_bank_id = req_it->addr_vec[m_bank_level] + 
                           req_it->addr_vec[m_bankgroup_level] * m_num_banks + 
                           req_it->addr_vec[m_rank_level] * m_num_banks * m_num_bankgroups;
        
        m_col_accesses[flat_bank_id]++;

        if (m_col_accesses[flat_bank_id] >= m_cap) {
          Request req(req_it->addr_vec, m_PRE_req_id);
          m_ctrl->priority_send(req);
          m_col_accesses[flat_bank_id] = 0;
          s_num_close_reqs++;
        }
      }
    };
};

class ClosedCAP : public IRowPolicy, public Implementation {
  RAMULATOR_REGISTER_IMPLEMENTATION(IRowPolicy, ClosedCAP, "ClosedCAP", "Ramulator 2.1 closed row policy with CAP: auto-precharge upgrade, PRE fallback.")

  private:
    IDRAM* m_dram;
    int m_cap = 4;
    int m_PRE_req_id = -1;
    int m_aqua_copy_read_id = -1;
    int m_aqua_copy_write_id = -1;
    int m_cmd_pre = -1;
    int m_cmd_rd = -1;
    int m_cmd_wr = -1;
    int m_cmd_rda = -1;
    int m_cmd_wra = -1;
    bool m_has_ap = false;
    bool m_pre_schedule_called = false;
    int m_num_levels = -1;
    int m_rank_level = -1;
    int m_bankgroup_level = -1;
    int m_bank_level = -1;
    int m_num_ranks = -1;
    int m_num_bankgroups = -1;
    int m_num_banks = -1;
    int s_num_close_reqs = 0;
    int s_num_ap_upgrades = 0;
    std::vector<int> m_col_accesses;
    std::vector<bool> m_prepb_injected;

    int flat_bank(int rank, int bg, int bank) const {
      return bank + bg * m_num_banks + rank * m_num_banks * m_num_bankgroups;
    }

    bool is_aqua_copy(const Request& req) const {
      return req.type_id == m_aqua_copy_read_id || req.type_id == m_aqua_copy_write_id;
    }

  public:
    void init() override {
      m_cap = param<int>("cap").default_val(4);
    };

    void setup(IFrontEnd* frontend, IMemorySystem* memory_system) override {
      m_ctrl = cast_parent<IDRAMController>();
      m_dram = m_ctrl->m_dram;
      m_num_levels = m_dram->m_levels.size();
      m_rank_level = m_dram->m_levels("rank");
      m_bankgroup_level = m_dram->m_levels("bankgroup");
      m_bank_level = m_dram->m_levels("bank");
      m_num_ranks = m_dram->get_level_size("rank");
      m_num_bankgroups = m_dram->get_level_size("bankgroup");
      m_num_banks = m_dram->get_level_size("bank");
      m_PRE_req_id = m_dram->m_requests("close-row");
      m_aqua_copy_read_id = m_dram->m_requests("aqua-copy-read");
      m_aqua_copy_write_id = m_dram->m_requests("aqua-copy-write");
      m_cmd_pre = m_dram->m_commands("PRE");
      m_cmd_rd = m_dram->m_commands("RD");
      m_cmd_wr = m_dram->m_commands("WR");
      m_has_ap = m_dram->m_commands.contains("RDA") && m_dram->m_commands.contains("WRA");
      if (m_has_ap) {
        m_cmd_rda = m_dram->m_commands("RDA");
        m_cmd_wra = m_dram->m_commands("WRA");
      }
      int total = m_num_ranks * m_num_bankgroups * m_num_banks;
      m_col_accesses.assign(total, 0);
      m_prepb_injected.assign(total, false);
      register_stat(s_num_close_reqs).name("num_close_reqs");
      register_stat(s_num_ap_upgrades).name("num_ap_upgrades");
    };

    void try_upgrade_command(Request& req) override {
      if (!m_has_ap || is_aqua_copy(req)) return;
      int fb = flat_bank(req.addr_vec[m_rank_level], req.addr_vec[m_bankgroup_level], req.addr_vec[m_bank_level]);
      if (m_col_accesses[fb] < m_cap) return;
      if (req.command == m_cmd_rd && m_dram->check_ready(m_cmd_rda, req.addr_vec)) {
        req.command = m_cmd_rda;
        req.final_command = m_cmd_rda;
        s_num_ap_upgrades++;
      } else if (req.command == m_cmd_wr && m_dram->check_ready(m_cmd_wra, req.addr_vec)) {
        req.command = m_cmd_wra;
        req.final_command = m_cmd_wra;
        s_num_ap_upgrades++;
      }
    }

    void pre_schedule() override {
      m_pre_schedule_called = true;
      for (int r = 0; r < m_num_ranks; r++) {
        for (int bg = 0; bg < m_num_bankgroups; bg++) {
          for (int b = 0; b < m_num_banks; b++) {
            int fb = flat_bank(r, bg, b);
            if (m_col_accesses[fb] < m_cap || m_prepb_injected[fb]) continue;
            AddrVec_t addr(m_num_levels, -1);
            addr[0] = m_ctrl->m_channel_id;
            addr[m_rank_level] = r;
            addr[m_bankgroup_level] = bg;
            addr[m_bank_level] = b;
            if (!m_dram->check_ready(m_cmd_pre, addr)) continue;
            Request req(addr, m_PRE_req_id);
            if (m_ctrl->priority_send(req)) {
              m_prepb_injected[fb] = true;
              s_num_close_reqs++;
            }
          }
        }
      }
    }

    void update(bool request_found, ReqBuffer::iterator& req_it) override {
      if (!m_pre_schedule_called) {
        throw std::runtime_error("ClosedCAP needs a controller that calls pre_schedule() and try_upgrade_command() (ReadDisturb).");
      }
      if (!request_found) return;
      const auto& meta = m_dram->m_command_meta(req_it->command);
      if (meta.is_closing) {
        int rank = req_it->addr_vec[m_rank_level];
        int bg = req_it->addr_vec[m_bankgroup_level];
        int bank = req_it->addr_vec[m_bank_level];
        for (int g = 0; g < m_num_bankgroups; g++) {
          if (bg != -1 && g != bg) continue;
          for (int b = 0; b < m_num_banks; b++) {
            if (bank != -1 && b != bank) continue;
            int fb = flat_bank(rank, g, b);
            m_col_accesses[fb] = 0;
            m_prepb_injected[fb] = false;
          }
        }
      } else if (meta.is_accessing && !is_aqua_copy(*req_it)) {
        int fb = flat_bank(req_it->addr_vec[m_rank_level], req_it->addr_vec[m_bankgroup_level], req_it->addr_vec[m_bank_level]);
        m_col_accesses[fb]++;
      }
    };
};

}       // namespace Ramulator
