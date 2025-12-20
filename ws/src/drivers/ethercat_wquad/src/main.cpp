#include "ismc_ecat.h"

ecat_mng_t _ecat1;
ecat_mng_t _ecat2;
ismc_ctrl_t *ecat1_ctrl_buf[2];
ismc_status_t *ecat1_status_buf[2];
ismc_ctrl_t *ecat2_ctrl_buf[2];
ismc_status_t *ecat2_status_buf[2];

int main(int argc, char *argv[]) {
    _ecat1.master_idx = 1;
    _ecat1.slave_num = 8;
    _ecat1.master = nullptr;
    _ecat1.domain = nullptr;
    _ecat1.domain_pd = nullptr;
    _ecat1.entry_regs = nullptr;
    _ecat1.pdo_entries = nullptr;
    _ecat1._data = {nullptr, nullptr};
    ecat1_ctrl_buf[0] = new ismc_ctrl_t[_ecat1.slave_num + _ecat2.slave_num]();
    ecat1_ctrl_buf[1] = new ismc_ctrl_t[_ecat1.slave_num + _ecat2.slave_num]();
    ecat1_status_buf[0] = new ismc_status_t[_ecat1.slave_num + _ecat2.slave_num]();
    ecat1_status_buf[1] = new ismc_status_t[_ecat1.slave_num + _ecat2.slave_num]();
    _ecat2.master_idx = 2;
    _ecat2.slave_num = 8;
    _ecat2.master = nullptr;
    _ecat2.domain = nullptr;
    _ecat2.domain_pd = nullptr;
    _ecat2.entry_regs = nullptr;
    _ecat2.pdo_entries = nullptr;
    _ecat2._data = {nullptr, nullptr};
    ecat2_ctrl_buf[0] = new ismc_ctrl_t[_ecat2.slave_num + _ecat2.slave_num]();
    ecat2_ctrl_buf[1] = new ismc_ctrl_t[_ecat2.slave_num + _ecat2.slave_num]();
    ecat2_status_buf[0] = new ismc_status_t[_ecat2.slave_num + _ecat2.slave_num]();
    ecat2_status_buf[1] = new ismc_status_t[_ecat2.slave_num + _ecat2.slave_num]();
}