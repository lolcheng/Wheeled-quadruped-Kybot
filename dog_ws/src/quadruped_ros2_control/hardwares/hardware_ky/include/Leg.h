#pragma once
#include <array>
#include <vector>
#include "EthercatStruct.h"

class Leg
{
public:
     Leg();
    ~ Leg();
    int init_ethercat();
    void check_domain_state();
    void do_rt_task(LegInfo*leg_info);
    void SetMasterClock(int64_t time_ns);

protected:
    void EthercatSlavesGet();
    void EtherecatSlavesPdoConfig();
    void EtherecatSlavesDcConfig();
    void EtherecatSlavesWatchdogConfig();
    void WatchDogCheck();
    ec_pdo_entry_reg_t *get_slave_pdo_entries(uint8_t slave_num, pdos_t **pdos);
private:
    int32_t target_mode[LEGJOINTSNUMBER];
    int32_t target_position[LEGJOINTSNUMBER];
    int32_t target_velocity[LEGJOINTSNUMBER];
    int32_t target_torque[LEGJOINTSNUMBER];
    int32_t actual_position[LEGJOINTSNUMBER];
    int32_t actual_velocity[LEGJOINTSNUMBER];
    int32_t actual_torque[LEGJOINTSNUMBER];
    ec_master_t *master = NULL;
    ec_domain_t *domain = NULL;
    ec_domain_state_t domain_state={0};
    uint8_t *domain_pd = NULL;
    
    int start_enc = 0;
    int64_t system_time_ns = 0;

    ec_slave_config_t* slaves_config_[LEGJOINTSNUMBER];
    ec_sync_info_t* syncs_[LEGJOINTSNUMBER];
    std::vector<std::vector<ec_pdo_info_t>> slave_pdos_;
    ec_sync_info_t* slave_syncs_[LEGJOINTSNUMBER];
    std::vector<std::vector<ec_pdo_entry_info_t>> pdo_entries_;
    pdos_t *pdo_entries;
    ec_pdo_entry_reg_t *entry_regs;
};


