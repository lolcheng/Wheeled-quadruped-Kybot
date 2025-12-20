#include "Leg.h"
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#define CYCLE_TIME_NS 1000000
#define FREQUENCY       1000
#define PROTECT_TIME    5000

ec_pdo_entry_info_t slave_pdo_entries[] = {
    {0x6040, 0x00, 16}, /* Controlword */
    {0x607a, 0x00, 32}, /* Target position */
    {0x6081, 0x00, 32}, /* Profile velocity */
    {0x60ff, 0x00, 32}, /* Target velocity */
    {0x6071, 0x00, 16}, /* Target torque */
    {0x60b2, 0x00, 16}, /* Torque offset */
    {0x2000, 0x01, 32}, /* Position loop Kp */
    {0x2000, 0x02, 32}, /* Velocity loop Kp */
    {0x6060, 0x00, 8}, /* Modes of operation */
    {0x0000, 0x00, 8}, /* Complement */
    {0x6041, 0x00, 16}, /* Statusword */
    {0x603f, 0x00, 16}, /* Error code */
    {0x6064, 0x00, 32}, /* Position actual value */
    {0x606c, 0x00, 32}, /* Velocity actual value */
    {0x6077, 0x00, 16}, /* Torque actual value */
    {0x6061, 0x00, 8}, /* Modes of operation display */
    {0x0000, 0x00, 8} /* Complement */
};

ec_pdo_info_t slave_pdos[] = {
    {0x1600, 10, slave_pdo_entries + 0}, /* Reference process data mapping */
    {0x1a00, 7, slave_pdo_entries + 10}, /* FeedBack process data mapping */
};

ec_sync_info_t slave_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, slave_pdos + 0, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, slave_pdos + 1, EC_WD_DISABLE},
    {0xff, EC_DIR_INVALID, 0, NULL, EC_WD_DEFAULT}
};


Leg::Leg() 
{
    init_ethercat();
}

Leg::~Leg()
{
}

int Leg::init_ethercat() {
   RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), ("init_ethercat Start!\n"));
    master = ecrt_request_master(1);
    if (!master) {
        RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"), ("Fail to request master0!\n"));
        return -1;
    }
    domain = ecrt_master_create_domain(master);
    if (!domain) {
        RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"), ("Fail to create domain!\n"));
        return -1;
    }
    EthercatSlavesGet();
    EtherecatSlavesPdoConfig();
    EtherecatSlavesWatchdogConfig();
    entry_regs = get_slave_pdo_entries(LEGJOINTSNUMBER, &pdo_entries);
    
    if (ecrt_domain_reg_pdo_entry_list(domain, entry_regs)) {
        RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"), ("Fail to register pdo entry!\n"));
        return -1;
    }
    if (ecrt_master_activate(master)) {
        RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"), ("Fail to active master0!\n"));
        return -1;
    }
    domain_pd = ecrt_domain_data(domain);
    if (!domain_pd) {
        RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"), ("Fail to get domain_pd\n"));
        return -1;
    }
    return 0;
}

void Leg::check_domain_state() {
    ec_domain_state_t ds;
    ecrt_domain_state(domain, &ds);
    if (ds.working_counter != domain_state.working_counter) {
       // RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "working counter is: %u\n", ds.working_counter);
        domain_state = ds;
    }
    if (ds.wc_state != domain_state.wc_state) {
       // RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "working counter state changed: %u\n", ds.wc_state);
        domain_state = ds;
    }
}

void Leg::do_rt_task(LegInfo*leg_info)
{
     //RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "1111111111111111111:");
    ecrt_master_receive(master);
    ecrt_domain_process(domain);
    for (int i = 0; i < Slave_Num; ++i) {
        leg_info->data_info_[i].status_word_ = EC_READ_U16(domain_pd + pdo_entries[i].statusword);
        leg_info->data_info_[i].joint_position_ = EC_READ_S32(domain_pd + pdo_entries[i].position_actual_value);
        //leg_info->data_info_[i].joint_velocities_ = EC_READ_S32(domain_pd + pdo_entries[i].velocity_actual_value);
        leg_info->data_info_[i].joint_effort_ = EC_READ_S16(domain_pd + pdo_entries[i].torque_actual_value);
        // EC_WRITE_U16(domain_pd + entries.pdos[i].modes_of_operation, 3);
        // EC_WRITE_U16(domain_pd + entries.pdos[i].target_velocity, 0);
        // if ((leg_info->data_info_[i].status_word_&0x40) == 0x40) {
        //     EC_WRITE_U16(domain_pd + entries.pdos[i].controlword, 0x0006);
        // }
        // if ((leg_info->data_info_[i].status_word_&0x21) == 0x21) {
        //     EC_WRITE_U16(domain_pd + entries.pdos[i].controlword, 0x0007);
        // }
        // if ((leg_info->data_info_[i].status_word_&0x23) == 0x23) {
        //     EC_WRITE_U16(domain_pd + entries.pdos[i].controlword, 0x000f);
        // }
        // if ((leg_info->data_info_[i].status_word_&0x27) == 0x27) {
        //     EC_WRITE_S32(domain_pd + entries.pdos[i].target_velocity, leg_info->command_info_[i].joint_velocities_command_);
        // }

    }
    ecrt_domain_queue(domain);
    if (ecrt_master_send(master) != 0)
        RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"),("master send error\n"));
    if (2000000 == leg_info->command_info_[0].joint_velocities_command_) {
        for (int i = 0; i < Slave_Num; ++i) {
            RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "joint_position_:%d", leg_info->data_info_[i].joint_position_);
   //         RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "status_word_:%f", leg_info->data_info_[i].status_word_);
    //        RCLCPP_INFO(rclcpp::get_logger("hardware_ky"), "joint_effort_:%f", leg_info->data_info_[i].joint_effort_);
        }
    }


    WatchDogCheck();
}

void Leg::SetMasterClock(int64_t time_ns)
{
    ecrt_master_application_time(master, time_ns);
    ecrt_master_sync_reference_clock(master);
    ecrt_master_sync_slave_clocks(master);
}

void Leg::EthercatSlavesGet()
{
    for(int i = 0; i < LEGJOINTSNUMBER; ++i) {
        slaves_config_[i] = ecrt_master_slave_config(master, 0, i, ISMC);
        if (!slaves_config_[i])
            RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"), "EthercatSlavesGet failed");
    }
    // slaves_config_[0] = ecrt_master_slave_config(master, Diamond0, ISMC);
    // slaves_config_[1] = ecrt_master_slave_config(master, Diamond1, ISMC);
    // slaves_config_[2] = ecrt_master_slave_config(master, Diamond2, ISMC);
    // slaves_config_[3] = ecrt_master_slave_config(master, Diamond3, ISMC);
}

void Leg::EtherecatSlavesPdoConfig()
{
    for (int i = 0 ; i < LEGJOINTSNUMBER; ++i) {
        if (ecrt_slave_config_pdos(slaves_config_[i], EC_END, slave_syncs))
            RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"), "ecrt_slave_config_pdos failed");
    }
    // ecrt_slave_config_pdos(slaves_config_[0], EC_END, slave_0_syncs);
    // ecrt_slave_config_pdos(slaves_config_[1], EC_END, slave_1_syncs);
    // ecrt_slave_config_pdos(slaves_config_[2], EC_END, slave_2_syncs);
    // ecrt_slave_config_pdos(slaves_config_[3], EC_END, slave_3_syncs);
}

void Leg::EtherecatSlavesDcConfig()
{
    for (int i = 0 ; i < LEGJOINTSNUMBER; ++i) {
        if (!ecrt_slave_config_dc(slaves_config_[i], 0x0300, (uint32_t)(1e9/FREQUENCY), 0, 0, 0))
            RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"),"EtherecatSlavesDcConfig failed");
    }
}

void Leg::EtherecatSlavesWatchdogConfig()
{
    for (int i = 0 ; i < LEGJOINTSNUMBER; ++i) {
        if (ecrt_slave_config_watchdog(slaves_config_[i], 25000, PROTECT_TIME))
            RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"),"ecrt_slave_config_watchdog failed");
    }
}

void Leg::WatchDogCheck()
{
    ec_domain_state_t ds;
    ecrt_domain_state(domain, &ds);
    if (ds.working_counter != domain_state.working_counter) {
        //RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"),"working counter is: %u\n", ds.working_counter);
        domain_state = ds;
    }
    if (ds.wc_state != domain_state.wc_state) {
        //RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"),"working counter state changed: %u\n", ds.wc_state);
        domain_state = ds;
    }
}


ec_pdo_entry_reg_t* Leg::get_slave_pdo_entries(uint8_t slave_num, pdos_t **pdos) {
    if (slave_num == 0 || slave_num > LEGJOINTSNUMBER) {
        RCLCPP_ERROR(rclcpp::get_logger("hardware_ky"), "slave_num err:%d", slave_num);
        return NULL;
    }
    int pdos_num = slave_pdos[0].n_entries + slave_pdos[1].n_entries - 2;
    *pdos = (pdos_t *)malloc(sizeof(pdos_t) * slave_num);
    memset(*pdos, 0, sizeof(pdos_t) * slave_num);
    ec_pdo_entry_reg_t *regs = (ec_pdo_entry_reg_t *)malloc(
                                sizeof(ec_pdo_entry_reg_t) * (pdos_num * slave_num + 1));
    ec_pdo_entry_reg_t *_reg = regs;
    if (regs == NULL || pdos == NULL) {
        return NULL;
    }
    for (uint8_t i = 0; i < slave_num; ++i) {
        for (uint16_t j = 0; j < pdos_num; ++j) {
            _reg->alias = 0;
            _reg->position = i;
            _reg->vendor_id = ISMC_ID;
            _reg->product_code = ISMC_CODE;
            if (j < slave_pdos[0].n_entries - 1) {
                _reg->index = slave_pdo_entries[j].index;
                _reg->subindex = slave_pdo_entries[j].subindex;
            } else {
                _reg->index = slave_pdo_entries[j + 1].index;
                _reg->subindex = slave_pdo_entries[j + 1].subindex;
            }

            _reg->offset = &((uint32_t *)&((*pdos)[i]))[j];
            _reg->bit_position = NULL;
            ++_reg;
        }
    }
    uint32_t *complement = (uint32_t *)malloc(sizeof(uint32_t));
    ec_pdo_entry_reg_t complement_reg = {0 , 0, ISMC_ID, ISMC_CODE, 0x0000, 0x00, complement, NULL};
    memcpy(_reg, &complement_reg, sizeof(ec_pdo_entry_reg_t));
    return regs;
}