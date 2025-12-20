#include "ismc_ecat.h"
#include "ecat_cstruct.h"
#include "lwlog.h"
#include <string.h>
#include <stdbool.h>
#include <math.h>

extern ec_pdo_entry_info_t slave_pdo_entries[];
extern ec_pdo_info_t slave_pdos[];
extern ec_sync_info_t slave_syncs[];

static int ecat_slaves_get(ecat_mng_t *ecat);
static int ecat_slaves_pdo_config(ecat_mng_t *ecat);
static int ecat_slaves_watchdog_config(ecat_mng_t *ecat);
ec_pdo_entry_reg_t *get_slave_pdo_entries(uint8_t slave_num, pdos_t **pdos);

int ismc_ec_init(ecat_mng_t *ecat) {
   if (ecat->master_idx >= MAX_MASTER_NUM) {
        lwlog_err("Invalid master idx: %d", ecat->master_idx);
        return -1;
    }
    ecat->master = ecrt_request_master(ecat->master_idx);
    if (!ecat->master) {
        lwlog_err("Fail to request master%d!", ecat->master_idx);
        return -1;
    }
    ecat->domain = ecrt_master_create_domain(ecat->master);
    if (!ecat->domain) {
        lwlog_err("Fail to create domain%d!", ecat->master_idx);
        return -1;
    }
    int ret = ecat_slaves_get(ecat);
    if (ret) {
        lwlog_err("Fail to get slave! errorcode:%d", ret);
        return -1;
    }
    ret = ecat_slaves_pdo_config(ecat);
    if (ret) {
        lwlog_err("Fail to config slave pdo! errorcode:%d", ret);
        return -1;
    }
    ret = ecat_slaves_watchdog_config(ecat);
    if (ret) {
        lwlog_err("Fail to config slave watchdog! errorcode:%d", ret);
        return -1;
    }
    ecat->entry_regs = get_slave_pdo_entries(ecat->slave_num, &ecat->pdo_entries);
    if (!ecat->entry_regs) {
        lwlog_err("Fail to get slave PDO entries for slave");
        return -1;
    }
    if (ecrt_domain_reg_pdo_entry_list(ecat->domain, ecat->entry_regs)) {
        lwlog_err("Fail to register pdo entry!");
        return -1;
    }
    if (ecrt_master_activate(ecat->master)) {
        lwlog_err("Fail to active master0!");
        return -1;
    }
    ecat->domain_pd = ecrt_domain_data(ecat->domain);
    if (!ecat->domain_pd) {
        lwlog_err("Fail to get domain_pd");
        return -1;
    }
    return 0;
}


void ismc_wc_check(void *arg) {
    ecat_mng_t *ecat = (ecat_mng_t *)arg;
    ec_domain_state_t ds;
    static ec_domain_state_t domain_state[MAX_MASTER_NUM];
    ecrt_domain_state(ecat->domain, &ds);
    if (ds.working_counter != domain_state[ecat->master_idx].working_counter) {
        lwlog_info("ecat%d working counter is: %u", ecat->master_idx, ds.working_counter);
        domain_state[ecat->master_idx] = ds;
    }
    if (ds.wc_state != domain_state[ecat->master_idx].wc_state) {
        lwlog_info("ecat%d working counter state changed: %u", ecat->master_idx, ds.wc_state);
        domain_state[ecat->master_idx] = ds;
    }
}


void ismc_do_ctrl(void *arg) {
    ecat_mng_t *ecat = (ecat_mng_t *)arg;
    ecrt_master_receive(ecat->master);
    ecrt_domain_process(ecat->domain);
    for (uint8_t i = 0; i < ecat->slave_num; ++i) {
        ecat->_data.status[i].statusword = EC_READ_U16(ecat->domain_pd + ecat->pdo_entries[i].statusword);
        ecat->_data.status[i].error_code = EC_READ_U16(ecat->domain_pd + ecat->pdo_entries[i].error_code);
        ecat->_data.status[i].actual_postion = EC_READ_S32(ecat->domain_pd + ecat->pdo_entries[i].position_actual_value);
        ecat->_data.status[i].actual_torque = EC_READ_S16(ecat->domain_pd + ecat->pdo_entries[i].torque_actual_value);
    }
    for (uint8_t i = 0; i < ecat->slave_num; ++i) {
        EC_WRITE_U32(ecat->domain_pd + ecat->pdo_entries[i].profile_velocity, ecat->_data.ctrl[i].profile_velocity);
        EC_WRITE_S32(ecat->domain_pd + ecat->pdo_entries[i].target_velocity, ecat->_data.ctrl[i].target_velocity);
        EC_WRITE_S32(ecat->domain_pd + ecat->pdo_entries[i].target_position, ecat->_data.ctrl[i].target_position);
        EC_WRITE_S16(ecat->domain_pd + ecat->pdo_entries[i].target_torque, ecat->_data.ctrl[i].target_torque);
        EC_WRITE_U8(ecat->domain_pd + ecat->pdo_entries[i].modes_of_operation, ecat->_data.ctrl[i].target_mode);
        EC_WRITE_U16(ecat->domain_pd + ecat->pdo_entries[i].controlword, ecat->_data.ctrl[i].controlword);
    }
    ecrt_domain_queue(ecat->domain);
    ecrt_master_send(ecat->master);
}


static int ecat_slaves_get(ecat_mng_t *ecat) {
    if (!ecat->master) {
        lwlog_err("master is not initialized!");
        return -1;
    }
    if (ecat->slave_num == 0 || ecat->slave_num > MAX_SLAVE_MOUNT) {
        lwlog_err("Invalid slave num: %d", ecat->slave_num);
        return -2;
    }
    for (uint8_t i = 0; i < ecat->slave_num; ++i) {
        ecat->sc[i] = ecrt_master_slave_config(ecat->master, 0, i, ISMC);
        if (!ecat->sc[i]) {
            lwlog_err("Fail to get slave config for slave %d", i);
            return i + 1;
        }
    }
    return 0;
}
static int ecat_slaves_pdo_config(ecat_mng_t *ecat) {
    if (ecat->slave_num == 0 || ecat->slave_num > MAX_SLAVE_MOUNT) {
        lwlog_err("Invalid slave num: %d", ecat->slave_num);
        return -2;
    }
    for (uint8_t i = 0; i < ecat->slave_num; i++) {
        if (!ecat->sc[i]) {
            lwlog_err("slave is not configuration!");
            return -1;
        }
        if (ecrt_slave_config_pdos(ecat->sc[i], EC_END, slave_syncs)) {
            lwlog_err("Fail to set slave %d pdos", i);
            return i + 1;
        }
    }
    return 0;
}
static int ecat_slaves_watchdog_config(ecat_mng_t *ecat) {
    if (ecat->slave_num == 0 || ecat->slave_num > MAX_SLAVE_MOUNT) {
        lwlog_err("Invalid slave num: %d", ecat->slave_num);
        return -2;
    }
    for (uint8_t i = 0; i < ecat->slave_num; i++) {
        if (!ecat->sc[i]) {
            lwlog_err("slave is not configuration!");
            return -1;
        }
        if (ecrt_slave_config_watchdog(ecat->sc[i], 25000, WATCH_DOG_TIME)) {
            lwlog_err("Fail to set slave %d watchdog", i);
            return i + 1;
        }
    }
    return 0;
}
ec_pdo_entry_reg_t *get_slave_pdo_entries(uint8_t slave_num, pdos_t **pdos) {
    if (slave_num == 0 || slave_num > MAX_SLAVE_MOUNT) {
        lwlog_err("slave_num err:%d", slave_num);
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

char log_info[256] = {0};
void wquad_status_update(void *arg) {
    ecat_mng_t *ecat = (ecat_mng_t *)arg;
    static uint64_t tick = 0;
    if (tick/1000 <= 2)
    {
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            if ((ecat->_data.status[i].statusword&0x0008) == 0x0008 || ecat->_data.status[i].error_code != 0) {
                if (tick % 500 == 0) {
                    lwlog_err("actuator%d fault, errorcode:%x", i, ecat->_data.status[i].error_code);
                }
                if (tick > 1000) {
                    ecat->_data.ctrl[i].controlword = 0x0080;
                }
            }
        }
    } else  {
        for (uint8_t c = 0; c < ecat->slave_num/4; ++c) {
            for (uint8_t i = 0; i < 4; ++i) {
                if ((ecat->_data.status[c*4+i].statusword & 0x0008) == 0x0008) {
                        tick = 0;
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0037) == 0x0037) {
                    ecat->_data.ctrl[c*4+i].controlword = 0x0006;
                    ecat->_data.ctrl[c*4+i].target_torque = 0;
                    ecat->_data.ctrl[c*4+i].target_mode = 0x04;

                } else if ((ecat->_data.status[c*4+i].statusword & 0x0033) == 0x0033) {
                    // ecat->_data.ctrl[c*4+i].controlword = 0x000f;
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0031) == 0x0031) {
                    // ecat->_data.ctrl[c*4+i].controlword = 0x0007;
                }
            }
        }
    }
    if (++tick % 1000 < 2) {
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "ecat%d", ecat->master_idx);
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "status:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %x", ecat->_data.status[i].statusword);
        }
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "pos:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.status[i].actual_postion);
        }
        lwlog_info("%s", log_info);
        memset(log_info, 0, sizeof(log_info));
    }
}

typedef struct {
    int32_t hip_r;
    int32_t hip_p;
    int32_t knee;
}zero_point_t;

#define JOINT_OFFSET 90000
#define HIP_P_EXTRA_OFFSET  -8000
int hip_p_route = (699050 - JOINT_OFFSET)/3.5556;
int knee_route = 699050 - JOINT_OFFSET;

zero_point_t f_zero_point[2] = {
    {
        .hip_r = 216518,
        .hip_p = 7239818 + (JOINT_OFFSET/3.5556) + HIP_P_EXTRA_OFFSET,
        .knee = 22744918 + JOINT_OFFSET
    },
    {
        .hip_r = -3712390,
        .hip_p = 601329 + (JOINT_OFFSET/3.5556) + HIP_P_EXTRA_OFFSET,
        .knee = -104389390 + JOINT_OFFSET
    }
};
zero_point_t b_zero_point[2] = {
    {
        .hip_r = -2115490088,
        .hip_p = 116824264 + (JOINT_OFFSET/3.5556) + HIP_P_EXTRA_OFFSET,
        .knee = -967909 + JOINT_OFFSET
    },
    {
        .hip_r = -8594380,
        .hip_p = -554566697 + (JOINT_OFFSET/3.5556) + HIP_P_EXTRA_OFFSET,
        .knee = -20982978 + JOINT_OFFSET
    }
};
float log_angle_hip,log_angle_knee;
float log_hight = 0.0;

void wquad_squatdown_demo(void *arg) {
    ecat_mng_t *ecat = (ecat_mng_t *)arg;
    static uint64_t squatdown_tick = 0;
    static uint8_t stand_err_flag = 0;
    if (squatdown_tick <= 2000)
    {
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            if ((ecat->_data.status[i].statusword&0x0008) == 0x0008 || ecat->_data.status[i].error_code != 0) {
                if (squatdown_tick % 500 == 0) {
                    lwlog_err("ecat%d actuator%d fault, errorcode:%x",ecat->master_idx, i, ecat->_data.status[i].error_code);
                }
                if (squatdown_tick > 1000) {
                    ecat->_data.ctrl[i].controlword = 0x0080;
                    stand_err_flag = 0;
                }
            }
        }
    } else {
        for (uint8_t c = 0; c < ecat->slave_num/4; ++c) {
            for (uint8_t i = 0; i < 3; ++i) {
                if ((ecat->_data.status[c*4+i].statusword & 0x0008) == 0x0008) {
                    if (stand_err_flag != 1) {
                        squatdown_tick = 0;
                        stand_err_flag = 1;
                    }
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0037) == 0x0037) {
                    switch (i) {
                    case 0:
                        ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                        ecat->_data.ctrl[c*4+i].profile_velocity = 50000;
                        ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_r):(b_zero_point[c].hip_r);
                        ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                        break;
                    case 1:
                        ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                        ecat->_data.ctrl[c*4+i].profile_velocity = (350000/3.5556);
                        ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_p):(b_zero_point[c].hip_p);
                        ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                        break;
                    case 2:
                        ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                        ecat->_data.ctrl[c*4+i].profile_velocity = 350000;
                        ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].knee):(b_zero_point[c].knee);
                        ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                        break;
                    case 3:
                        break;
                    default:
                        break;
                    }
                    if ((ecat->_data.status[c*4+i].statusword&0x1000) == 0x1000) {
                        ecat->_data.ctrl[c*4+i].controlword = 0x002f;
                    }
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0033) == 0x0033) {
                    ecat->_data.ctrl[c*4+i].controlword = 0x000f;
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0031) == 0x0031) {
                    ecat->_data.ctrl[c*4+i].controlword = 0x0007;
                }
            }
        }
    }

    if (++squatdown_tick % 1000 < 2) {
        char log_info[256] = {0};
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "ecat%d", ecat->master_idx);
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "status:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %x", ecat->_data.status[i].statusword);
        }
        // snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        // snprintf(&log_info[strlen(log_info)], sizeof(log_info), "tar_pos:");
        // for (uint8_t i = 0; i < ecat->slave_num; ++i) {
        //     snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.ctrl[i].target_position);
        // }
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "cur_toq:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.status[i].actual_torque);
        }
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "cur_pos:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.status[i].actual_postion);
        }

        lwlog_info("%s", log_info);
    }
}
void wquad_standup_demo(void *arg) {
    ecat_mng_t *ecat = (ecat_mng_t *)arg;
    static uint64_t standup_tick = 0;
    static uint8_t stand_err_flag = 0;
    if (standup_tick/1000 <= 2)
    {
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            if ((ecat->_data.status[i].statusword&0x0008) == 0x0008 || ecat->_data.status[i].error_code != 0) {
                if (standup_tick % 500 == 0) {
                    lwlog_err("ecat%d actuator%d fault, errorcode:%x",ecat->master_idx, i, ecat->_data.status[i].error_code);
                }
                if (standup_tick > 1000) {
                    ecat->_data.ctrl[i].controlword = 0x0080;
                    stand_err_flag = 0;
                }
            }
        }
    }else if ((standup_tick/1000 > 2) && (standup_tick/1000 < 5)) {
        for (uint8_t c = 0; c < ecat->slave_num/4; ++c) {
            for (uint8_t i = 0; i < 3; ++i) {
                ecat->_data.ctrl[c*4+i].controlword = 0x0006;
                ecat->_data.ctrl[c*4+i].target_torque = 0;
                ecat->_data.ctrl[c*4+i].target_mode = 0x04;
            }
        }
    } else {
        for (uint8_t c = 0; c < ecat->slave_num/4; ++c) {
            for (uint8_t i = 0; i < 3; ++i) {
                if ((ecat->_data.status[c*4+i].statusword & 0x0008) == 0x0008) {
                    if (stand_err_flag != 1) {
                        standup_tick = 0;
                        stand_err_flag = 1;
                    }
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0037) == 0x0037) {
                    ecat->_data.ctrl[c*4+i].target_mode = 0x03;
                    ecat->_data.ctrl[c*4+i].target_velocity = 0;
                    ecat->_data.ctrl[c*4+i].controlword = 0x000f;
                    if (standup_tick > 8000) {
                        if (standup_tick < 20000) {
                            switch (i) {
                            case 0:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].profile_velocity = 50000;
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_r):(b_zero_point[c].hip_r);
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 1:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].profile_velocity = (50000/3.5556);
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_p):(b_zero_point[c].hip_p);
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 2:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].profile_velocity = 50000;
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].knee):(b_zero_point[c].knee);
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 3:
                                ecat->_data.ctrl[c*4+i].controlword = 0x0006;
                                break;
                            default:
                                break;
                            }
                            if ((ecat->_data.status[c*4+i].statusword&0x1000) == 0x1000) {
                                ecat->_data.ctrl[c*4+i].controlword = 0x002f;
                            }
                        } else {
                            switch (i) {
                            case 0:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_r):(b_zero_point[c].hip_r);
                                ecat->_data.ctrl[c*4+i].profile_velocity = 50000;
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 1:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_p + hip_p_route):(b_zero_point[c].hip_p + hip_p_route);
                                ecat->_data.ctrl[c*4+i].profile_velocity = 350000/3.5556;//100000:4.6
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 2:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].knee + knee_route):(b_zero_point[c].knee + knee_route);
                                ecat->_data.ctrl[c*4+i].profile_velocity = 350000;
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 3:
                                ecat->_data.ctrl[c*4+i].controlword = 0x0006;
                                break;
                            default:
                                break;
                            }
                            if ((ecat->_data.status[c*4+i].statusword&0x1000) == 0x1000) {
                                ecat->_data.ctrl[c*4+i].controlword = 0x002f;
                            }
                        }
                    }
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0033) == 0x0033) {
                    ecat->_data.ctrl[c*4+i].controlword = 0x000f;
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0031) == 0x0031) {
                    ecat->_data.ctrl[c*4+i].controlword = 0x0007;
                }
            }
        }
    }

    if (++standup_tick % 1000 < 2) {
        char log_info[256] = {0};
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "ecat%d", ecat->master_idx);
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "status:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %x", ecat->_data.status[i].statusword);
        }
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "cur_toq:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.status[i].actual_torque);
        }
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "cur_pos:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.status[i].actual_postion);
        }

        lwlog_info("%s", log_info);
    }
}

void wquad_move_demo(void *arg, struct wquad_odom *odom) {
    ecat_mng_t *ecat = (ecat_mng_t *)arg;
    static uint64_t move_tick = 0;
    static uint8_t move_err_flag = 0;
    float vxl,vxr;
    if (move_tick/1000 <= 2)
    {
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            if ((ecat->_data.status[i].statusword&0x0008) == 0x0008 || ecat->_data.status[i].error_code != 0) {
                if (move_tick % 500 == 0) {
                    lwlog_err("actuator%d fault, errorcode:%x", i, ecat->_data.status[i].error_code);
                }
                if (move_tick > 1000) {
                    ecat->_data.ctrl[i].controlword = 0x0080;
                    move_err_flag = 0;
                }
            }
        }
    } else  {
        for (uint8_t c = 0; c < ecat->slave_num/4; ++c) {
            for (uint8_t i = 3; i < 4; ++i) {
                if ((ecat->_data.status[c*4+i].statusword & 0x0008) == 0x0008) {
                        if (move_err_flag != 1) {
                        move_tick = 0;
                        move_err_flag = 1;
                    }
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0037) == 0x0037) {
                    ecat->_data.ctrl[c*4+i].target_mode = 3;
                    vxl = odom->velc_x - ((odom->omiga_z/180000*3.1416)*525.0)/2.0;
                    vxr = odom->velc_x + ((odom->omiga_z/180000*3.1416)*525.0)/2.0;
                    if (ecat->master_idx <= 1) {
                        ecat->_data.ctrl[c*4+i].target_velocity = c?(vxr*12*131072/225.5/3.14156):(vxl*12*131072/225.5/3.14156);
                    } else {
                        ecat->_data.ctrl[c*4+i].target_velocity = c?(vxl*12*131072/225.5/3.14156):(vxr*12*131072/225.5/3.14156);
                    }
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0033) == 0x0033) {
                        ecat->_data.ctrl[c*4+i].controlword = 0x000f;
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0031) == 0x0031) {
                    ecat->_data.ctrl[c*4+i].controlword = 0x0007;
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0040) == 0x0040) {
                    ecat->_data.ctrl[c*4+i].controlword = 0x0006;
                }
            }
        }
    }
    if (++move_tick % 1000 < 2) {
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "ecat%d", ecat->master_idx);
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "status:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %x", ecat->_data.status[i].statusword);
        }
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "vel:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.ctrl[i].target_velocity);
        }
        lwlog_info("%s", log_info);
        memset(log_info, 0, sizeof(log_info));
    }

}



void wquad_standup(ecat_mng_t *ecat, int32_t route, bool comb) {
    static uint64_t standup_tick = 0;
    static uint8_t stand_err_flag = 0;
    if (comb == true)  standup_tick = 0;
    if (standup_tick <= 2000)
    {
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            if ((ecat->_data.status[i].statusword&0x0008) == 0x0008 || ecat->_data.status[i].error_code != 0) {
                if (standup_tick % 500 == 0) {
                    lwlog_err("ecat%d actuator%d fault, errorcode:%x",ecat->master_idx, i, ecat->_data.status[i].error_code);
                }
                if (standup_tick > 1000) {
                    ecat->_data.ctrl[i].controlword = 0x0080;
                    stand_err_flag = 0;
                }
            }
        }
    }else if (standup_tick > 2000) {
        for (uint8_t c = 0; c < ecat->slave_num/4; ++c) {
            for (uint8_t i = 0; i < 3; ++i) {
                if ((ecat->_data.status[c*4+i].statusword & 0x0008) == 0x0008) {
                    if (stand_err_flag != 1) {
                        standup_tick = 0;
                        stand_err_flag = 1;
                    }
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0037) == 0x0037) {
                    ecat->_data.ctrl[c*4+i].target_mode = 0x03;
                    ecat->_data.ctrl[c*4+i].target_velocity = 0;
                    ecat->_data.ctrl[c*4+i].controlword = 0x000f;
                    if (standup_tick > 5000) {
                        if (standup_tick < 10000) {
                            switch (i) {
                            case 0:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].profile_velocity = 50000;
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_r):(b_zero_point[c].hip_r);
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 1:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].profile_velocity = (50000/3.5556);
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_p):(b_zero_point[c].hip_p);
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 2:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].profile_velocity = 50000;
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].knee):(b_zero_point[c].knee);
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 3:
                                ecat->_data.ctrl[c*4+i].controlword = 0x0006;
                                break;
                            default:
                                break;
                            }
                            if ((ecat->_data.status[c*4+i].statusword&0x1000) == 0x1000) {
                                ecat->_data.ctrl[c*4+i].controlword = 0x002f;
                            }
                        } else {
                            switch (i) {
                            case 0:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_r):(b_zero_point[c].hip_r);
                                ecat->_data.ctrl[c*4+i].profile_velocity = 50000;
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 1:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_p + route/3.5556):(b_zero_point[c].hip_p + route/3.5556);
                                ecat->_data.ctrl[c*4+i].profile_velocity = 350000/3.5556;//100000:4.6
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 2:
                                ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                                ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].knee + route):(b_zero_point[c].knee + route);
                                ecat->_data.ctrl[c*4+i].profile_velocity = 350000;
                                ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                                break;
                            case 3:
                                ecat->_data.ctrl[c*4+i].controlword = 0x0006;
                                break;
                            default:
                                break;
                            }
                            if ((ecat->_data.status[c*4+i].statusword&0x1000) == 0x1000) {
                                ecat->_data.ctrl[c*4+i].controlword = 0x002f;
                            }
                        }
                    }
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0033) == 0x0033) {
                    ecat->_data.ctrl[c*4+i].controlword = 0x000f;
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0031) == 0x0031) {
                    ecat->_data.ctrl[c*4+i].controlword = 0x0007;
                }
            }
        }
    }

    if (++standup_tick % 1000 < 2) {
        char log_info[256] = {0};
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "ecat%d", ecat->master_idx);
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "status:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %x", ecat->_data.status[i].statusword);
        }
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "cur_toq:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.status[i].actual_torque);
        }
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "cur_pos:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.status[i].actual_postion);
        }

        lwlog_info("%s", log_info);
    }
}

void wquad_squatdown(ecat_mng_t *ecat, int32_t route, bool comb) {
    static uint64_t squatdown_tick = 0;
    static uint8_t stand_err_flag = 0;
    if (comb == true) squatdown_tick = 0;
    if (squatdown_tick <= 2000)
    {
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            if ((ecat->_data.status[i].statusword&0x0008) == 0x0008 || ecat->_data.status[i].error_code != 0) {
                if (squatdown_tick % 500 == 0) {
                    lwlog_err("ecat%d actuator%d fault, errorcode:%x",ecat->master_idx, i, ecat->_data.status[i].error_code);
                }
                if (squatdown_tick > 1000) {
                    ecat->_data.ctrl[i].controlword = 0x0080;
                    stand_err_flag = 0;
                }
            }
        }
    } else {
        for (uint8_t c = 0; c < ecat->slave_num/4; ++c) {
            for (uint8_t i = 0; i < 3; ++i) {
                if ((ecat->_data.status[c*4+i].statusword & 0x0008) == 0x0008) {
                    if (stand_err_flag != 1) {
                        squatdown_tick = 0;
                        stand_err_flag = 1;
                    }
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0037) == 0x0037) {
                    switch (i) {
                    case 0:
                        ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                        ecat->_data.ctrl[c*4+i].profile_velocity = 50000;
                        ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_r):(b_zero_point[c].hip_r);
                        ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                        break;
                    case 1:
                        ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                        ecat->_data.ctrl[c*4+i].profile_velocity = (350000/3.5556);
                        ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].hip_p):(b_zero_point[c].hip_p);
                        ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                        break;
                    case 2:
                        ecat->_data.ctrl[c*4+i].target_mode = 0x01;
                        ecat->_data.ctrl[c*4+i].profile_velocity = 350000;
                        ecat->_data.ctrl[c*4+i].target_position = (ecat->master_idx <= 1)?(f_zero_point[c].knee):(b_zero_point[c].knee);
                        ecat->_data.ctrl[c*4+i].controlword = 0x003f;
                        break;
                    case 3:
                        break;
                    default:
                        break;
                    }
                    if ((ecat->_data.status[c*4+i].statusword&0x1000) == 0x1000) {
                        ecat->_data.ctrl[c*4+i].controlword = 0x002f;
                    }
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0033) == 0x0033) {
                    ecat->_data.ctrl[c*4+i].controlword = 0x000f;
                } else if ((ecat->_data.status[c*4+i].statusword & 0x0031) == 0x0031) {
                    ecat->_data.ctrl[c*4+i].controlword = 0x0007;
                }
            }
        }
    }

    if (++squatdown_tick % 1000 < 2) {
        char log_info[256] = {0};
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "ecat%d", ecat->master_idx);
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "status:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %x", ecat->_data.status[i].statusword);
        }
        // snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        // snprintf(&log_info[strlen(log_info)], sizeof(log_info), "tar_pos:");
        // for (uint8_t i = 0; i < ecat->slave_num; ++i) {
        //     snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.ctrl[i].target_position);
        // }
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "cur_toq:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.status[i].actual_torque);
        }
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "\n");
        snprintf(&log_info[strlen(log_info)], sizeof(log_info), "cur_pos:");
        for (uint8_t i = 0; i < ecat->slave_num; ++i) {
            snprintf(&log_info[strlen(log_info)], sizeof(log_info), " %d", ecat->_data.status[i].actual_postion);
        }

        lwlog_info("%s", log_info);
    }
}
