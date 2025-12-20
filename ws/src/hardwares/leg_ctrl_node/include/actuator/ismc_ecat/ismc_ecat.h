#ifndef __ISMC_ECAT_H
#define __ISMC_ECAT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "ecrt.h"
#include "ecat_cstruct.h"

#define DIAMOND_PLUS_I      1
#define DIAMOND_PLUS_II     2
#define ISMC_HW_VERSION DIAMOND_PLUS_II
#if (ISMC_HW_VERSION == DIAMOND_PLUS_I)
#define ISMC        0x00418108U, 0x00009252U
#define ISMC_ID     0x00418108U
#define ISMC_CODE   0x00009252U
#elif (ISMC_HW_VERSION == DIAMOND_PLUS_II)
#define ISMC        0x00418108U, 0x00000002U
#define ISMC_ID     0x00418108U
#define ISMC_CODE   0x00000002U
#endif

#define MAX_MASTER_NUM      4
#define MAX_SLAVE_MOUNT     8

#define WATCH_DOG_TIME      5000

typedef struct {
    uint16_t controlword;
    int32_t target_position;
    uint32_t profile_velocity;
    int32_t target_velocity;
    int16_t target_torque;
    int16_t torque_offset;
    // int32_t position_kp;    //1:80 2:80 3:80 4:80
    // int32_t velocity_kp;    //1:400 2:400 3:600 4:200
    uint8_t target_mode;
}ismc_ctrl_t;
typedef struct {
    uint16_t statusword;
    uint16_t error_code;
    int32_t actual_postion;
    int32_t actual_velocity;
    int16_t actual_torque;
    uint8_t acutal_mode;
}ismc_status_t;
typedef struct {
    ismc_ctrl_t *ctrl;
    ismc_status_t *status;
}ismc_data_t;

typedef struct {
    uint8_t master_idx;
    ec_master_t *master;
    ec_domain_t *domain;
    uint8_t *domain_pd;
    uint8_t slave_num;
    ec_slave_config_t *sc[MAX_SLAVE_MOUNT];
    ec_pdo_entry_reg_t *entry_regs;
    pdos_t *pdo_entries;
    ismc_data_t _data;
}ecat_mng_t;

struct wquad_odom{
    float velc_x;
    float velc_y;
    float omiga_z;
};

int ismc_ec_init(ecat_mng_t *ecat);
void ismc_wc_check(void *arg);
void ismc_do_ctrl(void *arg);
void wquad_squatdown_demo(void *arg);
void wquad_standup_demo(void *arg);
void wquad_status_update(void *arg);
void wquad_move_demo(void *arg, struct wquad_odom *odom);

#ifdef __cplusplus
}
#endif

#endif
