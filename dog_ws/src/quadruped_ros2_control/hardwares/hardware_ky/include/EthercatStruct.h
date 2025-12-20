#pragma once

#include <ecrt.h>

#define ISMC            0x00418108U, 0x00009252U

#define MAXJONITSNUMBER     12
#define LEGJOINTSNUMBER     4
#define LEGNUMBER           2
#define Slave_Num       LEGJOINTSNUMBER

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

struct Diamond_PDOS {
    uint32_t controlword;
    uint32_t target_position;
    uint32_t velocity_offset;
    uint32_t torque_offset;
    uint32_t target_velocity;
    uint32_t target_torque;
    uint32_t modes_of_operation;
    uint32_t statusword;
    uint32_t position_actual_value;
    uint32_t velocity_actual_value;
    uint32_t torque_actual_value;
    uint32_t modes_of_operation_display;
};

struct Diamond_Entries {
    struct Diamond_PDOS pdos[Slave_Num];
};


struct MotorCommandInfo
{
    double joint_torque_command_;
    double joint_position_command_;
    double joint_velocities_command_;
    double joint_kp_command_;
    double joint_kd_command_;
    double mode_;
};

struct MotorDataInfo
{
    int32_t joint_position_;
    int32_t joint_velocities_;
    int32_t joint_effort_;
    uint16_t status_word_;
};

struct LegCommandInfo
{
    struct MotorCommandInfo motor_command_1;
    struct MotorCommandInfo motor_command_2;
    struct MotorCommandInfo motor_command_3;
    struct MotorCommandInfo motor_command_4;
};

struct LegDataInfo
{
    struct MotorDataInfo motor_data_1;
    struct MotorDataInfo motor_data_2;
    struct MotorDataInfo motor_data_3;
    struct MotorDataInfo motor_data_4;
};

struct LegInfo
{
    struct MotorDataInfo data_info_[LEGJOINTSNUMBER];
    struct MotorCommandInfo command_info_[LEGJOINTSNUMBER];
};

struct DogLegsDataInfo
{
    struct LegCommandInfo command_info_[MAXJONITSNUMBER/LEGJOINTSNUMBER];
    struct LegDataInfo data_info_[MAXJONITSNUMBER/LEGJOINTSNUMBER];
};

struct pdos_t {
    uint32_t controlword;
    uint32_t target_position;
    uint32_t profile_velocity;
    uint32_t target_velocity;
    uint32_t target_torque;
    uint32_t torque_offset;
    uint32_t position_loop_kp;
    uint32_t velocity_loop_kp;
    uint32_t modes_of_operation;
    uint32_t statusword;
    uint32_t error_code;
    uint32_t position_actual_value;
    uint32_t velocity_actual_value;
    uint32_t torque_actual_value;
    uint32_t modes_of_operation_display;
};

extern ec_pdo_entry_info_t slave_0_pdo_entries[];
extern ec_pdo_info_t slave_0_pdos[];
extern ec_sync_info_t slave_0_syncs[];
extern ec_pdo_entry_info_t slave_1_pdo_entries[];
extern ec_pdo_info_t slave_1_pdos[];
extern ec_sync_info_t slave_1_syncs[];
extern ec_pdo_entry_info_t slave_2_pdo_entries[];
extern ec_pdo_info_t slave_2_pdos[];
extern ec_sync_info_t slave_2_syncs[];
extern ec_pdo_entry_info_t slave_3_pdo_entries[];
extern ec_pdo_info_t slave_3_pdos[];
extern ec_sync_info_t slave_3_syncs[];
extern ec_pdo_entry_reg_t domain_regs[];
extern struct Diamond_Entries entries;
