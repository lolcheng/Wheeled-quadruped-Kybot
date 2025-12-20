#ifndef __ECAT_CSTRUCT_H
#define __ECAT_CSTRUCT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

typedef struct ismc_pdos {
    uint32_t controlword;
    uint32_t target_position;
    uint32_t profile_velocity;
    uint32_t target_velocity;
    uint32_t target_torque;
    uint32_t torque_offset;
    uint32_t modes_of_operation;
    uint32_t statusword;
    uint32_t error_code;
    uint32_t position_actual_value;
    uint32_t velocity_actual_value;
    uint32_t torque_actual_value;
    uint32_t modes_of_operation_display;
}pdos_t;

#ifdef __cplusplus
}
#endif

#endif //__ECAT_CSTRUCT_H