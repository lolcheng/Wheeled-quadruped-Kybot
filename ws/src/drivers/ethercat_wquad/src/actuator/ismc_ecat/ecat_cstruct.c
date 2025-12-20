#include "ecat_cstruct.h"
#include <ecrt.h>

ec_pdo_entry_info_t slave_pdo_entries[] = {
    {0x6040, 0x00, 16}, /* Controlword */
    {0x607a, 0x00, 32}, /* Target position */
    {0x6081, 0x00, 32}, /* Profile velocity */
    {0x60ff, 0x00, 32}, /* Target velocity */
    {0x6071, 0x00, 16}, /* Target torque */
    {0x60b2, 0x00, 16}, /* Torque offset */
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
    {0x1600, 8, slave_pdo_entries + 0}, /* Reference process data mapping */
    {0x1a00, 7, slave_pdo_entries + 8}, /* FeedBack process data mapping */
};

ec_sync_info_t slave_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, slave_pdos + 0, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, slave_pdos + 1, EC_WD_DISABLE},
    {0xff, EC_DIR_INVALID, 0, NULL, EC_WD_DEFAULT}
};
