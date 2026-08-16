#ifndef HMC5883L_DRIVER_H
#define HMC5883L_DRIVER_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int16_t  raw_x, raw_y, raw_z;   
    float    heading_deg;           
    bool     data_valid;
    uint32_t last_update_tick;
} hmc5883l_data_t;


typedef struct {
    bool    passed;
    int16_t delta_x, delta_y, delta_z;   
} hmc5883l_selftest_result_t;

bool                          hmc5883l_init(void);
void                          hmc5883l_update(void);       
bool                          hmc5883l_is_healthy(void);
const hmc5883l_data_t*        hmc5883l_get_data(void);
void                          hmc5883l_set_hard_iron_offset(int16_t offset_x, int16_t offset_y);


hmc5883l_selftest_result_t   hmc5883l_run_self_test(void);

#endif /* HMC5883L_DRIVER_H */
