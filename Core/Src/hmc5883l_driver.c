#include "hmc5883l_driver.h"
#include "main.h"
#include <math.h>
#include <string.h>


extern I2C_HandleTypeDef hi2c1;        
#define COMPASS_I2C     (&hi2c1)
#define HMC5883L_ADDR   (0x1E << 1)    

static bool port_write_reg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(COMPASS_I2C, HMC5883L_ADDR, reg, 1, &value, 1, 20) == HAL_OK;
}

static bool port_read_regs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    return HAL_I2C_Mem_Read(COMPASS_I2C, HMC5883L_ADDR, reg, 1, buf, len, 20) == HAL_OK;
}


#define REG_CONFIG_A    0x00
#define REG_CONFIG_B    0x01
#define REG_MODE        0x02
#define REG_DATA_X_MSB  0x03   /* 6 bytes from here = X,Z,Y (not X,Y,Z), MSB first per axis */
#define REG_STATUS      0x09   /* bit0 = data ready */
#define REG_ID_A        0x0A   /* REG_ID_A..C should read back ASCII 'H','4','3' */

#define CONFIG_A_NORMAL          0x70   /* 8-sample average, 15 Hz, normal measurement    */
#define CONFIG_A_POSITIVE_BIAS   0x71   /* same, but injects the self-test field           */
#define CONFIG_B_GAIN_DEFAULT    0xA0   /* ~390 LSB/gauss — a reasonable default gain      */
#define MODE_CONTINUOUS          0x00
#define MODE_SINGLE               0x01

static hmc5883l_data_t g_data;
static int16_t          cal_offset_x = 0, cal_offset_y = 0;

static void read_axes(int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t raw[6];
    port_read_regs(REG_DATA_X_MSB, raw, 6);
    *x = (int16_t)((raw[0] << 8) | raw[1]);
    *z = (int16_t)((raw[2] << 8) | raw[3]);
    *y = (int16_t)((raw[4] << 8) | raw[5]);
}

bool hmc5883l_init(void)
{
    memset(&g_data, 0, sizeof(g_data));

    uint8_t id[3] = {0};
    if (!port_read_regs(REG_ID_A, id, 3) || id[0] != 'H' || id[1] != '4' || id[2] != '3') {
        return false;   
    }

    port_write_reg(REG_CONFIG_A, CONFIG_A_NORMAL);
    port_write_reg(REG_CONFIG_B, CONFIG_B_GAIN_DEFAULT);
    port_write_reg(REG_MODE, MODE_CONTINUOUS);
    return true;
}

void hmc5883l_update(void)
{
    uint8_t status = 0;
    if (!port_read_regs(REG_STATUS, &status, 1) || !(status & 0x01)) {
        return;   
    }

    int16_t x, y, z;
    read_axes(&x, &y, &z);

    g_data.raw_x = (int16_t)(x - cal_offset_x);
    g_data.raw_y = (int16_t)(y - cal_offset_y);
    g_data.raw_z = z;

    float heading = atan2f((float)g_data.raw_y, (float)g_data.raw_x) * (180.0f / (float)M_PI);
    if (heading < 0.0f) heading += 360.0f;
    g_data.heading_deg = heading;

    g_data.data_valid       = true;
    g_data.last_update_tick = HAL_GetTick();
}

bool hmc5883l_is_healthy(void)
{
    return (HAL_GetTick() - g_data.last_update_tick) < 500;
}

const hmc5883l_data_t* hmc5883l_get_data(void)
{
    return &g_data;
}

void hmc5883l_set_hard_iron_offset(int16_t offset_x, int16_t offset_y)
{
    cal_offset_x = offset_x;
    cal_offset_y = offset_y;
}

hmc5883l_selftest_result_t hmc5883l_run_self_test(void)
{
    hmc5883l_selftest_result_t result = {0};
    int16_t m1_x, m1_y, m1_z, m2_x, m2_y, m2_z;

    /* M1: one normal-mode reading — ambient field only */
    port_write_reg(REG_CONFIG_A, CONFIG_A_NORMAL);
    port_write_reg(REG_MODE, MODE_SINGLE);
    HAL_Delay(7);   
    read_axes(&m1_x, &m1_y, &m1_z);

    /* M2: one reading with the chip's own known test field also injected */
    port_write_reg(REG_CONFIG_A, CONFIG_A_POSITIVE_BIAS);
    port_write_reg(REG_MODE, MODE_SINGLE);
    HAL_Delay(7);
    read_axes(&m2_x, &m2_y, &m2_z);

    result.delta_x = (int16_t)(m2_x - m1_x);
    result.delta_y = (int16_t)(m2_y - m1_y);
    result.delta_z = (int16_t)(m2_z - m1_z);

   
    result.passed = (result.delta_x > 10) && (result.delta_y > 10) && (result.delta_z > 10);

   
    port_write_reg(REG_CONFIG_A, CONFIG_A_NORMAL);
    port_write_reg(REG_MODE, MODE_CONTINUOUS);

    return result;
}
