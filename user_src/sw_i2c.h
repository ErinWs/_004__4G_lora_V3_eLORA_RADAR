#ifndef SW_I2C_H
#define SW_I2C_H


typedef struct SW_I2C_COMPONENTS
{
	char *desc;
	uint8_t (*const init)(void);
	uint8_t (*const write)(unsigned int addr,  void const *data, unsigned int n);
	uint8_t (*const read )(unsigned int addr,  void       *data, unsigned int n);
}sw_i2c_comps_t;

extern sw_i2c_comps_t sw_i2c_comps;
#endif

