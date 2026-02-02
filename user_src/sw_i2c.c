/*****************************************************************************/
#include "r_cg_macrodriver.h"
#include "r_cg_userdefine.h"
#include  "sw_i2c.h"




#define   MD_SW_I2C_VCC_HIGH     do{NOP();} while(0)
#define   MD_SW_I2C_VCC_LOW      do{NOP();} while(0)

#define   MD_SW_I2C_SCL_HIGH     P0_bit.no1=1
#define   MD_SW_I2C_SCL_LOW      P0_bit.no1=0
#define   MD_SW_I2C_SCL_HIGH     P0_bit.no1=1
#define   MD_SW_I2C_SCL_LOW      P0_bit.no1=0
#define   MD_SW_I2C_SCL_IN       PM0_bit.no1=1
#define   MD_SW_I2C_SCL_OUT      PM0_bit.no1=0 
#define   MD_SW_I2C_GET_SCL      P0_bit.no1


#define   MD_SW_I2C_SDA_HIGH     P0_bit.no5=1
#define   MD_SW_I2C_SDA_LOW      P0_bit.no5=0
#define   MD_SW_I2C_SDA_IN       PM0_bit.no5=1
#define   MD_SW_I2C_SDA_OUT      PM0_bit.no5=0 
#define   MD_SW_I2C_GET_SDA      P0_bit.no5

                              
#define  MD_SW_I2C_STATUS_TRUE     0
#define  MD_SW_I2C_STATUS_FALSE    1
#define  MD_SW_I2C_RETURN_FALSE    {MD_SW_I2C_VCC_LOW;MD_SW_I2C_SCL_IN;MD_SW_I2C_SDA_IN;return MD_SW_I2C_STATUS_FALSE;}
#define  MD_SW_I2C_RETURN_TRUE     {MD_SW_I2C_VCC_LOW;MD_SW_I2C_SCL_IN;MD_SW_I2C_SDA_IN;return MD_SW_I2C_STATUS_TRUE;}

//static void DelayMs(int16_t TimeMs)
//{
//	volatile int16_t j;
//	int16_t  i;
//	for(j=0;j<TimeMs*10;j++)
//	{		
//		i=97;	//100us at 8Mhz
//		while(i>0) 
//		{	
//			i--;
//		}
//	}
//}

static void SW_I2CDelay(void)	
{	
    volatile int8_t i=7;//10us at 8Mhz
	while(i>0)
	{
		i--;
	}
}
static int check_i2c_idle(void)
{
    int idle=0;
    MD_SW_I2C_SCL_IN;
    SW_I2CDelay();
    if(MD_SW_I2C_GET_SCL)
    {
        idle=1;
        MD_SW_I2C_SCL_OUT;
    }
    return idle;
}
static void SW_I2CStart(void)
{
	
	MD_SW_I2C_SCL_HIGH;
	MD_SW_I2C_SDA_IN; 
	SW_I2CDelay(); 
	MD_SW_I2C_SDA_LOW;
	MD_SW_I2C_SDA_OUT;  
	SW_I2CDelay();
	MD_SW_I2C_SCL_LOW;
}

static void SW_I2CStop(void)
{
	MD_SW_I2C_SDA_OUT;
	MD_SW_I2C_SDA_LOW;
	SW_I2CDelay(); 
	MD_SW_I2C_SCL_HIGH; 
	SW_I2CDelay(); 
	MD_SW_I2C_SDA_IN;  
	SW_I2CDelay();
	MD_SW_I2C_SDA_IN;
}
 
static void SW_I2CACK(void)
{
	MD_SW_I2C_SDA_LOW;
	MD_SW_I2C_SDA_OUT;
	SW_I2CDelay(); 
	MD_SW_I2C_SCL_HIGH;
	SW_I2CDelay(); 
	MD_SW_I2C_SCL_LOW;
	SW_I2CDelay(); 
}

static void SW_I2CNOACK(void)
{
	MD_SW_I2C_SDA_IN;
	SW_I2CDelay(); 
	MD_SW_I2C_SCL_HIGH;
	SW_I2CDelay(); 
	MD_SW_I2C_SCL_LOW;
	SW_I2CDelay(); 
}

static int8_t  SW_I2CByteTX(int8_t byte)
{
	int8_t loop = 8;
    while(loop--)
    {
		if(byte & 0x80)  
		{
		   MD_SW_I2C_SDA_HIGH;
		}
		else
		{
			MD_SW_I2C_SDA_LOW;
			MD_SW_I2C_SDA_OUT;
		}
		SW_I2CDelay();
		MD_SW_I2C_SCL_HIGH;
		SW_I2CDelay();
		MD_SW_I2C_SCL_LOW;
		byte  <<= 1;
	} 
	MD_SW_I2C_SDA_IN; 
	SW_I2CDelay();
	MD_SW_I2C_SCL_HIGH;
	SW_I2CDelay();
	if(MD_SW_I2C_GET_SDA == 1)
	{
		
		return MD_SW_I2C_STATUS_FALSE;
	}
	MD_SW_I2C_SCL_LOW;
	SW_I2CDelay();
	return MD_SW_I2C_STATUS_TRUE;
}

static int8_t  SW_I2CByteRX(void)
{
	int8_t byte;
	int8_t loop = 8;
	MD_SW_I2C_SDA_IN;
	do
	{
		byte <<= 1;
		MD_SW_I2C_SCL_HIGH;
		SW_I2CDelay();
		if(MD_SW_I2C_GET_SDA == 1) 
		{
		    byte |= 0x01;
		}
		MD_SW_I2C_SCL_LOW;
		SW_I2CDelay();
		loop--;
	}while(loop > 0);
	return(byte);
}


static uint8_t i2c_write(uint16_t addr,  void const *data, uint16_t n)
{
	int8_t w_wait,SlaveAddr;	
	int8_t const *src=(int8_t *)data;

	MD_SW_I2C_VCC_HIGH;
	SW_I2CDelay();
    if(!check_i2c_idle())
    {
        MD_SW_I2C_RETURN_FALSE;
    }
	SlaveAddr = addr<<1;
	for(w_wait=0; w_wait<4; w_wait++)
	{
		SW_I2CStart();
		if(MD_SW_I2C_STATUS_TRUE == SW_I2CByteTX(SlaveAddr))
		{
		    break;
		}
		SW_I2CStop();
		SW_I2CDelay(); 
    }	
	if(w_wait >= 4) 
	{
	    MD_SW_I2C_RETURN_FALSE;
	}
	while(n--)
	{
		if(MD_SW_I2C_STATUS_FALSE == SW_I2CByteTX(*src++)) 
		{
		    MD_SW_I2C_RETURN_FALSE;
		}
	}	
	SW_I2CStop();
    SW_I2CDelay();
	MD_SW_I2C_RETURN_TRUE;
}

static uint8_t i2c_read(uint16_t addr, void *data, uint16_t n)
{
	int8_t w_wait,SlaveAddr;
	int8_t *dest=(int8_t *)data;
	MD_SW_I2C_VCC_HIGH;
	SW_I2CDelay(); 	
    if(!check_i2c_idle())
    {
        MD_SW_I2C_RETURN_FALSE;
    }
	SlaveAddr =	(addr<<1) | 1;
	for(w_wait=0; w_wait<4; w_wait++)
	{
		SW_I2CStart();
		if(MD_SW_I2C_STATUS_TRUE == SW_I2CByteTX(SlaveAddr))
	    {
		    break;
		}
		SW_I2CStop();
		SW_I2CDelay(); 
	}
	if(w_wait >= 4)
	{
	    MD_SW_I2C_RETURN_FALSE;
	}
	
	while(n--)
	{
		*dest++	= SW_I2CByteRX();
		if(n != 0)
		{
			SW_I2CACK();
		}
		
	}
	SW_I2CNOACK();
	SW_I2CStop();	
	SW_I2CDelay();
   MD_SW_I2C_RETURN_TRUE;
}

static uint8_t i2c_init(void)
{
    int8_t status=MD_SW_I2C_STATUS_FALSE;
    MD_SW_I2C_VCC_LOW;           
    MD_SW_I2C_SCL_IN;            
    MD_SW_I2C_SDA_IN;            
    status=MD_SW_I2C_STATUS_TRUE;
    return status;

}

sw_i2c_comps_t sw_i2c_comps=
{
	"", //int8_t *desc;
	i2c_init,       
	i2c_write,      
	i2c_read       
};


