
#include "r_cg_macrodriver.h"
#include "r_cg_userdefine.h"
#include "r_cg_sau.h"
#include "r_cg_rtc.h"
#include "r_cg_macrodriver.h"
#include "r_cg_userdefine.h"
#include "r_cg_intp.h"
#include "r_cg_sau.h"
#include "r_cg_tau.h"
#include "24cxx.h"
#include "device.h"
#include "hum.h"
//#include "rad.h"
#include "irc.h"
#include "elora.h"
#include "modbus.h"
#include "string.h"
#include "stdio.h"



static struct 
{ 
	unsigned char  send_buf[96];
	unsigned char  recv_buf[64];
	unsigned char  rec_pos;
	
        unsigned char  recv_cfg_buf[64];
        unsigned char  send_cfg_buf[64];
	unsigned char  rec_cfg_pos;
	
	modbus_param_t param;
}
modbusMisc=
{
	{0},
	{0},
	 0,
	 
	{0},
	 0, 
	 
    {0}
};

static void * const modbus_data_map[]=
{
    &modbusMisc.param.addr,
    &modbusMisc.param.baud,
    &device_comps.calibration_param.dot,
    &device_comps.calibration_param.unit,
    &device_comps.current_press,
    &device_comps.calibration_param.y[3],
    &device_comps.current_temp,
    &device_comps.battery_voltage,
    &device_comps.coe_threshold_param.press,
    &device_comps.coe_threshold_param.temp,
};

/*static void * const modbus_rad_data_map[]=
{
//    &radComps.average_high_cm,
  //  &radComps.average_high_mm,
  //  &radComps.position_height_cm,
 //   &radComps.position_height_mm,
 //   &device_comps.radar_param.total_high_mm,
  //  &device_comps.radar_param.coe_threshold_param
};*/



static int read_modbus_param(void  *buf,int len )
{
     return _24cxx_comps.read(MD_MODBUS_PARAM_START_ADDR,buf,len);
}

static int save_modbus_param(void const *buf,int len )
{
    modbus_param_t *param_pt = (modbus_param_t *)buf;
    param_pt->cs = Check_Sum_5A(buf, &param_pt->cs - (unsigned char *)buf);
    return _24cxx_comps.write(MD_MODBUS_PARAM_START_ADDR,buf,len);
}


static unsigned int generateCRC(unsigned char *buffer, unsigned int messageLength)
{
	unsigned int crc = 0xFFFF;
	int i, j = 0;
	for (i = 0;i < messageLength;i++)
	{
		crc ^= buffer[i];
		for (j = 8; j != 0; j--)
		{
			if ((crc & 0x0001) != 0)
			{
				crc >>= 1;
				crc ^= 0xA001;
			}
			else
			{
				crc >>= 1;
			}
		}
	}
	
	return crc;
}




static unsigned char Pro_modbus(unsigned char Cmd,unsigned char *buf,int len)
{
	int i=0;
	unsigned int crc;
	long tmp;
	
	unsigned int addr=((unsigned int)buf[2]<<8)+buf[3];
	if(Cmd==0x03)//Read
	{
		unsigned int num=((unsigned int)buf[4]<<8)+buf[5];
		int k;
		if(addr==0x40)//ser_num
		{
            modbusMisc.send_buf[i++]=modbusMisc.param.addr;
            modbusMisc.send_buf[i++]=Cmd;
            modbusMisc.send_buf[i++]=4*2;//length
            memcpy(&modbusMisc.send_buf[i],&device_comps.device_sensor.ser_num[0],sizeof(device_comps.device_sensor.ser_num));
            i+=sizeof(device_comps.device_sensor.ser_num);
            crc=generateCRC(modbusMisc.send_buf, i);
            modbusMisc.send_buf[i++]=crc;
            modbusMisc.send_buf[i++]=crc>>8;
	        modbusComps.write(modbusMisc.send_buf,i);
            return len;
		}
	
         else if((addr<10)&&(num+addr<11))
		 {
    		
                modbusMisc.send_buf[i++]=modbusMisc.param.addr;
                modbusMisc.send_buf[i++]=Cmd;
                modbusMisc.send_buf[i++]=num*2;//length
                for(k=0;k<num;k++)
                {
                    if(addr==0||addr==1||addr==3||addr==7)//addr, baud,measure_unit battery_voltage
                    {   
                        modbusMisc.send_buf[i++] =0;
                        modbusMisc.send_buf[i++] =*((unsigned char *)modbus_data_map[addr++]);
                    }
                    else if(addr==2)//dot
                    {
                        modbusMisc.send_buf[i++] =0;
                        modbusMisc.send_buf[i++] =(*((unsigned char *)modbus_data_map[addr++]))-2;
                    }
                    else if(addr==4||addr==5)//press full
                    {
                        modbusMisc.send_buf[i++] =*((long *)modbus_data_map[addr])/100>>8;
                        modbusMisc.send_buf[i++] =*((long *)modbus_data_map[addr++])/100;
                    }
                    else if(addr==6||addr==8||addr==9)//6 8 9 temp press_coi temp_coi
                    {
                        modbusMisc.send_buf[i++] =*((int*)modbus_data_map[addr])>>8;
                        modbusMisc.send_buf[i++] =*((int*)modbus_data_map[addr++]);
                    }
                    else
                    {
                        return 1;
                    }   
                }
                crc=generateCRC(modbusMisc.send_buf, i);
                modbusMisc.send_buf[i++]=crc;
                modbusMisc.send_buf[i++]=crc>>8;
                modbusComps.write(modbusMisc.send_buf,i);
    		    return len;
             
         }
     
       /*  else if((addr>0x2f)&&(addr<0x32)&&(num+addr<0x33))
         {
            modbusMisc.send_buf[i++]=modbusMisc.param.addr;
            modbusMisc.send_buf[i++]=Cmd;
            modbusMisc.send_buf[i++]=num*2;//length
            for(k=0;k<num;k++)
            {
                if(addr==0x30)
                {
                    modbusMisc.send_buf[i++] =device_comps.coe_threshold_param.current>>8;
                    modbusMisc.send_buf[i++] =device_comps.coe_threshold_param.current;
                    addr++;
                }
                else if(addr==0x31)//
                {
                    
                    modbusMisc.send_buf[i++] =device_comps.current_4_20ma>>8;
                    modbusMisc.send_buf[i++] =device_comps.current_4_20ma;
                    addr++;
                }
                else
                {
                    return 1;
                }   
            }
            crc=generateCRC(modbusMisc.send_buf, i);
            modbusMisc.send_buf[i++]=crc;
            modbusMisc.send_buf[i++]=crc>>8;
            modbusComps.write(modbusMisc.send_buf,i);
            return len;
         }*/
         else if(addr==0x2001)
         {
            modbusMisc.send_buf[i++]=modbusMisc.param.addr;
            modbusMisc.send_buf[i++]=Cmd;
            modbusMisc.send_buf[i++]=num*2;//length
            
            modbusMisc.send_buf[i++] =0;
            modbusMisc.send_buf[i++] =modbusMisc.param.addr;
            
            crc=generateCRC(modbusMisc.send_buf, i);
            modbusMisc.send_buf[i++]=crc;
            modbusMisc.send_buf[i++]=crc>>8;
            modbusComps.write(modbusMisc.send_buf,i);
            return len;
         }
         else 
         {
            return 1;
         }
    }
	else if(Cmd==6)//Write
	{
        if(addr==0||addr==0x2001)
        {
            modbusMisc.send_buf[i++]=buf[5];
        } 
        else
        {
            modbusMisc.send_buf[i++]=modbusMisc.param.addr;
        }
		modbusMisc.send_buf[i++]=Cmd;
		modbusMisc.send_buf[i++]=buf[2];
		modbusMisc.send_buf[i++]=buf[3];
		modbusMisc.send_buf[i++]=buf[4];
		modbusMisc.send_buf[i++]=buf[5];;
	    switch(addr)
	    {
       
         	 case 0:                //addr
                modbusMisc.param.addr=buf[5];
                modbusMisc.param.cs=Check_Sum_5A(&modbusMisc.param, &modbusMisc.param.cs-(unsigned char *)&modbusMisc.param);
                modbusComps.save_param(&modbusMisc.param,sizeof(modbusMisc.param));
                break;
                
		  case 1:                //baud
		        tmp=buf[5];
		        if(tmp>0&&tmp<5)
		        {
    				modbusMisc.param.baud=tmp;
    				
                    modbusMisc.param.cs=Check_Sum_5A(&modbusMisc.param, &modbusMisc.param.cs-(unsigned char *)&modbusMisc.param);
        			modbusComps.save_param(&modbusMisc.param,sizeof(modbusMisc.param));
        			modbusComps.sw._bit.baud_modified=1;
        		}
				break;
        
		   case 5:                //radar_param.coe_threshold_param
    	       /* tmp=((unsigned int)buf[4]<<8)+buf[5];
    	        if(tmp>=7000&&tmp<=13000)
    	        {
                	device_comps.radar_param.coe_threshold_param=tmp;
                	device_comps.radar_param.cs=Check_Sum_5A(&device_comps.radar_param, & device_comps.radar_param.cs-(unsigned char *)&device_comps.radar_param);
	                device_comps.save_radar_param(&device_comps.radar_param,sizeof(device_comps.radar_param));
        		}*/
                break;
		   case 8:                //press_coe
		        tmp=((unsigned int)buf[4]<<8)+buf[5];
		        if(tmp>=7000&&tmp<=13000)
		        {
                	device_comps.coe_threshold_param.press=tmp;
                	device_comps.coe_threshold_param.cs=Check_Sum_5A(&device_comps.coe_threshold_param, &device_comps.coe_threshold_param.cs-(unsigned char *)&device_comps.coe_threshold_param);
        			device_comps.save_coe_threshold_param(&device_comps.coe_threshold_param,sizeof(device_comps.coe_threshold_param));
        		}
                break;
		  	
		   case 9:                //temp_coe
		        tmp=((unsigned int)buf[4]<<8)+buf[5];
		        if(tmp>=7000&&tmp<=13000)
		        {
                     device_comps.coe_threshold_param.temp=tmp;
                     device_comps.coe_threshold_param.cs=Check_Sum_5A(&device_comps.coe_threshold_param, &device_comps.coe_threshold_param.cs-(unsigned char *)&device_comps.coe_threshold_param);
        			 device_comps.save_coe_threshold_param(&device_comps.coe_threshold_param,sizeof(device_comps.coe_threshold_param));
    			}
                 break;
          /*  case 0x30:                //current_coe
		        tmp=((unsigned int)buf[4]<<8)+buf[5];
		        if(tmp>=7000&&tmp<=13000)
		        {
                     		device_comps.coe_threshold_param.current=tmp;
                     		device_comps.coe_threshold_param.cs=Check_Sum_5A(&device_comps.coe_threshold_param, &device_comps.coe_threshold_param.cs-(unsigned char *)&device_comps.coe_threshold_param);
        			device_comps.save_coe_threshold_param(&device_comps.coe_threshold_param,sizeof(device_comps.coe_threshold_param));
    			}
                break; */

            case 0x2001:                //addr
				modbusMisc.param.addr=buf[5];
                modbusMisc.param.cs=Check_Sum_5A(&modbusMisc.param, &modbusMisc.param.cs-(unsigned char *)&modbusMisc.param);
    			modbusComps.save_param(&modbusMisc.param,sizeof(modbusMisc.param));
    			break;    
		   default:       
					return 1;	
		}
		crc=generateCRC(modbusMisc.send_buf, i);
		modbusMisc.send_buf[i++]=crc;
		modbusMisc.send_buf[i++]=crc>>8;
		modbusComps.write(modbusMisc.send_buf,i);
		return len;
		
	}
	else if(Cmd==0x10)//many bytes wirte
	{
        switch(addr)
        {
            case 0x40://write ser_num
                memcpy(device_comps.device_sensor.ser_num,&buf[7],8);
            	device_comps.device_sensor.cs=Check_Sum_5A(&device_comps.device_sensor.ser_num, &device_comps.device_sensor.cs-(unsigned char *)&device_comps.device_sensor.ser_num);
            	device_comps.save_device_sensor(&device_comps.device_sensor.ser_num,sizeof(device_comps.device_sensor));
            	break;
        	case 0x04://rad radar_param:total height
             
                break;
        	
        	default:
        	        return 1;
        }	        
        modbusMisc.send_buf[i++]=modbusMisc.param.addr;
        modbusMisc.send_buf[i++]=Cmd;
        modbusMisc.send_buf[i++]=buf[2];
        modbusMisc.send_buf[i++]=buf[3];
        modbusMisc.send_buf[i++]=buf[4];
        modbusMisc.send_buf[i++]=buf[5];
        crc=generateCRC(modbusMisc.send_buf, i);
		modbusMisc.send_buf[i++]=crc;
		modbusMisc.send_buf[i++]=crc>>8;
		modbusComps.write(modbusMisc.send_buf,i);
		return len;
	}
	return 1;
	
}

static unsigned char Check_modbus_Com(unsigned char *Rec_Data,unsigned char Rec_Pos)
{
    int len;
	if(modbusComps.sw._bit.busy)
	{
	    return 0;
	}
	if(Rec_Pos<2)
	{
		return 0;
	}
	if(Rec_Data[0]!=modbusMisc.param.addr&&Rec_Data[0]!=0)
	{
		return 1;
	}
	if(Rec_Data[1]!=0x03&&Rec_Data[1]!=0x06&&Rec_Data[1]!=0x10)
	{
		return 1;
	}
	if(Rec_Pos<8)
	{
		return 0;
	}
	if(Rec_Data[1]==0x10)
	{
        if(Rec_Data[6]!=8&&Rec_Data[6]!=4)
        {
            return 1;
        }
        if(Rec_Pos<Rec_Data[6]+9) 
        {
            return 0;
        }
        len=Rec_Data[6]+9;
	}
	else 
	{
	  len=8;
	}
	if(((unsigned int)Rec_Data[len-1]<<8)+Rec_Data[len-2]!=generateCRC(Rec_Data,len-2))
	{
		return 1;
	}
	return Pro_modbus(Rec_Data[1],Rec_Data,len);
}


static unsigned char pro_modbus_config(unsigned char cmd,unsigned char *buf,int len)
{
    
     return 1;
 }
 
static unsigned char Check_Sum(unsigned char *Data,unsigned char Len)
{
	unsigned char Sum=0;
	unsigned char i=0;
	for(i=0;i<Len;i++)
	{
		Sum+=Data[i];
	}
	return Sum;
}


static void Deal_modbus(void)
{
	unsigned char err=0;
	do
	{
		err=Check_modbus_Com(modbusMisc.recv_buf,modbusMisc.rec_pos); 
		if(err>0)
		{	
			DI();
			memcpy(modbusMisc.recv_buf,modbusMisc.recv_buf+err,modbusMisc.rec_pos-=err);
			EI();
    		}
		
	}
    while (err>0);

   
	
}

static void  modbusComps_task_handle(void)
{
    static int init_once=1;
    if(init_once)
    {
        modbusComps.read_param(&modbusMisc.param,sizeof(modbusMisc.param));
        if(modbusMisc.param.cs!=Check_Sum_5A(&modbusMisc.param, &modbusMisc.param.cs-(unsigned char *)&modbusMisc.param))
        {
            modbusMisc.param.baud=3;
        }
        if(modbusMisc.param.baud==0||modbusMisc.param.baud>4)
        {
            modbusMisc.param.baud=3;
        }
       #ifndef MD_MODBUS
        modbusComps.sw._bit.runing=0;
       #else
	     modbusComps.sw._bit.runing=1;
         modbusComps.modify_baud(modbusMisc.param.baud,0);
         enable_modbus_receive();
	#endif  
        init_once=0;
    }
   if(modbusComps.sw._bit.runing)
   {
        Deal_modbus();
   }
}

static void write_modbus(unsigned char * const buf,unsigned int len)
{
    if(len>0)
    {
        enable_modbus_send();
        disable_modbus_receive();  
        modbusComps.sw._bit.busy=1;
        R_UART0_Send(buf,len);
    }
}

modbusComps_t modbusComps=
{
    modbusMisc.recv_buf,
    &modbusMisc.rec_pos,
   
    30,
    
    modbusMisc.recv_cfg_buf,
    modbusMisc.send_cfg_buf,
    &modbusMisc.rec_cfg_pos,
    
    &modbusMisc.param,
    {0},

    read_modbus_param,
    save_modbus_param,
    modbus_modify_baud,
    write_modbus,
    modbusComps_task_handle
};




