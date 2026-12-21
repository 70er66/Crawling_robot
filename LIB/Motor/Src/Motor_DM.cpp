#include "Motor_DM.h"

DM_Motor::DM_Motor(DM_MotorType type, uint32_t m_id,uint32_t id, CANbus *bus)
: Motor_Base(id, false, bus),type_(type)
{
	DM_Id=id;
	Master_Id=m_id;
}
void DM_Motor::updateFeedback(const CanFrame& cf) 
{
	if (!matchesFrame(cf))
		return;
	const uint8_t* can_rx_data = cf.data;
	switch(type_)
	{
		case J4310_Type:
		{

      
			Error_num=((can_rx_data[0]>>4)&0x0F);
            p_int = (can_rx_data[1] << 8) | can_rx_data[2];         // 电机位置数据
            v_int = (can_rx_data[3] << 4) | (can_rx_data[4] >> 4);  // 电机速度数据
            i_int = ((can_rx_data[4] & 0xF) << 8) | can_rx_data[5]; // 电机扭矩数据
			T_Mos_int = can_rx_data[6];                             //MOS驱动器的温度
			T_Rotor_int = can_rx_data[7];
            angle = uint_to_float(p_int, P_MIN, P_MAX, 16); // 转子机械角度
            speed = uint_to_float(v_int, V_MIN, V_MAX, 12); // 实际转子转速
            tarque = uint_to_float(i_int, TFF_MIN, TFF_MAX, 12);     // 实际反馈扭矩
			T_mos = static_cast<float>(T_Mos_int);
			T_Rotor=static_cast<float>(T_Rotor_int);
			break;
		}
		case J4340_Type:
		{
			Error_num=((can_rx_data[0]>>4)&0x0F);
            p_int = (can_rx_data[1] << 8) | can_rx_data[2];         // 电机位置数据
            v_int = (can_rx_data[3] << 4) | (can_rx_data[4] >> 4);  // 电机速度数据
            i_int = ((can_rx_data[4] & 0xF) << 8) | can_rx_data[5]; // 电机扭矩数据
			T_Mos_int = can_rx_data[6];                             //MOS驱动器的温度
			T_Rotor_int = can_rx_data[7];
            angle = uint_to_float(p_int, P_MIN, P_MAX, 16); // 转子机械角度
            speed = uint_to_float(v_int, V_MIN, V_MAX, 12); // 实际转子转速
            tarque = uint_to_float(i_int, TFF_MIN, TFF_MAX, 12);     // 实际反馈扭矩
			T_mos = static_cast<float>(T_Mos_int);
			T_Rotor=static_cast<float>(T_Rotor_int);
			break;
			
		}
		case M3519_Type:
		{
			Error_num=((can_rx_data[0]>>4)&0x0F);
            p_int = (can_rx_data[1] << 8) | can_rx_data[2];         // 电机位置数据
            v_int = (can_rx_data[3] << 4) | (can_rx_data[4] >> 4);  // 电机速度数据
            i_int = ((can_rx_data[4] & 0xF) << 8) | can_rx_data[5]; // 电机扭矩数据
			T_Mos_int = can_rx_data[6];                             //MOS驱动器的温度
			T_Rotor_int = can_rx_data[7];
            angle = uint_to_float(p_int, P_MIN, P_MAX, 16); // 转子机械角度
            speed = uint_to_float(v_int, V_MIN, V_MAX, 12); // 实际转子转速
            tarque = uint_to_float(i_int, TFF_MIN, TFF_MAX, 12);     // 实际反馈扭矩
			T_mos = static_cast<float>(T_Mos_int);
			T_Rotor=static_cast<float>(T_Rotor_int);
			break;
		}
	}
}
void DM_Motor::setTargetTotalAngle(float v_target ,float totalAngle_set)
{
	
	V_des=(v_target*pi)/180;
	P_des=(totalAngle_set*pi)/180;
	dm_mode_=MOTOR_POSVEL_MODE;
	control_mode_=MOTOR_POSVEL_MODE;
}

void DM_Motor::setTargetRPM(float rpm_set)
{
	V_des=(rpm_set*2.0f*pi)/60.0f;
	dm_mode_=MOTOR_VEL_MODE;
	control_mode_=MOTOR_VEL_MODE;
}

void DM_Motor::setMIT(float pos,float vel,float kp, float kd ,float t_ff )
{
	P_des=(pos*pi)/180;
	V_des=(vel*pi)/180;
	Kp=kp;
	Kd=kd;
	T_ff=t_ff;
	dm_mode_=MOTOR_MIT_MODE;
	control_mode_=MOTOR_MIT_MODE;
}

void DM_Motor::setFORCEPOS(float pos ,float vel ,float i)
{
	if(type_==J4310_Type||type_==J4340_Type)
	{
		P_des=(pos*pi)/180;
		V_des=(vel*100*pi)/180;
		I_des=(i*10000);
		dm_mode_=MOTOR_FORCEPOS_MODE;
		control_mode_=MOTOR_FORCEPOS_MODE;
	}
}

float DM_Motor::getAngle()const 
	{
		float current_angle;
		current_angle=APP_Math::fmod(angle*180.0f/pi,360.0f);
		return current_angle;
	}

float DM_Motor:: uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    if (bits <= 0 || bits > 16 || !(x_max > x_min))
        return x_min;
 /// converts unsigned int to float, given range and number of bits ///
	float span = x_max- x_min;
	float offset = x_min;
	return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

int DM_Motor::float_to_uint(float x,float x_min, float x_max, int bits)
{
  // 先限幅，避免越界后打包出的位段相互覆盖。
  if (bits <= 0 || bits > 16 || !(x_max > x_min) || !std::isfinite(x))
      return 0;
  if (x < x_min) x = x_min;
  if (x > x_max) x = x_max;
  float span = x_max-x_min;
  float offset =x_min;
  return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}

std::size_t DM_Motor:: packCommand(CanFrame outFrames[], std::size_t maxFrames)
{
	if(outFrames == nullptr || maxFrames < 1)
        return 0; // 无法打包

    CanFrame &cf = outFrames[0];
    cf = CanFrame{};
    cf.ID = DM_Id;
    if (control_mode_ == MOTOR_POSVEL_MODE) cf.ID += 0x100U;
    else if (control_mode_ == MOTOR_VEL_MODE) cf.ID += 0x200U;
    else if (control_mode_ == MOTOR_FORCEPOS_MODE) cf.ID += 0x300U;
    if (cf.ID > 0x7FFU)
        return 0;
    cf.DLC = 8;
    cf.isextended = false;
    std::memset(cf.data, 0, 8);
	switch (dm_mode_)
	{
		case MOTOR_MIT_MODE:
		{
			if (Error_num != 0x01 || !std::isfinite(P_des) || !std::isfinite(V_des) ||
				!std::isfinite(Kp) || !std::isfinite(Kd) || !std::isfinite(T_ff))
				return 0;
			if(Error_num==0x01)
            {
				
				uint16_t pos=0,vel=0,kp=0,kd=0,t_ff=0;
				pos=float_to_uint(P_des,P_MIN,P_MAX,16);
				vel=float_to_uint(V_des,V_MIN,V_MAX,12);
				kp=float_to_uint(Kp,KP_MIN,KP_MAX,12);
				kd=float_to_uint(Kd,KD_MIN,KD_MAX,12);
				t_ff=float_to_uint(T_ff,TFF_MIN,TFF_MAX,12);
                cf.data[0] = (pos >> 8 )& 0xFF;
                cf.data[1] =  pos & 0xFF;
                cf.data[2] = (vel>>4) & 0xFF;
				cf.data[3] = ((vel<<4)|(kp>>8))&0xFF;
				cf.data[4] = kp&0xFF;
				cf.data[5] = (kd>>4);
				cf.data[6] = ((kd&0xF)<<4)|(t_ff>>8);
				cf.data[7] = t_ff;
				
            }
				break;
         }

		case MOTOR_POSVEL_MODE:
		{
			if (!std::isfinite(P_des) || !std::isfinite(V_des))
				return 0;
			if(Error_num==0x01)
            {
                uint8_t *vbuf,*pbuf;
                vbuf=  (uint8_t *)&this->V_des;
                pbuf = (uint8_t *)&this->P_des;
                for(int i =0;i<4;i++)
                {
                    cf.data[i]=*(pbuf+i);
                }
                for(int i=4;i<8;i++)
                {
                    cf.data[i]=*(vbuf+i-4);
                }
			}
            else
                return 0;
			break;
		}
		case MOTOR_VEL_MODE:
		{
			if (Error_num != 0x01 || !std::isfinite(V_des))
				return 0;
			if(Error_num==0x01)
			{
				cf.DLC = 4;
				uint8_t *vbuf;
				vbuf= (uint8_t*)&this->V_des;
				
				for (int i=0;i<4;i++)
				{
					cf.data[i]=*(vbuf+i);
				}
			}
			break;
		}
		case MOTOR_ENABLE_MODE:
		{
			for(int i =0;i<7;i++)
			{
				cf.data[i]=0xFF;
			}
			cf.data[7]=0xFC;
			break;
		}
		case MOTOR_DISABLE_MODE:
		{
			for(int i =0;i<7;i++)
			{
				cf.data[i]=0xFF;
			}
			cf.data[7]=0xFD;
			break;
		}
		case MOTOR_SETZERO_MODE:
		{
			for(int i =0;i<7;i++)
			{
				cf.data[i]=0xFF;
			}
			cf.data[7]=0xFE;
			break;
		}
		case MOTOR_CLEARERR_MODE:
		{
			for(int i =0;i<7;i++)
			{
				cf.data[i]=0xFF;
			}
			cf.data[7]=0xFB;
			break;
		}
		case MOTOR_FORCEPOS_MODE:
		{
			if (Error_num != 0x01 || !std::isfinite(P_des) ||
				!std::isfinite(V_des) || !std::isfinite(I_des))
				return 0;
			// 限速和限流是无符号整数，不能截取 float 内存的低两个字节。
			const uint16_t vel = static_cast<uint16_t>(V_des < 0.0f ? 0.0f : (V_des > 10000.0f ? 10000.0f : V_des));
			const uint16_t current = static_cast<uint16_t>(I_des < 0.0f ? 0.0f : (I_des > 10000.0f ? 10000.0f : I_des));
			std::memcpy(cf.data,&P_des,sizeof(P_des));
			cf.data[4]=vel & 0xFFU;
			cf.data[5]=vel >> 8;
			cf.data[6]=current & 0xFFU;
			cf.data[7]=current >> 8;
			break;
		}
		default:
		{
			return 0;
		}
	}
		return 1;
}


//后续更新，敬请期待！(*^▽^*)
void DM_Motor::update()
{
	switch(type_)
	{
		case J4310_Type:
		{
			switch(dm_mode_)
			{
				case MOTOR_MIT_MODE:
				{
					break;
				}
				case  MOTOR_POSVEL_MODE:
				{
					break;
				}
				case MOTOR_VEL_MODE:
				{
					break;
				}
				
			}
			break;
		}
		case J4340_Type:
		{
			break;
		}
		case M3519_Type:
		{
			break;
		}
	}
}
