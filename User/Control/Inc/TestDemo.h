 
#ifndef __TESTDEMO_H
#define __TESTDEMO_H
#pragma once
#ifdef __cplusplus
extern "C" {
    #include <stdint.h>
    #include "BSP_CanFrame.h"
	
}
#endif

#ifdef __cplusplus

#include "Motor_Base.h"
#include <cstring>
#include "APP_Math.h"
#include "Motor_DM.h"
#include "BSP_TimeStamp.h"
#include "BSP_Rtos.h"
#include "APP_ChassisSolving.h"

#define R_WHEEL_LEFT   0.1f
#define R_WHEEL_RIGHT  0.1f
#define DLR            0.2f
namespace DMMotorTest
{
	typedef struct
	{
		float angle;
		float speed;
		float torque;
		float Kp;
		float Kd;
	} MotorControlParam;

	typedef enum
	{
		STATE_MANUAL,
		STATE_AUTO,
		STATE_CALIBRATE,
		STATE_IDEL,
		STATE_STOP	
	}DemoState;

	typedef struct
	{
		float now_time = 0.0f;  //全局时间戳
		bool is_calibrate = false;
		bool is_motor_enable = false;
		bool is_motor_setzero = false;//电机上电初始化标志位

	}StateFlag;
}

class DMMotorTestDemo:public RtosTask
{
public:
	DMMotorTestDemo();
	bool init()
	{
		if (this->handle() != nullptr)
			return true;
		if (!claw_l_motor_ || !claw_r_motor_ || !wheel_l_motor_ || !wheel_r_motor_ || !support_motor_)
			return false;
		return this->start(osPriorityAboveNormal,256);
	};
		
	void loop() override;
	bool registerMotors(DM_Motor* claw_l_motor,DM_Motor* claw_r_motor,DM_Motor* wheel_l_motor,DM_Motor* wheel_r_motor,DM_Motor* support_motor)
	{
		
		claw_l_motor_=claw_l_motor;
		claw_r_motor_=claw_r_motor;
		wheel_l_motor_=wheel_l_motor;
		wheel_r_motor_=wheel_r_motor;
		support_motor_=support_motor;
		if(claw_l_motor_!=nullptr &&claw_r_motor_!=nullptr&&wheel_l_motor_!=nullptr&&wheel_r_motor_!=nullptr&&support_motor_!=nullptr)
		{
			return true;
		}else
		{
			return false;
		}
	}

	bool setSupport_Angel(float angle,float speed,float Kp,float Kd,float torque)
	{
		support_motor_param_.angle=angle;
		support_motor_param_.speed=speed;
		support_motor_param_.Kp=Kp;
		support_motor_param_.Kd=Kd;
		support_motor_param_.torque=torque;
		return true;
	}

	bool setClaw_L_Angel(float angle,float speed,float Kp,float Kd,float torque)
	{
		claw_l_motor_param_.angle=angle;
		claw_l_motor_param_.speed=speed;
		claw_l_motor_param_.Kp=Kp;
		claw_l_motor_param_.Kd=Kd;
		claw_l_motor_param_.torque=torque;
		return true;
	}
	bool setClaw_R_Angel(float angle,float speed,float Kp,float Kd,float torque)
	{
		claw_r_motor_param_.angle=angle;
		claw_r_motor_param_.speed=speed;
		claw_r_motor_param_.Kp=Kp;
		claw_r_motor_param_.Kd=Kd;
		claw_r_motor_param_.torque=torque;
		return true;
	}

	bool setWheel_L_Angel(float angle,float speed)
	{
		wheel_l_motor_param_.angle=angle;
		wheel_l_motor_param_.speed=speed;

		return true;
	}

	bool setWheel_R_Angel(float angle,float speed)
	{
		wheel_r_motor_param_.angle=angle;
		wheel_r_motor_param_.speed=speed;
		return true;
	}

	bool Calibrate();
	bool Manual();
	bool Auto();
	void Stop();
	void Idel();
	
	

	void update();
	
private:
	float angle_=0.0f;
	float speed_=0.0f;
	DM_Motor* claw_l_motor_=nullptr;
	DM_Motor* claw_r_motor_=nullptr;
	DM_Motor* wheel_l_motor_=nullptr;
	DM_Motor* wheel_r_motor_=nullptr;
	DM_Motor* support_motor_=nullptr;
	
	uint8_t test_num_=0;
	DMMotorTest::MotorControlParam claw_l_motor_param_={0,0,0,0,0};
	DMMotorTest::MotorControlParam claw_r_motor_param_={0,0,0,0,0};
	DMMotorTest::MotorControlParam wheel_l_motor_param_={0,0,0,0,0};
	DMMotorTest::MotorControlParam wheel_r_motor_param_={0,0,0,0,0};
	DMMotorTest::MotorControlParam support_motor_param_={0,0,0,0,0};

	DMMotorTest::DemoState demo_state_=DMMotorTest::STATE_IDEL;  //由遥控器控制
	DMMotorTest::StateFlag state_flag_; 
	Chassis_solving Chassis_{R_WHEEL_LEFT,R_WHEEL_RIGHT,DLR};
	
};









#endif
#endif
