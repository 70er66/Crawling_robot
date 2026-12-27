 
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
#include "main.h"
#include "usart.h"
#include "Motor_Base.h"
#include <cstring>
#include "APP_Math.h"
#include "Motor_DM.h"
#include "BSP_TimeStamp.h"
#include "BSP_Rtos.h"
#include "APP_ChassisSolving.h"
#include "Module_Elrs.h"

#define R_WHEEL_LEFT   0.0725f
#define R_WHEEL_RIGHT  0.0725f
#define DLR            0.15f
#define CLAW_MAX_ANGLE  60.0f
#define CLAW_MIN_ANGLE  -60.0f
#define SUPPORT_MAX_ANGLE  60.0f
#define SUPPORT_MIN_ANGLE  -60.0f
#define WHEEL_MAX_SPEED  57.6f
#define MOTOR_MAX_SPEED  45.0f // 除底盘电机外所有电机可以运行的最大瞬时速度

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

	struct StateFlag
	{
		float now_time = 0.0f;  //全局时间戳
		bool is_calibrate = false;    // 五台首次全部就绪后置位
		bool is_motor_enable = false; // 当前五台反馈均新鲜且状态为 1
		bool is_motor_setzero = true;//电机上电初始化标志位

		bool is_roll_init = false;

	};

	struct MotorReversed
	{
		int claw_l_reversed = 1;
		int claw_r_reversed = 1;
		int wheel_l_reversed = -1;
		int wheel_r_reversed = 1;
		int support_reversed = -1;
	};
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
	
	
	float constrain(float value, float min_value, float max_value)
	{
		if (value < min_value)
			return min_value;
		else if (value > max_value)
			return max_value;
		else
			return value;
	}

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
	
	float rad_to_deg(float* rad)
	{
		return *rad*pi/180;
	}
	bool Calibrate();
	bool Manual();
	bool Auto();
	void Stop();
	void Idel();
	
	

	void update();
	
private:
	bool checkMotorFeedback(bool request_enable);
	bool enable_requested_ = false;
	TickType_t last_enable_tick_ = 0;
	float roll_init_ = 0.0f;
	DM_Motor* claw_l_motor_=nullptr;
	DM_Motor* claw_r_motor_=nullptr;
	DM_Motor* wheel_l_motor_=nullptr;
	DM_Motor* wheel_r_motor_=nullptr;
	DM_Motor* support_motor_=nullptr;
	
	uint8_t test_num_=0xFF; // 上电不执行支撑电机单机测试
	DMMotorTest::MotorControlParam claw_l_motor_param_={0,0,0,0,0};
	DMMotorTest::MotorControlParam claw_r_motor_param_={0,0,0,0,0};
	DMMotorTest::MotorControlParam wheel_l_motor_param_={0,0,0,0,0};
	DMMotorTest::MotorControlParam wheel_r_motor_param_={0,0,0,0,0};
	DMMotorTest::MotorControlParam support_motor_param_={0,0,0,0,0};

	DMMotorTest::DemoState demo_state_=DMMotorTest::STATE_IDEL;  //由遥控器控制
	DMMotorTest::StateFlag state_flag_; 
	Chassis_solving Chassis_{R_WHEEL_LEFT,R_WHEEL_RIGHT,DLR};
	AirData AirData_;
	DMMotorTest::MotorReversed MotorReversed_;
	float pi = 3.1415926;
	float target_v=0.0f,target_w=0.0f,claw_angle=0.0f,support_angle=0.0f,roll_offset=0.0f;
	
};









#endif
#endif
