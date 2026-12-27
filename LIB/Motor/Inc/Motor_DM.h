/**
 * @file Motor_DM.h
 * @author 70er66
 * @brief 达妙电机驱动封装
 * @version 1.0
 * 
 * 本文件对达妙 J4310 电机进行封装。
 */
 
 
 
#ifndef __DM_MOTOR_H
#define __DM_MOTOR_H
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
#include <cmath>
#include "APP_Math.h"


/*
* 关于电机型号：目前学院只有 DM_J4310。
  其他型号可根据对应协议继续扩展，逐步封装达妙其他系列电机。
* 目前封装了速度模式、位置速度模式和 MIT 模式，通过 dm_mode_ 切换，并与上位机配置保持一致。
* 电机使用须知：
  使用前需通过上位机正确设置电机模式并完成参数标定。P_MAX、V_MAX、TFF_MAX 等参数需与上位机一致，否则会影响控制帧和反馈帧的数值映射。
  确认电机 ID：Slave_ID 用于接收控制帧，对应构造参数 id；Master_ID 用于发送反馈帧并匹配反馈报文，对应构造参数 m_id。两者均需在上位机中设置。
  使用前先发送电机使能帧，再发送控制帧；使用完成后发送电机失能帧。
* 速度控制帧使用 DLC=4，其他控制帧和特殊命令使用 DLC=8。
* 后续可继续扩展电机控制功能和 MIT 模式相关算法。
*/

typedef enum {
	J4310_Type,
	J4340_Type,
	M3519_Type
} DM_MotorType;


typedef enum{
	MOTOR_MIT_MODE,        //MIT 模式
	MOTOR_POSVEL_MODE,		//位置速度模式
	MOTOR_VEL_MODE,        //速度模式
	MOTOR_DISABLE_MODE,		//电机失能
	MOTOR_FORCEPOS_MODE,	//力位混控
	MOTOR_ENABLE_MODE,     //电机使能
	MOTOR_SETZERO_MODE,   //设置电机零点
	MOTOR_CLEARERR_MODE,	//清除电机错误
}DM_MOTOR_MODE;



class DM_Motor : public Motor_Base
{
public:
	 DM_Motor(DM_MotorType type, uint32_t m_id,uint32_t id, CANbus *bus);
    ~DM_Motor(){};
	bool matchesFrame(const CanFrame& cf) const override
    {
		return !cf.isextended && cf.ID == Master_Id && cf.DLC == 8U &&
			(cf.data[0] & 0x0FU) == (DM_Id & 0x0FU);
    }
//	
	void updateFeedback(const CanFrame& cf) override;
	
	void update() override;
	
	std::size_t packCommand(CanFrame outFrames[], std::size_t maxFrames) override;
//以下函数用于设置目标值及切换电机模式
/*------------------------------------------------------------------------------------*/	
	void setTargetTotalAngle(float v_target ,float totalAngle_set); 
    void setTargetRPM(float rpm_set) override;
	void setMIT(float pos,float vel,float kp, float kd ,float t_ff);
	void setFORCEPOS(float pos ,float vel ,float i);
	void motorEnable(void){dm_mode_=MOTOR_ENABLE_MODE;}
	void motorDisable(void){dm_mode_=MOTOR_DISABLE_MODE;}
	void motorSetZero(void){dm_mode_=MOTOR_SETZERO_MODE;}
	void motorClearErr(void){dm_mode_=MOTOR_CLEARERR_MODE;}
	
/*------------------------------------------------------------------------------------*/

	float getCurrentVel(){return v_int;}
	float getCurrentPos(){return p_int;}
	float getCurrentID(){return DM_Id; }
    
    float getTotalAngle() const override { return angle * 180.0f / 3.1415926f; }
	
	float getAngle() const override;
	
	float uint_to_float(int x_int, float x_min, float x_max, int bits);
	int float_to_uint(float x,float x_min, float x_max, int bits);
	uint8_t getErrorNum() const {return Error_num;}


private:
	// 目标每 1 ms 刷新，CAN 每 2 ms 打包。保留未打包的使能请求和最新的控制模式。
	void selectControlMode(DM_MOTOR_MODE mode)
	{
		control_mode_ = mode;
		if (dm_mode_ != MOTOR_ENABLE_MODE)
			dm_mode_ = mode;
	}

//以下变量用于保存反馈帧解析得到的数据
/*------------------------------------------------------------------------------------*/
	uint32_t Master_Id;                         //反馈帧 ID（Master ID）
	uint32_t DM_Id;                             //配置的电机 ID，不能被反馈低四位覆盖
	volatile uint8_t Error_num = 0;                 // CAN_Rx 更新，控制及发送任务读取
	
	int p_int=0,v_int=0,i_int=0,T_Mos_int=0,T_Rotor_int=0;
	float angle=0.0f,speed=0.0f,tarque=0.0f,T_mos=0.0f,T_Rotor=0.0f; //角度、速度、扭矩
/*------------------------------------------------------------------------------------*/


//以下参数需与上位机配置保持一致
/*------------------------------------------------------------------------------------*/
	const float P_MIN = -12.5f, P_MAX = 12.5f;   //位置映射范围
    const float V_MIN = -30.0f, V_MAX = 30.0f;   //速度映射范围
	const float KP_MAX =500.0f,KP_MIN=0.0f;
	const float KD_MAX =5.0f,KD_MIN=0.0f;
	const float TFF_MAX=10.0f,TFF_MIN=-10.0f;
	DM_MOTOR_MODE dm_mode_ = MOTOR_DISABLE_MODE;
	DM_MOTOR_MODE control_mode_ = MOTOR_MIT_MODE; // 特殊命令沿用最近设置的控制模式 ID 偏移
/*------------------------------------------------------------------------------------*/
	float P_des=0.0f;                           //目标位置
	float V_des=0.0f;							//目标速度
	float I_des=0.0f;                           //目标扭矩（力位混控模式下使用）
	float Kp=0.0f,Kd=0.0f;						//PD 控制增益
	float T_ff=0.0f;							//前馈扭矩
	const float pi=3.1415926;

	
	DM_MotorType type_;
};


//std::size_t packCommand(CanFrame outFrames[], std::size_t maxFrames) override;
#endif



#endif
