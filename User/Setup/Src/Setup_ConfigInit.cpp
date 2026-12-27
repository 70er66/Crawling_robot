#include "Setup_ConfigInit.h"

CANbus *const CAN1_Bus = CANbus::getInstance(&hcan1);
CANbus *const CAN2_Bus = CANbus::getInstance(&hcan2);

DM_Motor ClawLeft_Motor(J4310_Type,0x01,0x01,CAN1_Bus);
DM_Motor ClawRight_Motor(J4310_Type,0x02,0x02,CAN1_Bus);
DM_Motor WheelLeft_Motor(M3519_Type,0x03,0x03,CAN1_Bus);
DM_Motor WheelRight_Motor(M3519_Type,0x04,0x04,CAN1_Bus);
DM_Motor Support_Motor(J4340_Type,0x05,0x05,CAN1_Bus);

DMMotorTestDemo testdemo;

void CAN_Motor_Init(void)
{
	CAN1_Bus->registerMotor(&ClawLeft_Motor);
	CAN1_Bus->registerMotor(&ClawRight_Motor);
	CAN1_Bus->registerMotor(&WheelLeft_Motor);
	CAN1_Bus->registerMotor(&WheelRight_Motor);
	CAN1_Bus->registerMotor(&Support_Motor);
	CAN1_Bus ->init();
	ClawLeft_Motor.reset_controlFrequency(500);
	ClawRight_Motor.reset_controlFrequency(500);
	WheelLeft_Motor.reset_controlFrequency(500);
	WheelRight_Motor.reset_controlFrequency(500);
	Support_Motor.reset_controlFrequency(500);
}


void ALL_Setup_ConfigInit(void)
{
	TimeStamp::getInstance().init(&htim4);
	CAN_Motor_Init();
	testdemo.registerMotors(&ClawLeft_Motor,&ClawRight_Motor,&WheelLeft_Motor,&WheelRight_Motor,&Support_Motor);
	testdemo.init();
	Elrs::getInstance(&huart6).init();
}


