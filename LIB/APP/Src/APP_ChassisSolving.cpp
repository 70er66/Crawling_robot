#include "APP_ChassisSolving.h"
Chassis_solving::Chassis_solving(float R_wheel_l,float R_wheel_r, float dLR)
{
	R_wheel_l_ = R_wheel_l;
	R_wheel_r_ = R_wheel_r;
	dLR_ = dLR;
}


void Chassis_solving::VelToDeg(float target_v , float target_w)
{
	float v_l ,v_r;
	v_l = target_v - 0.5f * target_w * dLR_;
	v_r = target_v + 0.5f * target_w * dLR_;
	
	w_left_ = v_l/R_wheel_l_;
	w_right_= v_r/R_wheel_r_;
}