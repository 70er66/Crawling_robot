#ifndef APP_CHASSISSOLVING_H
#define APP_CHASSISSOLVING_H

#pragma once

#ifdef __cplusplus



class Chassis_solving{
public:
	Chassis_solving(float R_wheel_l,float R_wheel_r, float dLR);
	void VelToDeg(float target_v , float target_W);
	float Get_w_left(){return w_left_;}
	float Get_w_right(){return w_right_;}
	
private:
	float w_left_;
	float w_right_;
	float dLR_;
	float R_wheel_l_;
	float R_wheel_r_;
};



#endif

#endif