#include "TestDemo.h"

DMMotorTestDemo::DMMotorTestDemo():RtosTask("DMMotorTestDemo",1)
{
	
}


void DMMotorTestDemo::update()
{

    // 更新电机状态

    constrain(claw_l_motor_param_.angle, CLAW_MIN_ANGLE, CLAW_MAX_ANGLE);
    constrain(claw_r_motor_param_.angle, CLAW_MIN_ANGLE, CLAW_MAX_ANGLE);
    constrain(support_motor_param_.angle, SUPPORT_MIN_ANGLE, SUPPORT_MAX_ANGLE);
    constrain(wheel_l_motor_param_.speed, -WHEEL_MAX_SPEED/R_WHEEL_LEFT, WHEEL_MAX_SPEED/R_WHEEL_LEFT);
    constrain(wheel_r_motor_param_.speed, -WHEEL_MAX_SPEED/R_WHEEL_RIGHT, WHEEL_MAX_SPEED/R_WHEEL_RIGHT);
    constrain(claw_l_motor_param_.speed, -MOTOR_MAX_SPEED, MOTOR_MAX_SPEED);
    constrain(claw_r_motor_param_.speed, -MOTOR_MAX_SPEED, MOTOR_MAX_SPEED);
    constrain(support_motor_param_.speed, -MOTOR_MAX_SPEED, MOTOR_MAX_SPEED);
	
	rad_to_deg(&claw_l_motor_param_.angle);
	rad_to_deg(&claw_r_motor_param_.angle);
	rad_to_deg(&wheel_l_motor_param_.speed);
	rad_to_deg(&wheel_r_motor_param_.speed);
	rad_to_deg(&claw_r_motor_param_.speed);
	rad_to_deg(&claw_r_motor_param_.speed);
	rad_to_deg(&support_motor_param_.angle);
	rad_to_deg(&support_motor_param_.speed);
	
	
	
    this->claw_l_motor_->setMIT(claw_l_motor_param_.angle,claw_l_motor_param_.speed,claw_l_motor_param_.Kp,claw_l_motor_param_.Kd,claw_l_motor_param_.torque);
    this->claw_r_motor_->setMIT(claw_r_motor_param_.angle,claw_r_motor_param_.speed,claw_r_motor_param_.Kp,claw_r_motor_param_.Kd,claw_r_motor_param_.torque);
    this->wheel_l_motor_->setTargetRPM(wheel_l_motor_param_.speed);
    this->wheel_r_motor_->setTargetRPM(wheel_r_motor_param_.speed);
    this->support_motor_->setMIT(support_motor_param_.angle,support_motor_param_.speed,support_motor_param_.Kp,support_motor_param_.Kd,support_motor_param_.torque);
}

void DMMotorTestDemo::loop()
{
    state_flag_.now_time = TimeStamp::getInstance().getSeconds();

    AirData_= Elrs::getInstance(&huart6).getAirData();


    if(!state_flag_.is_calibrate)
    {
        demo_state_ = DMMotorTest::STATE_CALIBRATE;
    }

//	DMMotorTestDemo::demo_state_ = DMMotorTest::STATE_MANUAL;

    update();



	switch (test_num_)
    {
        case 0:
            this->support_motor_->motorSetZero();
            break;
        case 1:
            this->support_motor_->motorEnable();
            break;
        case 2:
            this->setSupport_Angel(60.0f,10.0f,0.1f,0.1f,0.0f);
            break;
        default:
            break;
    }

    switch (demo_state_)
    {
        case DMMotorTest::STATE_CALIBRATE:
            if(Calibrate())
            {
               state_flag_.is_calibrate = true;
            }
            break;
        case DMMotorTest::STATE_MANUAL:
            Manual();
            break;
        case DMMotorTest::STATE_AUTO:
            Auto();
            break;
        case DMMotorTest::STATE_IDEL:
            Idel();
            break;
        case DMMotorTest::STATE_STOP:
            Stop();
            break;
        default:
            break;
    }
}




bool DMMotorTestDemo::Calibrate()
{
    if(!state_flag_.is_motor_enable)
    {
        this->support_motor_->motorEnable();
        this->claw_l_motor_->motorEnable();
        this->claw_r_motor_->motorEnable();
        this->wheel_l_motor_->motorEnable();
        this->wheel_r_motor_->motorEnable();
        state_flag_.is_motor_enable = true;
    }
    if(this->support_motor_->getErrorNum()==0x01&&wheel_l_motor_->getErrorNum()==0x01
        &&wheel_r_motor_->getErrorNum()==0x01&&claw_l_motor_->getErrorNum()==0x01
        &&claw_r_motor_->getErrorNum()==0x01)
    {
        DMMotorTestDemo::demo_state_ = DMMotorTest::STATE_MANUAL;
        return true;
       
    }else{
        return false;
    }
}

bool DMMotorTestDemo::Manual()
{
    if(!state_flag_.is_roll_init)
    {
        float roll_init = AirData_.roll;
        state_flag_.is_roll_init = true;
    }
    float roll_init = AirData_.roll;

    float target_v=0.0f,target_w=0.0f,claw_angle=0.0f;
    if(AirData_.stick_r_y>5.0f||AirData_.stick_r_y<-5.0f)
    {
        target_v=AirData_.stick_l_y*0.01;
    }else
    {
        target_v=0.0f;
    }
    if(AirData_.stick_r_x>5.0f||AirData_.stick_r_x<-5.0f)
    {
        target_w=-AirData_.stick_r_x*0.01;
    }else
    {
        target_w=0.0f;
    }
    if(AirData_.stick_l_x>5.0f||AirData_.stick_l_x<-5.0f)
    {   
        if(claw_angle>CLAW_MAX_ANGLE)
        {
            claw_angle=CLAW_MAX_ANGLE;
        }else
        {
            claw_angle+=AirData_.stick_l_x*0.6f;
        }
        this->setClaw_L_Angel(claw_angle,10.0f,0.1f,0.1f,0.0f);
        this->setClaw_R_Angel(claw_angle,10.0f,0.1f,0.1f,0.0f);
    }else
    {
        //do nothing
    }


    float roll_offset = AirData_.roll - roll_init;
    if(roll_offset>=0)
    {
        float support_angle = roll_offset/200*60.0f;
        setSupport_Angel(support_angle,10.0f,0.1f,0.1f,0.0f);

    }else{
        //do nothing
    }
  
    Chassis_.VelToDeg(target_v,target_w);
    wheel_l_motor_param_.speed=Chassis_.Get_w_left();
    wheel_r_motor_param_.speed=Chassis_.Get_w_right();
    
    return true;
}

bool DMMotorTestDemo::Auto()
{
    return true;
}

void DMMotorTestDemo::Stop()
{
}

void DMMotorTestDemo::Idel()
{
}