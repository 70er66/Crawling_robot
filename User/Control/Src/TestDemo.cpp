#include "TestDemo.h"

DMMotorTestDemo::DMMotorTestDemo():RtosTask("DMMotorTestDemo",1)
{
	
}


void DMMotorTestDemo::update()
{
    if (!claw_l_motor_ || !claw_r_motor_ || !wheel_l_motor_ || !wheel_r_motor_ || !support_motor_)
        return;
    // 更新电机状态
    this->claw_l_motor_->setMIT(claw_l_motor_param_.angle,claw_l_motor_param_.speed,claw_l_motor_param_.Kp,claw_l_motor_param_.Kd,claw_l_motor_param_.torque);
    this->claw_r_motor_->setMIT(claw_r_motor_param_.angle,claw_r_motor_param_.speed,claw_r_motor_param_.Kp,claw_r_motor_param_.Kd,claw_r_motor_param_.torque);
    this->wheel_l_motor_->setTargetTotalAngle(wheel_l_motor_param_.speed,wheel_l_motor_param_.angle);
    this->wheel_r_motor_->setTargetTotalAngle(wheel_r_motor_param_.speed,wheel_r_motor_param_.angle);
    this->support_motor_->setMIT(support_motor_param_.angle,support_motor_param_.speed,support_motor_param_.Kp,support_motor_param_.Kd,support_motor_param_.torque);
}

void DMMotorTestDemo::loop()
{
    state_flag_.now_time = TimeStamp::getInstance().getSeconds();




    if(!state_flag_.is_calibrate)
    {
        demo_state_ = DMMotorTest::STATE_CALIBRATE;
    }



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
        return true;
    }else{
        return false;
    }
}

bool DMMotorTestDemo::Manual()
{
    float target_v=0.0f,target_w=0.0f;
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