#include "TestDemo.h"

DMMotorTestDemo::DMMotorTestDemo():RtosTask("DMMotorTestDemo",1)
{
}

void DMMotorTestDemo::update()
{
	claw_l_motor_param_.angle=claw_l_motor_param_.angle*MotorReversed_.claw_l_reversed;
    claw_l_motor_param_.speed=claw_l_motor_param_.speed*MotorReversed_.claw_l_reversed;
    wheel_l_motor_param_.speed=180*wheel_l_motor_param_.speed*MotorReversed_.wheel_l_reversed/pi;
    claw_r_motor_param_.speed=claw_r_motor_param_.speed*MotorReversed_.claw_r_reversed;
	claw_r_motor_param_.angle=claw_r_motor_param_.angle*MotorReversed_.claw_r_reversed;
	wheel_r_motor_param_.speed=180*wheel_r_motor_param_.speed*MotorReversed_.wheel_r_reversed/pi;
	support_motor_param_.angle=support_motor_param_.angle*MotorReversed_.support_reversed;
    support_motor_param_.speed=support_motor_param_.speed*MotorReversed_.support_reversed;
	support_motor_param_.torque=support_motor_param_.torque*MotorReversed_.support_reversed;
    // 在同一轮提交五台电机的目标。MIT 角度、速度由驱动统一换算。
    const auto set_joint = [this](DM_Motor* motor, const DMMotorTest::MotorControlParam& p,
                                  float min_angle, float max_angle)
    {
        motor->setMIT(constrain(p.angle, min_angle, max_angle),
                      constrain(p.speed, -MOTOR_MAX_SPEED, MOTOR_MAX_SPEED),
                      p.Kp, p.Kd, p.torque);
    };

        set_joint(claw_l_motor_, claw_l_motor_param_, CLAW_MIN_ANGLE, CLAW_MAX_ANGLE);
        set_joint(claw_r_motor_, claw_r_motor_param_, CLAW_MIN_ANGLE, CLAW_MAX_ANGLE);
        set_joint(support_motor_, support_motor_param_, SUPPORT_MIN_ANGLE, SUPPORT_MAX_ANGLE);

    const float left_limit = WHEEL_MAX_SPEED / R_WHEEL_LEFT;
    const float right_limit = WHEEL_MAX_SPEED / R_WHEEL_RIGHT;
    wheel_l_motor_->setTargetRPM(constrain(wheel_l_motor_param_.speed, -left_limit, left_limit));
    wheel_r_motor_->setTargetRPM(constrain(wheel_r_motor_param_.speed, -right_limit, right_limit));
}

void DMMotorTestDemo::loop()
{
    state_flag_.now_time = TimeStamp::getInstance().getSeconds();
    Elrs& receiver = Elrs::getInstance(&huart6);
    AirData_ = receiver.isOnline() ? receiver.getAirData() : AirData{};

    if (!state_flag_.is_calibrate)
    {
        state_flag_.is_calibrate = Calibrate();
        state_flag_.is_motor_enable = state_flag_.is_calibrate;
        demo_state_ = state_flag_.is_calibrate ? DMMotorTest::STATE_MANUAL : DMMotorTest::STATE_CALIBRATE;
    }
    else
    {
        // 正常运行后不自动重新使能已失能或故障的电机。
        state_flag_.is_motor_enable = checkMotorFeedback(false);
    }

    if (!state_flag_.is_motor_enable)
    {
        // 等待期间已上线的电机仍然收发，但不执行整机运动目标。
        Stop();
    }
    else
    {
        switch (demo_state_)
        {
            case DMMotorTest::STATE_MANUAL:
                Manual();
                break;
            case DMMotorTest::STATE_AUTO:
                Auto();
                break;
            case DMMotorTest::STATE_IDEL:
                Idel();
                break;
            default:
                Stop();
                break;
        }
    }


    update();

    // 仅在显式选择单机测试时覆盖支撑电机，正常运行保持 0xFF。
    switch (test_num_)
    {
        case 0:
            support_motor_->motorSetZero();
            break;
        case 1:
            support_motor_->motorEnable();
            break;
        case 2:
            if (state_flag_.is_motor_enable)
                support_motor_->setMIT(60.0f, 10.0f, 0.1f, 0.1f, 0.0f);
            break;
        default:
            break;
    }
}

bool DMMotorTestDemo::checkMotorFeedback(bool request_enable)
{
    const TickType_t now = xTaskGetTickCount();
    const TickType_t timeout = pdMS_TO_TICKS(100);
    DM_Motor* motors[] = {claw_l_motor_, claw_r_motor_, wheel_l_motor_, wheel_r_motor_, support_motor_};
    bool ready = true;
    for (DM_Motor* motor : motors)
    {
        const uint8_t status = motor->getErrorNum();
        if (status == 0x01U && motor->hasRecentFeedback(now, timeout))
            continue;
        ready = false;
        if (request_enable && status == 0U)
            motor->motorEnable();
    }
    return ready;
}

bool DMMotorTestDemo::Calibrate()
{
    // 启动时只重试未使能的电机。收到故障码时不自动清错或强行使能。
    const TickType_t now = xTaskGetTickCount();
    const bool retry = !enable_requested_ || now - last_enable_tick_ >= pdMS_TO_TICKS(100);
    if (retry)
    {
        last_enable_tick_ = now;
        enable_requested_ = true;
    }
    return checkMotorFeedback(retry);
}

bool DMMotorTestDemo::Manual()
{

    if (!state_flag_.is_roll_init)
    {
        roll_init_ = AirData_.roll;
        state_flag_.is_roll_init = true;
    }

   if(!state_flag_.is_motor_setzero)
   {
    claw_l_motor_->motorSetZero();
    claw_r_motor_->motorSetZero();
    support_motor_->motorSetZero();
    state_flag_.is_motor_setzero = true;
   }
   
    if(AirData_.stick_r_y>5.0f||AirData_.stick_r_y<-5.0f)
    {
        target_v=AirData_.stick_r_y*0.01;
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

    
	
   roll_offset = AirData_.roll - roll_init_;
    support_angle = constrain(-roll_offset * 0.3f, SUPPORT_MIN_ANGLE, SUPPORT_MAX_ANGLE);
    setSupport_Angel(support_angle, 10.0f, 20.0f, 10.0f, 1.5f);

    Chassis_.VelToDeg(target_v, target_w);
    wheel_l_motor_param_.speed = Chassis_.Get_w_left();
    wheel_r_motor_param_.speed = Chassis_.Get_w_right();
    return true;
}

bool DMMotorTestDemo::Auto()
{
    return true;
}

void DMMotorTestDemo::Stop()
{
    // MIT 零增益、零前馈和轮速 0，不向驱动器写入新零点。
    claw_l_motor_param_ = {};
    claw_r_motor_param_ = {};
    wheel_l_motor_param_ = {};
    wheel_r_motor_param_ = {};
    support_motor_param_ = {};
    state_flag_.is_roll_init = false;
}

void DMMotorTestDemo::Idel()
{
}
