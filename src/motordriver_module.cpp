#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "forky_interfaces/msg/target_wheel_velocity.hpp"
#include "forky_interfaces/msg/motor_feedback.hpp"
#include "zlac_ros2/zlac8015.h"
using std::placeholders::_1;
using namespace std::chrono_literals;

class MotorDriver_Module: public rclcpp::Node
{
    public:
        MotorDriver_Module() : Node("MotorDriver")
        {   
            
            motorL.begin("/dev/LEFTMotor",115200,0x01);
            motorR.begin("/dev/RIGHTMotor",115200,0x02);
            
            motorR.set_vel_mode();
            motorR.enable();
            // motorR.set_acc_time(500);
            // motorR.set_decc_time(500);
            // motorR.set_kp(500);
            // motorR.set_ki(100);
            // motorR.set_kf(1000);
            // motorR.max_speed(80);
            // motorR.set_feedforward_output_smoothing(100);
            // motorR.set_vel_smoothing(20000);

            motorL.set_vel_mode();
            motorL.enable();
            // motorL.set_acc_time(500);
            // motorL.set_decc_time(500);
            // motorL.set_ki(100);
            // motorL.set_kp(500);
            // motorL.set_kf(1000);
            // motorL.max_speed(80);
            // motorL.set_feedforward_output_smoothing(100);
            // motorL.set_vel_smoothing(20000);

            target_wheel_vel_subscriber = this->create_subscription<forky_interfaces::msg::TargetWheelVelocity>("target_wheel_velocity",10,std::bind(&MotorDriver_Module::target_wheel_vel_callback,this,_1));
            motor_feedback_publisher = this->create_publisher<forky_interfaces::msg::MotorFeedback>("motor_feedback",10);
            timer_ptr = this->create_wall_timer(10ms, std::bind(&MotorDriver_Module::timer_callback, this),timer_cb_group_);
        }
    private:
        
        void target_wheel_vel_callback(const forky_interfaces::msg::TargetWheelVelocity & msg) 
        {
            left_wheel_rpm = msg.left_wheel_rpm;
            right_wheel_rpm = -msg.right_wheel_rpm;
            // RCLCPP_INFO(this->get_logger(),"Vel L and R %d %d",left_wheel_rpm,right_wheel_rpm);
        }

        void timer_callback()
        {   
            motorR.enable();
            motorL.enable();
            
            motorR.set_rpm(right_wheel_rpm);
            motorL.set_rpm(left_wheel_rpm);
            auto motor_feedback_msg = forky_interfaces::msg::MotorFeedback();
            // RCLCPP_INFO(this->get_logger(),"Set RPM");

            if (!motorL.read_motor())
            {
                motorL_position = motorL.get_position();
                motorL_rpm = motorL.get_rpm();
                motorL_error = motorL.get_error();
                motorL_torque = motorL.get_torque();
                
                motor_feedback_msg.left_motor_position = motorL_position;
                motor_feedback_msg.left_motor_rpm = motorL_rpm;
                motor_feedback_msg.left_motor_torque = motorL_torque;
                motor_feedback_msg.left_motor_error = motorL_error;

                // printf("read pos L: %d \n", motorL_position);
                // printf("read rpm L: %f \n", motorL_rpm);
                // printf("read torque L: %f \n", motorL_torque);
                // printf("read error L: %d \n", motorL_error);
            }
            if (!motorR.read_motor())
            {
                motorR_position = motorR.get_position();
                motorR_rpm = motorR.get_rpm();
                motorR_error = motorR.get_error();
                motorR_torque = motorR.get_torque();

                motor_feedback_msg.right_motor_position = motorR_position;
                motor_feedback_msg.right_motor_rpm = -motorR_rpm;
                motor_feedback_msg.right_motor_torque = motorR_torque;
                motor_feedback_msg.right_motor_error = motorR_error;
                
                // printf("read pos R: %d \n", motorR_position);
                // printf("read rpm R: %f \n", motorR_rpm);
                // printf("read torque R: %f \n", motorR_torque);
                // printf("read error R: %d \n", motorR_error);
            }

            motor_feedback_publisher->publish(motor_feedback_msg);

            // std::this_thread::sleep_for(std::chrono::milliseconds(4));
        }

        rclcpp::Subscription<forky_interfaces::msg::TargetWheelVelocity>::SharedPtr target_wheel_vel_subscriber;
        rclcpp::Publisher<forky_interfaces::msg::MotorFeedback>::SharedPtr motor_feedback_publisher;
        rclcpp::CallbackGroup::SharedPtr timer_cb_group_;
        rclcpp::TimerBase::SharedPtr timer_ptr;

        ZLAC motorR;
        ZLAC motorL;

        int left_wheel_rpm {};
        int right_wheel_rpm {};

        int32_t motorL_position {};
        float motorL_rpm {};
        uint16_t motorL_error {};
        float motorL_torque {};
        
        int32_t motorR_position {};
        float motorR_rpm {};
        uint16_t motorR_error {};
        float motorR_torque {};

};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotorDriver_Module>());
  rclcpp::shutdown();
  return 0;
}
