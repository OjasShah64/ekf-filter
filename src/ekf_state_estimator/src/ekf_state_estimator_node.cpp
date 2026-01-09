// Author: oshah7

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"

class MyEkfNode : public rclcpp::Node
{
public:
    MyEkfNode() : Node("ekf_node_name"){
        timer_ = this->create_wall_timer(std::chrono::seconds(1), std::bind(&MyEkfNode::timer_callback, this));
        publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("/odometry/filtered", 10);
        imu_subscriber_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "/imu/data", 10, 
            std::bind(&MyEkfNode::imu_callback, this, std::placeholders::_1));
    }

private:
    void timer_callback(){
        auto msg = nav_msgs::msg::Odometry();
        
        msg.header.stamp = this->get_clock()->now();
        msg.header.frame_id = "odom";
        msg.child_frame_id = "base_link";
        
        double t = this->now().seconds();
        msg.pose.pose.position.x = cos(t);
        msg.pose.pose.position.y = sin(t);
        msg.pose.pose.position.z = 0.0;
        
        publisher_->publish(msg);
        
        RCLCPP_INFO(this->get_logger(), "Published odometry: x=%.2f, y=%.2f", 
                    msg.pose.pose.position.x, msg.pose.pose.position.y);
    }

    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg){
        RCLCPP_INFO(this->get_logger(), "Received IMU: orientation.z = %.2f", 
                    msg->orientation.z);
    }

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscriber_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv){
    rclcpp::init(argc,argv);
    auto node = std::make_shared<MyEkfNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

