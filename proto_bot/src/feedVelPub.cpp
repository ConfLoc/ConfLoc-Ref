#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "feedVelPub/feedVelPub.hpp"

using namespace std::chrono_literals;
using std::placeholders::_1;

FeedVelPublisher::FeedVelPublisher():Node("feed_vel_publisher")
{
  feedVelPub = this->create_publisher<geometry_msgs::msg::Twist>("feed_vel",10);
  cmdVelSub = this->create_subscription<geometry_msgs::msg::Twist>("cmd_vel", 10, std::bind(&FeedVelPublisher::cmdVelCallback, this, _1));
  cmdReceived = false;
  // Publish rate
  ratePublisher = this->create_wall_timer(50ms, std::bind(&FeedVelPublisher::feedVelPublisher, this));
}

FeedVelPublisher::~FeedVelPublisher()
{
  
}

void FeedVelPublisher::cmdVelCallback(const geometry_msgs::msg::Twist &msg)
{
    cmdVel = msg;
    cmdReceived = true;
    //RCLCPP_WARN(rclcpp::get_logger("Feed Vel Publisher"), "cmdReCeived: %d",cmdReceived);
}

void FeedVelPublisher::feedVelPublisher()
{
  try
  {
    geometry_msgs::msg::Twist feedVel;
    if (cmdReceived)
    {
        feedVel = cmdVel;
        cmdReceived = false;
    }
    feedVelPub->publish(feedVel);
  }
  catch(const std::exception& e)
  {
    RCLCPP_WARN(rclcpp::get_logger("Feed Vel Publisher"), "Feed_Vel Pub Error ...");
  }
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FeedVelPublisher>());
  rclcpp::shutdown();
  return 0;
}
