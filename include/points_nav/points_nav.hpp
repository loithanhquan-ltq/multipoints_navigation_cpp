
#include <ros/ros.h>
#include <move_base_msgs/MoveBaseActionResult.h>
#include <actionlib_msgs/GoalID.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>

class MultipointNavigation
{
public:
    MultipointNavigation() {}
    ~MultipointNavigation() {}

    void run();

private:

    bool init();

    // VARIABLES
    ros::NodeHandle m_nh;
    ros::Rate m_rate;
    visualization_msgs::MarkerArray m_markerArray;
    int m_count;
    int m_index;
    int m_tryAgain;

    // PUBLISHERS
    ros::Publisher m_pubMarker;
    ros::Publisher m_pubGoal;
    ros::Publisher m_pubCancelGoal;
    ros::Publisher m_pubRTABInitpose;

    // SUBCRIBERS
    ros::Subscriber m_subClick;
    ros::Subscriber m_subGoalResult;
    ros::Subscriber m_subInitialpose;

    // CALLBACK
    void initialPoseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &msg);
    void clickCallback(const geometry_msgs::PointStamped::ConstPtr &msg);
    void publishTargetPoint(double x, double y);
    void goalResultCallback(const move_base_msgs::MoveBaseActionResult::ConstPtr &msg);
};