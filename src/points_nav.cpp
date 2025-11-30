#include "points_nav.hpp"

MultipointNavigation::MultipointNavigation() : m_count(0), m_index(0), m_tryAgain(1), m_rate(10)
{
}

MultipointNavigation::~MultipointNavigation()
{
    m_pubCancelGoal.publish(actionlib_msgs::GoalID());
}

bool MultipointNavigation::init()
{
    // PUBLISHER
    m_pubMarker = m_nh.advertise<visualization_msgs::MarkerArray>("/path_point", 100);
    m_pubGoal = m_nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 1);
    m_pubCancelGoal = m_nh.advertise<actionlib_msgs::GoalID>("/move_base/cancel", 10);
    m_pubRTABInitpose = m_nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("/rtabmap/initialpose", 10);

    // SUBCRIBERS
    m_subClick = m_nh.subscribe("/clicked_point", 10, &MultipointNavigation::clickCallback, this);
    m_subGoalResult = m_nh.subscribe("/move_base/result", 10, &MultipointNavigation::goalResultCallback, this);
    m_subInitialpose = m_nh.subscribe("/initialpose", 10, MultipointNavigation::initialPoseCallback, this);
}

void MultipointNavigation::run()
{
    if (!init())
    {
        ROS_INFO("Fail to Initialize!!!");
        return;
    }
    while (ros::ok())
    {
        m_pubMarker.publish(m_markerArray);
        ros::spinOnce();
        m_rate.sleep();
    }
}

void MultipointNavigation::initialPoseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &msg)
{
    m_markerArray.markers.clear();

    visualization_msgs::Marker del;
    del.action = visualization_msgs::Marker::DELETEALL;

    m_markerArray.markers.push_back(del);
    m_pubMarker.publish(m_markerArray);

    m_count = 0;
    m_index = 0;
    m_tryAgain = 1;
    m_markerArray.markers.clear();
    m_pubCancelGoal.publish(actionlib_msgs::GoalID());
    m_pubRTABInitpose.publish(*msg);
}

void MultipointNavigation::clickCallback(const geometry_msgs::PointStamped::ConstPtr &msg)
{
    ROS_INFO("Add new target point %d", m_count);

    visualization_msgs::Marker marker;
    marker.header.frame_id = "map";
    marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::Marker::ADD;

    marker.scale.x = 1;
    marker.scale.y = 1;
    marker.scale.z = 1;

    marker.pose.position.x = msg->point.x;
    marker.pose.position.y = msg->point.y;
    marker.pose.position.z = msg->point.z;

    marker.text = std::to_string(m_count);

    m_markerArray.markers.push_back(marker);

    for (int i = 0; i < m_markerArray.markers.size(); i++)
    {
        m_markerArray.markers[i].id = i;
    }

    if (m_count == 0)
    {
        publishTargetPoint(msg->point.x, msg->point.y);
        m_index++;
    }
    m_count++;
}

void MultipointNavigation::publishTargetPoint(double x, double y)
{
    geometry_msgs::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = ros::Time::now();
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.orientation.z = 0;
    pose.pose.orientation.w = 1;

    m_pubGoal.publish(pose);
}

void MultipointNavigation::goalResultCallback(const move_base_msgs::MoveBaseActionResult::ConstPtr &msg)
{
    if (m_count == 0)
    {
        return;
    }

    ROS_INFO("Received goal result...");

    if (msg->status.status == 3)
    {
        m_tryAgain = 1;

        ROS_INFO("Reached target point %d", m_index - 1);

        if (m_index == m_count)
        {
            m_index = 0;
        }

        double x = m_markerArray.markers[m_index].pose.position.x;
        double y = m_markerArray.markers[m_index].pose.position.y;

        publishTargetPoint(x, y);
        m_index++;
    }
    else
    {
        ROS_ERROR("Retry failed !!!");
    }
}

int main(int argc, char** argv)
{
    ros::init(argc,argv,"Multipoints_Navigation");
    MultipointNavigation multipoint_nav;
    multipoint_nav.run();
    return 0;
}