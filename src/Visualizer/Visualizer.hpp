#ifndef VISUALIZER_HPP
#define VISUALIZER_HPP

// #include <visualization_msgs/Marker.h>
#include <geometry_msgs/Point.h>
#include <Global/Global.hpp>

void PublishPointCloud (const ros::Publisher& pub, 
                        const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, 
                        const std_msgs::Header& header);

void PublishCluster(const ros::Publisher& pub, 
                    const std::vector<LidarCluster>& vec_clusters, 
                    const std_msgs::Header& header);

#endif