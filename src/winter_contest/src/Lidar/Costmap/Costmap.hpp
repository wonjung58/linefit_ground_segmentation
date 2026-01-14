// #ifndef COSTMAP_HPP
// #define COSTMAP_HPP
// #include <Global/Global.hpp>

// using namespace std;

// tf2_ros::Buffer *tfBuffer = nullptr;
// ros::Publisher pub_costmap;
// CostmapParams params;
// std::string costmap_frame = "base_link";
// CostmapState state;

// string normalizeFrameId(std::string frame_id);
// void transformLidarToBaselink(const sensor_msgs::PointCloud2 &input);
// void initializeCostmap(const ros::Time &stamp);
// void clearOriginArea();
// int clampToRange(int value, int min_val, int max_val);

// void projectAABB3DTo2D(const Eigen::Vector3f &min_3d,
//                        const Eigen::Vector3f &max_3d,
//                        float &min_2d_x, float &min_2d_y,
//                        float &max_2d_x, float &max_2d_y);

// bool convertBaselinkToGrid(const nav_msgs::OccupancyGrid &costmap,
//                            float baselink_x, float baselink_y,
//                            int &grid_x, int &grid_y);

// int convertGridToIndex(const nav_msgs::OccupancyGrid &costmap,
//                        int grid_x, int grid_y);

// void projectAABBToGrid(const nav_msgs::OccupancyGrid &costmap,
//                        float min_x, float min_y,
//                        float max_x, float max_y,
//                        int &grid_x0, int &grid_y0,
//                        int &grid_x1, int &grid_y1,
//                        float inflation_radius);

// // 인덱스로 1칸 채우기 (콜백에서 흐름 노출용)
// void fillCostAtIndex(nav_msgs::OccupancyGrid &costmap,
//                      int idx,
//                      int8_t cost_value);

// #endif