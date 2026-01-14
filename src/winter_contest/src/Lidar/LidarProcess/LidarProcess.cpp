#include <Lidar/LidarProcess/LidarProcess.hpp>

MultiObjectTracker g_tracker;

void LidarProcess(Lidar& st_Lidar) 
{
    FilterHeight(st_Lidar);
    FilterRange(st_Lidar);
    CropBox(st_Lidar);
    Voxel(st_Lidar);
    Ransac(st_Lidar);
    Euclidean(st_Lidar);
    LShapeFitting(st_Lidar);

    double current_time = ros::Time::now().toSec();
    g_tracker.updateTracks(st_Lidar, current_time);
    // =============================================================================
    // costmap
    // =============================================================================
    
    // // LShapeFitting()의 결과를 Detection 스트럭쳐에 저장
    // // -> costmap 에서 Detection 구조체에 접근해서 사용

    // // 라이다좌표계-> 베이스링크좌표계 TF 변환
    // transformLidarToBaselink(*msg);   
    // // 지금은 sensormsgs를 받아오는데, Lshapefitting 결과를 costmap으로 옮겨야한다. 
    
    // if (!state.tf_ok) return;
    // initializeCostmap(msg->header.stamp); // Costmap 초기화
    // clearOriginArea();  //원점 주변 클리어

    // for (const auto &det : state.detections) // 장애물마다 단계별로 직접 호출하며 투영
    // {
    //     float min_x, min_y, max_x, max_y;
    //     projectAABB3DTo2D(det.min_pt, det.max_pt, min_x, min_y, max_x, max_y); // 3D AABB -> 2D AABB
    //     int gx0, gy0, gx1, gy1;
    //     projectAABBToGrid(state.costmap,min_x, min_y, max_x, max_y,gx0, gy0, gx1, gy1,params.inflation_radius); // 2D AABB -> grid 좌표
    //     for (int y = gy0; y <= gy1; ++y) // grid 영역 채우기
    //     {
    //     for (int x = gx0; x <= gx1; ++x)
    //     {
    //         int idx = convertGridToIndex(state.costmap, x, y); // grid -> index
    //         fillCostAtIndex(state.costmap, idx, params.obstacle_cost); // 비용 채우기
    //     }
    //     }
    // }
    // pub_costmap.publish(state.costmap);
}