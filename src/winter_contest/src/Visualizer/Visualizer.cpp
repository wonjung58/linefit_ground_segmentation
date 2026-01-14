#include <Visualizer/Visualizer.hpp>

// ===============================================================================
// pointcloud 시각화
// ===============================================================================

void PublishPointCloud (const ros::Publisher& pub, 
                        const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud, 
                        const std_msgs::Header& header)
{
    if (cloud->empty()) return;
    sensor_msgs::PointCloud2 ros_msg;
    pcl::toROSMsg(*cloud, ros_msg);
    ros_msg.header = header;
    pub.publish(ros_msg);
}

// ===============================================================================
// cluster 시각화
// ===============================================================================

void PublishCluster(const ros::Publisher& pub, 
                    const vector<LidarCluster>& vec_clusters, 
                    const std_msgs::Header& header)
{
    if (vec_clusters.empty()) return;

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);

    for (int i = 0; i < vec_clusters.size(); ++i)
    {
        // 2. 클러스터 번호(i)를 이용해 고유 색상 생성 (간단한 수식)
        uint8_t r = (i * 70) % 255;
        uint8_t g = (i * 150) % 255;
        uint8_t b = (i * 210) % 255;

        for (const pcl::PointXYZI& pt_in : vec_clusters[i].pcl_cluster_point->points)
        {
            pcl::PointXYZRGB pt_out;
            pt_out.x = pt_in.x;
            pt_out.y = pt_in.y;
            pt_out.z = pt_in.z;
            pt_out.r = r; pt_out.g = g; pt_out.b = b;
            colored_cloud->push_back(pt_out);
        }
    }
    sensor_msgs::PointCloud2 output;
    pcl::toROSMsg(*colored_cloud, output);
    output.header = header;

    pub.publish(output);
}

// =========================================================
// 클러스터 정보 계산
// =========================================================

// pointcloud로 구성된 클러스터
vector<Detection> ClusterInfo (
  const vector<LidarCluster> &vec_clusters, 
  const std_msgs::Header& header)
{
  vector<Detection> vec_cluster_info;
  vec_cluster_info.reserve(vec_clusters.size());

  // ============== 가드레일, 건물 제거 =================
  // const float max_limit = 9.0f; // 6m 이상 제외

  // =========== 장애물이 아닌 클러스터 제거 ==============
//   const float min_limit = 0.1f; 

  for (int i = 0; i < (int)vec_clusters.size(); ++i) {

    const pcl::PointCloud<pcl::PointXYZI>::Ptr& cluster_cloud = vec_clusters[i].pcl_cluster_point;
    if (cluster_cloud->empty()) continue;

    float min_x =  numeric_limits<float>::infinity();
    float min_y =  numeric_limits<float>::infinity();
    float min_z =  numeric_limits<float>::infinity();
    float max_x = -numeric_limits<float>::infinity();
    float max_y = -numeric_limits<float>::infinity();
    float max_z = -numeric_limits<float>::infinity();

    for (const pcl::PointXYZI& p : *cluster_cloud) {
      min_x = min(min_x, p.x); min_y = min(min_y, p.y); min_z = min(min_z, p.z);
      max_x = max(max_x, p.x); max_y = max(max_y, p.y); max_z = max(max_z, p.z);
    }

    // ================ 가드레일, 건물, 극소형 장애물 제거 위해 ==============
    // 1. 크기 계산
    float size_x = max_x - min_x;
    float size_y = max_y - min_y;
    float size_z = max_z - min_z;

    // 2. 구조물 필터링 조건
    // if (size_x > max_limit || size_y > max_limit) continue;
    // if (size_z < min_limit) continue;
    // ================================================================

    Detection d;
    d.id = i;
    d.stamp = header.stamp;
    d.centroid = Eigen::Vector3f((min_x + max_x)/2, (min_y + max_y)/2, (min_z + max_z)/2);
    d.size = Eigen::Vector3f(max_x - min_x, max_y - min_y, max_z - min_z);
    d.max_pt = {max_x, max_y, max_z};
    d.min_pt = {min_x, min_y, min_z};

    vec_cluster_info.push_back(d);
  }
  return vec_cluster_info;
}



// =========================================================
// bounding box 시각화
// =========================================================

void PublishBoundingBox (const ros::Publisher &pub_bounding_box,
                        Lidar& st_Lidar,
                        const std_msgs::Header& header) 
{
    visualization_msgs::MarkerArray msg_marker_array;
    visualization_msgs::Marker delete_all_marker;
    delete_all_marker.header.frame_id = "Lidar3D";
    delete_all_marker.header.stamp = ros::Time::now();
    delete_all_marker.action = visualization_msgs::Marker::DELETEALL;
    msg_marker_array.markers.push_back(delete_all_marker);

    vector<Detection> vec_aabb = ClusterInfo(st_Lidar.vec_clusters, header);

    for (const Detection &d : vec_aabb) {
        visualization_msgs::Marker m;
        m.header.frame_id = "Lidar3D";
        m.header.stamp = d.stamp;
        m.ns = "all_clusters";
        m.id = d.id;
        m.type = visualization_msgs::Marker::CUBE;
        m.action = visualization_msgs::Marker::ADD;

        // 위치 설정 (Centroid)
        m.pose.position.x = d.centroid.x();
        m.pose.position.y = d.centroid.y();
        m.pose.position.z = d.centroid.z();
        m.pose.orientation.w = 1.0;

        // 크기 설정 (Size)
        m.scale.x = max(0.1f, d.size.x());
        m.scale.y = max(0.1f, d.size.y());
        m.scale.z = max(0.1f, d.size.z());

        // 색상 설정 (초록색 반투명 예시)
        m.color.r = 0.0f; m.color.g = 1.0f; m.color.b = 0.0f;
        m.color.a = 0.4f;

        m.lifetime = ros::Duration(0.0);
        msg_marker_array.markers.push_back(m);
    }
    // 이전 프레임 마커 삭제를 위해 클러스터가 없을 때도 빈 배열이라도 퍼블리시
    pub_bounding_box.publish(msg_marker_array);
}


void PublishOBBLineStrip (const ros::Publisher &pub_bounding_box,
                          Lidar& st_Lidar,
                          const std_msgs::Header& header) 
{
    visualization_msgs::MarkerArray msg_marker_array;

    // 1. 이전 마커 삭제
    visualization_msgs::Marker delete_all_marker;
    delete_all_marker.header.frame_id = "Lidar3D";
    delete_all_marker.header.stamp = ros::Time::now();
    delete_all_marker.action = visualization_msgs::Marker::DELETEALL;
    msg_marker_array.markers.push_back(delete_all_marker);

    // 필터링 임계값 설정
    // const float max_limit = 9.0f; // 6m 이상 구조물 제외
    // const float min_limit = 0.1f; // 너무 작은 노이즈 제외

    for (size_t i = 0; i < st_Lidar.vec_clusters.size(); ++i) 
    {
        const LidarCluster& cluster = st_Lidar.vec_clusters[i];
        
        // 데이터가 비어있으면 스킵
        if (cluster.pcl_cluster_point->empty()) continue;

        // OBB 기준 실제 크기 계산
        float rotate_size_x = cluster.rotate_rect_max_x - cluster.rotate_rect_min_x;
        float rotate_size_y = cluster.rotate_rect_max_y - cluster.rotate_rect_min_y;
        float rotate_size_z = cluster.max_z - cluster.min_z;

        // if (size_x > max_limit || size_y > max_limit) continue; // 너무 긴 가드레일이나 건물
        // if (rotate_size_z < min_limit) continue;                       // 바닥 노이즈

        // 3. 마커 생성 (필터를 통과한 경우에만)
        visualization_msgs::Marker m;
        m.header = header;
        m.header.frame_id = "Lidar3D";
        m.ns = "obb_filtered";
        m.id = i;
        m.type = visualization_msgs::Marker::LINE_STRIP;
        m.action = visualization_msgs::Marker::ADD;

        m.pose.orientation.w = 1.0; 
        m.scale.x = 0.05; // 선 두께
        m.color.r = 1.0f; m.color.g = 1.0f; m.color.b = 0.0f; // 노란색
        m.color.a = 1.0f;

        // 4개 꼭짓점 추가 (바닥면 기준)
        for (int j = 0; j < 4; j++) {
            geometry_msgs::Point p;
            p.x = cluster.vec_Corners[j].x;
            p.y = cluster.vec_Corners[j].y;
            p.z = cluster.min_z; 
            m.points.push_back(p);
        }
        m.points.push_back(m.points[0]); // 사각형 닫기

        msg_marker_array.markers.push_back(m);
    }
    pub_bounding_box.publish(msg_marker_array);
}