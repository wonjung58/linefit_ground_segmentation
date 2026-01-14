// #pragma once
// #include <vector>
// #include <algorithm>

// #include <pcl/point_cloud.h>
// #include <pcl/point_types.h>

// using namespace std; 
// 헤더에는 using namespace std; 를 안 쓰는 게 좋대

struct Point2D
{
  double x;
  double y;
  
};

// 2D로 변환하는 걸 따로 함수로 만들지 않고, 그냥 z만 버리면 됨
// static std::vector<std::vector<Point2D>> TranslatePoint2D(const std::vector<pcl::PointIndices> &clusters,
//                                                const pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud)
// {
//   std::vector<std::vector<Point2D>> clusters2D;
//   clusters2D.reserve(clusters.size());

// //   for (const auto &cluster : clusters)
//   for (int i=0; i<clusters.size(); ++i)
//   {
//     const std::vector<int> &idxs = clusters[i].indices;
//     if (idxs.empty()) continue;

//     std::vector<Point2D> point2D;
//     point2D.reserve(idxs.size());


//     for (int idx : idxs)
//     {
//         if (idx < 0 || idx >= (int)cloud->size()) continue; // cloud = ransac_cloud
//         const pcl::PointXYZI &point = cloud->points[idx];
//         point2D.push_back({point.x, point.y});
//     }
//     if(!point2D.empty())
//       clusters2D.push_back(std::move(point2D));
//   }
//   return clusters2D;
// }

bool comparePoint2D(const Point2D &a, const Point2D &b)
{
    return (a.x < b.x) || (a.x == b.x && a.y < b.y);
}

static std::vector<std::vector<Point2D>> SortClusters2D(const std::vector<std::vector<Point2D>> &clusters2D)
{
    std::vector<std::vector<Point2D>> sortedClusters2D;
    sortedClusters2D.reserve(clusters2D.size());

    for (const auto &cluster : clusters2D)
    {
        std::vector<Point2D> sortedCluster = cluster; // 복사
        std::sort(sortedCluster.begin(), sortedCluster.end(), comparePoint2D);
        sortedClusters2D.push_back(std::move(sortedCluster));
    }
    return sortedClusters2D;
}

// static std::vector<std::vector<Point2D>> ConvexHull(std:: vector<Point2D>& point2D)
// {

// }