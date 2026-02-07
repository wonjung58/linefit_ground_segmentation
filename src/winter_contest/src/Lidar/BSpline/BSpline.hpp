// #ifndef BSPLINE_HPP
// #define BSPLINE_HPP
// #include <Global/Global.hpp>


// struct PCAOrderedPoint {
//     Point2D original_pt;
//     double s; 
// };

// struct BSplineParams {
//     int order = 3;            
//     int refinement = 5;       
//     int iterations = 10;      
//     double mesh_resolution = 0.02; 
// };

// class BSplineProcess {
// public:
//     BSplineProcess() {}
//     ~BSplineProcess() {}

//     // /** @brief 가드레일 클러스터 통합 처리 메인 함수 */
//     void ProcessGuardrail(LidarCluster& cluster);

// private:
//     // /** @brief 1. PCA 기반 정렬 및 파라미터 추출 */
//     std::vector<Point2D> GetSortedGuardrailPoints(const std::vector<Point2D>& vec_Convexhull_P, 
//                                                   Eigen::Vector2d& out_v1, 
//                                                   double& out_cx, double& out_cy);

//     // /** @brief 2. 로직 B: PCA 좌표계 기반 차량 쪽 점 선택 */
//     std::vector<Point2D> FilterByLocalAxes_LogicB(const std::vector<Point2D>& vec_points, 
//                                                   const Eigen::Vector2d& v1, 
//                                                   double cx, double cy, double x_eps = 0.2);

//     // /** @brief 3. B-Spline 곡선 생성 (NURBS) */
//     std::vector<Point2D> GenerateBSplineCurve(const std::vector<Point2D>& filtered_points, 
//                                               const BSplineParams& params);

//     // /** @brief 4. 지렁이 폴리곤(장애물 영역) 생성 */
//     std::vector<Point2D> GenerateWormPolygon(const std::vector<Point2D>& bspline_points, 
//                                              float threshold);
// };

// #endif 