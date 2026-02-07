// #include <Lidar/BSpline/BSpline.hpp>

// // ==================================================
// // Global.hpp 에 선언
// // ==================================================

// // PCA 정렬 결과를 담을 구조체
// struct PCAOrderedPoint {
//     Point2D original_pt;
//     double s; // 주성분 축 v1으로 투영된 거리 스칼라
// };

// // ==================================================
// // 1. PCA
// // ==================================================

// // LidarCluster 구조체에 선언. -> vector<Point2D> vec_Convexhull_Points

// // /**
// //  * @brief Convex Hull 정점들을 PCA 주성분 방향으로 정렬하고, PCA 파라미터를 반환
// //  * @param vec_Convexhull_P 입력 정점
// //  * @param out_v1 [출력] 주성분 벡터 (진행 방향)
// //  * @param out_cx [출력] 중심점 x
// //  * @param out_cy [출력] 중심점 y
// //  */
// vector<Point2D> GetSortedGuardrailPoints(const vector<Point2D>& vec_Convexhull_P, 
//                                          Eigen::Vector2d& out_v1, 
//                                          double& out_cx, double& out_cy) {
//     if (vec_Convexhull_P.size() < 2) return vec_Convexhull_P;

//     int n = static_cast<int>(vec_Convexhull_P.size());
//     Eigen::MatrixXd data(n, 2);

//     // 1. 데이터 중심(Centroid) 계산 및 Zero-centering
//     out_cx = 0.0; out_cy = 0.0;
//     for (const Point2D& p : vec_Convexhull_P) {
//         out_cx += p.x;
//         out_cy += p.y;
//     }
//     out_cx /= n;
//     out_cy /= n;

//     for (int i = 0; i < n; ++i) {
//         data(i, 0) = vec_Convexhull_P[i].x - out_cx;
//         data(i, 1) = vec_Convexhull_P[i].y - out_cy;
//     }

//     // 2. 공분산 행렬 계산 및 고유값 분해
//     Eigen::Matrix2d cov = (data.transpose() * data) / double(n - 1);
//     Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(cov);
    
//     // 3. 길이 방향 주성분 벡터 (v1) 추출
//     out_v1 = es.eigenvectors().col(1); 

//     // 4. 모든 정점을 v1 축으로 내적(Projection)하여 스칼라 s 계산
//     vector<PCAOrderedPoint> vec_ordered_buffer;
//     for (int i = 0; i < n; ++i) {
//         Eigen::Vector2d p_centered(data(i, 0), data(i, 1));
//         double s = p_centered.dot(out_v1); // v1 방향 위에서의 위치값
//         vec_ordered_buffer.push_back({vec_Convexhull_P[i], s});
//     }

//     // 5. 스칼라 s를 기준으로 오름차순 정렬
//     sort(vec_ordered_buffer.begin(), vec_ordered_buffer.end(), 
//               [](const PCAOrderedPoint& a, const PCAOrderedPoint& b) {
//                   return a.s < b.s;
//               });

//     // 6. 정렬된 포인트 추출
//     vector<Point2D> vec_Sorted_Points;
//     vec_Sorted_Points.reserve(n);
//     for (const auto& op : vec_ordered_buffer) {
//         vec_Sorted_Points.push_back(op.original_pt);
//     }

//     return vec_Sorted_Points;
// }

// // ==================================================
// // 2. 차량과 가까운 가드레일 포인트 클라우드 검출
// // ==================================================

// // ==================================================
// // 로직 A : 투영 거리 s 구간 기반 필터링
// // ==================================================

// // /**
// //  * @brief 로직 A: s 구간별 차량과 가장 가까운 점 추출
// //  * @param sorted_points PCA로 정렬된 점 집합
// //  * @param s_interval 묶음 기준이 될 투영 거리 간격 (예: 0.5m)
// //  */

// std::vector<Point2D> FilterByInterval_LogicA(const std::vector<PCAOrderedPoint>& sorted_points, double s_interval) {
//     if (sorted_points.empty()) return {};

//     std::vector<Point2D> filtered_points;
//     std::vector<PCAOrderedPoint> current_group;
    
//     // 첫 번째 점의 s값을 기준으로 시작
//     double group_start_s = sorted_points[0].s;

//     for (const auto& op : sorted_points) {
//         // 설정한 간격(s_interval) 안에 있으면 그룹에 추가
//         if (op.s < group_start_s + s_interval) {
//             current_group.push_back(op);
//         } else {
//             // 그룹이 완성되면 차량 중심(0,0)과 가장 가까운 점 선택
//             if (!current_group.empty()) {
//                 auto closest_it = std::min_element(current_group.begin(), current_group.end(), 
//                     [](const PCAOrderedPoint& a, const PCAOrderedPoint& b) {
//                         return (a.original_pt.x * a.original_pt.x + a.original_pt.y * a.original_pt.y) <
//                                (b.original_pt.x * b.original_pt.x + b.original_pt.y * b.original_pt.y);
//                     });
//                 filtered_points.push_back(closest_it->original_pt);
//             }
//             // 다음 그룹 시작
//             current_group.clear();
//             current_group.push_back(op);
//             group_start_s = op.s;
//         }
//     }
//     return filtered_points;
// }

// // ==================================================
// // 로직 B : PCA 좌표계 기준 차량 쪽 점 선택
// // ==================================================

// // /**
// //  * @brief 로직 B: PCA 로컬 좌표계 변환 - 주성분 벡터 v1을 x축, 법선 벡터 v2를 y축으로
// //                  폭 방향(y') 정제
// //  * @param v1 주성분 벡터 (진행 방향)
// //  * @param cx, cy 데이터 중심점
// //  */
// std::vector<Point2D> FilterByLocalAxes_LogicB(const std::vector<Point2D>& vec_hull, 
//                                               const Eigen::Vector2d& v1, 
//                                               double cx, double cy, double x_eps = 0.1) {
//     // 1. v1에 수직인 v2(폭 방향) 계산
//     Eigen::Vector2d v2(-v1.y(), v1.x());
    
//     struct LocalPoint {
//         Point2D original;
//         double lx, ly; // PCA 로컬 좌표
//     };
//     std::vector<LocalPoint> local_points;

//     for (const auto& p : vec_hull) {
//         Eigen::Vector2d rel_p(p.x - cx, p.y - cy);
//         local_points.push_back({p, rel_p.dot(v1), rel_p.dot(v2)});
//     }

//     // 2. 로컬 x축(진행 방향) 기준으로 정렬
//     std::sort(local_points.begin(), local_points.end(), [](const LocalPoint& a, const LocalPoint& b) {
//         return a.lx < b.lx;
//     });

//     // 3. x'가 비슷하면 차량(0,0)과 유클리드 거리가 가까운 점만 남김
//     std::vector<Point2D> filtered;
//     if (local_points.empty()) return filtered;

//     LocalPoint best_p = local_points[0];
//     for (size_t i = 1; i < local_points.size(); ++i) {
//         if (std::abs(local_points[i].lx - best_p.lx) < x_eps) {
//             // 같은 x' 구간 내에서 차량과의 거리 비교
//             double dist_curr = std::sqrt(std::pow(local_points[i].original.x, 2) + std::pow(local_points[i].original.y, 2));
//             double dist_best = std::sqrt(std::pow(best_p.original.x, 2) + std::pow(best_p.original.y, 2));
//             if (dist_curr < dist_best) best_p = local_points[i];
//         } else {
//             filtered.push_back(best_p.original);
//             best_p = local_points[i];
//         }
//     }
//     filtered.push_back(best_p.original);
//     return filtered;
// }

// // =======================================================
// // 3. PCA 주축 기준으로 정제된 점들을 이용해서 B-Spline 곡선 생성 
// // =======================================================

// // =======================================================
// // Global
// // =======================================================

// // BSpline 생성을 위한 파라미터 구조체 (필요 시 Global.hpp 이동)
// struct BSplineParams {
//     int order = 3;            // 곡선의 차수 (3차 비스플레인 권장)
//     int refinement = 5;       // 곡선 세분화 횟수
//     int iterations = 10;      // 피팅 반복 횟수
//     double mesh_resolution = 0.1; // 출력 곡선의 해상도 (m)
// };

// // /**
// //  * @brief 정제된 가드레일 점들을 기반으로 B-Spline 곡선 포인트들을 생성
// //  */
// std::vector<Point2D> GenerateBSplineCurve(const std::vector<Point2D>& filtered_points, const BSplineParams& params) {
//     if (filtered_points.size() < 4) return filtered_points; // 최소 점 개수 부족 시 원본 반환

//     // 1. PCL 데이터 타입으로 변환
//     pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
//     for (const auto& p : filtered_points) {
//         cloud->push_back(pcl::PointXYZ(p.x, p.y, 0.0f));
//     }

//     // 2. PCA를 이용한 초기 곡선(Init) 설정
//     // PCL NURBS 내부적으로도 방향성을 잡기 위해 PCA를 사용함
//     pcl::on_nurbs::FittingCurve2d::Parameter curve_params;
//     curve_params.order = params.order;

//     // 초기 선형 베이스라인 생성
//     ON_NurbsCurve curve = pcl::on_nurbs::FittingCurve2d::initCPOrder(params.order, cloud);

//     // 3. Curve Fitting (반복 최적화)
//     pcl::on_nurbs::FittingCurve2d fit(cloud, curve);
    
//     // 반복적으로 데이터 포인트에 곡선을 밀착시킴
//     for (int i = 0; i < params.iterations; i++) {
//         fit.assemble(curve_params);
//         fit.solve();
//     }

//     // 4. 결과 곡선에서 샘플링 (Costmap에 그릴 점들 추출)
//     std::vector<Point2D> bspline_points;
//     ON_NurbsCurve final_curve = fit.m_nurbs;
    
//     // 곡선의 시작(0.0)부터 끝(1.0)까지 일정 간격으로 점을 추출
//     for (double t = 0.0; t <= 1.0; t += 0.02) { // 0.02 간격 = 약 50개 포인트
//         double p[3];
//         final_curve.Evaluate(t, 3, p);
//         bspline_points.push_back({static_cast<float>(p[0]), static_cast<float>(p[1])});
//     }

//     return bspline_points;
// }

// // =======================================================
// // 4. spline 기준, threshold만큼 장애물 영역 설정 
// // =======================================================

// // /**
// //  * @brief B-Spline 곡선과 Threshold를 이용하여 지렁이 형태의 영역 정점 생성
// //  * @param bspline_points GenerateBSplineCurve에서 얻은 중심선 점들
// //  * @param threshold 가드레일의 절반 두께 (곡선으로부터 한쪽으로 확장될 거리)
// //  * @return 폴리곤 외곽을 형성하는 정점 리스트 (시계/반시계 방향 순서)
// //  */
// std::vector<Point2D> GenerateWormPolygon(const std::vector<Point2D>& bspline_points, float threshold) {
//     if (bspline_points.size() < 2) return bspline_points;

//     std::vector<Point2D> left_side;  // 곡선 진행방향 기준 왼쪽 정점들
//     std::vector<Point2D> right_side; // 곡선 진행방향 기준 오른쪽 정점들

//     for (size_t i = 0; i < bspline_points.size(); ++i) {
//         float dx, dy;

//         // 1. 해당 점에서의 진행 방향 벡터(Tangent) 계산
//         if (i == 0) { // 시작점
//             dx = bspline_points[i+1].x - bspline_points[i].x;
//             dy = bspline_points[i+1].y - bspline_points[i].y;
//         } else if (i == bspline_points.size() - 1) { // 끝점
//             dx = bspline_points[i].x - bspline_points[i-1].x;
//             dy = bspline_points[i].y - bspline_points[i-1].y;
//         } else { // 중간점 (중앙 차분 이용)
//             dx = bspline_points[i+1].x - bspline_points[i-1].x;
//             dy = bspline_points[i+1].y - bspline_points[i-1].y;
//         }

//         // 2. 법선 벡터(Normal) 계산: 진행 방향에 수직인 단위 벡터
//         float length = std::sqrt(dx * dx + dy * dy);
//         float nx = -dy / length; // 수직 벡터 x
//         float ny = dx / length;  // 수직 벡터 y

//         // 3. 양옆으로 threshold만큼 확장하여 정점 생성
//         left_side.push_back({ bspline_points[i].x + nx * threshold, 
//                               bspline_points[i].y + ny * threshold });
//         right_side.push_back({ bspline_points[i].x - nx * threshold, 
//                                bspline_points[i].y - ny * threshold });
//     }

//     // 4. 폴리곤 형태를 위해 한 바퀴 도는 순서로 정렬 (Left -> Right 역순)
//     std::vector<Point2D> worm_polygon;
//     worm_polygon.reserve(left_side.size() + right_side.size());

//     // 왼쪽 라인 추가 (진행 방향)
//     for (const auto& p : left_side) worm_polygon.push_back(p);
//     // 오른쪽 라인 추가 (역방향으로 추가해야 폴리곤이 닫힘)
//     for (int i = right_side.size() - 1; i >= 0; --i) worm_polygon.push_back(right_side[i]);

//     return worm_polygon;
//     // 장애물 점유 영역 나타내는 다각형 정점 반환
// }

// // =======================================================
// // 전체 process
// // =======================================================

// void BSplineProcess::ProcessGuardrail(LidarCluster& cluster) {
//     // 0. 점 개수 확인 (B-Spline 피팅을 위해 최소 4개 권장)
//     if (cluster.vec_Convexhull_Points.size() < 4) return;

//     // PCA 결과물들을 담을 변수 선언
//     Eigen::Vector2d v1;
//     double cx, cy;

//     // 1. PCA 수행 및 진행 방향 정렬
//     // 입력: Convex Hull 정점 -> 출력: 정렬된 점들 + PCA 파라미터(v1, cx, cy)
//     vector<Point2D> sorted_points = GetSortedGuardrailPoints(cluster.vec_Convexhull_Points, v1, cx, cy);

//     // 2. 로직 B: PCA 좌표계 기반 차량 쪽 점 선택
//     std::vector<Point2D> filtered_points = FilterByLocalAxes_LogicB(sorted_points, v1, cx, cy, 0.2);

//     // 3. B-Spline 곡선 생성
//     BSplineParams params;
//     std::vector<Point2D> spline_centerline = GenerateBSplineCurve(filtered_points, params);

//     // 4. 지렁이 폴리곤 생성 (최종 결과 저장)
//     float guardrail_threshold = 0.3f; 
//     cluster.vec_Worm_Polygon = GenerateWormPolygon(spline_centerline, guardrail_threshold);
// }