#include <Lidar/Kalman/Kalman.hpp>

// --- EKFTracker 구현 ---
EKFTracker::EKFTracker(int id_val, const LidarCluster& cluster) : id(id_val), miss_count(0) {
    x = Eigen::VectorXd::Zero(6);
    // LidarCluster의 OBB 정보로 초기화
    x << cluster.centroid_x, cluster.centroid_y, cluster.theta, 0.0, cluster.width, cluster.length;
    P = Eigen::MatrixXd::Identity(6, 6) * 1.0;
}

void EKFTracker::predict(double dt, const Eigen::MatrixXd& Q_mat) {
    double theta = x(2);
    double v = x(3);

    x(0) += v * cos(theta) * dt;
    x(1) += v * sin(theta) * dt;

    Eigen::MatrixXd F = Eigen::MatrixXd::Identity(6, 6);
    F(0, 2) = -v * sin(theta) * dt;
    F(0, 3) = cos(theta) * dt;
    F(1, 2) = v * cos(theta) * dt;
    F(1, 3) = sin(theta) * dt;

    P = F * P * F.transpose() + Q_mat;
}

void EKFTracker::update(const LidarCluster& cluster, const Eigen::MatrixXd& H_mat, const Eigen::MatrixXd& R_mat) {
    Eigen::VectorXd z(5);
    z << cluster.centroid_x, cluster.centroid_y, cluster.theta, cluster.width, cluster.length;

    // L-shape Symmetry (90도/180도 대응)
    double angle_diff = z(2) - x(2);
    while (angle_diff > M_PI/4.0) {
        angle_diff -= M_PI/2.0;
        std::swap(z(3), z(4)); 
    }
    while (angle_diff < -M_PI/4.0) {
        angle_diff += M_PI/2.0;
        std::swap(z(3), z(4));
    }
    z(2) = x(2) + angle_diff;

    Eigen::VectorXd y = z - H_mat * x;
    Eigen::MatrixXd S = H_mat * P * H_mat.transpose() + R_mat;
    Eigen::MatrixXd K = P * H_mat.transpose() * S.inverse();

    x = x + K * y;
    P = (Eigen::MatrixXd::Identity(6, 6) - K * H_mat) * P;
}

// --- MultiObjectTracker 구현 ---
MultiObjectTracker::MultiObjectTracker() : next_id(0), last_timestamp(0.0) {
    Q = Eigen::MatrixXd::Identity(6, 6) * 0.1;
    R = Eigen::MatrixXd::Identity(5, 5) * 0.5;
    H = Eigen::MatrixXd::Zero(5, 6);
    H(0,0)=1; H(1,1)=1; H(2,2)=1; H(3,4)=1; H(4,5)=1;
}

void MultiObjectTracker::updateTracks(Lidar& st_Lidar, double current_time) {
    double dt = (last_timestamp <= 0.0) ? 0.1 : (current_time - last_timestamp);
    last_timestamp = current_time;

    // 1. Prediction
    for (auto& t : tracks) t.predict(dt, Q);

    // 2. Association & Update
    std::vector<bool> track_used(tracks.size(), false);
    vec_KalmanDetections.clear(); // 매 프레임 결과 리셋

    for (auto& cluster : st_Lidar.vec_clusters) {
        double min_dist = 1.5; 
        int best_idx = -1;

        for (size_t j = 0; j < tracks.size(); ++j) {
            if (track_used[j]) continue;
            double d = sqrt(pow(cluster.centroid_x - tracks[j].x(0), 2) + 
                            pow(cluster.centroid_y - tracks[j].x(1), 2));
            if (d < min_dist) {
                min_dist = d;
                best_idx = j;
            }
        }

        if (best_idx != -1) {
            tracks[best_idx].update(cluster, H, R);
            track_used[best_idx] = true;
            tracks[best_idx].miss_count = 0;
        } else {
            // 매칭 안 된 경우 새로운 트랙 생성
            tracks.emplace_back(next_id++, cluster);
            track_used.push_back(true); // 새로 추가된 트랙 표시
        }
    }

    // 3. 미매칭 트랙 관리 및 삭제
    for (size_t j = 0; j < tracks.size(); ++j) {
        if (!track_used[j]) tracks[j].miss_count++;
    }

    tracks.erase(std::remove_if(tracks.begin(), tracks.end(), [](const EKFTracker& t){
        return t.miss_count > 10;
    }), tracks.end());

    // 4. 최종 결과를 vec_KalmanDetections 구조체에 복사
    for (const auto& t : tracks) {
        KalmanDetection res;
        res.id = t.id;
        res.x = t.x(0); 
        res.y = t.x(1); 
        res.yaw = t.x(2);
        res.v = t.x(3); 
        res.w = t.x(4); 
        res.l = t.x(5);
        
        res.is_confirmed = (t.miss_count == 0);
        vec_KalmanDetections.push_back(res);
    }
}