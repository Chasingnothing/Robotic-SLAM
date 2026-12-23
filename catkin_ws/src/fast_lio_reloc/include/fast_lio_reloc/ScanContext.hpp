#pragma once

#include <cmath>
#include <vector>
#include <algorithm>
#include <utility>
#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace fast_lio_reloc {

struct ScanContextCandidate {
    int kf_index;
    double distance;
    double yaw_offset_rad;
};

class ScanContextManager {
public:
    static constexpr int NUM_RING = 20;
    static constexpr int NUM_SECTOR = 60;

    explicit ScanContextManager(double max_radius = 40.0, double z_offset = 2.0)
        : max_radius_(max_radius), z_offset_(z_offset) {}

    Eigen::MatrixXd makeScanContext(const pcl::PointCloud<pcl::PointXYZI>& cloud) const {
        Eigen::MatrixXd desc = Eigen::MatrixXd::Zero(NUM_RING, NUM_SECTOR);
        const double ring_gap = max_radius_ / static_cast<double>(NUM_RING);
        const double sector_gap = (2.0 * M_PI) / static_cast<double>(NUM_SECTOR);

        for (const auto& pt : cloud.points) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
            double r = std::hypot(pt.x, pt.y);
            if (r < 0.5 || r >= max_radius_) continue;

            double angle = std::atan2(pt.y, pt.x);
            if (angle < 0.0) angle += 2.0 * M_PI;

            int ring_idx = std::min(NUM_RING - 1, std::max(0, static_cast<int>(r / ring_gap)));
            int sec_idx  = std::min(NUM_SECTOR - 1, std::max(0, static_cast<int>(angle / sector_gap)));

            double h = std::max(0.05, static_cast<double>(pt.z) + z_offset_);
            if (h > desc(ring_idx, sec_idx)) {
                desc(ring_idx, sec_idx) = h;
            }
        }
        return desc;
    }

    Eigen::VectorXd makeRingKey(const Eigen::MatrixXd& desc) const {
        return desc.rowwise().mean();
    }

    void addKeyframe(const pcl::PointCloud<pcl::PointXYZI>& cloud) {
        Eigen::MatrixXd sc = makeScanContext(cloud);
        descriptors_.push_back(sc);
        ring_keys_.push_back(makeRingKey(sc));
    }

    size_t size() const { return descriptors_.size(); }

    static Eigen::MatrixXd circShiftCols(const Eigen::MatrixXd& mat, int shift) {
        if (shift == 0) return mat;
        Eigen::MatrixXd out(mat.rows(), mat.cols());
        int cols = mat.cols();
        int s = ((shift % cols) + cols) % cols;
        for (int j = 0; j < cols; ++j) {
            out.col((j + s) % cols) = mat.col(j);
        }
        return out;
    }

    static double distDirectSC(const Eigen::MatrixXd& sc1, const Eigen::MatrixXd& sc2) {
        int valid_cols = 0;
        double sum_cos_sim = 0.0;
        for (int j = 0; j < sc1.cols(); ++j) {
            Eigen::VectorXd c1 = sc1.col(j);
            Eigen::VectorXd c2 = sc2.col(j);
            double n1 = c1.norm();
            double n2 = c2.norm();
            if (n1 < 1e-6 || n2 < 1e-6) continue;
            double cos_sim = c1.dot(c2) / (n1 * n2);
            sum_cos_sim += cos_sim;
            valid_cols++;
        }
        if (valid_cols == 0) return 1.0;
        return 1.0 - (sum_cos_sim / static_cast<double>(valid_cols));
    }

    std::pair<double, int> distanceBtnScanContext(const Eigen::MatrixXd& query_sc,
                                                  const Eigen::MatrixXd& db_sc) const {
        double min_dist = 1.0;
        int best_shift = 0;
        for (int s = 0; s < NUM_SECTOR; ++s) {
            Eigen::MatrixXd shifted = circShiftCols(query_sc, s);
            double d = distDirectSC(shifted, db_sc);
            if (d < min_dist) {
                min_dist = d;
                best_shift = s;
            }
        }
        return {min_dist, best_shift};
    }

    std::vector<ScanContextCandidate> queryTopK(const pcl::PointCloud<pcl::PointXYZI>& query_cloud,
                                                int top_k = 5) const {
        std::vector<ScanContextCandidate> results;
        if (descriptors_.empty()) return results;

        Eigen::MatrixXd q_sc = makeScanContext(query_cloud);
        Eigen::VectorXd q_rk = makeRingKey(q_sc);

        std::vector<std::pair<double, int>> rk_dists;
        rk_dists.reserve(ring_keys_.size());
        for (size_t i = 0; i < ring_keys_.size(); ++i) {
            double d = (q_rk - ring_keys_[i]).norm();
            rk_dists.emplace_back(d, static_cast<int>(i));
        }
        std::sort(rk_dists.begin(), rk_dists.end());

        int num_candidates = std::min<int>(rk_dists.size(), std::max(25, top_k * 5));
        for (int i = 0; i < num_candidates; ++i) {
            int idx = rk_dists[i].second;
            auto sc_res = distanceBtnScanContext(q_sc, descriptors_[idx]);
            double yaw_offset = static_cast<double>(sc_res.second) * (2.0 * M_PI / static_cast<double>(NUM_SECTOR));
            results.push_back({idx, sc_res.first, yaw_offset});
        }
        std::sort(results.begin(), results.end(),
                  [](const ScanContextCandidate& a, const ScanContextCandidate& b) {
                      return a.distance < b.distance;
                  });
        if (static_cast<int>(results.size()) > top_k) {
            results.resize(top_k);
        }
        return results;
    }

private:
    double max_radius_;
    double z_offset_;
    std::vector<Eigen::MatrixXd> descriptors_;
    std::vector<Eigen::VectorXd> ring_keys_;
};

} // namespace fast_lio_reloc
