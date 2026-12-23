#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_eigen/tf2_eigen.h>

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/ndt.h>
#include <pcl/registration/icp.h>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <mutex>
#include <thread>
#include <atomic>
#include <deque>
#include <cmath>

#include "fast_lio_reloc/ScanContext.hpp"

using PointType = pcl::PointXYZI;
using CloudPtr = pcl::PointCloud<PointType>::Ptr;

struct KeyframeEntry {
    int id;
    double timestamp;
    Eigen::Isometry3d pose;
};

class RelocalizationNode {
public:
    RelocalizationNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
        : prior_map_ds_(new pcl::PointCloud<PointType>()),
          latest_cloud_body_(new pcl::PointCloud<PointType>()),
          sc_manager_(40.0, 2.0) {
        pnh.param<std::string>("map_dir", map_dir_, "");
        pnh.param<std::string>("prior_map_path", prior_map_path_, "");
        if (prior_map_path_.empty() && !map_dir_.empty()) {
            prior_map_path_ = map_dir_ + "/prior_map.pcd";
        }
        pnh.param<double>("sc_max_radius", sc_max_radius_, 40.0);
        pnh.param<int>("top_k", top_k_, 8);
        pnh.param<double>("init_fitness_thresh", init_fitness_thresh_, 0.38);
        pnh.param<double>("track_fitness_thresh", track_fitness_thresh_, 0.38);
        pnh.param<double>("init_inlier_ratio", init_inlier_ratio_, 0.45);
        pnh.param<double>("track_inlier_ratio", track_inlier_ratio_, 0.40);
        pnh.param<double>("local_crop_radius", local_crop_radius_, 50.0);
        pnh.param<double>("scan_max_range", scan_max_range_, 40.0);
        pnh.param<double>("map_voxel_size", map_voxel_size_, 0.20);
        pnh.param<double>("scan_voxel_size", scan_voxel_size_, 0.25);
        pnh.param<double>("icp_max_corr_init", icp_max_corr_init_, 3.5);
        pnh.param<double>("icp_max_corr_track", icp_max_corr_track_, 1.5);
        pnh.param<double>("track_period", track_period_, 0.8);
        pnh.param<bool>("use_degeneracy_gate", use_degeneracy_gate_, true);

        sc_manager_ = fast_lio_reloc::ScanContextManager(sc_max_radius_, 2.0);

        if (!loadPriorMapAndKeyframes()) {
            ROS_ERROR("[Reloc] Failed to load prior map from: %s", prior_map_path_.c_str());
        }

        pub_prior_map_     = nh.advertise<sensor_msgs::PointCloud2>("/localization/prior_map", 1, true);
        pub_aligned_cloud_ = nh.advertise<sensor_msgs::PointCloud2>("/localization/aligned_cloud", 20);
        pub_loc_odom_      = nh.advertise<nav_msgs::Odometry>("/localization/odometry", 50);
        pub_loc_path_      = nh.advertise<nav_msgs::Path>("/localization/path", 20);
        pub_status_        = nh.advertise<std_msgs::String>("/localization/status", 20);

        if (!prior_map_ds_->empty()) {
            sensor_msgs::PointCloud2 map_msg;
            pcl::toROSMsg(*prior_map_ds_, map_msg);
            map_msg.header.frame_id = "map";
            map_msg.header.stamp = ros::Time::now();
            pub_prior_map_.publish(map_msg);
        }

        sub_odom_  = nh.subscribe("/Odometry", 100, &RelocalizationNode::odomCb, this);
        sub_cloud_ = nh.subscribe("/cloud_registered_body", 50, &RelocalizationNode::cloudCb, this);
        sub_degen_ = nh.subscribe("/degeneracy/is_degenerate", 50, &RelocalizationNode::degenCb, this);
        sub_init_  = nh.subscribe("/initialpose", 5, &RelocalizationNode::initialPoseCb, this);

        loc_path_.header.frame_id = "map";
        worker_thread_ = std::thread(&RelocalizationNode::workerLoop, this);
        ROS_INFO("[Reloc] Node ready. Keyframes=%zu, PriorMapPts=%zu", keyframes_.size(), prior_map_ds_->size());
    }

    ~RelocalizationNode() {
        running_ = false;
        if (worker_thread_.joinable()) worker_thread_.join();
    }

private:
    bool loadPriorMapAndKeyframes() {
        if (prior_map_path_.empty()) return false;
        CloudPtr raw_map(new pcl::PointCloud<PointType>());
        if (pcl::io::loadPCDFile<PointType>(prior_map_path_, *raw_map) < 0 || raw_map->empty()) {
            return false;
        }
        pcl::VoxelGrid<PointType> vg;
        vg.setLeafSize(map_voxel_size_, map_voxel_size_, map_voxel_size_);
        vg.setInputCloud(raw_map);
        vg.filter(*prior_map_ds_);
        kdtree_map_.setInputCloud(prior_map_ds_);

        std::string kf_txt = map_dir_ + "/keyframes.txt";
        std::ifstream fin(kf_txt);
        if (fin.is_open()) {
            std::string line;
            while (std::getline(fin, line)) {
                if (line.empty()) continue;
                std::istringstream iss(line);
                int id; double ts, tx, ty, tz, qx, qy, qz, qw;
                if (!(iss >> id >> ts >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) continue;
                std::ostringstream pcd_oss;
                pcd_oss << map_dir_ << "/kf_" << std::setw(4) << std::setfill('0') << id << ".pcd";
                CloudPtr kf_cloud(new pcl::PointCloud<PointType>());
                if (pcl::io::loadPCDFile<PointType>(pcd_oss.str(), *kf_cloud) < 0 || kf_cloud->empty()) continue;

                Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
                pose.translation() = Eigen::Vector3d(tx, ty, tz);
                pose.linear() = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
                keyframes_.push_back({id, ts, pose});
                sc_manager_.addKeyframe(*kf_cloud);
            }
            fin.close();
        }
        return true;
    }

    CloudPtr cropBodyScan(const CloudPtr& cloud, double max_range) const {
        CloudPtr out(new pcl::PointCloud<PointType>());
        out->points.reserve(cloud->size());
        double max_sq = max_range * max_range;
        for (const auto& pt : cloud->points) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
            double d2 = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
            if (d2 >= 0.3 && d2 <= max_sq) {
                out->points.push_back(pt);
            }
        }
        out->width = out->points.size();
        out->height = 1;
        out->is_dense = true;
        return out;
    }

    CloudPtr extractLocalMap(const Eigen::Vector3d& center, double radius) const {
        CloudPtr submap(new pcl::PointCloud<PointType>());
        if (prior_map_ds_->empty()) return submap;
        PointType search_pt;
        search_pt.x = static_cast<float>(center.x());
        search_pt.y = static_cast<float>(center.y());
        search_pt.z = static_cast<float>(center.z());
        std::vector<int> indices;
        std::vector<float> sq_dists;
        kdtree_map_.radiusSearch(search_pt, radius, indices, sq_dists);
        submap->points.reserve(indices.size());
        for (int idx : indices) {
            submap->points.push_back(prior_map_ds_->points[idx]);
        }
        submap->width = submap->points.size();
        submap->height = 1;
        submap->is_dense = true;
        return submap;
    }

    void evaluateAlignment(const CloudPtr& aligned,
                            const CloudPtr& local_map,
                            double inlier_dist_thresh,
                            double& out_rmse,
                            double& out_inlier_ratio) const {
        out_rmse = 1e9;
        out_inlier_ratio = 0.0;
        if (!aligned || aligned->empty() || !local_map || local_map->empty()) return;

        pcl::KdTreeFLANN<PointType> tree;
        tree.setInputCloud(local_map);
        std::vector<int> idx(1);
        std::vector<float> sq_dist(1);

        double thresh_sq = inlier_dist_thresh * inlier_dist_thresh;
        double sum_sq = 0.0;
        int inliers = 0;
        for (const auto& pt : aligned->points) {
            if (tree.nearestKSearch(pt, 1, idx, sq_dist) > 0 && sq_dist[0] <= thresh_sq) {
                sum_sq += sq_dist[0];
                inliers++;
            }
        }
        out_inlier_ratio = static_cast<double>(inliers) / static_cast<double>(aligned->size());
        if (inliers > 0) {
            out_rmse = std::sqrt(sum_sq / static_cast<double>(inliers));
        }
    }

    void odomCb(const nav_msgs::OdometryConstPtr& msg) {
        Eigen::Isometry3d T_odom_body = Eigen::Isometry3d::Identity();
        T_odom_body.translation() = Eigen::Vector3d(
            msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
        T_odom_body.linear() = Eigen::Quaterniond(
            msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y, msg->pose.pose.orientation.z).normalized().toRotationMatrix();

        Eigen::Isometry3d T_map_odom_copy;
        bool is_reloc = false;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            latest_odom_ = T_odom_body;
            has_odom_ = true;
            T_map_odom_copy = T_map_to_odom_;
            is_reloc = relocalized_.load();
        }

        if (!is_reloc) return;

        geometry_msgs::TransformStamped tf_msg = tf2::eigenToTransform(T_map_odom_copy);
        tf_msg.header.stamp = msg->header.stamp;
        tf_msg.header.frame_id = "map";
        tf_msg.child_frame_id = "camera_init";
        tf_br_.sendTransform(tf_msg);

        Eigen::Isometry3d T_map_body = T_map_odom_copy * T_odom_body;
        Eigen::Quaterniond q(T_map_body.linear());
        q.normalize();

        nav_msgs::Odometry out_odom;
        out_odom.header.stamp = msg->header.stamp;
        out_odom.header.frame_id = "map";
        out_odom.child_frame_id = "body";
        out_odom.pose.pose.position.x = T_map_body.translation().x();
        out_odom.pose.pose.position.y = T_map_body.translation().y();
        out_odom.pose.pose.position.z = T_map_body.translation().z();
        out_odom.pose.pose.orientation.x = q.x();
        out_odom.pose.pose.orientation.y = q.y();
        out_odom.pose.pose.orientation.z = q.z();
        out_odom.pose.pose.orientation.w = q.w();
        out_odom.twist = msg->twist;
        pub_loc_odom_.publish(out_odom);

        geometry_msgs::PoseStamped ps;
        ps.header = out_odom.header;
        ps.pose = out_odom.pose.pose;
        if (loc_path_.poses.empty() ||
            (T_map_body.translation() - last_path_pt_).norm() > 0.15) {
            loc_path_.header.stamp = msg->header.stamp;
            loc_path_.poses.push_back(ps);
            pub_loc_path_.publish(loc_path_);
            last_path_pt_ = T_map_body.translation();
        }
    }

    void cloudCb(const sensor_msgs::PointCloud2ConstPtr& msg) {
        CloudPtr cloud(new pcl::PointCloud<PointType>());
        pcl::fromROSMsg(*msg, *cloud);
        if (cloud->empty()) return;

        Eigen::Isometry3d T_map_body = Eigen::Isometry3d::Identity();
        bool is_reloc = false;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            latest_cloud_body_ = cloud;
            latest_cloud_odom_ = latest_odom_;
            has_cloud_ = true;
            if (has_odom_) {
                scan_ring_.push_back({cloud, latest_odom_});
                if (scan_ring_.size() > 2) scan_ring_.pop_front();
                T_map_body = T_map_to_odom_ * latest_odom_;
            }
            is_reloc = relocalized_.load();
        }

        if (is_reloc && pub_aligned_cloud_.getNumSubscribers() > 0) {
            CloudPtr aligned(new pcl::PointCloud<PointType>());
            pcl::transformPointCloud(*cloud, *aligned, T_map_body.matrix().cast<float>());
            sensor_msgs::PointCloud2 out_msg;
            pcl::toROSMsg(*aligned, out_msg);
            out_msg.header.stamp = msg->header.stamp;
            out_msg.header.frame_id = "map";
            pub_aligned_cloud_.publish(out_msg);
        }
    }

    void degenCb(const std_msgs::BoolConstPtr& msg) {
        is_degenerate_ = msg->data;
    }

    void initialPoseCb(const geometry_msgs::PoseWithCovarianceStampedConstPtr& msg) {
        Eigen::Isometry3d hint = Eigen::Isometry3d::Identity();
        hint.translation() = Eigen::Vector3d(
            msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
        hint.linear() = Eigen::Quaterniond(
            msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y, msg->pose.pose.orientation.z).normalized().toRotationMatrix();
        std::lock_guard<std::mutex> lk(mtx_);
        manual_hint_ = hint;
        has_manual_hint_ = true;
        relocalized_ = false;
        ROS_INFO("[Reloc] Received /initialpose hint (%.2f, %.2f, %.2f)",
                 hint.translation().x(), hint.translation().y(), hint.translation().z());
    }

    bool alignWithNDTAndICP(const CloudPtr& scan_ds,
                            const CloudPtr& local_map,
                            const Eigen::Isometry3d& init_guess,
                            double icp_max_corr,
                            bool run_ndt,
                            Eigen::Isometry3d& out_pose,
                            double& out_rmse,
                            double& out_inlier_ratio) {
        if (!scan_ds || scan_ds->size() < 50 || !local_map || local_map->size() < 100) return false;

        Eigen::Matrix4f guess = init_guess.matrix().cast<float>();
        if (run_ndt) {
            pcl::NormalDistributionsTransform<PointType, PointType> ndt;
            ndt.setTransformationEpsilon(0.01);
            ndt.setStepSize(0.25);
            ndt.setResolution(2.0);
            ndt.setMaximumIterations(25);
            ndt.setInputSource(scan_ds);
            ndt.setInputTarget(local_map);
            CloudPtr ndt_out(new pcl::PointCloud<PointType>());
            ndt.align(*ndt_out, guess);
            if (ndt.hasConverged()) {
                guess = ndt.getFinalTransformation();
            }
        }

        pcl::IterativeClosestPoint<PointType, PointType> icp;
        icp.setMaxCorrespondenceDistance(icp_max_corr);
        icp.setMaximumIterations(35);
        icp.setTransformationEpsilon(1e-5);
        icp.setEuclideanFitnessEpsilon(1e-5);
        icp.setInputSource(scan_ds);
        icp.setInputTarget(local_map);
        CloudPtr icp_out(new pcl::PointCloud<PointType>());
        icp.align(*icp_out, guess);

        if (!icp.hasConverged()) return false;
        Eigen::Matrix4d T = icp.getFinalTransformation().cast<double>();
        out_pose = Eigen::Isometry3d::Identity();
        out_pose.matrix() = T;
        evaluateAlignment(icp_out, local_map, 1.0, out_rmse, out_inlier_ratio);
        return true;
    }

    void publishStatus(const std::string& s) {
        std_msgs::String msg;
        msg.data = s;
        pub_status_.publish(msg);
    }

    void workerLoop() {
        ros::WallRate init_rate(2.0);
        while (running_ && ros::ok()) {
            if (!has_odom_ || !has_cloud_ || prior_map_ds_->empty()) {
                publishStatus("WAITING_FOR_DATA");
                init_rate.sleep();
                continue;
            }

            if (!relocalized_) {
                CloudPtr query_accum(new pcl::PointCloud<PointType>());
                Eigen::Isometry3d T_odom_ref = Eigen::Isometry3d::Identity();
                bool use_hint = false;
                Eigen::Isometry3d hint_pose;
                {
                    std::lock_guard<std::mutex> lk(mtx_);
                    if (scan_ring_.empty()) {
                        *query_accum = *latest_cloud_body_;
                        T_odom_ref = latest_cloud_odom_;
                    } else {
                        T_odom_ref = scan_ring_.back().second;
                        Eigen::Isometry3d T_ref_inv = T_odom_ref.inverse();
                        for (const auto& item : scan_ring_) {
                            Eigen::Isometry3d T_rel = T_ref_inv * item.second;
                            CloudPtr tmp(new pcl::PointCloud<PointType>());
                            pcl::transformPointCloud(*item.first, *tmp, T_rel.matrix().cast<float>());
                            *query_accum += *tmp;
                        }
                    }
                    use_hint = has_manual_hint_;
                    hint_pose = manual_hint_;
                }

                CloudPtr query_cropped = cropBodyScan(query_accum, scan_max_range_);
                CloudPtr query_ds(new pcl::PointCloud<PointType>());
                pcl::VoxelGrid<PointType> vg;
                vg.setLeafSize(scan_voxel_size_, scan_voxel_size_, scan_voxel_size_);
                vg.setInputCloud(query_cropped);
                vg.filter(*query_ds);

                double best_score = 1e9;
                double best_rmse = 1e9;
                double best_ratio = 0.0;
                Eigen::Isometry3d best_pose = Eigen::Isometry3d::Identity();
                int best_kf_id = -1;

                if (use_hint) {
                    CloudPtr local_map = extractLocalMap(hint_pose.translation(), local_crop_radius_);
                    Eigen::Isometry3d refined;
                    double rmse = 1e9, ratio = 0.0;
                    if (alignWithNDTAndICP(query_ds, local_map, hint_pose, icp_max_corr_init_, true, refined, rmse, ratio)) {
                        best_rmse = rmse;
                        best_ratio = ratio;
                        best_pose = refined;
                    }
                    std::lock_guard<std::mutex> lk(mtx_);
                    has_manual_hint_ = false;
                } else if (!keyframes_.empty()) {
                    auto candidates = sc_manager_.queryTopK(*query_ds, top_k_);
                    for (const auto& cand : candidates) {
                        const auto& kf = keyframes_[cand.kf_index];
                        CloudPtr local_map = extractLocalMap(kf.pose.translation(), local_crop_radius_);

                        for (double sign : {1.0, -1.0}) {
                            Eigen::Isometry3d guess = kf.pose;
                            Eigen::AngleAxisd rz(sign * cand.yaw_offset_rad, Eigen::Vector3d::UnitZ());
                            guess.linear() = kf.pose.linear() * rz.toRotationMatrix();

                            Eigen::Isometry3d refined;
                            double rmse = 1e9, ratio = 0.0;
                            if (alignWithNDTAndICP(query_ds, local_map, guess, icp_max_corr_init_, true, refined, rmse, ratio)) {
                                double score = rmse / (ratio + 0.05);
                                if (ratio >= init_inlier_ratio_ && rmse < init_fitness_thresh_ && score < best_score) {
                                    best_score = score;
                                    best_rmse = rmse;
                                    best_ratio = ratio;
                                    best_pose = refined;
                                    best_kf_id = kf.id;
                                } else if (best_kf_id == -1 && rmse < best_rmse) {
                                    best_rmse = rmse;
                                    best_ratio = ratio;
                                }
                            }
                            if (best_kf_id != -1 && best_ratio > 0.70 && best_rmse < 0.25) break;
                        }
                        if (best_kf_id != -1 && best_ratio > 0.70 && best_rmse < 0.25) break;
                    }
                }

                if (best_ratio >= init_inlier_ratio_ && best_rmse < init_fitness_thresh_) {
                    std::lock_guard<std::mutex> lk(mtx_);
                    T_map_to_odom_ = best_pose * T_odom_ref.inverse();
                    relocalized_ = true;
                    last_track_time_ = ros::WallTime::now();
                    std::ostringstream oss;
                    oss << "RELOCALIZED kf=" << best_kf_id
                        << " rmse=" << std::fixed << std::setprecision(4) << best_rmse
                        << " inlier=" << std::setprecision(2) << best_ratio;
                    publishStatus(oss.str());
                    ROS_INFO("[Reloc] %s pos=(%.2f, %.2f, %.2f)", oss.str().c_str(),
                             best_pose.translation().x(), best_pose.translation().y(), best_pose.translation().z());
                } else {
                    std::ostringstream oss;
                    oss << "INITIALIZING rmse=" << std::fixed << std::setprecision(4) << best_rmse
                        << " inlier=" << std::setprecision(2) << best_ratio;
                    publishStatus(oss.str());
                    ROS_INFO_THROTTLE(2.0, "[Reloc] %s", oss.str().c_str());
                }
                init_rate.sleep();
            } else {
                ros::Duration(track_period_).sleep();
                if (!running_ || !ros::ok()) break;

                if (use_degeneracy_gate_ && is_degenerate_.load()) {
                    publishStatus("TRACKING_DEGEN_GATED");
                    continue;
                }

                CloudPtr scan_copy(new pcl::PointCloud<PointType>());
                Eigen::Isometry3d T_odom_copy, T_map_odom_copy;
                {
                    std::lock_guard<std::mutex> lk(mtx_);
                    *scan_copy = *latest_cloud_body_;
                    T_odom_copy = latest_cloud_odom_;
                    T_map_odom_copy = T_map_to_odom_;
                }

                CloudPtr scan_cropped = cropBodyScan(scan_copy, scan_max_range_);
                CloudPtr scan_ds(new pcl::PointCloud<PointType>());
                pcl::VoxelGrid<PointType> vg;
                vg.setLeafSize(scan_voxel_size_, scan_voxel_size_, scan_voxel_size_);
                vg.setInputCloud(scan_cropped);
                vg.filter(*scan_ds);

                Eigen::Isometry3d guess = T_map_odom_copy * T_odom_copy;
                CloudPtr local_map = extractLocalMap(guess.translation(), local_crop_radius_);

                Eigen::Isometry3d refined;
                double rmse = 1e9, ratio = 0.0;
                if (alignWithNDTAndICP(scan_ds, local_map, guess, icp_max_corr_track_, false, refined, rmse, ratio)) {
                    if (ratio >= track_inlier_ratio_ && rmse < track_fitness_thresh_) {
                        Eigen::Isometry3d delta = guess.inverse() * refined;
                        double d_trans = delta.translation().norm();
                        Eigen::AngleAxisd aa(delta.linear());
                        double d_rot = std::abs(aa.angle());
                        if (d_trans < 1.5 && d_rot < 0.35) {
                            std::lock_guard<std::mutex> lk(mtx_);
                            T_map_to_odom_ = refined * T_odom_copy.inverse();
                            std::ostringstream oss;
                            oss << "TRACKING rmse=" << std::fixed << std::setprecision(4) << rmse
                                << " inlier=" << std::setprecision(2) << ratio;
                            publishStatus(oss.str());
                        } else {
                            publishStatus("TRACKING_JUMP_REJECTED");
                        }
                    } else {
                        std::ostringstream oss;
                        oss << "TRACKING_LOW_INLIER rmse=" << std::fixed << std::setprecision(4) << rmse
                            << " inlier=" << std::setprecision(2) << ratio;
                        publishStatus(oss.str());
                    }
                }
            }
        }
    }

    ros::Publisher pub_prior_map_, pub_aligned_cloud_, pub_loc_odom_, pub_loc_path_, pub_status_;
    ros::Subscriber sub_odom_, sub_cloud_, sub_degen_, sub_init_;
    tf2_ros::TransformBroadcaster tf_br_;

    std::string map_dir_, prior_map_path_;
    double sc_max_radius_, init_fitness_thresh_, track_fitness_thresh_;
    double init_inlier_ratio_, track_inlier_ratio_;
    double local_crop_radius_, scan_max_range_, map_voxel_size_, scan_voxel_size_;
    double icp_max_corr_init_, icp_max_corr_track_, track_period_;
    int top_k_;
    bool use_degeneracy_gate_;

    CloudPtr prior_map_ds_, latest_cloud_body_;
    pcl::KdTreeFLANN<PointType> kdtree_map_;
    std::vector<KeyframeEntry> keyframes_;
    fast_lio_reloc::ScanContextManager sc_manager_;
    std::deque<std::pair<CloudPtr, Eigen::Isometry3d>> scan_ring_;

    std::mutex mtx_;
    Eigen::Isometry3d latest_odom_ = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d latest_cloud_odom_ = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d T_map_to_odom_ = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d manual_hint_ = Eigen::Isometry3d::Identity();
    bool has_odom_ = false, has_cloud_ = false, has_manual_hint_ = false;
    std::atomic<bool> relocalized_{false};
    std::atomic<bool> is_degenerate_{false};
    std::atomic<bool> running_{true};

    nav_msgs::Path loc_path_;
    Eigen::Vector3d last_path_pt_ = Eigen::Vector3d::Zero();
    ros::WallTime last_track_time_;
    std::thread worker_thread_;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "relocalization_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");
    RelocalizationNode node(nh, pnh);
    ros::spin();
    return 0;
}
