/*******************************************************
 * Copyright (C) 2019, Aerial Robotics Group, Hong Kong University of Science and Technology
 *
 * This file is part of VINS.
 *
 * Licensed under the GNU General Public License v3.0;
 * you may not use this file except in compliance with the License.
 *******************************************************/

#pragma once

#include "navbridge/health.hpp"
#include "navbridge/math.hpp"
#include "navbridge/pose_jumps.hpp"
#include "navbridge/bias_anchor.hpp"
#include "navbridge/posix.hpp"
#include "navbridge/reset_diagnostics.hpp"
#include "navbridge/stereo_grace.hpp"
#include "navbridge/vision_motion.hpp"
#include <atomic>
#include <ceres/ceres.h>
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>
#include <mutex>
#include <opencv2/core/eigen.hpp>
#include <queue>
#include <deque>
#include <thread>
#include <unordered_map>

#include "../factor/bias_anchor_factor.h"
#include "../factor/imu_factor.h"
#include "../factor/marginalization_factor.h"
#include "../factor/pose_local_parameterization.h"
#include "../factor/projectionOneFrameTwoCamFactor.h"
#include "../factor/projectionTwoFrameOneCamFactor.h"
#include "../factor/projectionTwoFrameTwoCamFactor.h"
#include "../fake_ros.h"
#include "../initial/initial_alignment.h"
#include "../initial/initial_ex_rotation.h"
#include "../initial/initial_sfm.h"
#include "../initial/solve_5pts.h"
#include "../utility/tic_toc.h"
#include "../utility/utility.h"
#include "feature_manager.h"
#include "parameters.h"

class Estimator {
  public:
    Estimator();
    ~Estimator();
    void setParameter();

    // interface
    void initFirstPose(Eigen::Vector3d p, Eigen::Matrix3d r);
    void inputIMU(double t, const Vector3d &linearAcceleration, const Vector3d &angularVelocity,
                  const navbridge::Header &header = navbridge::Header{});
    void inputFeature(double t,
                      const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &featureFrame,
                      const navbridge::Header &header = navbridge::Header{},
                      const navbridge::Stats &stats = navbridge::Stats{});
    void inputTrackerStatus(const navbridge::Header &header);
    navbridge::HealthMachine nav_health;
    navbridge::StereoGrace nav_stereo_grace; // how long min_stereo may be unmet while Healthy
    bool nav_stereo_grace_active = false;    // for the session log only
    uint32_t nav_received = 0;               // corners in the frame just processed (with or without depth)
    navbridge::BiasAnchor nav_bias_anchor;   // acc_bias_anchor_sigma_mps2; off while sigma == 0
    double nav_keyframe_max_interval_s = 0;  // keyframe_max_interval_s; 0 = parallax rule only
    // For the session log: IMU links used by the last solve / frame pairs in the window, the longest
    // link in the window, and whether the last frame was a keyframe (and made one by the time rule).
    int nav_imu_links_used = 0, nav_imu_links_total = 0;
    double nav_imu_link_max_s = 0;
    bool nav_keyframe = false, nav_keyframe_forced = false;
    navbridge::Header nav_header;
    navbridge::Stats nav_stats;
    navbridge::Pose nav_pose;
    bool nav_constructed = false, nav_reset_requested = false, nav_solver_ok = false;
    navbridge::ResetRequest nav_pending_reset;
    uint64_t nav_clear_sequence = 0;
    int nav_solver_threads = 2;
    double nav_residual_rms = 0, nav_last_imu_t = 0, nav_last_feature_t = 0, nav_imu_gap = 0;
    uint64_t nav_last_imu_host = 0, nav_last_feature_host = 0, nav_tracker_status_host = 0,
             nav_tracker_session = 0;
    uint32_t nav_sensor_flags = 0;
    uint32_t nav_tracker_generation = 0, nav_tracker_resets = 0;
    navbridge::Header nav_previous_header;
    navbridge::Pose nav_previous_pose;
    bool nav_have_previous = false;
    // A jumped pose is held back for a while instead of resetting at once (pose_jumps.hpp), and
    // the estimator's movement is checked against the stereo picture (vision_motion.hpp).
    navbridge::JumpTolerance nav_jumps;
    navbridge::VisionMotion nav_vision;
    navbridge::MismatchMonitor nav_vision_monitor;
    navbridge::VisionVerdict nav_vision_verdict; // of the frame just processed, for the log
    navbridge::TrackBreak nav_track_break;
    std::vector<navbridge::StereoPoint> nav_vision_points; // corners with depth of the frame being processed
    bool nav_vision_enforce = false;      // false: the check only reports; true: it resets the estimator
    bool nav_track_break_restart = false; // true: reset when the tracker loses most corners in one frame
    bool nav_track_break_now = false;
    // For the log: how often the picture gave a verdict and disagreed (since program start), and
    // the largest difference/allowed ratio of the last completed block of 100 frames.
    uint64_t nav_vision_frames = 0, nav_vision_known_frames = 0, nav_vision_mismatch_frames = 0;
    double nav_vision_worst = 0, nav_vision_worst_block = 0;
    void noteVisionFrame(const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &features, uint32_t tracked);
    void captureNavOutput();
    void inputImage(double t, const cv::Mat &_img, const cv::Mat &_img1 = cv::Mat());
    void processIMU(double t, double dt, const Vector3d &linear_acceleration,
                    const Vector3d &angular_velocity);
    void processImage(const map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> &image,
                      const double header);
    void processMeasurements();
    void changeSensorType(int use_imu, int use_stereo);

    // internal
    void clearState(uint32_t reason = navbridge::ResetUnspecified,
                    navbridge::ResetRequest request = navbridge::ResetRequest{});
    navbridge::ResetSnapshot resetSnapshot(bool initialized) const; // caller holds mBuf
    bool initialStructure();
    bool visualInitialAlign();
    bool relativePose(Matrix3d &relative_R, Vector3d &relative_T, int &l);
    void slideWindow();
    void slideWindowNew();
    void slideWindowOld();
    void optimization();
    void vector2double();
    void double2vector();
    bool failureDetection();
    bool getIMUInterval(double t0, double t1, vector<pair<double, Eigen::Vector3d>> &accVector,
                        vector<pair<double, Eigen::Vector3d>> &gyrVector);
    void getPoseInWorldFrame(Eigen::Matrix4d &T);
    void getPoseInWorldFrame(int index, Eigen::Matrix4d &T);
    void outliersRejection(set<int> &removeIndex);
    double reprojectionError(Matrix3d &Ri, Vector3d &Pi, Matrix3d &rici, Vector3d &tici,
                             Matrix3d &Rj, Vector3d &Pj, Matrix3d &ricj, Vector3d &ticj,
                             double depth, Vector3d &uvi, Vector3d &uvj);
    void updateLatestStates();
    void fastPredictIMU(double t, Eigen::Vector3d linear_acceleration,
                        Eigen::Vector3d angular_velocity);
    bool IMUAvailable(double t);
    void initFirstIMUPose(vector<pair<double, Eigen::Vector3d>> &accVector);

    enum SolverFlag { INITIAL, NON_LINEAR };

    enum MarginalizationFlag { MARGIN_OLD = 0, MARGIN_SECOND_NEW = 1 };

    // std::mutex mProcess;
    std::mutex mBuf;
    std::mutex mPropagate;
    queue<pair<double, Eigen::Vector3d>> accBuf;
    queue<pair<double, Eigen::Vector3d>> gyrBuf;
    struct FeatureMeasurement {
        double t;
        map<int, vector<pair<int, Eigen::Matrix<double, 7, 1>>>> features;
        navbridge::Header header;
        navbridge::Stats stats;
        uint64_t enqueued_ns = 0;
    };
    std::deque<FeatureMeasurement> featureBuf;
    double prevTime, curTime;
    bool openExEstimation;

    std::thread processThread;

    SolverFlag solver_flag;
    MarginalizationFlag marginalization_flag;
    Vector3d g;

    Matrix3d ric[2];
    Vector3d tic[2];

    Vector3d Ps[(WINDOW_SIZE + 1)];
    Vector3d Vs[(WINDOW_SIZE + 1)];
    Matrix3d Rs[(WINDOW_SIZE + 1)];
    Vector3d Bas[(WINDOW_SIZE + 1)];
    Vector3d Bgs[(WINDOW_SIZE + 1)];
    double td;

    Matrix3d back_R0, last_R, last_R0;
    Vector3d back_P0, last_P, last_P0;
    double Headers[(WINDOW_SIZE + 1)];

    IntegrationBase *pre_integrations[(WINDOW_SIZE + 1)] = {0};
    Vector3d acc_0, gyr_0;

    vector<double> dt_buf[(WINDOW_SIZE + 1)];
    vector<Vector3d> linear_acceleration_buf[(WINDOW_SIZE + 1)];
    vector<Vector3d> angular_velocity_buf[(WINDOW_SIZE + 1)];

    int frame_count;
    int sum_of_outlier, sum_of_back, sum_of_front, sum_of_invalid;
    int inputImageCnt;

    FeatureManager f_manager;
    MotionEstimator m_estimator;
    InitialEXRotation initial_ex_rotation;

    bool first_imu;
    bool is_valid, is_key;
    bool failure_occur;

    vector<Vector3d> point_cloud;
    vector<Vector3d> margin_cloud;
    vector<Vector3d> key_poses;
    double initial_timestamp;

    double para_Pose[WINDOW_SIZE + 1][SIZE_POSE];
    double para_SpeedBias[WINDOW_SIZE + 1][SIZE_SPEEDBIAS];
    double para_Feature[NUM_OF_F][SIZE_FEATURE];
    double para_Ex_Pose[2][SIZE_POSE];
    double para_Retrive_Pose[SIZE_POSE];
    double para_Td[1][1];
    double para_Tr[1][1];

    int loop_window_index;

    MarginalizationInfo *last_marginalization_info = 0;
    vector<double *> last_marginalization_parameter_blocks;

    map<double, ImageFrame> all_image_frame;
    IntegrationBase *tmp_pre_integration = 0;

    Eigen::Vector3d initP;
    Eigen::Matrix3d initR;

    double latest_time;
    Eigen::Vector3d latest_P, latest_V, latest_Ba, latest_Bg, latest_acc_0, latest_gyr_0;
    Eigen::Quaterniond latest_Q;

    bool initFirstPoseFlag;
    bool initThreadFlag;
};
