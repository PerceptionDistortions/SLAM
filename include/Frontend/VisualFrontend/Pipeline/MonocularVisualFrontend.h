#pragma once

#include <Eigen/Geometry>

#include<unordered_set>

#include "Frontend/VisualFrontend/Pipeline/VisualFrontend.h"
#include "Sensors/Calibration/DataStructures/CameraCalibration.h"
#include "Frontend/VisualFrontend/Parallax/IParallaxChecker.h"
#include "Frontend/VisualFrontend/Baseline/IBaselineChecker.h"
#include"Frontend/VisualFrontend/Parallax/MonocularParallaxChecker.h"
#include"Frontend/VisualFrontend/Baseline/MonocularBaselineChecker.h"
#include"AliasesEnumsTypes/CameraPose.h"
#include "Configuration/NewConfigs/VisualFrontendConfigs.h"
#include "Configuration/NewConfigs/TriangulationConfig.h"
#include"Configuration/NewConfigs/VisualTrackConfig.h"
#include "Configuration/NewConfigs/PnpConfig.h"
#include "Backend/VisualFrontend/EssentialMatrixOptimization.h"
#include "Backend/VisualFrontend/PoseOnlyOptimization.h"
#include "Backend/Solver/OptimizationSolver.h"

class MonocularVisualFrontend : public VisualFrontend
{
public:
    //CONSTRUCTOR: CALLED BY FACTORY
    MonocularVisualFrontend(
    const VisualFrontendConfigs& config,
    const TriangulationConfig& triangulationConfig,
    const VisualTrackConfig& visualTrackConfig,
    const PnpConfig& pnpConfig,
    const CameraCalibration& cameraCalibration,
    const cv::Size& imageResolution,
    std::unique_ptr<IFeatureDetectorDescriptor> featureDetector,
    std::unique_ptr<IFeatureMatcher> featureMatcher,
    std::unique_ptr<IMotionBlurChecker> motionBlurChecker,
    std::unique_ptr<IExposureCorrector> exposureCorrector,
    std::unique_ptr<ICrossCheckStrategy> crossChecker,
    std::unique_ptr<IDistanceFilter> distanceFilter,
    std::unique_ptr<ITrackManager> trackManager,
    std::unique_ptr<IMotionGating> motionGating,
    std::unique_ptr<IPnPAlgorithm> pnpRansac,
    std::unique_ptr<EssentialMatrixOptimization> essentialMatrixOptimizer,
    std::unique_ptr<OptimizationSolver> essentialMatrixSolver,
    std::unique_ptr<PoseOnlyOptimization> poseOnlyOptimizer,
    std::unique_ptr<OptimizationSolver> poseOnlySolver,
    MapManager& mapManager,
    std::string camid
    );
    
    //DESTRUCTOR
    ~MonocularVisualFrontend() override = default;

    //OVERRIDEN METHODS
    std::unique_ptr<Measurement> processVisual(const VisualData& data) override;
    bool init() override;
    void shutdown() override;

    //CORRECT THE PREVIOUS FRAME POSE FROM ESTIMATOR
    void setPreviousFramePose(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation);

//CALIBRATION AND CONSTRUCTOR OPERATION
private:
    //CONFIGURATION FILES
    const VisualFrontendConfigs& config_;
    const TriangulationConfig& triangulationConfig_;
    const VisualTrackConfig trackConfig_;
    const PnpConfig pnpConfig_;

    // CAMERA CALIBRATION PASSED IN CONSRTRUCTOR, Camera Id
    std::string cameraId_;
    CameraCalibration cameraCalibration_;
    cv::Mat cameraMatrix_;
    cv::Mat distCoeffs_;
    cv::Size imageResolution_;   // image width/height from config, for landmark visibility
    void initializeCalibration();

//FRAME HANDLING
private:
    //FRAME ID COUNTER
    FrameId nextFrameId_{0};
    FrameId prevFrameId_{0};
    
    //PREVIOUS FRAME DATA
    std::vector<cv::KeyPoint> prevKeypoints_;
    cv::Mat prevDescriptors_;
    bool hasPrevFrame_ = false;
    CameraPose prevFramePose_;

    //FALSE WHEN prevFramePose_ IS ONLY PREDICTED (LAST FRAME REJECTED BY MOTION GATING)
    bool prevPoseReliable_{true};
    Eigen::Isometry3d lastGoodMotion_{Eigen::Isometry3d::Identity()};

    //LAST FRAME ACCEPTED BY MOTION GATING: ID AND POSE ALWAYS BELONG TO THE SAME FRAME
    FrameId lastValidFrameId_{0};
    CameraPose lastValidPose_;
    bool emFromLastValid_{false}; //TRUE WHEN EM USES THE LAST VALID FRAME INSTEAD OF THE PREVIOUS ONE

    //CURRENT FRAME DATA
    std::vector<cv::KeyPoint> keypoints_;
    cv::Mat descriptors_;
    std::vector<cv::DMatch> matches_; //MATCH WITH PREVIOUS FRAME
    CameraPose currFramePose_;
    
    //PREPROCESSING, PROCESSING
    bool preprocessImage(const MonocularFrame& frame,cv::Mat& processedImage);

    //PARALLAX AND BASELINE CHECKS
    std::unique_ptr<IParallaxChecker> parallaxChecker_;
    std::unique_ptr<IBaselineChecker> baselineChecker_;
    
    //FRONTEND-OWNED OPTIMIZERS (STATELESS) AND THEIR CONFIGURED SOLVERS
    //CREATED BY THE FACTORY, OWNED HERE; NOT SHARED WITH THE BACKEND
    std::unique_ptr<EssentialMatrixOptimization> essentialMatrixOptimizer_;
    std::unique_ptr<OptimizationSolver> essentialMatrixSolver_;
    std::unique_ptr<PoseOnlyOptimization> poseOnlyOptimizer_;
    std::unique_ptr<OptimizationSolver> poseOnlySolver_;

    //LANDMARK ID COUNTER
    LandmarkId nextLandmarkId_{0};

private:
    //UTILITY FOR PROCESS VISUAL
    bool estimateFramePose(
        const std::vector<cv::Point2f>& points1,
        const std::vector<cv::Point2f>& points2,
        const std::vector<cv::DMatch>& validMatches,
        bool usePnP,
        cv::Mat& essentialMatrix,
        cv::Mat& inlierMask,
        cv::Mat& R,
        cv::Mat& t,
        cv::Mat& poseInlierMask,
        PnPResult& pnpResult);

    //EM AFTER A REJECTED FRAME: SWITCH EM INPUT TO THE LAST VALID FRAME (FALSE IF TOO FEW MATCHES)
    bool useLastValidFrameForEM(
        std::vector<cv::Point2f>& points1,
        std::vector<cv::Point2f>& points2,
        std::vector<cv::DMatch>& validMatches) const;

    void buildValidCorrespondences(
        std::vector<cv::Point2f>& points1,
        std::vector<cv::Point2f>& points2,
        std::vector<cv::DMatch>& validMatches);

    std::vector<std::uint8_t> initialTrackUpdate(
        const cv::Mat& finalMask,
        const std::vector<cv::DMatch>& validMatches,
        FrameId currentFrameId,
        bool usePnP);

    bool evaluateMotionGating(
        const std::vector<cv::DMatch>& validMatches,
        const cv::Mat& inlierMask,
        const cv::Mat& finalMask,
        bool usePnP,
        const cv::Mat& R,
        const cv::Mat& t,
        const PnPResult& pnpResult,
        FrameId currentFrameId);

    std::vector<TrackId> parallaxBaselineCheck(FrameId currentFrameId,bool usePnP);

    //TRIANGULATE ALL CANDIDATES
    void triangulateCandidates(const std::vector<TrackId>& triangulationCandidates,
        FrameId currentFrameId, std::unordered_set<TrackId>& newlyTriangulatedTracks);

    //VALIDATE A NEWLY TRNAGULATED POINT: IS IT GOOD TO CONTINUE?
    [[nodiscard]]
    bool validateTriangulatedPoint(
        const Eigen::Vector3d& pointWorld,
        const Eigen::Vector2d& previousPixel,
        const Eigen::Vector2d& currentPixel,
        const Eigen::Matrix4d& previousTcw,
        const Eigen::Matrix4d& currentTcw,
        const Eigen::Matrix3d& intrinsicMatrix,
        int invalidPointCount,
        int previousCheiralityFailures,
        int currentCheiralityFailures,
        int previousReprojectionFailures,
        int currentReprojectionFailures) const;

    // VALIDATE EXISTING TRIANGULATED TRACK AGAINST CURRENT FRAME
    bool matchTriangulatedFeatures(
        const Eigen::Vector3d& pointWorld,
        const FeatureObservation& observation,
        const Eigen::Matrix4d& Tcw,
        const Eigen::Matrix3d& K) const;

    void triangulatedTrackUpdated(FrameId currentFrameId);

    double maxTriangulationReprojectionErrorPixels_{3.0};
};
