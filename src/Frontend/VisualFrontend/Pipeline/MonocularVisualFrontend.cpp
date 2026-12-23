#include"Frontend/VisualFrontend/Pipeline/MonocularVisualFrontend.h"
#include "Sensors/Calibration/DataStructures/CameraCalibration.h"
#include "Frontend/VisualFrontend/Triangulation/MidpointTriangulator.h"
#include "Configuration/NewConfigs/VisualFrontendConfigs.h"
#include"Configuration/NewConfigs/TriangulationConfig.h"
#include"Estimation/Measurement/MonocularVisualMeasurement.h"
#include "Telemetry/Telemetry.h"

#include <utility>
#include<iostream>
#include <memory>
#include <Eigen/Geometry>
#include<unordered_set>
#include <unordered_map>
#include <algorithm>

//CONSTRUCTOR
MonocularVisualFrontend::MonocularVisualFrontend(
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
    std::string camId)
    : VisualFrontend(
          std::move(featureDetector),
          std::move(featureMatcher),
          std::move(motionBlurChecker),
          std::move(exposureCorrector),
          std::move(crossChecker),
          std::move(distanceFilter),
          std::move(trackManager),
          std::move(motionGating),
          std::move(pnpRansac),
          mapManager),
      config_(config),triangulationConfig_(triangulationConfig),
      trackConfig_(visualTrackConfig),
      pnpConfig_(pnpConfig),
      cameraCalibration_(cameraCalibration),
      cameraId_(std::move(camId)),
      imageResolution_(imageResolution),
      parallaxChecker_(std::make_unique<MonocularParallaxChecker>(0.3)),
      baselineChecker_(std::make_unique<MonocularBaselineChecker>(0.01)),
      essentialMatrixOptimizer_(std::move(essentialMatrixOptimizer)),
      essentialMatrixSolver_(std::move(essentialMatrixSolver)),
      poseOnlyOptimizer_(std::move(poseOnlyOptimizer)),
      poseOnlySolver_(std::move(poseOnlySolver))
{
    initializeCalibration();

    //PNP CANDIDATE FILTER: LANDMARKS PROJECTING INTO THE PREDICTED VIEW (+100 PX MARGIN FOR PREDICTION ERROR)
    landmarkVisibility_ = std::make_unique<LandmarkVisibility>(cameraMatrix_, imageResolution_, 1e-6, 100.0);
    if (!landmarkVisibility_->isValid())
        std::cerr << "LandmarkVisibility: invalid intrinsics or image size, PnP visibility filter disabled" << std::endl;
}

//OVERRIDEN METHODS
bool MonocularVisualFrontend::init(){
    return true;
}

//BEFORE PROCESSING, UPDATE CORRECTED POSE
std::unique_ptr<Measurement> MonocularVisualFrontend::processVisual(const VisualData& data){

    //FRAME NULL CHECK, ASSIGN FRAME ID: CONVERT DATA INTO FRAME
    const MonocularFrame* frame = std::get_if<MonocularFrame>(&data);
    if (frame == nullptr)
    { 
        std::cerr << "MonocularFrame not valid."<< std::endl;
        return nullptr;
    }
    const FrameId currentFrameId = nextFrameId_++;
    std::cout<<"Frame id: "<<currentFrameId<<std::endl;

    //TELEMETRY: ONE RECORD PER FRAME, WRITTEN ON EVERY EXIT PATH
    telemetry::FrameRecord frameRecord(static_cast<long long>(currentFrameId), frame->timestamp);

    //--------------------------------------------------------------------

    //PREPROCESS IMAGE: UNDISTORT, GRAYSCALE, MOTION BLUR, EXPOSURE
    //LIGHT EXPOSURE AND MOTION BLUR IMPLEMENTATION PENDING
    //PROCESSED IMAGE WILL BE USED FROM HERE ON: UNDISTORTED
    cv::Mat processedImage;
    if (!preprocessImage(*frame, processedImage))
    {
        std::cerr << "Image preprocessing failed."<< std::endl;
        frameRecord.status("preprocess_failed");
        return nullptr;
    }
    frameRecord.lap("preprocess");

    //--------------------------------------------------------------------

    //DETECT COMPUTE: KEYPOINTS AND DESCRIPTORS (ORB)
    if(!detectCompute(processedImage, keypoints_, descriptors_))
    {
        std::cerr << "Feature detection and description failed."<< std::endl;
        frameRecord.status("detection_failed");
        return nullptr;
    }
    frameRecord.lap("detect");
    frameRecord.set("num_keypoints", keypoints_.size());

    //-------------------------------------------------------------------

    //FIRST FRAME INIT: PREV FRAME
    //INIT TRACKS: OBSERVATIONS OF ALL FEATURE POINTS CREATED IN VECTOR AND STORED
    //PREV FRAME DATA AND POSE
    if(!hasPrevFrame_)
    {
        const std::vector<FeatureObservation> currentObservations =
        createObservations(currentFrameId, cameraId_, keypoints_);
        trackManager_->update(currentObservations, {}, {});

        prevKeypoints_ = keypoints_;
        prevDescriptors_ = descriptors_.clone();
        prevFrameId_ = currentFrameId;
        hasPrevFrame_ = true;

        //POSE OF FIRST FRAME
        //UPDATE AFTER CORRECTION STAGE IN ESTIMATOR LATER
        prevFramePose_.worldFromCameraRotation = Eigen::Matrix3d::Identity();
        prevFramePose_.positionWorld = Eigen::Vector3d::Zero();
        prevFramePose_.valid = true;

        lastValidFrameId_ = currentFrameId;
        lastValidPose_ = prevFramePose_;

        frameRecord.status("first_frame");
        return nullptr;
    }

    //---------------------------------------------------------------------------

    //FEATURE MATCHING: STORE RESULT IN DMATCH
    //KNN, or NORMAL+LOWE IN BF
    if(!knnMatchDescriptors(prevDescriptors_, descriptors_,matches_))
    {
        std::cerr << "Feature matching failed."<< std::endl;
        frameRecord.status("matching_failed");
        return nullptr;
    }
    frameRecord.lap("match");
    frameRecord.set("num_matches", matches_.size());

    //---------------------------------------------------------------------------

    //DESCRIPTOR FILTERING: CROSS CHECK: TODO
    //NEEDS REVERSE SIDE MATCHES TOO
    //SKIPPED WHEN cross_check: none (crossChecker_ IS NULL)
    if (crossChecker_)
    {
        std::vector<cv::DMatch> reverseMatches;
        if (matchDescriptors(descriptors_, prevDescriptors_, reverseMatches))
        {
            std::vector<cv::DMatch> crossCheckedMatches;
            crossChecker_->filter(matches_, reverseMatches, crossCheckedMatches);
            matches_ = std::move(crossCheckedMatches);
        }
    }

    //DESCRIPTOR FILTERING: DISTANCE FILTERING: TODO

    
    //PIXEL MATCHING BETWEEN FRAMES, USE DMATCH RESULTS
    //USED BY E-RANSAC
    std::vector<cv::Point2f> points1;
    std::vector<cv::Point2f> points2;
    std::vector<cv::DMatch> validMatches;
    buildValidCorrespondences(points1, points2, validMatches);
    frameRecord.lap("correspondences");
    frameRecord.set("num_valid_correspondences", validMatches.size());

    //---------------------------------------------------------------------------

    //COUNT TRACKED 2D-3D CORRESPONDENCES AND DECIDE BETWEEN ESSENTIAL MATRIX VS PNP
    //TRACKED 2D-3D: CURRENT MATCHES WHOSE PREVIOUS FEATURE BELONGS TO A TRACK WITH A LANDMARK (NO POSE NEEDED)
    //IF E: NO BASELINE CHECK WITH NORMALIZED ARBITRARY SCALE
    const std::unordered_map<FeatureId, LandmarkId> landmarkOfPreviousFeature = landmarkOfPreviousFeatures();
    std::size_t trackedLandmarkMatches = 0;
    for (const auto& match : validMatches)
    {
        if (landmarkOfPreviousFeature.count(static_cast<FeatureId>(match.queryIdx)) != 0) ++trackedLandmarkMatches;
    }
    std::cout << "Landmarks count: " << mapManager_.getLandmarkCount()
              << " | tracked 2D-3D matches: " << trackedLandmarkMatches << std::endl;

    //ONE-WAY SWITCH: ONCE IN PNP (METRIC MAP), NEVER BACK TO EM (UNIT-SCALE): A PNP FAILURE DROPS THE FRAME
    if (!pnpMode_ && trackedLandmarkMatches >= static_cast<std::size_t>(pnpConfig_.minimumLandmarkPnp)) pnpMode_ = true;
    const bool usePnP = pnpMode_;
    frameRecord.set("mode", usePnP ? "pnp" : "essential");
    frameRecord.set("map_landmarks", mapManager_.getLandmarkCount());
    frameRecord.set("tracked_landmark_matches", trackedLandmarkMatches);

    //---------------------------------------------------------------------------

    //DEFINE VARS REQUIRED FOR ESSENTIAL+RECOVER POSE
    cv::Mat essentialMatrix; //RESULT: GEOMETRY BETWEEN 2 FRAMES
    cv::Mat inlierMask; //USED TO VERIFY WHICH OF MATCHES ARE ALIGNED WITH GEOMETRY

    //Recover relative pose
    cv::Mat R;
    cv::Mat t;
    cv::Mat poseInlierMask;

    //DEFINE VARS REQUIRED FOR PNP
    PnPResult pnpResult;
    std::vector<cv::Point3f> objectPoints;
    std::vector<cv::Point2f> imagePoints;

    //---------------------------------------------------------------------------

    //EM AFTER A REJECTED FRAME: USE LAST VALID FRAME
    //DOES NOT PERFORM EM BUT ONLY SWITCHES THE INPUT TO THE LAST VALID FRAME
    emFromLastValid_ = !usePnP
        && lastValidFrameId_ != prevFrameId_
        && useLastValidFrameForEM(points1, points2, validMatches);
    frameRecord.set("em_from_last_valid", emFromLastValid_);

    //CONSTANT-VELOCITY PREDICTION: ONLY TO FILTER PNP CANDIDATES BY VISIBILITY (LOCAL, NEVER STORED)
    CameraPose predictedPose;
    const bool hasPrediction = usePnP && predictCurrentPose(currentFrameId, predictedPose);
    frameRecord.set("pnp_prediction_used", hasPrediction);

    //RANSAC: E+RECOVER POSE or PNP BASED ON NUMBER OF LANDMARKS (PNP FAILURE: REFINED EM FALLBACK)
    bool usedEmFallback = false;
    if (!estimateFramePose(
        points1,
        points2,
        validMatches,
        landmarkOfPreviousFeature,
        hasPrediction ? &predictedPose : nullptr,
        usePnP,
        essentialMatrix,
        inlierMask,
        R,
        t,
        poseInlierMask,
        pnpResult,
        usedEmFallback))
    {
        frameRecord.status("pose_estimation_failed");

        //PREV FRAME DATA NOT UPDATED ON FAILURE: TRACK MANAGER WAS NOT UPDATED WITH THIS FRAME,
        //SO BOTH STAY ON THE LAST GOOD FRAME (UPDATING ONLY prev* CAUSED PnP trackNotFound CASCADE)
        return nullptr;
    }
    frameRecord.lap("pose");

    //HOW THE POSE WAS ACTUALLY OBTAINED: AN EM FALLBACK POSE HAS EM MASKS AND EM GATING INPUTS (NOT PNP ONES)
    //IT IS IN MAP SCALE (REFINED), SO THE METRIC BASELINE CHECK (usePnP) STILL APPLIES
    const bool poseFromPnP = usePnP && !usedEmFallback;
    if (poseFromPnP) frameRecord.set("pose_method", "pnp");
    if (!inlierMask.empty()) frameRecord.set("geometric_inliers", cv::countNonZero(inlierMask.reshape(1, 1)));
    if (!poseInlierMask.empty()) frameRecord.set("pose_inliers", cv::countNonZero(poseInlierMask.reshape(1, 1)));
    if (poseFromPnP)
    {
        frameRecord.set("pnp_candidates", pnpResult.candidateCount);
        frameRecord.set("pnp_inliers", pnpResult.inlierCount);
        frameRecord.set("pnp_mean_reprojection_px", pnpResult.meanReprojectionError);
    }
    //CHALLENGES FACED
    //1. PnP failed : enough landmarks still not enough correspondences
    //2. Even with good number of correspondeces, pnp motion gating failed
    //3. Zero triangulation candidates for pnp based iteration


    //BUNDLE ADJUSTMENT FOR ESSENTIAL MATRIX 
    //AT LEAST ONE 3D POINT/LANDMARK IS REQUIRED
    //TRIANGULATED POINT IS SUFFICIENT, LANDMARK NOT REQUIRED


    //INITIAL TENTATIVE AND ACTIVE TRACKS UPDATE
    //masks should have dimensions predictable for indexing: RESHAPE METHOD
    cv::Mat finalMask = poseInlierMask.reshape(1, 1);
    if (finalMask.type() != CV_8UC1 ||finalMask.total() != validMatches.size())
    {
        std::cerr<< "Pose inlier mask does not match matches_."<< std::endl;
        frameRecord.status("mask_mismatch");
        return nullptr;
    }
    std::vector<std::uint8_t> geometricInlierMask =initialTrackUpdate(finalMask,validMatches,currentFrameId,poseFromPnP);
    frameRecord.lap("track_update");
    //CHALLENGES FACED IN INITIAL TRACK UPDATE
    //1. Too many tentative tracks: 6000-86
    //2. Features points were not being added to triangulated and landmarks


    //MOTION GATING GEOMETRIC VERIFICATION: PNP AND ESSENTIAL MATRIX
    //DOES NOT AFFECT FEATURES OR TRACKS, DISCARDS FRAME FROM FURTHER PROCESSING
    if (!evaluateMotionGating(
            validMatches,
            inlierMask,
            finalMask,
            poseFromPnP,
            R,
            t,
            pnpResult,
            currentFrameId))
    {
        frameRecord.status("motion_gating_rejected");
        return nullptr;
    }
    frameRecord.lap("gating");

    //-------------------------------------------------------------------------------------

    //PARALLAX AND BASELINE CHECKS FOR TRACKS: GET TRIANGULATION CANDIDATES
    //DOES NOT DISCARD FRAME, KEYFRAME, NO DEMOTION OF TRACKS, ACTIVE TRACKS MAX MATCH CHECK
    const std::vector<TrackId> triangulationCandidates =parallaxBaselineCheck(currentFrameId, usePnP);
    std::cout << "Triangulation candidates (parallax, baseline, active max match check): "
    << triangulationCandidates.size() << std::endl;
    frameRecord.lap("parallax");
    frameRecord.set("triangulation_candidates", triangulationCandidates.size());
    //4. Do not check parallax from previous frame but from the last keyframe of current track. TODO
    
    
    //---------------------------------------------------------------------------------------

    //POSE ONLY REFINEMENT: MINIMIZE THE REPROJECTION ERROR: TODO
    //AT LEAST 20 CORRESPONCECES BETWEN FEATURES AND LANDMARKS

    //---------------------------------------------------------------------------------------


    //TRIANGULATION (CANDIDATE TRACK ONLY OPERATION): BASED ON PARALLAX AND BASELINE CHECKS
    //ONLY SELECTED ACTIVE TRACKS THAT CAN BE PROMOTED
    //VALIDATION ALSO DONE OF TRIANGULATION: IF SUCCESS KEEP

    MidpointTriangulator triangulator(triangulationConfig_);
    Eigen::Matrix3d intrinsicMatrix;
    intrinsicMatrix << cameraCalibration_.fx, 0.0, cameraCalibration_.cx,
                       0.0, cameraCalibration_.fy, cameraCalibration_.cy,
                       0.0, 0.0, 1.0;

    //Logs
    int triangulationInvalidCount=0;
    int invalidPointCount=0;
    int previousCheiralityFailures=0;
    int currentCheiralityFailures=0;
    int previousReprojectionFailures=0;
    int currentReprojectionFailures=0;

    const auto makeWorldToCamera = [](const CameraPose& pose)
    {
        Eigen::Matrix4d Tcw = Eigen::Matrix4d::Identity();
        const Eigen::Matrix3d Rcw = pose.worldFromCameraRotation.transpose();
        Tcw.block<3, 3>(0, 0) = Rcw;
        Tcw.block<3, 1>(0, 3) = -Rcw * pose.positionWorld;
        return Tcw;
    };

    if (!prevFramePose_.valid || !currFramePose_.valid)
    {
        frameRecord.status("invalid_pose");
        return nullptr;
    }

    const Eigen::Matrix4d previousTcw = makeWorldToCamera(prevFramePose_);
    const Eigen::Matrix4d currentTcw = makeWorldToCamera(currFramePose_);

    std::unordered_set<TrackId> newlyTriangulatedTracks;
    int triangulatedTracks=0;

    //RUN THE LOOP IN ALL TRIANGULATION CANDIDATES DETERMINED BY PARALLAX AND BASELINE
    for (const TrackId trackId : triangulationCandidates)
    {
        IFeatureTrack* track = trackManager_->getTrack(trackId);
        if (track == nullptr) continue;
        if (track->getState() == TrackState::Triangulated) continue;

        const FeatureObservation* previousObservation = nullptr;
        const FeatureObservation* currentObservation = nullptr;
        for (const auto& observation : track->getObservations())
        {
            if (observation.cameraId != cameraId_) continue;
            if (observation.frameId == prevFrameId_) previousObservation = &observation;
            else if (observation.frameId == currentFrameId) currentObservation = &observation;
        }

        if (previousObservation == nullptr || currentObservation == nullptr) continue;

        TriangulationObservation first;
        first.pixel = cv::Point2d(previousObservation->pixel.x(), previousObservation->pixel.y());
        first.Tcw = previousTcw;
        first.K = intrinsicMatrix;

        TriangulationObservation second;
        second.pixel = cv::Point2d(currentObservation->pixel.x(), currentObservation->pixel.y());
        second.Tcw = currentTcw;
        second.K = intrinsicMatrix;

        const TriangulationResult result = triangulator.triangulate(first, second);
        // std::cout << "Triangulation failure: " << static_cast<int>(result.failure) << '\n';
        if (!result.valid()){
            ++triangulationInvalidCount;
            continue;
        }

        //VALIDATE THE TRIANGULATION
        //REPROJECTION ERROR IN CURRENT FRAME AND PREV FRAME
        //CHIRALITY CHECK IN PREV FRAME
        //NUMERICAL VALUES SHOULD BE VALID

        const Eigen::Vector2d previousPixel(
            previousObservation->pixel.x(),
            previousObservation->pixel.y());

        const Eigen::Vector2d currentPixel(
            currentObservation->pixel.x(),
            currentObservation->pixel.y());

        if (!validateTriangulatedPoint(
        result.pointWorld,
        previousPixel,
        currentPixel,
        previousTcw,
        currentTcw,
        intrinsicMatrix,
        invalidPointCount,
        previousCheiralityFailures,
        currentCheiralityFailures,
        previousReprojectionFailures,
        currentReprojectionFailures))
        {
            //std::cout<<"Triangulation init failed for track."<<std::endl;
            continue;
        }

        //PROMOTE THE TRACK IF TRNAGULATION SUCCESS
        // Store the validated 3D point and mark the track as triangulated.
        track->setTriangulatedPointWorld(result.pointWorld);

        if (!trackManager_->markTriangulated(trackId))
        {
            track->clearTriangulatedPointWorld();
            continue;
        }
        newlyTriangulatedTracks.insert(trackId);
        ++triangulatedTracks;
    }
    // std::cout<< " Invalid results=" << triangulationInvalidCount<<std::endl;

    // std::cout << "[Triangulation Debug]"
    //       << " Invalid points=" << invalidPointCount
    //       << " Previous cheirality=" << previousCheiralityFailures
    //       << " Current cheirality=" << currentCheiralityFailures
    //       << " Previous reprojection=" << previousReprojectionFailures
    //       << " Current reprojection=" << currentReprojectionFailures
    //       << std::endl;

    //CHALLENGES FACED IN TRIANGULATION
    //1. Segmentation fault: core dumped, very large number of landmarks
    //2. The triangulated point values for same feature point varies largely across each iteration.
    //This is because no landmark was present in the map manager.
    //Check that the point is already triangulated and skip
    //100 candidates and all failed

    // KEYFRAME DETERMINATION
    // NUMBER OF SUCCESSFUL VALIDATED TRIANGULATED POINTS
    // PERCENT OF SUCCESSFUL VALIDATED TRIANGULATED POINTS
    frameRecord.lap("triangulation");
    frameRecord.set("triangulated_valid", triangulatedTracks);
    frameRecord.set("triangulation_invalid", triangulationInvalidCount);
    frameRecord.set("keyframe", false);
    std::cout<<"Validated triangulation count: "<<triangulatedTracks<<std::endl;
    const double verifiedRatio =triangulationCandidates.empty()
        ? 0.0: static_cast<double>(triangulatedTracks) /static_cast<double>(triangulationCandidates.size());
    std::cout<<"Validated fraction to promote to keyframe: "<<verifiedRatio<<std::endl;
    if (verifiedRatio>=triangulationConfig_.midpoint_fraction_keyframe && currFramePose_.valid && triangulatedTracks>=10)
    {
        std::cout<<"Keyframe selected: TRUE"<<std::endl;
        auto keyframe = std::make_shared<Keyframe>(
            currentFrameId,
            frame->timestamp,
            currFramePose_
        );

        if (mapManager_.addKeyframe(keyframe))
        {
            std::cout << "KEYFRAME accepted by map manager: "<< currentFrameId << std::endl;
            frameRecord.set("keyframe", true);
        }
        else{
            std::cout<<"Map manager rejected track."<<std::endl;
        }
    }
    else{
        std::cout<<"Keyframe selected: FALSE (Ratio or pose invalid)"<<std::endl;
    }
    std::cout<<"Total active keyframes: "<<mapManager_.getKeyframeCount()<<std::endl;
    //CHALLENGES FACED WITH KEYFRAME DETERMINATION
    //1. All frames are being changed to keyframes
    //2. Do not rely in total candidates but realized landmarks

    //-----------------------------------------------------------------------------------

    // LANDMARK DETERMINATION AND TRIANGULATED TRACK RECOVERY
    for (const TrackId trackId : trackManager_->getTrackIds())
    {
        IFeatureTrack* track = trackManager_->getTrack(trackId);
        if (track == nullptr) continue;

        const TrackState state = track->getState();
        if (state != TrackState::Triangulated && state != TrackState::Triangulated_Lost) continue;
        if (newlyTriangulatedTracks.count(trackId) > 0) continue;

        const auto& pointWorld = track->getTriangulatedPointWorld();

        if (!pointWorld.has_value())
        {
            track->clearTriangulatedPointWorld();
            if (state == TrackState::Triangulated)
                track->setState(TrackState::Active);
            continue;
        }

        const FeatureObservation* currentObservation = nullptr;

        for (const auto& observation : track->getObservations())
        {
            if (observation.cameraId == cameraId_ && observation.frameId == currentFrameId)
            {
                currentObservation = &observation;
                break;
            }
        }

        // Missing observations are handled by MonocularTrackManager::update().
        if (currentObservation == nullptr) continue;

        const bool inlier = matchTriangulatedFeatures(*pointWorld, *currentObservation, currentTcw, intrinsicMatrix);

        if (inlier)
        {
            track->setConsecutiveInliers(track->getConsecutiveInliers() + 1);
            track->setConsecutiveFailures(0);

            if (state == TrackState::Triangulated_Lost)
            {
                if (track->getConsecutiveInliers() >= trackConfig_.triangulated_lost_max_match)
                {
                    track->setState(TrackState::Triangulated);
                    track->setConsecutiveInliers(0);
                    track->setConsecutiveFailures(0);
                }
            }
            else if (track->getConsecutiveInliers() >= trackConfig_.triangulated_max_matches)
            {
                const LandmarkId landmarkId = nextLandmarkId_++;
                auto landmark = std::make_shared<Landmark>(landmarkId, *pointWorld);

                //ASSIGN DESCRIPTOR OF CURRENT-FRAME OBSERVATION (featureId = ROW IN descriptors_)
                const int descriptorRow = static_cast<int>(currentObservation->featureId);
                if (descriptorRow >= 0 && descriptorRow < descriptors_.rows)
                    landmark->setDescriptor(descriptors_.row(descriptorRow));

                if (mapManager_.addLandmark(landmark))
                {
                    track->setLandmarkId(landmarkId);
                    track->clearTriangulatedPointWorld();
                    track->setState(TrackState::Landmark);
                }
            }
        }
        else
        {
            track->setConsecutiveFailures(track->getConsecutiveFailures() + 1);
            track->setConsecutiveInliers(0);

            if (state == TrackState::Triangulated &&
                track->getConsecutiveFailures() >= trackConfig_.triangulated_max_correspondences_mismatch)
            {
                track->setState(TrackState::Triangulated_Lost);
            }
            else if (state == TrackState::Triangulated_Lost &&
                    track->getConsecutiveFailures() >= trackConfig_.triangulated_lost_max_miss)
            {
                track->clearTriangulatedPointWorld();
            }
        }
    }

    std::cout<<"Landmark determination loop finished."<<std::endl;

    trackManager_->prune();

    std::cout<<"Prune finished"<<std::endl;
    frameRecord.lap("landmarks_prune");
    frameRecord.set("map_landmarks_after", mapManager_.getLandmarkCount());
    frameRecord.set("map_keyframes", mapManager_.getKeyframeCount());
    frameRecord.set("num_tracks", trackManager_->getTrackIds().size());

    //UPDATE PREV FRAME DATA
    const FrameId previousFrameId = prevFrameId_; //BEFORE OVERWRITE: NEEDED FOR THE PER-FRAME MOTION CHECK
    prevKeypoints_ = keypoints_;
    prevDescriptors_ = descriptors_.clone();
    prevFrameId_ = currentFrameId;

    //SAVING THE POSE COMPUTED BY RANSAC
    if (currFramePose_.valid)
    {
        //SAVE THE MOTION ONLY IF BOTH POSES WERE ACCEPTED AND THE FRAMES ARE CONSECUTIVE
        //(AFTER FAILED FRAMES prevFramePose_ IS SEVERAL FRAMES OLD: THAT MOTION IS NOT A PER-FRAME VELOCITY)
        if (prevPoseReliable_ && currentFrameId == previousFrameId + 1)
        {
            const Eigen::Matrix3d Rcw = prevFramePose_.worldFromCameraRotation.transpose();
            lastGoodMotion_.linear() = Rcw * currFramePose_.worldFromCameraRotation;
            lastGoodMotion_.translation() = Rcw * (currFramePose_.positionWorld - prevFramePose_.positionWorld);
        }
        prevFramePose_ = currFramePose_;
        prevPoseReliable_ = true;

        //LAST FRAME ACCEPTED BY MOTION GATING
        lastValidFrameId_ = currentFrameId;
        lastValidPose_ = currFramePose_;
    }

    // return nullptr; //REMOVE LATER

    //TELEMETRY: FRONTEND POSE OF THIS FRAME
    telemetry::Telemetry::instance().writePose(
        telemetry::PoseStream::Frontend, frame->timestamp, currFramePose_.positionWorld,
        Eigen::Quaterniond(currFramePose_.worldFromCameraRotation));
    frameRecord.status("ok");

    //CONVERT THE COMPUTED POSE DATA IN MONOCULAR DATA STRUCTURE AND SEND TO SLAM
    return std::make_unique<MonocularVisualMeasurement>
    (frame->timestamp, currFramePose_.positionWorld,
        Eigen::Quaterniond(currFramePose_.worldFromCameraRotation));
}

void MonocularVisualFrontend::shutdown(){
    
}


bool MonocularVisualFrontend::preprocessImage(const MonocularFrame& frame,
    cv::Mat& processedImage)
{
    processedImage.release();

    // 1. Validate input
    if (frame.camera.image.empty())
    {
        std::cerr << "MonocularVisualFrontend: "
                     "Empty input image."
                  << std::endl;
        return false;
    }

    // 2. Undistort
    cv::Mat undistortedImage;

    if (!undistortImage(
            frame.camera.image,
            undistortedImage,
            cameraMatrix_,
            distCoeffs_))
    {
        std::cerr << "MonocularVisualFrontend: "
                     "Failed to undistort image."
                  << std::endl;
        return false;
    }

    // 3. Convert to grayscale directly into output
    if (!convertToGrayscale(undistortedImage,processedImage))
    {
        std::cerr <<"Failed to convert image to grayscale."<< std::endl;
        return false;
    }

    //LIGHT EXPOSURE CHECK
    if (exposureCorrector_) processedImage = exposureCorrector_->correct(processedImage);

    //MOTION BLUE CHECK
    if (motionBlurChecker_ && motionBlurChecker_->isBlurred(processedImage))
    {
        std::cerr << "MonocularVisualFrontend: Motion blurred frame." << std::endl;
        processedImage.release();
        return false;
    }

    return true;
}

void MonocularVisualFrontend::initializeCalibration()
{
    // --------------------------------------------------
    // CAMERA INTRINSIC MATRIX
    //
    //       [ fx   0  cx ]
    // K  =  [  0  fy  cy ]
    //       [  0   0   1 ]
    // --------------------------------------------------

    cameraMatrix_ = (cv::Mat_<double>(3, 3) <<
        cameraCalibration_.fx, 0.0, cameraCalibration_.cx,
        0.0, cameraCalibration_.fy, cameraCalibration_.cy,
        0.0, 0.0, 1.0
    );

    // --------------------------------------------------
    // DISTORTION COEFFICIENTS
    //
    // Typically:
    // [ k1, k2, p1, p2, k3 ]
    // --------------------------------------------------

    distCoeffs_ = cv::Mat(
        1,static_cast<int>(cameraCalibration_.distortion.size()),CV_64F);

    for (size_t i = 0;i < cameraCalibration_.distortion.size();++i)
    {
        distCoeffs_.at<double>(0, static_cast<int>(i)) =
            cameraCalibration_.distortion[i];
    }
}

//UTILITY FOR PROCESS VISUAL
bool MonocularVisualFrontend::estimateFramePose(
    const std::vector<cv::Point2f>& points1,
    const std::vector<cv::Point2f>& points2,
    const std::vector<cv::DMatch>& validMatches,
    const std::unordered_map<FeatureId, LandmarkId>& landmarkOfPreviousFeature,
    const CameraPose* predictedPose,
    bool usePnP,
    cv::Mat& essentialMatrix,
    cv::Mat& inlierMask,
    cv::Mat& R,
    cv::Mat& t,
    cv::Mat& poseInlierMask,
    PnPResult& pnpResult,
    bool& usedEmFallback)
{
    usedEmFallback = false;
    if (usePnP)
    {
        //2D-3D CORRESPONDENCES FROM DIRECT MATCHING: LANDMARK DESCRIPTORS vs CURRENT FRAME DESCRIPTORS
        //PREV-CURRENT FRAME MATCHES (validMatches) ARE NOT USED HERE: THEY ONLY FEED THE TRACKS
        std::vector<cv::Point3f> objectPoints;
        std::vector<cv::Point2f> imagePoints;

        //PARALLEL TO objectPoints: LANDMARK AND CURRENT KEYPOINT OF EACH 2D-3D PAIR
        std::vector<LandmarkId> pnpLandmarkIds;
        std::vector<int> pnpKeypointIndices;

        //LANDMARK SNAPSHOT AND VISIBILITY FILTER (PREDICTED POSE: SEARCH HINT ONLY, NOT A POSE ESTIMATE)
        const auto allLandmarks = mapManager_.getAllLandmarks();
        Eigen::Matrix3d R_cw_predicted = Eigen::Matrix3d::Identity();
        Eigen::Vector3d t_cw_predicted = Eigen::Vector3d::Zero();
        const bool canFilter = predictedPose != nullptr && predictedPose->valid &&
                               landmarkVisibility_ && landmarkVisibility_->isValid();
        if (canFilter) LandmarkVisibility::worldToCamera(*predictedPose, R_cw_predicted, t_cw_predicted);

        std::vector<std::shared_ptr<Landmark>> queryLandmarks;
        std::vector<cv::DMatch> landmarkMatches;
        std::size_t invalidLandmark = 0;
        std::size_t unusableDescriptor = 0;
        std::size_t outsidePredictedView = 0;

        //STEPS 1-4 AS ONE PASS: RUN WITH THE VISIBILITY FILTER, AND AGAIN WITHOUT IT AS A FALLBACK
        const auto selectAndMatch = [&](bool useVisibilityFilter)
        {
            objectPoints.clear();
            imagePoints.clear();
            pnpLandmarkIds.clear();
            pnpKeypointIndices.clear();
            queryLandmarks.clear();
            landmarkMatches.clear();
            invalidLandmark = 0;
            unusableDescriptor = 0;
            outsidePredictedView = 0;

            //1. VALID LANDMARKS WITH A DESCRIPTOR COMPATIBLE WITH THE CURRENT DESCRIPTORS
            //   (AND INSIDE THE PREDICTED VIEW WHEN FILTERING)
            queryLandmarks.reserve(allLandmarks.size());
            cv::Mat landmarkDescriptors;
            cv::Point2d predictedPixel;

            for (const auto& landmark : allLandmarks)
            {
                if (!landmark->isValid())
                {
                    ++invalidLandmark;
                    continue;
                }

                const cv::Mat& descriptor = landmark->getDescriptor();
                if (descriptor.empty() || descriptor.rows != 1 ||
                    descriptor.type() != descriptors_.type() ||
                    descriptor.cols != descriptors_.cols)
                {
                    ++unusableDescriptor;
                    continue;
                }

                if (useVisibilityFilter &&
                    !landmarkVisibility_->projectToImage(landmark->getPosition(), R_cw_predicted, t_cw_predicted, predictedPixel))
                {
                    ++outsidePredictedView;
                    continue;
                }

                landmarkDescriptors.push_back(descriptor);
                queryLandmarks.push_back(landmark);
            }

            //2. KNN + RATIO TEST: QUERY = LANDMARK ROW, TRAIN = CURRENT KEYPOINT
            if (!landmarkDescriptors.empty() && !descriptors_.empty())
            {
                knnMatchDescriptors(landmarkDescriptors, descriptors_, landmarkMatches);
            }

            //3. ONE-TO-ONE: A CURRENT KEYPOINT KEEPS ONLY ITS CLOSEST LANDMARK
            std::unordered_map<int, std::size_t> bestMatchOfKeypoint;
            for (std::size_t i = 0; i < landmarkMatches.size(); ++i)
            {
                const auto& match = landmarkMatches[i];
                if (match.queryIdx < 0 || match.queryIdx >= static_cast<int>(queryLandmarks.size()) ||
                    match.trainIdx < 0 || match.trainIdx >= static_cast<int>(keypoints_.size()))
                    continue;

                const auto it = bestMatchOfKeypoint.find(match.trainIdx);
                if (it == bestMatchOfKeypoint.end())
                    bestMatchOfKeypoint.emplace(match.trainIdx, i);
                else if (match.distance < landmarkMatches[it->second].distance)
                    it->second = i;
            }

            //4. BUILD 2D-3D PAIRS (IN MATCH ORDER: DETERMINISTIC INPUT FOR RANSAC)
            objectPoints.reserve(bestMatchOfKeypoint.size());
            imagePoints.reserve(bestMatchOfKeypoint.size());
            pnpLandmarkIds.reserve(bestMatchOfKeypoint.size());
            pnpKeypointIndices.reserve(bestMatchOfKeypoint.size());

            for (std::size_t i = 0; i < landmarkMatches.size(); ++i)
            {
                const auto& match = landmarkMatches[i];
                const auto it = bestMatchOfKeypoint.find(match.trainIdx);
                if (it == bestMatchOfKeypoint.end() || it->second != i) continue;

                const auto& landmark = queryLandmarks[match.queryIdx];
                const Eigen::Vector3d& position = landmark->getPosition();

                objectPoints.emplace_back(
                    static_cast<float>(position.x()),
                    static_cast<float>(position.y()),
                    static_cast<float>(position.z()));

                imagePoints.push_back(keypoints_[match.trainIdx].pt);
                pnpLandmarkIds.push_back(landmark->getId());
                pnpKeypointIndices.push_back(match.trainIdx);
            }
        };

        //FILTERED FIRST; TOO FEW PAIRS -> REPEAT WITHOUT THE FILTER (A WRONG PREDICTION MUST NOT COST THE FRAME)
        const std::size_t minPairs = static_cast<std::size_t>(
            std::max(pnpConfig_.pnpMinCorrespondence, config_.pnpMotionGatingMinCorrespondence));
        selectAndMatch(canFilter);
        bool visibilityFallback = false;
        const std::size_t outsideViewBeforeFallback = outsidePredictedView;
        if (canFilter && objectPoints.size() < minPairs)
        {
            visibilityFallback = true;
            selectAndMatch(false);
        }

        if (auto* record = telemetry::currentFrame())
        {
            record->set("pnp_visibility_filter", canFilter);
            record->set("pnp_landmarks_outside_predicted_view", outsideViewBeforeFallback);
            record->set("pnp_visibility_fallback", visibilityFallback);
        }

        std::cerr
        << "\n[PnP Debug] Direct landmark matching"
        << "\n  mapLandmarks       = " << allLandmarks.size()
        << "\n  invalidLandmark    = " << invalidLandmark
        << "\n  unusableDescriptor = " << unusableDescriptor
        << "\n  queriedLandmarks   = " << queryLandmarks.size()
        << "\n  currentKeypoints   = " << keypoints_.size()
        << "\n  ratioTestMatches   = " << landmarkMatches.size()
        << "\n  objectPoints       = " << objectPoints.size()
        << "\n  pnpRansacAvailable = " << (pnpRansac_ != nullptr)
        << std::endl;

        if (auto* record = telemetry::currentFrame())
        {
            record->set("pnp_landmarks_queried", queryLandmarks.size());
            record->set("pnp_direct_matches", landmarkMatches.size());
        }

        if (auto* record = telemetry::currentFrame())
            record->set("pnp_correspondences", objectPoints.size());

        if (!pnpRansac_ ||
            objectPoints.size() < static_cast<std::size_t>(pnpConfig_.pnpMinCorrespondence) ||
            objectPoints.size() != imagePoints.size() ||
            objectPoints.size() != pnpKeypointIndices.size() ||
            !pnpRansac_->estimate(
                objectPoints,
                imagePoints,
                cameraMatrix_,
                cv::Mat(), //KEYPOINTS ALREADY UNDISTORTED (IMAGE UNDISTORTED BEFORE DETECTION): NO DISTORTION HERE
                pnpResult) ||
            !pnpResult.success)
        {
            std::cerr << "PnP pose estimation failed." << std::endl;
            if (auto* record = telemetry::currentFrame())
                record->set("fail_reason", objectPoints.size() < static_cast<std::size_t>(pnpConfig_.pnpMinCorrespondence) ? "pnp_too_few_correspondences" : "pnp_solver_failed");

            //EM FALLBACK: EM GIVES ROTATION AND MOTION DIRECTION, REFINEMENT AGAINST THE MAP GIVES THE MAP'S SCALE
            //REFINEMENT IS MANDATORY HERE: AN UNREFINED (UNIT-SCALE) EM POSE WOULD MIX SCALES IN THE METRIC MAP
            //EXTRA 2D-3D PAIRS: THE DIRECT LANDMARK MATCHES PNP COULD NOT SOLVE WITH
            std::vector<Eigen::Vector3d> fallbackPoints;
            std::vector<int> fallbackKeypoints;
            for (std::size_t i = 0; i < pnpLandmarkIds.size() && i < pnpKeypointIndices.size(); ++i)
            {
                const auto landmark = mapManager_.getLandmark(pnpLandmarkIds[i]);
                if (!landmark || !landmark->isValid()) continue;
                fallbackPoints.push_back(landmark->getPosition());
                fallbackKeypoints.push_back(pnpKeypointIndices[i]);
            }

            cv::Mat emEssential, emInlierMask, emR, emT, emPoseInlierMask;
            bool fallbackOk = estimateEssentialMatrixPose(points1, points2, validMatches,
                    emEssential, emInlierMask, emR, emT, emPoseInlierMask, "em_fallback_fail_reason") &&
                currFramePose_.valid;
            if (fallbackOk)
            {
                const EmRefinement refinement = refineEmPoseWithMap(
                    validMatches, emPoseInlierMask, landmarkOfPreviousFeature, fallbackPoints, fallbackKeypoints);
                fallbackOk = refinement == EmRefinement::Refined;
                if (!fallbackOk)
                    if (auto* record = telemetry::currentFrame())
                        record->set("em_fallback_fail_reason", refinement == EmRefinement::TooFewPairs
                            ? "em_refine_too_few_pairs" : "em_refine_rejected");
            }

            if (auto* record = telemetry::currentFrame())
            {
                record->set("em_fallback_attempted", true);
                record->set("em_fallback_success", fallbackOk);
            }

            if (!fallbackOk)
            {
                currFramePose_.valid = false;
                return false;
            }

            //FALLBACK POSE ACCEPTED (STILL SUBJECT TO MOTION GATING AS AN EM POSE)
            essentialMatrix = emEssential;
            inlierMask = emInlierMask;
            R = emR;
            t = emT;
            poseInlierMask = emPoseInlierMask;
            pnpResult = PnPResult{};
            usedEmFallback = true;
            if (auto* record = telemetry::currentFrame()) record->set("pose_method", "essential_fallback_refined");
            return true;
        }

        // PnP estimates the world-to-camera pose:
        // X_camera = R * X_world + t.
        R = pnpResult.rotation;
        t = pnpResult.translation;

        // POSE DETERMINATION
        cv::Mat R_CW;
        R.convertTo(R_CW, CV_64F);

        cv::Mat t_CW;
        t.convertTo(t_CW, CV_64F);

        Eigen::Matrix3d R_world_camera;

        for (int r = 0; r < 3; ++r)
        {
            for (int c = 0; c < 3; ++c)
            {
                R_world_camera(r, c) = R_CW.at<double>(r, c);
            }
        }

        Eigen::Vector3d t_world_camera(
            t_CW.at<double>(0),
            t_CW.at<double>(1),
            t_CW.at<double>(2));

        currFramePose_.worldFromCameraRotation =R_world_camera.transpose();
        currFramePose_.positionWorld =-currFramePose_.worldFromCameraRotation * t_world_camera;
        currFramePose_.valid = true;
        //MAP PNP INLIERS BACK TO validMatches (TRACK UPDATE AND GATING USE MASKS IN validMatches INDEXING)
        //A PREV-CURRENT MATCH IS AN INLIER ONLY IF ITS CURRENT KEYPOINT IS A PNP INLIER AND
        //ITS PREVIOUS-FRAME TRACK HOLDS THE SAME LANDMARK THAT PNP MATCHED TO THAT KEYPOINT

        //CURRENT KEYPOINT -> LANDMARK IT WAS PNP-INLIER-MATCHED TO
        std::unordered_map<int, LandmarkId> inlierLandmarkOfKeypoint;
        for (std::size_t i = 0;
             i < pnpResult.inlierMask.size() && i < pnpKeypointIndices.size();
             ++i)
        {
            if (pnpResult.inlierMask[i] != 0)
                inlierLandmarkOfKeypoint.emplace(pnpKeypointIndices[i], pnpLandmarkIds[i]);
        }

        //PREVIOUS-FRAME FEATURE -> LANDMARK OF ITS TRACK: landmarkOfPreviousFeature, BUILT ONCE IN processVisual

        inlierMask = cv::Mat::zeros(
            1,
            static_cast<int>(validMatches.size()),
            CV_8UC1);

        for (std::size_t i = 0; i < validMatches.size(); ++i)
        {
            const auto& match = validMatches[i];

            const auto current = inlierLandmarkOfKeypoint.find(match.trainIdx);
            if (current == inlierLandmarkOfKeypoint.end()) continue;

            const auto previous = landmarkOfPreviousFeature.find(static_cast<FeatureId>(match.queryIdx));
            if (previous == landmarkOfPreviousFeature.end()) continue;

            if (previous->second == current->second)
                inlierMask.at<std::uint8_t>(0, static_cast<int>(i)) = 1;
        }

        if (auto* record = telemetry::currentFrame())
            record->set("pnp_track_confirmed_matches", cv::countNonZero(inlierMask));

        poseInlierMask = inlierMask.clone();
    }
    else
    {
        //EM: RELATIVE POSE (UNIT TRANSLATION) CHAINED ONTO THE MEASURED BASE POSE
        if (!estimateEssentialMatrixPose(points1, points2, validMatches,
                essentialMatrix, inlierMask, R, t, poseInlierMask, "fail_reason"))
            return false;

        //REFINE AGAINST THE MAP WHEN POSSIBLE: GIVES THE EM POSE THE MAP'S SCALE
        //OPTIONAL IN EM MODE: DURING BOOTSTRAP THE MAP IS EMPTY OR TINY, THEN THE UNIT-SCALE EM POSE IS KEPT
        if (currFramePose_.valid)
        {
            const EmRefinement refinement =
                refineEmPoseWithMap(validMatches, poseInlierMask, landmarkOfPreviousFeature, {}, {});
            if (auto* record = telemetry::currentFrame())
                record->set("pose_method", refinement == EmRefinement::Refined ? "essential_refined" : "essential");
        }
    }

    return true;
}

//ESSENTIAL MATRIX + RECOVER POSE, CHAINED ONTO THE MEASURED BASE POSE (UNIT-LENGTH TRANSLATION)
//SETS currFramePose_. failReasonKey: TELEMETRY KEY FOR FAILURES ("fail_reason", OR A SEPARATE KEY IN THE PNP FALLBACK)
bool MonocularVisualFrontend::estimateEssentialMatrixPose(
    const std::vector<cv::Point2f>& points1,
    const std::vector<cv::Point2f>& points2,
    const std::vector<cv::DMatch>& validMatches,
    cv::Mat& essentialMatrix,
    cv::Mat& inlierMask,
    cv::Mat& R,
    cv::Mat& t,
    cv::Mat& poseInlierMask,
    const char* failReasonKey)
{
    //EM MUST CHAIN FROM A MEASURED POSE: NO MATCHES BACK TO THE LAST VALID FRAME -> FAIL THE FRAME
    if (!prevPoseReliable_ && !emFromLastValid_)
    {
        std::cerr << "EM: too few matches to last valid frame " << lastValidFrameId_ << std::endl;
        if (auto* record = telemetry::currentFrame()) record->set(failReasonKey, "em_no_valid_base");
        return false;
    }

    //PREVIOUS KEYPOINTS WITH EM PIXELS (LAST VALID FRAME WHEN emFromLastValid_)
    std::vector<cv::KeyPoint> emKeypoints = prevKeypoints_;
    for (std::size_t i = 0; i < validMatches.size(); ++i)
        emKeypoints[validMatches[i].queryIdx].pt = points1[i];

    if (!estimateEssentialMatrixRANSAC(
            emKeypoints,
            keypoints_,
            validMatches,
            cameraMatrix_,
            config_.eRansacConfidence,
            config_.eRansacMaxEpipolarErrorPx,
            config_.eRansacMinMatches,
            config_.eRansacMinInliers,
            essentialMatrix,
            inlierMask))
    {
        std::cerr << "Essential matrix estimation failed."
                  << std::endl;
        if (auto* record = telemetry::currentFrame()) record->set(failReasonKey, "essential_ransac_failed");
        return false;
    }

    if (!recoverRelativePose(
            essentialMatrix,
            points1,
            points2,
            cameraMatrix_,
            inlierMask,
            config_.recoverPoseDistanceThreshold,
            config_.eRecoverPoseMinMatches,
            R,
            t,
            poseInlierMask))
    {
        std::cerr << "Relative pose recovery failed."
                  << std::endl;
        if (auto* record = telemetry::currentFrame()) record->set(failReasonKey, "recover_pose_failed");
        return false;
    }

    // DETERMINE THE NEW FRAME POSE: START FROM THE FRAME EM PIXELS CAME FROM
    const CameraPose& basePose = emFromLastValid_ ? lastValidPose_ : prevFramePose_;
    if (basePose.valid)
    {
        cv::Mat R_rel, t_rel;
        R.convertTo(R_rel, CV_64F);
        t.convertTo(t_rel, CV_64F);

        Eigen::Matrix3d R_current_previous;

        for (int r = 0; r < 3; ++r)
        {
            for (int c = 0; c < 3; ++c)
            {
                R_current_previous(r, c) =
                    R_rel.at<double>(r, c);
            }
        }

        Eigen::Vector3d t_current_previous(
            t_rel.at<double>(0),
            t_rel.at<double>(1),
            t_rel.at<double>(2));

        const double translationNorm =
            t_current_previous.norm();

        if (translationNorm > 1e-8)
        {
            t_current_previous /= translationNorm;

            currFramePose_.worldFromCameraRotation =
                basePose.worldFromCameraRotation *
                R_current_previous.transpose();

            currFramePose_.positionWorld =
                basePose.positionWorld -
                currFramePose_.worldFromCameraRotation *
                t_current_previous;

            currFramePose_.valid = true;

            // std::cout << "\nCurrent Frame Pose (World):\n";
            // std::cout << "Rotation:\n" << currFramePose_.worldFromCameraRotation << "\n";
            // std::cout << "Position (unit-scale):\n" << currFramePose_.positionWorld << "\n";
        }
        else
        {
            currFramePose_.valid = false;
        }
    }
    else
    {
        currFramePose_.valid = false;
    }

    return true;
}

//PIXEL CORRESPONDECE IN TWO FRAMES
void MonocularVisualFrontend::buildValidCorrespondences(
    std::vector<cv::Point2f>& points1,
    std::vector<cv::Point2f>& points2,
    std::vector<cv::DMatch>& validMatches)
{
    points1.reserve(matches_.size());
    points2.reserve(matches_.size());
    validMatches.reserve(matches_.size());

    for (const auto& match : matches_)
    {
        if (match.queryIdx < 0 || match.trainIdx < 0 ||
            match.queryIdx >= static_cast<int>(prevKeypoints_.size()) ||
            match.trainIdx >= static_cast<int>(keypoints_.size()))
        {
            continue;
        }

        const cv::Point2f& p1 = prevKeypoints_[match.queryIdx].pt;
        const cv::Point2f& p2 = keypoints_[match.trainIdx].pt;

        if (!std::isfinite(p1.x) || !std::isfinite(p1.y) ||
            !std::isfinite(p2.x) || !std::isfinite(p2.y))
        {
            continue;
        }

        points1.push_back(p1);
        points2.push_back(p2);
        validMatches.push_back(match);
    }
}

//INITIAL TRACK UPDATE
std::vector<std::uint8_t>
MonocularVisualFrontend::initialTrackUpdate(
    const cv::Mat& finalMask,
    const std::vector<cv::DMatch>& validMatches,
    FrameId currentFrameId,
    bool usePnP)
{
    // Convert OpenCV's mask to the format expected by TrackManager.
    std::vector<std::uint8_t> geometricInlierMask(validMatches.size(), 0);

    for (std::size_t i = 0; i < validMatches.size(); ++i)
    {
        geometricInlierMask[i] =finalMask.at<std::uint8_t>(0, static_cast<int>(i)) != 0;
    }

    // Create observations for the current keypoints.
    const std::vector<FeatureObservation> currentObservations =
        createObservations(currentFrameId,cameraId_,keypoints_);

    // Update existing tracks and create tentative tracks for
    // unmatched current-frame features.
    trackManager_->update(
        currentObservations,
        validMatches,
        geometricInlierMask,
        usePnP); //PNP MASK: TRACKS WITHOUT LANDMARK WERE NOT TESTED, KEEP THEIR 2D MATCH

    return geometricInlierMask;
}

// MOTION GATING
bool MonocularVisualFrontend::evaluateMotionGating(
    const std::vector<cv::DMatch>& validMatches,
    const cv::Mat& inlierMask,
    const cv::Mat& finalMask,
    bool usePnP,
    const cv::Mat& R,
    const cv::Mat& t,
    const PnPResult& pnpResult,
    FrameId currentFrameId)
{
    //A DATA STRUCTURE TO HOLD ALL THE REQUIRED INFORMATION FOR MOTION GATING
    //CALCULATE IT AND PASS TO ACTUAL MOTION GATING FUNCTION
    //CURRENT FUNCTION IS ONLY FOR DATA COLLECTION AND PREPARATION
    MotionGatingInput gatingInput;

    //WE NEED MATCH COUNT FOR RANSAC TYPES AND MASKS FINAL
    //WILL BE DONE FOR BOTH PNP AND ESSENTIAL MATRIX
    gatingInput.candidateMatchCount = usePnP
    ? pnpResult.candidateCount                 // 2D-3D correspondences fed to PnP
    : static_cast<int>(validMatches.size());   // 2D-2D matches fed to E-RANSAC

    cv::Mat ransacMask = inlierMask.reshape(1, 1);

    if (ransacMask.type() != CV_8UC1 ||
        ransacMask.total() != validMatches.size())
    {
        std::cerr << "Invalid RANSAC inlier mask."
                  << std::endl;
        return false;
    }

    //PNP: INLIERS OVER THE SAME SET AS candidateCount (DIRECT 2D-3D PAIRS), NOT THE validMatches MASK
    gatingInput.ransacInlierCount = usePnP
    ? pnpResult.inlierCount
    : cv::countNonZero(ransacMask);
    gatingInput.rotation = R;
    gatingInput.translation = t;

    if (usePnP)
    {
        gatingInput.method = MotionEstimationType::PnP;
        gatingInput.meanReprojectionError =
            pnpResult.meanReprojectionError;
        gatingInput.positiveDepthCount =
            pnpResult.positiveDepthCount;
        gatingInput.recoverPoseInlierCount = 0;
    }
    else
    {
        gatingInput.method = MotionEstimationType::EssentialMatrix;
        gatingInput.recoverPoseInlierCount = cv::countNonZero(finalMask);
    }

    const MotionGatingResult gatingResult =motionGating_->evaluate(gatingInput);

    if (!gatingResult.accepted)
    {
        std::cerr
            << "[MotionGating] Rejected pose. Reason: "
            << static_cast<int>(gatingResult.failure)
            << " | RANSAC ratio: "
            << gatingResult.ransacInlierRatio
            << " | Cheirality ratio: "
            << gatingResult.cheiralityRatio
            << " | Rotation: "
            << gatingResult.rotationDegrees
            << " degrees"
            << std::endl;

        prevKeypoints_ = keypoints_;
        prevDescriptors_ = descriptors_.clone();
        prevFrameId_ = currentFrameId;

        //NEVER STORE THE REJECTED POSE: PREDICT BY REPEATING THE LAST GOOD MOTION
        prevPoseReliable_ = false;
        return false;
    }

    std::cerr << "Motion gating passed." << std::endl;

    return true;
}

std::vector<TrackId>
MonocularVisualFrontend::parallaxBaselineCheck(FrameId currentFrameId, bool usePnP)
{
    //RETURN RESULT
    std::vector<TrackId> triangulationCandidates;

    //PREVIOUS POSE IS ONLY PREDICTED: DO NOT TRIANGULATE FROM IT
    if (!prevPoseReliable_) return triangulationCandidates;

    if (!prevFramePose_.valid ||!currFramePose_.valid ||!parallaxChecker_)
    {
        return triangulationCandidates;
    }

    bool sufficientBaseline = true;

    if (usePnP && baselineChecker_)
    {
        double baselineDistance = 0.0;

        sufficientBaseline = baselineChecker_->hasSufficientBaseline(
            prevFramePose_.positionWorld,
            currFramePose_.positionWorld,
            baselineDistance);
    }

    if (!sufficientBaseline)
    {
        return triangulationCandidates;
    }

    const auto toBearing = [this](const Eigen::Vector2d& pixel)
    {
        return Eigen::Vector3d(
            (pixel.x() - cameraCalibration_.cx) / cameraCalibration_.fx,
            (pixel.y() - cameraCalibration_.cy) / cameraCalibration_.fy,
            1.0).normalized();
    };

    for (const TrackId trackId :trackManager_->getTrackIds(TrackState::Active))
    {
        IFeatureTrack* track = trackManager_->getTrack(trackId);

        if (track == nullptr) continue;
        if(track->getConsecutiveInliers()<trackConfig_.active_max_matches) continue;
        
        // ASCCOCIATED WITH LANDMARK: NO NEED TO TRIANGULATE
        if (track->getLandmarkId().has_value()) continue;

        const auto& observations = track->getObservations();

        const FeatureObservation* previousObservation = nullptr;
        const FeatureObservation* currentObservation = nullptr;

        for (const auto& observation : observations)
        {
            if (observation.cameraId != cameraId_) continue;
            if (observation.frameId == prevFrameId_)
            {
                previousObservation = &observation;
            }
            else if (observation.frameId == currentFrameId)
            {
                currentObservation = &observation;
            }
        }

        if (previousObservation == nullptr || currentObservation == nullptr)
        {
            continue;
        }

        const Eigen::Vector3d bearingPrevious =
            prevFramePose_.worldFromCameraRotation *
            toBearing(previousObservation->pixel);

        const Eigen::Vector3d bearingCurrent =
            currFramePose_.worldFromCameraRotation *
            toBearing(currentObservation->pixel);

        double parallaxDegrees = 0.0;

        const bool sufficientParallax =
            parallaxChecker_->hasSufficientParallax(
                bearingPrevious,
                bearingCurrent,
                parallaxDegrees);

        // Optional diagnostic:
        // std::cout << "[Parallax] track=" << trackId
        //           << " angle_deg=" << parallaxDegrees
        //           << " sufficient=" << sufficientParallax
        //           << std::endl;

        if (sufficientParallax) triangulationCandidates.push_back(trackId);
    }

    return triangulationCandidates;
}

//TRIANGULATE ALL CANDIDATES
void MonocularVisualFrontend::triangulateCandidates(
    const std::vector<TrackId>& triangulationCandidates,
    FrameId currentFrameId,
    std::unordered_set<TrackId>& newlyTriangulatedTracks)
{
    MidpointTriangulator triangulator(triangulationConfig_);
    Eigen::Matrix3d intrinsicMatrix;
    intrinsicMatrix << cameraCalibration_.fx, 0.0, cameraCalibration_.cx,
                       0.0, cameraCalibration_.fy, cameraCalibration_.cy,
                       0.0, 0.0, 1.0;

    //Logs
    int triangulationInvalidCount=0;
    int invalidPointCount=0;
    int previousCheiralityFailures=0;
    int currentCheiralityFailures=0;
    int previousReprojectionFailures=0;
    int currentReprojectionFailures=0;

    const auto makeWorldToCamera = [](const CameraPose& pose)
    {
        Eigen::Matrix4d Tcw = Eigen::Matrix4d::Identity();
        const Eigen::Matrix3d Rcw = pose.worldFromCameraRotation.transpose();
        Tcw.block<3, 3>(0, 0) = Rcw;
        Tcw.block<3, 1>(0, 3) = -Rcw * pose.positionWorld;
        return Tcw;
    };

}

//VALIDATE A TRIANGULATED POINT
bool MonocularVisualFrontend::validateTriangulatedPoint(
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
    int currentReprojectionFailures
    ) const
{
    // 1. Numerical validity and configured 3D bounds.
    if (!isPointValid(pointWorld)){
        ++invalidPointCount;
        return false;
    }

    // 2. Cheirality in both observing frames.
    if (!isPointInFrontOfCamera(pointWorld, previousTcw)) { ++previousCheiralityFailures; return false; }
    if (!isPointInFrontOfCamera(pointWorld, currentTcw)) { ++currentCheiralityFailures; return false; }

    // 3. Reprojection error in both observing frames.
    const double previousError = computeReprojectionError(
        pointWorld,
        previousPixel,
        previousTcw,
        intrinsicMatrix);

    const double currentError = computeReprojectionError(
        pointWorld,
        currentPixel,
        currentTcw,
        intrinsicMatrix);

    if (previousError > maxTriangulationReprojectionErrorPixels_) { ++previousReprojectionFailures; return false; }
    if (currentError > maxTriangulationReprojectionErrorPixels_) { ++currentReprojectionFailures; return false; }

    return true;
}

//TRIANGULATED TRACK UPDATE
void MonocularVisualFrontend::triangulatedTrackUpdated(
    FrameId currentFrameId)
{
    constexpr int MAX_CONSECUTIVE_FAILURES = 3;
    const auto trackIds =trackManager_->getTrackIds(TrackState::Triangulated);
    for (const TrackId trackId : trackIds)
    {
        IFeatureTrack* track =trackManager_->getTrack(trackId);
        if (track == nullptr) continue;
        const auto landmarkId = track->getLandmarkId();
        if (!landmarkId.has_value()) continue;
        const auto& observations = track->getObservations();

        if (observations.empty())
            continue;

        // Only validate tracks observed in the current frame.
        if (observations.back().frameId != currentFrameId)
            continue;

        // TODO: Retrieve the existing landmark from MapManager.
        // TODO: Project it using the current camera pose.
        // TODO: Compute reprojection error against observations.back().
        // TODO: Update consecutive inlier/failure counters.

        // Once the reprojection result is available:
        //
        // if (reprojectionValid)
        // {
        //     track->setConsecutiveInliers(
        //         track->getConsecutiveInliers() + 1);
        //     track->setConsecutiveFailures(0);
        // }
        // else
        // {
        //     track->setConsecutiveInliers(0);
        //     track->setConsecutiveFailures(
        //         track->getConsecutiveFailures() + 1);
        //
        //     if (track->getConsecutiveFailures() >=
        //         MAX_CONSECUTIVE_FAILURES)
        //     {
        //         // Apply your chosen demotion policy.
        //     }
        // }
    }
}

//COMPARE A FEARURE AGAINST A TRINGULATED TRACK
bool MonocularVisualFrontend::matchTriangulatedFeatures(
    const Eigen::Vector3d& pointWorld,
    const FeatureObservation& observation,
    const Eigen::Matrix4d& Tcw,
    const Eigen::Matrix3d& K) const
{
    constexpr double MAX_REPROJECTION_ERROR_PX = 3.0;

    // 1. Validate input values.
    if (!pointWorld.allFinite() ||
        !Tcw.allFinite() ||
        !K.allFinite())
    {
        return false;
    }

    // 2. Transform the existing triangulated point into camera coordinates.
    const Eigen::Vector3d pointCamera =
        Tcw.block<3, 3>(0, 0) * pointWorld +
        Tcw.block<3, 1>(0, 3);

    if (!pointCamera.allFinite())
    {
        return false;
    }

    // 3. Cheirality check: point must be in front of the camera.
    if (pointCamera.z() <= 0.0)
    {
        return false;
    }

    // 4. Project the 3D point into the current image.
    const Eigen::Vector3d projected = K * pointCamera;

    if (!projected.allFinite() || projected.z() <= 0.0)
    {
        return false;
    }

    const Eigen::Vector2d projectedPixel(
        projected.x() / projected.z(),
        projected.y() / projected.z());

    // 5. Obtain the actual current-frame feature location.
    const Eigen::Vector2d observedPixel(
        observation.pixel.x(),
        observation.pixel.y());

    if (!projectedPixel.allFinite() ||
        !observedPixel.allFinite())
    {
        return false;
    }

    // 6. Check reprojection error.
    const double reprojectionError =(projectedPixel - observedPixel).norm();
    return std::isfinite(reprojectionError) &&
           reprojectionError <= MAX_REPROJECTION_ERROR_PX;
}

//USED TO UPDATE POSE AFTER EKF CORRECTION
void MonocularVisualFrontend::setPreviousFramePose(const Eigen::Vector3d& position,
    const Eigen::Quaterniond& orientation)
{
    prevFramePose_.positionWorld = position;
    prevFramePose_.worldFromCameraRotation = orientation.toRotationMatrix();
    prevFramePose_.valid = true;

    //ONLY CALLED AFTER AN ACCEPTED FRAME: SAME FRAME, CORRECTED POSE
    lastValidPose_ = prevFramePose_;
}

//REFINE THE EM POSE (currFramePose_) AGAINST FIXED MAP LANDMARKS WITH POSE-ONLY OPTIMIZATION
//2D-3D PAIRS: EM-INLIER MATCHES WHOSE PREVIOUS FEATURE BELONGS TO A LANDMARK TRACK, PLUS OPTIONAL EXTRA PAIRS
//START: EM ROTATION AT THE BASE POSITION (ZERO DISPLACEMENT: THE EM STEP LENGTH IS ARBITRARY, REAL MOTION IS SMALL)
//THE OPTIMIZER FINDS THE DISPLACEMENT IN MAP UNITS. LANDMARKS ARE NOT MOVED (BACKEND BA'S JOB)
MonocularVisualFrontend::EmRefinement MonocularVisualFrontend::refineEmPoseWithMap(
    const std::vector<cv::DMatch>& validMatches,
    const cv::Mat& poseInlierMask,
    const std::unordered_map<FeatureId, LandmarkId>& landmarkOfPreviousFeature,
    const std::vector<Eigen::Vector3d>& extraPoints,
    const std::vector<int>& extraKeypoints)
{
    //FEW PAIRS: TRUST THE EM ROTATION (FROM MANY 2D-2D MATCHES) AND OPTIMIZE ONLY THE POSITION
    constexpr std::size_t FIX_ROTATION_BELOW_PAIRS = 15;
    //MOST USED PAIRS MUST AGREE WITH THE REFINED POSE
    constexpr double MIN_INLIER_FRACTION = 0.5;
    const std::size_t minInliers = static_cast<std::size_t>(
        std::max({3, pnpConfig_.pnpMinCorrespondence, config_.pnpMotionGatingMinCorrespondence}));

    if (!poseOnlyOptimizer_ || !poseOnlySolver_ || !currFramePose_.valid) return EmRefinement::TooFewPairs;

    //1. 2D-3D PAIRS, AT MOST ONE PER CURRENT KEYPOINT
    std::vector<Eigen::Vector3d> worldPoints;
    std::vector<Eigen::Vector2d> measurements;
    std::unordered_set<int> usedKeypoints;
    const auto addPair = [&](const Eigen::Vector3d& point, int keypointIndex)
    {
        if (keypointIndex < 0 || keypointIndex >= static_cast<int>(keypoints_.size())) return;
        if (!usedKeypoints.insert(keypointIndex).second) return;
        worldPoints.push_back(point);
        measurements.emplace_back(keypoints_[keypointIndex].pt.x, keypoints_[keypointIndex].pt.y);
    };

    const cv::Mat mask = poseInlierMask.empty() ? cv::Mat() : poseInlierMask.reshape(1, 1);
    const bool useMask = !mask.empty() && mask.type() == CV_8UC1 && mask.total() == validMatches.size();
    for (std::size_t i = 0; i < validMatches.size(); ++i)
    {
        if (useMask && mask.at<std::uint8_t>(0, static_cast<int>(i)) == 0) continue;
        const auto it = landmarkOfPreviousFeature.find(static_cast<FeatureId>(validMatches[i].queryIdx));
        if (it == landmarkOfPreviousFeature.end()) continue;
        const auto landmark = mapManager_.getLandmark(it->second);
        if (!landmark || !landmark->isValid()) continue;
        addPair(landmark->getPosition(), validMatches[i].trainIdx);
    }
    for (std::size_t i = 0; i < extraPoints.size() && i < extraKeypoints.size(); ++i)
        addPair(extraPoints[i], extraKeypoints[i]);

    if (auto* record = telemetry::currentFrame()) record->set("em_refine_pairs", worldPoints.size());
    if (worldPoints.size() < minInliers) return EmRefinement::TooFewPairs;

    //2. START POSE AND OPTIMIZATION
    const CameraPose& basePose = emFromLastValid_ ? lastValidPose_ : prevFramePose_;
    CameraPose refined;
    refined.worldFromCameraRotation = currFramePose_.worldFromCameraRotation;
    refined.positionWorld = basePose.positionWorld;
    refined.valid = true;

    PoseOnlyOptimizationOptions options;
    options.fixRotation = worldPoints.size() < FIX_ROTATION_BELOW_PAIRS;
    PoseOnlyOptimizationResult result;
    const bool optimized = poseOnlyOptimizer_->optimize(
        refined, worldPoints, measurements, cameraCalibration_, *poseOnlySolver_, options, &result);

    if (auto* record = telemetry::currentFrame())
    {
        record->set("em_refine_fixed_rotation", options.fixRotation);
        record->set("em_refine_used", result.pointsUsed);
        record->set("em_refine_inliers", result.inlierCount);
        record->set("em_refine_inlier_rms_px", result.inlierRmsPx);
        record->set("em_refine_final_rms_px", result.finalRmsPx);
    }

    //3. ACCEPT ONLY A WELL-SUPPORTED RESULT
    if (!optimized || result.inlierCount < minInliers ||
        static_cast<double>(result.inlierCount) < MIN_INLIER_FRACTION * static_cast<double>(result.pointsUsed))
        return EmRefinement::Rejected;

    currFramePose_ = refined;
    return EmRefinement::Refined;
}

//CONSTANT-VELOCITY PREDICTION OF THE CURRENT FRAME POSE
//START: LAST VALID (MEASURED) POSE; STEP: LAST PER-FRAME MOTION, ONCE PER FRAME SINCE THE LAST VALID FRAME
//SEARCH HINT ONLY: THE RESULT IS NEVER STORED, NEVER AN EM BASE, NEVER USED FOR TRIANGULATION OR THE ESTIMATOR
bool MonocularVisualFrontend::predictCurrentPose(FrameId currentFrameId, CameraPose& predicted) const
{
    //PREDICTION ERROR GROWS WITH EVERY EXTRAPOLATED FRAME: BEYOND THIS, DO NOT FILTER BY IT
    constexpr FrameId MAX_PREDICTION_GAP = 5;

    if (!lastValidPose_.valid || currentFrameId <= lastValidFrameId_) return false;
    const FrameId gap = currentFrameId - lastValidFrameId_;
    if (gap > MAX_PREDICTION_GAP) return false;

    predicted = lastValidPose_;
    for (FrameId k = 0; k < gap; ++k)
    {
        predicted.positionWorld += predicted.worldFromCameraRotation * lastGoodMotion_.translation();
        predicted.worldFromCameraRotation = predicted.worldFromCameraRotation * lastGoodMotion_.linear();
    }
    predicted.valid = true;
    return true;
}

//PREVIOUS-FRAME FEATURE -> LANDMARK OF ITS TRACK (TRACKS WITH A LANDMARK ONLY)
//MOVED FROM THE PNP BRANCH OF estimateFramePose: SAME LOGIC, NOW ALSO USED FOR THE PNP/EM DECISION
std::unordered_map<FeatureId, LandmarkId> MonocularVisualFrontend::landmarkOfPreviousFeatures() const
{
    std::unordered_map<FeatureId, LandmarkId> landmarkOfPreviousFeature;
    for (const TrackId trackId : trackManager_->getTrackIds())
    {
        const IFeatureTrack* track = trackManager_->getTrack(trackId);
        if (track == nullptr) continue;

        const auto landmarkId = track->getLandmarkId();
        if (!landmarkId.has_value()) continue;

        for (const auto& observation : track->getObservations())
        {
            if (observation.frameId == prevFrameId_ && observation.cameraId == cameraId_)
            {
                landmarkOfPreviousFeature.emplace(observation.featureId, *landmarkId);
                break;
            }
        }
    }
    return landmarkOfPreviousFeature;
}

//SWITCH EM INPUT TO THE LAST VALID FRAME: KEEP ONLY MATCHES WHOSE TRACK WAS SEEN THERE
bool MonocularVisualFrontend::useLastValidFrameForEM(
    std::vector<cv::Point2f>& points1,
    std::vector<cv::Point2f>& points2,
    std::vector<cv::DMatch>& validMatches) const
{
    //PREVIOUS FEATURE ID -> PIXEL OF THE SAME TRACK IN THE LAST VALID FRAME
    std::unordered_map<FeatureId, cv::Point2f> lastValidPixel;
    for (const TrackId trackId : trackManager_->getTrackIds())
    {
        const IFeatureTrack* track = trackManager_->getTrack(trackId);
        if (track == nullptr) continue;

        const FeatureObservation* prevObs = nullptr;
        const FeatureObservation* validObs = nullptr;
        for (const auto& obs : track->getObservations())
        {
            if (obs.cameraId != cameraId_) continue;
            if (obs.frameId == prevFrameId_) prevObs = &obs;
            else if (obs.frameId == lastValidFrameId_) validObs = &obs;
        }
        if (prevObs != nullptr && validObs != nullptr)
            lastValidPixel[prevObs->featureId] = cv::Point2f(
                static_cast<float>(validObs->pixel.x()), static_cast<float>(validObs->pixel.y()));
    }

    std::vector<cv::Point2f> newPoints1, newPoints2;
    std::vector<cv::DMatch> newMatches;
    for (std::size_t i = 0; i < validMatches.size(); ++i)
    {
        const auto it = lastValidPixel.find(static_cast<FeatureId>(validMatches[i].queryIdx));
        if (it == lastValidPixel.end()) continue;
        newPoints1.push_back(it->second);
        newPoints2.push_back(points2[i]);
        newMatches.push_back(validMatches[i]);
    }

    std::cout << "EM from last valid frame " << lastValidFrameId_ << ": "
              << newMatches.size() << " of " << validMatches.size() << " matches" << std::endl;

    //TOO FEW: KEEP PREVIOUS FRAME AND ITS PREDICTED POSE
    if (newMatches.size() < static_cast<std::size_t>(config_.eRansacMatchCount)) return false;

    points1 = std::move(newPoints1);
    points2 = std::move(newPoints2);
    validMatches = std::move(newMatches);
    return true;
}