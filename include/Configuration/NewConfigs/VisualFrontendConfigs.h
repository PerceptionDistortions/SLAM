#pragma once
#include<string>

struct VisualFrontendConfigs
{
    // PREPROCESSING
    std::string motionBlur{"laplacian"};
    std::string lightExposure{"clahe"};

    double claheCliplimit{2.0};
    int claheTileLimitSize{8};

    double laplacianVarianceThreshold{100.0};

    // FEATURE DETECTION AND MATCHING
    std::string detectionDescription{"orb"};
    std::string featureMatching{"bf"};
    std::string featureTracking{"none"};

    // ORB PARAMETERS
    int orbFeatureCount{2000};
    double orbScaleFactor{1.2};
    int orbLevels{8};

    // DESCRIPTOR MATCHING AND FILTERING
    double loweRatio{0.7};
    std::string crossCheck{"mutual_best"};
    std::string distanceFiltering{"fixed_distance"};

    //FIXED DISTANCE
    float fixedDistanceFilterMaxDistance{60};

    // MOTION ESTIMATION
    double recoverPoseDistanceThreshold{1e6};

    // POSE ESTIMATION
    double eRansacConfidence{0.999};
    double eRansacMaxEpipolarErrorPx{1.0};
    int eRansacMinMatches{5};
    int eRansacMinInliers{5};
    int eRecoverPoseMinMatches{5};
    int pnpRansacMinInliers{4};

    // MOTION GATING
    int eRansacMatchCount{30};
    int pnpMotionGatingMinCorrespondence{5};
    double pnpMotionGatingInlierRatio{0.25};
    int eMotionGatingMinRansacInliers{20};
    double eMotionGatingMinInlierRatio{0.25};
    int eMotionGatingMinRecoverPoseInliers{15};
    double eMotionGatingMinCheiralityRatio{0.35};
    double eMotionGatingMaxRotationDegrees{90.0};
    double eMotionGatingMinTranslationNorm{1e-8};
    double motionGatingRotationOrthogonalityTolerance{1e-3};
    double pnpMotionGatingMaxMeanReprojectionError{3.0};
    int pnpMotionGatingMinPositiveDepthCount{4};

    // CAMERA IMAGE FOR LANDMARK FILTERING (0 = not set)
    int imageResolutionWidth{0};
    int imageResolutionHeight{0};
};
