//
// Created by Peter van Dooren on 6-10-22.
//
#include <gtest/gtest.h>

#include <depthimage_to_navscan/depthimage_to_navscan.hpp>
#include <geolib/datatypes.hpp>

#if __has_include(<image_geometry/pinhole_camera_model.hpp>)
#include <image_geometry/pinhole_camera_model.hpp>
#else
#include <image_geometry/pinhole_camera_model.h>
#endif

#include <opencv2/core/hal/interface.h>
#include <opencv2/core/mat.hpp>

#include <sensor_msgs/distortion_models.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <cstddef>
#include <numbers>
#include <vector>

namespace
{

constexpr int CAM_WIDTH = 640;
constexpr int CAM_HEIGHT = 480;

sensor_msgs::msg::CameraInfo getDefaultCamInfo()
{
    sensor_msgs::msg::CameraInfo cam_info;
    cam_info.k = {554.2559327880068, 0.0, 320.5, 0.0, 554.2559327880068, 240.5, 0.0, 0.0, 1.0};
    cam_info.p = {554.2559327880068, 0.0, 320.5, 0.0, 0.0, 554.2559327880068, 240.5, 0.0, 0.0, 0.0, 1.0, 0.0};
    cam_info.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
    cam_info.width = CAM_WIDTH;
    cam_info.height = CAM_HEIGHT;
    return cam_info;
}

class IntegratorNoInit : public ::testing::Test
{
protected:
    DepthSensorIntegrator dsi;

    // sample config
    double slope_threshold = 1.0;
    double floor_slope_height = 0.2;
    double min_distance = 0.4;
    double max_distance = 2.0;
    double max_height = 1.7;
    int num_samples = 20;
    int slope_window_size = 30;
};

class IntegratorParamInit : public IntegratorNoInit
{
protected:
    void SetUp() override
    {
        dsi.initialize(slope_threshold,
                       floor_slope_height,
                       min_distance,
                       max_distance,
                       max_height,
                       num_samples,
                       slope_window_size);
    }
};

class IntegratorCamInit : public IntegratorNoInit
{
protected:
    void SetUp() override
    {
        const sensor_msgs::msg::CameraInfo cam_info_message = getDefaultCamInfo();
        cam_model.fromCameraInfo(cam_info_message);
        dsi.setCameraModel(cam_model);
    }

    // sample cameramodel
    image_geometry::PinholeCameraModel cam_model;
};

class IntegratorFullInit : public IntegratorCamInit
{
protected:
    void SetUp() override
    {
        IntegratorCamInit::SetUp();
        dsi.initialize(slope_threshold,
                       floor_slope_height,
                       min_distance,
                       max_distance,
                       max_height,
                       num_samples,
                       slope_window_size);
    }
};

TEST_F(IntegratorNoInit, CheckNotInitialised)
{
    // Generate input data
    std::vector<geo::Vector3> measurements;
    const cv::Mat depth;
    const geo::Pose3D sensor_pose;

    ASSERT_FALSE(dsi.isInitialized()) << "DepthSensorIntegrator believes itself to be initialized upon construction";
    ASSERT_FALSE(dsi.imageToNavscan(measurements, depth, sensor_pose))
        << "imageToNavscan returned true even when not initialised";
}

TEST_F(IntegratorParamInit, CheckCameraNotInitialised)
{
    // Generate input data
    std::vector<geo::Vector3> measurements;
    const cv::Mat depth;
    const geo::Pose3D sensor_pose;

    ASSERT_FALSE(dsi.isInitialized())
        << "DepthSensorIntegrator believes itself to be initialized, while the camera was not initialised";
    ASSERT_FALSE(dsi.imageToNavscan(measurements, depth, sensor_pose))
        << "imageToNavscan returned true even when the camera is not initialised";
}

TEST_F(IntegratorCamInit, CheckParamsNotInitialised)
{
    // Generate input data
    std::vector<geo::Vector3> measurements;
    const cv::Mat depth;
    const geo::Pose3D sensor_pose;

    ASSERT_FALSE(dsi.isInitialized())
        << "DepthSensorIntegrator believes itself to be initialized even though, the parameters were not intialised";
    ASSERT_FALSE(dsi.imageToNavscan(measurements, depth, sensor_pose))
        << "imageToNavscan returned true even when the parameters were not initialised";
}

TEST_F(IntegratorFullInit, CheckInitialised)
{
    // Generate input data
    std::vector<geo::Vector3> measurements;
    const cv::Mat depth;
    const geo::Pose3D sensor_pose;

    ASSERT_TRUE(dsi.isInitialized()) << "DepthSensorIntegrator believes itself to not be initialized, while it was";
    ASSERT_TRUE(dsi.imageToNavscan(measurements, depth, sensor_pose))
        << "imageToNavscan returned false when initialised";
}

TEST_F(IntegratorFullInit, CheckOutput)
{
    // Generate input data
    std::vector<geo::Vector3> measurements;
    const double distance = 1.0;
    const cv::Mat depth(CAM_WIDTH, CAM_HEIGHT, CV_32F, distance);
    const geo::Pose3D sensor_pose(0, 0, 1.0, std::numbers::pi / 2, -std::numbers::pi / 2, 0.0);

    dsi.imageToNavscan(measurements, depth, sensor_pose);
    ASSERT_EQ(measurements.size(), static_cast<std::size_t>(num_samples))
        << "Output navscan has incorrect number of points";
    for (const geo::Vector3& measurement : measurements)
    {
        ASSERT_EQ(measurement.y, distance) << "Measurement has incorrect distance";
    }
}

} // namespace

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
