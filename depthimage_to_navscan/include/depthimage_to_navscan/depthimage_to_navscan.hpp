#ifndef DEPTHIMAGE_TO_NAVSCAN_DEPTHIMAGE_TO_NAVSCAN_HPP_
#define DEPTHIMAGE_TO_NAVSCAN_DEPTHIMAGE_TO_NAVSCAN_HPP_

#include <opencv2/core/mat.hpp>

#include <geolib/datatypes.hpp>
#include <geolib/sensors/DepthCamera.hpp>

#if __has_include(<image_geometry/pinhole_camera_model.hpp>)
#include <image_geometry/pinhole_camera_model.hpp>
#else
#include <image_geometry/pinhole_camera_model.h>
#endif

#include <vector>

/**
 * @brief A depth image is converted to a pointcloud based on the normal. This is used for detection of obstacles
 */
class DepthSensorIntegrator
{

public:
    /**
     * @brief initialize
     * @param slope_threshold
     * @param floor_slope_height
     * @param min_distance
     * @param max_distance
     * @param max_height
     * @param num_samples
     * @param slope_window_size
     */
    void initialize(double slope_threshold,
                    double floor_slope_height,
                    double min_distance,
                    double max_distance,
                    double max_height,
                    int num_samples,
                    int slope_window_size);

    [[nodiscard]]
    double getSlopeThreshold() const
    {
        return slope_threshold_;
    }
    void setSlopeThreshold(double d) { slope_threshold_ = d; }

    [[nodiscard]]
    double getMinDistance() const
    {
        return min_distance_;
    }
    void setMinDistance(double d) { min_distance_ = d; }

    [[nodiscard]]
    double getMaxDistance() const
    {
        return max_distance_;
    }
    void setMaxDistance(double d) { max_distance_ = d; }

    [[nodiscard]]
    int getNumSamples() const
    {
        return num_samples_;
    }
    void setNumSamples(int n) { num_samples_ = n; }

    [[nodiscard]]
    int getSlopeWindowSize() const
    {
        return slope_window_size_;
    }
    void setSlopeWindowSize(int n) { slope_window_size_ = n; }

    /**
     * @brief isInitialized
     * @return If the instance is initialized
     */
    [[nodiscard]]
    bool isInitialized() const
    {
        return params_initialised_ && rasterizer_.initialized();
    }

    void setCameraModel(const image_geometry::PinholeCameraModel& cam_model)
    {
        rasterizer_.initFromCamModel(cam_model);
    }

    bool imageToNavscan(std::vector<geo::Vector3>& measurements, const cv::Mat& depth, const geo::Pose3D& sensor_pose);

private:
    bool params_initialised_ = false;

    geo::DepthCamera rasterizer_;

    // Params
    double slope_threshold_{};
    double floor_slope_height_{};
    double min_distance_{};
    double max_distance_{};
    double max_height_{};

    int num_samples_{};

    int slope_window_size_{};
};

#endif // DEPTHIMAGE_TO_NAVSCAN_DEPTHIMAGE_TO_NAVSCAN_HPP_
