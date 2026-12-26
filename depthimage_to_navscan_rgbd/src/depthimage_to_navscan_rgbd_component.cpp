#include <depthimage_to_navscan/depthimage_to_navscan.hpp>

#include <geolib/datatypes.hpp>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/context.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/timer.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <rgbd/image.hpp> // IWYU pragma: keep
#include <rgbd/image_buffer/image_buffer.hpp>
#include <rgbd/types.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <opencv2/core/mat.hpp>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace depthimage_to_navscan_rgbd
{

namespace
{

rcl_interfaces::msg::ParameterDescriptor readOnlyDescriptor(const std::string& description)
{
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.read_only = true;
    return descriptor;
}

} // namespace

/**
 * @brief Converts the depth images of an RGBD stream into a navscan pointcloud (sensor_msgs/PointCloud2) on ~/navscan.
 *
 * The RGBD images and the sensor pose come from an rgbd::ImageBuffer, which matches every image with the TF transform
 * from the camera frame to frame_id. The obstacle points are published in frame_id.
 */
class DepthimageToNavscanRGBD : public rclcpp::Node
{
public:
    explicit DepthimageToNavscanRGBD(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~DepthimageToNavscanRGBD() override;

private:
    /**
     * @brief Stop the image buffer while the context is still valid.
     *
     * The worker threads of rgbd::ImageBuffer sleep with an rclcpp::Rate, which throws once the context is shut down.
     */
    void shutdownImageBuffer();

    /**
     * @brief Process the most recent image, if there is a new one, and publish the navscan.
     */
    void process();

    std::string rgbd_topic_;
    std::string frame_id_;
    double rate_;

    DepthSensorIntegrator depth_sensor_integrator_;

    std::unique_ptr<rgbd::ImageBuffer> image_buffer_;
    std::mutex image_buffer_mutex_;
    rclcpp::PreShutdownCallbackHandle pre_shutdown_callback_handle_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud2_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

DepthimageToNavscanRGBD::DepthimageToNavscanRGBD(const rclcpp::NodeOptions& options) :
    rclcpp::Node("depthimage_to_navscan_rgbd", options),
    rgbd_topic_(declare_parameter<std::string>("rgbd_topic", readOnlyDescriptor("RGBD topic to subscribe to"))),
    frame_id_(declare_parameter<std::string>(
        "frame_id", readOnlyDescriptor("Frame in which the navscan points are computed and published"))),
    rate_(declare_parameter<double>("rate", 100.0, readOnlyDescriptor("Processing rate [Hz]")))
{
    const auto slope_threshold = declare_parameter<double>(
        "slope_threshold", 1.0, readOnlyDescriptor("Floor slope above which a point is an obstacle"));
    const auto floor_slope_height = declare_parameter<double>(
        "floor_slope_height",
        0.2,
        readOnlyDescriptor("Height [m] above which a point is always an obstacle; below it, the slope is checked"));
    const auto min_distance =
        declare_parameter<double>("min_distance", 0.4, readOnlyDescriptor("Minimal distance [m] of an obstacle"));
    const auto max_distance =
        declare_parameter<double>("max_distance", 10.0, readOnlyDescriptor("Maximal distance [m] of an obstacle"));
    const auto max_height =
        declare_parameter<double>("max_height", 1.7, readOnlyDescriptor("Obstacles above this height [m] are ignored"));
    const auto num_samples = static_cast<int>(declare_parameter<int64_t>(
        "num_samples", 20, readOnlyDescriptor("Number of image columns to sample; 0 or more than the width: all")));
    const auto slope_window_size = static_cast<int>(declare_parameter<int64_t>(
        "slope_window_size", 30, readOnlyDescriptor("Number of image rows over which the floor slope is computed")));

    depth_sensor_integrator_.initialize(
        slope_threshold, floor_slope_height, min_distance, max_distance, max_height, num_samples, slope_window_size);
    RCLCPP_INFO(get_logger(),
                "Initialised depth sensor integrator with:\n slope_threshold: %f, floor_slope_height: %f, "
                "min_distance: %f, max_distance: %f, max_height: %f, num_samples: %i, slope_window_size: %i",
                slope_threshold,
                floor_slope_height,
                min_distance,
                max_distance,
                max_height,
                num_samples,
                slope_window_size);

    pointcloud2_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/navscan", 20);

    // rgbd::ImageBuffer wants a shared pointer to the node, but shared_from_this() isn't available in the
    // constructor, and an owning pointer would keep this node alive forever. The buffer is a member, so it never
    // outlives the node: give it a non-owning pointer.
    image_buffer_ = std::make_unique<rgbd::ImageBuffer>(rclcpp::Node::SharedPtr(rclcpp::Node::SharedPtr(), this));
    image_buffer_->initialize(rgbd_topic_, frame_id_, static_cast<float>(rate_));
    pre_shutdown_callback_handle_ =
        get_node_base_interface()->get_context()->add_pre_shutdown_callback([this] { shutdownImageBuffer(); });

    const auto period =
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / rate_));
    timer_ = create_wall_timer(period, [this] { process(); });
}

DepthimageToNavscanRGBD::~DepthimageToNavscanRGBD()
{
    get_node_base_interface()->get_context()->remove_pre_shutdown_callback(pre_shutdown_callback_handle_);
}

void DepthimageToNavscanRGBD::shutdownImageBuffer()
{
    const std::scoped_lock lock(image_buffer_mutex_);
    image_buffer_.reset();
}

void DepthimageToNavscanRGBD::process()
{
    rgbd::ImageConstPtr image;
    geo::Pose3D sensor_pose;
    {
        const std::scoped_lock lock(image_buffer_mutex_);
        if (!image_buffer_ || !image_buffer_->nextImage(image, sensor_pose))
        {
            return;
        }
    }

    if (!depth_sensor_integrator_.isInitialized())
    {
        RCLCPP_INFO(get_logger(), "Configuring camera model");
        depth_sensor_integrator_.setCameraModel(image->getCameraModel());
        if (!depth_sensor_integrator_.isInitialized())
        {
            RCLCPP_ERROR(get_logger(), "Depth sensor integrator could not be initialised with the camera model");
            return;
        }
        RCLCPP_INFO(get_logger(), "Configured");
    }

    std::vector<geo::Vector3> measurements;

    const cv::Mat& depth = image->getDepthImage();

    // perform magic
    depth_sensor_integrator_.imageToNavscan(measurements, depth, sensor_pose);

    // fill output message
    sensor_msgs::msg::PointCloud2 pointcloud2_msg;
    pointcloud2_msg.header.frame_id = frame_id_;
    pointcloud2_msg.header.stamp = rclcpp::Time(static_cast<int64_t>(image->getTimestamp() * 1e9));

    pointcloud2_msg.height = 1;

    pointcloud2_msg.fields.resize(3);

    pointcloud2_msg.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pointcloud2_msg.fields[0].name = "x";
    pointcloud2_msg.fields[0].offset = 0;
    pointcloud2_msg.fields[0].count = 1;

    pointcloud2_msg.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pointcloud2_msg.fields[1].name = "y";
    pointcloud2_msg.fields[1].offset = 4;
    pointcloud2_msg.fields[1].count = 1;

    pointcloud2_msg.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
    pointcloud2_msg.fields[2].name = "z";
    pointcloud2_msg.fields[2].offset = 8;
    pointcloud2_msg.fields[2].count = 1;

    pointcloud2_msg.point_step = 12;

    pointcloud2_msg.row_step = pointcloud2_msg.point_step * measurements.size();
    pointcloud2_msg.width = measurements.size();

    // Fill a std::vector and move it into the message: on Rolling a uint8[] field is a rosidl::Buffer
    std::vector<uint8_t> data(pointcloud2_msg.row_step);
    uint8_t* point = data.data();
    for (const geo::Vector3& measurement : measurements)
    {
        const auto x = static_cast<float>(measurement.x);
        const auto y = static_cast<float>(measurement.y);
        const float z = 0.1F;

        // Copy x y z values to byte array
        std::memcpy(point, &x, sizeof(float));
        std::memcpy(point + 4, &y, sizeof(float));
        std::memcpy(point + 8, &z, sizeof(float));
        point += pointcloud2_msg.point_step;
    }
    pointcloud2_msg.data = std::move(data);

    pointcloud2_publisher_->publish(pointcloud2_msg);
}

} // namespace depthimage_to_navscan_rgbd

RCLCPP_COMPONENTS_REGISTER_NODE(depthimage_to_navscan_rgbd::DepthimageToNavscanRGBD)
