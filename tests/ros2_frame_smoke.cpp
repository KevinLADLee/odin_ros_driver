// Hardware-free test: exercise the real publisher with synthetic SDK data.
#include "host_sdk_sample.h"
#include <tf2_msgs/msg/tf_message.hpp>
#include <cassert>
#include <set>

int g_log_level = 0;
int g_sendcloudrender = 0;
int g_use_host_ros_time = 0;
double get_ptp_smoothed_delay() { return 0; }
double get_ptp_smoothed_offset() { return 0; }

class TestControl : public RosNodeControlInterface {
public:
    void setDtofSubframeODR(int) override {}
    int getDtofSubframeODR() const override { return 0; }
    void setSendOdomBaseLinkTF(bool) override {}
    bool sendOdomBaseLinkTF() const override { return true; }
    void setCloudRawConfidenceThreshold(int) override {}
    int cloudRawConfidenceThreshold() const override { return 35; }
    void setTfExtraPublishRate(int) override {}
    int getTfExtraPublishRate() const override { return 0; }
};
RosNodeControlInterface* getRosNodeControl() {
    static TestControl control;
    return &control;
}

static void check_prefix(const std::string& prefix) {
    const std::string ns = "/frame_smoke_" + std::to_string(getpid());
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("frame_prefix", prefix)});
    auto node = std::make_shared<rclcpp::Node>("publisher", ns, options);
    auto observer = std::make_shared<rclcpp::Node>("observer", ns);
    std::set<std::string> received, transforms;
    auto qos = rclcpp::SensorDataQoS();
    auto imu_sub = observer->create_subscription<sensor_msgs::msg::Imu>(
        "odin1/imu", qos, [&](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
            assert(msg->header.frame_id == prefix + "imu");
            received.insert("imu");
        });
    auto odom_sub = observer->create_subscription<nav_msgs::msg::Odometry>(
        "odin1/odometry", qos, [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
            assert(msg->header.frame_id == prefix + "odom");
            assert(msg->child_frame_id == prefix + "imu");
            assert(msg->pose.pose.position.x == 1.0);
            received.insert("odom");
        });
    auto high_sub = observer->create_subscription<nav_msgs::msg::Odometry>(
        "odin1/odometry_highfreq", qos, [&](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
            assert(msg->header.frame_id == prefix + "odom");
            assert(msg->child_frame_id == prefix + "imu");
            received.insert("highfreq");
        });
    auto cloud_sub = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
        "odin1/cloud_raw", qos, [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
            assert(msg->header.frame_id == prefix + "lidar");
            sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x"), y(*msg, "y"), z(*msg, "z");
            assert(std::abs(*x - .3f) < 1e-6 && std::abs(*y + .1f) < 1e-6 && std::abs(*z - .2f) < 1e-6);
            received.insert("cloud");
        });
    auto image_sub = observer->create_subscription<sensor_msgs::msg::Image>(
        "odin1/image", qos, [&](sensor_msgs::msg::Image::ConstSharedPtr msg) {
            assert(msg->header.frame_id == prefix + "camera_0");
            assert(msg->width == 2 && msg->height == 2 && msg->encoding == "bgr8");
            received.insert("image");
        });
    auto compressed_sub = observer->create_subscription<sensor_msgs::msg::CompressedImage>(
        "odin1/image/compressed", qos, [&](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
            assert(msg->header.frame_id == prefix + "camera_0");
            received.insert("compressed");
        });
    auto tf_sub = observer->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", rclcpp::QoS(100), [&](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
            for (const auto& tf : msg->transforms) {
                assert(tf.header.frame_id == prefix + "odom" || tf.header.frame_id == prefix + "imu");
                transforms.insert(tf.header.frame_id + "->" + tf.child_frame_id);
                if (tf.child_frame_id == prefix + "imu") {
                    assert(tf.transform.translation.x == 1.0);
                    assert(tf.transform.translation.y == 2.0);
                    assert(tf.transform.translation.z == 3.0);
                }
            }
        });
    MultiSensorPublisher publisher(node);
    const auto change = node->set_parameter(rclcpp::Parameter("frame_prefix", "wrong_"));
    assert(!change.successful);

    imu_convert_data_t imu{};
    imu.stamp = 1000000000;
    ros_odom_convert_complete_t odom{};
    odom.timestamp_ns = imu.stamp;
    odom.pos[0] = 1000000; odom.pos[1] = 2000000; odom.pos[2] = 3000000;
    odom.orient[3] = 1000000;
    for (int i : {0, 5, 10, 15}) { odom.pose_cov[i] = 1; odom.twist_cov[i] = 1; }
    capture_Image_List_t pose{};
    pose.imageCount = 1;
    pose.imageList[0].pAddr = &odom;
    pose.imageList[0].length = sizeof(odom);

    float xyz[] = {100, 200, 300};
    uint8_t intensity[] = {120}; uint16_t confidence[] = {100};
    capture_Image_List_t cloud{};
    cloud.imageCount = 4;
    cloud.imageList[0].pAddr = xyz;
    cloud.imageList[0].width = 1; cloud.imageList[0].height = 1;
    cloud.imageList[0].timestamp = imu.stamp;
    cloud.imageList[2].pAddr = intensity; cloud.imageList[3].pAddr = confidence;
    uint8_t nv12[] = {128, 128, 128, 128, 128, 128};
    capture_Image_List_t rgb{};
    rgb.imageCount = 1;
    rgb.imageList[0].pAddr = nv12;
    rgb.imageList[0].length = sizeof(nv12);
    rgb.imageList[0].width = 2; rgb.imageList[0].height = 2;
    rgb.imageList[0].format = LIDAR_RGB_FMT_NV12;
    rgb.imageList[0].timestamp = imu.stamp;

    for (int i = 0; i < 100 && (received.size() < 6 || transforms.size() < 3); ++i) {
        publisher.publishImu(&imu);
        publisher.publishWiwc(&pose);
        publisher.publishOdometry(&pose, OdometryType::STANDARD, false, false);
        publisher.publishOdometry(&pose, OdometryType::HIGHFREQ, false, false);
        publisher.publishIntensityCloud(&cloud, 0);
        publisher.publishRgb(&rgb);
        rclcpp::spin_some(observer);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    assert(received.size() == 6);
    assert(transforms == std::set<std::string>({prefix + "odom->" + prefix + "imu",
        prefix + "imu->" + prefix + "lidar", prefix + "odom->" + prefix + "camera_0"}));
    std::cout << "PASS frame prefix '" << prefix << "': headers, TF, coordinates, read-only parameter\n";
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    check_prefix("odin1_");
    check_prefix("front_odin_");
    check_prefix("");
    for (const auto& prefix : {"/odin1", "odin-", "a b"}) {
        bool rejected = false;
        try { odin_ros_driver::FrameNames names(prefix); }
        catch (const std::invalid_argument&) { rejected = true; }
        assert(rejected);
    }
    rclcpp::shutdown();
}
