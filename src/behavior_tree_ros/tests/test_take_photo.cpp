#include "take_photo.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <opencv2/imgcodecs.hpp>

using namespace std::chrono_literals;
namespace fs = std::filesystem;

namespace {

void require(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

// Only this test's newly created directory is removed on exit.
class TemporaryDirectory
{
public:
    TemporaryDirectory()
    {
        std::string pattern = (fs::temp_directory_path() / "bt-photo-test-XXXXXX").string();
        std::vector<char> buffer(pattern.begin(), pattern.end());
        buffer.push_back('\0');
        const auto result = ::mkdtemp(buffer.data());
        if (!result) throw std::runtime_error("Cannot create test directory");
        path = result;
    }

    ~TemporaryDirectory()
    {
        std::error_code ignored;
        fs::remove_all(path, ignored);
    }

    fs::path path;
};

void runScenario(const std::string& scenario)
{
    TemporaryDirectory temporary;
    auto node = std::make_shared<rclcpp::Node>("take_photo_test");
    auto publisher = node->create_publisher<sensor_msgs::msg::Image>(
        "/intel_realsense_r200_depth/image_raw", rclcpp::SensorDataQoS().keep_last(1));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    BT::BehaviorTreeFactory factory;
    factory.registerBuilder<TakePhoto>("TakePhoto", [node](const std::string& name,
                                                          const BT::NodeConfiguration& config) {
        return std::make_unique<TakePhoto>(name, config, node);
    });
    int return_steps = 0;
    factory.registerSimpleAction("ReturnHome", [&](BT::TreeNode&) {
        ++return_steps;
        return BT::NodeStatus::SUCCESS;
    });

    const auto folder = temporary.path / "photos";
    if (scenario == "invalid_folder") {
        std::ofstream blocker(folder);
        blocker << "This is a file, so it cannot hold photos.";
        require(blocker.good(), "Cannot create test blocker file");
    }

    auto blackboard = BT::Blackboard::create();
    blackboard->set("folder", folder.string());
    blackboard->set("photo", std::string{});
    auto tree = factory.createTreeFromText(R"(
        <root main_tree_to_execute="Test">
            <BehaviorTree ID="Test">
                <Sequence>
                    <TakePhoto folder="{folder}" photo_path="{photo}"/>
                    <ReturnHome/>
                </Sequence>
            </BehaviorTree>
        </root>)", blackboard);

    const auto pump = [&](std::chrono::milliseconds duration) {
        const auto until = std::chrono::steady_clock::now() + duration;
        do {
            executor.spin_some();
            std::this_thread::sleep_for(5ms);
        } while (std::chrono::steady_clock::now() < until);
        executor.spin_some();
    };

    const auto discovery_deadline = std::chrono::steady_clock::now() + 3s;
    while (publisher->get_subscription_count() == 0 &&
           std::chrono::steady_clock::now() < discovery_deadline) {
        pump(20ms);
    }
    require(publisher->get_subscription_count() == 1, "Camera subscriber not discovered");

    const auto publishImage = [&](rclcpp::Time stamp) {
        sensor_msgs::msg::Image image;
        image.header.stamp = stamp;
        image.header.frame_id = "camera";
        image.height = 6;
        image.width = 8;
        image.encoding = "bgr8";
        image.step = image.width * 3;
        image.data.resize(image.height * image.step);
        for (std::size_t pixel = 0; pixel < image.data.size(); pixel += 3) {
            image.data[pixel] = 20;
            image.data[pixel + 1] = 200;
            image.data[pixel + 2] = 30;
        }
        publisher->publish(image);
        pump(100ms);
    };

    const auto requireWaiting = [&] {
        require(tree.tickRoot() == BT::NodeStatus::RUNNING, "Expected to wait for a fresh image");
        require(return_steps == 0, "ReturnHome ran before a photo was saved");
        require(blackboard->get<std::string>("photo").empty(), "Published a path before saving");
        require(!fs::exists(folder), "Created a photo directory before accepting an image");
    };

    if (scenario == "stale") {
        // A frame already received before arrival must not become the inspection photo.
        const auto old_stamp = node->now();
        publishImage(old_stamp);
        requireWaiting();
        publishImage(old_stamp);  // Delayed delivery must not bypass the capture-time check.
        requireWaiting();
        publishImage(node->now() + rclcpp::Duration::from_seconds(5.0));
        requireWaiting();  // A future-dated frame is also not a current observation.
    } else {
        require(tree.tickRoot() == BT::NodeStatus::RUNNING, "Capture did not start asynchronously");
        require(return_steps == 0, "ReturnHome ran at capture start");
    }

    if (scenario == "missing") {
        auto status = BT::NodeStatus::RUNNING;
        const auto deadline = std::chrono::steady_clock::now() + 4s;
        while (status == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < deadline) {
            pump(25ms);
            status = tree.tickRoot();
        }
        require(status == BT::NodeStatus::FAILURE, "Missing camera did not produce bounded failure");
        require(return_steps == 0, "ReturnHome ran after camera timeout");
        require(blackboard->get<std::string>("photo").empty(), "Timeout published a photo path");
        require(!fs::exists(folder), "Timeout unexpectedly created output files");
        return;
    }

    if (scenario == "restart") {
        publishImage(node->now());  // A frame is queued for the capture about to be canceled.
        tree.haltTree();
        require(return_steps == 0, "Halt unexpectedly ran ReturnHome");
        const auto old_stamp = node->now();
        publishImage(old_stamp);  // New frame while idle must also be excluded at restart.
        requireWaiting();
        publishImage(old_stamp);
        requireWaiting();
    }

    publishImage(node->now());
    const auto status = tree.tickRoot();
    if (scenario == "invalid_folder") {
        require(status == BT::NodeStatus::FAILURE, "Saving into a regular file should fail");
        require(return_steps == 0, "ReturnHome ran after saving failed");
        require(blackboard->get<std::string>("photo").empty(), "Save failure published a photo path");
        require(fs::is_regular_file(folder), "Test blocker file was unexpectedly replaced");
        return;
    }

    require(status == BT::NodeStatus::SUCCESS, "Fresh image did not finish the sequence");
    require(return_steps == 1, "ReturnHome must run once after the photo is saved");
    const fs::path saved_path = blackboard->get<std::string>("photo");
    require(saved_path.parent_path() == folder, "Output path escaped its requested folder");
    require(fs::is_regular_file(saved_path), "Blackboard photo path does not exist");
    const auto decoded = cv::imread(saved_path.string());
    require(!decoded.empty() && decoded.cols == 8 && decoded.rows == 6,
            "Saved file is not a decodable photo with the source dimensions");
    const auto pixel = decoded.at<cv::Vec3b>(0, 0);
    require(pixel[1] > 150 && pixel[0] < 70 && pixel[2] < 70,
            "Saved photo did not preserve the published green image");
    require(std::distance(fs::directory_iterator(folder), fs::directory_iterator{}) == 1,
            "One capture created more than one file");
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc != 2) {
        std::cerr << "Usage: test_take_photo <success|missing|stale|invalid_folder|restart>\n";
        return 2;
    }
    const std::string scenario = argv[1];
    if (scenario != "success" && scenario != "missing" && scenario != "stale" &&
        scenario != "invalid_folder" && scenario != "restart") {
        std::cerr << "Unknown scenario: " << scenario << '\n';
        return 2;
    }

    rclcpp::init(argc, argv);
    try {
        runScenario(scenario);
        rclcpp::shutdown();
        std::cout << "PASS: " << scenario << '\n';
        return 0;
    } catch (const std::exception& error) {
        rclcpp::shutdown();
        std::cerr << "FAIL: " << scenario << ": " << error.what() << '\n';
        return 1;
    }
}
