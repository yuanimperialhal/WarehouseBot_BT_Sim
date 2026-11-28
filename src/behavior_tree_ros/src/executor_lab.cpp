#include <atomic>
#include <thread>
#include <chrono>
#include <string>
#include <memory>
#include <rclcpp/rclcpp.hpp>

using namespace std;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("executor_lab");
    const auto mode = node->declare_parameter<std::string>("mode", "single");

    if (mode != "single" && mode != "multi_same" && mode != "multi_split") {
        RCLCPP_ERROR(node->get_logger(), "Unknown mode: %s", mode.c_str());
        rclcpp::shutdown();
        return 1;}

    auto fast_group=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto slow_group=fast_group;

    // 只有这个模式，才把慢回调放进另一个组。
    if (mode == "multi_split") {
        slow_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    }

    // 快回调负责加一，慢回调会读取，所以用原子计数器。
    std::atomic<int> fast_ticks{0};
    
    auto fast_timer = node->create_wall_timer(250ms, [&] {
        const int count = ++fast_ticks;
        RCLCPP_INFO(node->get_logger(), "FAST tick=%d", count);
    }, fast_group);

    rclcpp::TimerBase::SharedPtr slow_timer;

    slow_timer = node->create_wall_timer(800ms, [&] {
        slow_timer->cancel();  // 慢任务只执行一次

        const int before = fast_ticks.load();
        RCLCPP_INFO(node->get_logger(), "SLOW start: working for 2 seconds");

        // 故意模拟耗时操作，用来观察它会不会拖住其他回调。
        std::this_thread::sleep_for(2s);

        const int during = fast_ticks.load() - before;
        RCLCPP_INFO(node->get_logger(), "SLOW end: fast callbacks during wait = %d", during);
    }, slow_group);
    shared_ptr<rclcpp::Executor> executor;
    if (mode == "single") 
        executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
     else 
        executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 2);

    executor->add_node(node);


    thread spin_thread([&executor]() {executor->spin();});
    std::this_thread::sleep_for(5s);  // 让 spin 线程运行一段时间再退出

    executor->cancel();
    spin_thread.join();

    RCLCPP_INFO(node->get_logger(), "Experiment finished");
    rclcpp::shutdown();
    return 0;
}