#include "mission_report.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>

using namespace std;
namespace fs = std::filesystem;

string saveMissionReport(BT::NodeStatus status,
                         const BT::Blackboard::Ptr& blackboard,
                         const string& folder)
{
    // 从黑板读取两张照片的路径。
    string photo_a, photo_b;
    blackboard->get("photo_A", photo_a);
    blackboard->get("photo_B", photo_b);

    // 每次任务生成一个独立报告文件。
    const auto directory = fs::absolute(folder);
    fs::create_directories(directory);

    const auto id = chrono::system_clock::now().time_since_epoch().count();
    const auto path = directory / ("mission_" + to_string(id) + ".txt");

    ofstream file(path);
    if (!file) throw runtime_error("Cannot open report: " + path.string());

    file << "Tree status: " << BT::toStr(status) << '\n';
    file << "A photo: " << (photo_a.empty() ? "NO_PHOTO" : photo_a) << '\n';
    file << "B photo: " << (photo_b.empty() ? "NO_PHOTO" : photo_b) << '\n';

    file.close();

    if (!file) throw runtime_error("Cannot finish report: " + path.string());

    return path.string();

}

string saveRouteMissionReport(BT::NodeStatus status,
                             const string& task_id,
                             const vector<string>& route,
                             const vector<string>& photos,
                             const string& folder)
{
    if (route.size() != photos.size()) throw invalid_argument("Inspection route/photo count mismatch");
    const auto directory = fs::absolute(folder);
    fs::create_directories(directory);
    const auto id = chrono::system_clock::now().time_since_epoch().count();
    const auto path = directory / ("mission_" + to_string(id) + ".txt");
    ofstream file(path);
    if (!file) throw runtime_error("Cannot open report: " + path.string());

    string photo_a, photo_b;
    for (size_t index = 0; index < route.size(); ++index) {
        if (photos[index].empty()) continue;
        if (route[index] == "A") photo_a = photos[index];
        if (route[index] == "B") photo_b = photos[index];
    }
    file << "Tree status: " << BT::toStr(status) << '\n';
    file << "Task ID: " << task_id << '\n';
    // Preserve these labels for callers of the former A/B result contract.
    file << "A photo: " << (photo_a.empty() ? "NO_PHOTO" : photo_a) << '\n';
    file << "B photo: " << (photo_b.empty() ? "NO_PHOTO" : photo_b) << '\n';
    file << "Visit count: " << route.size() << '\n';
    for (size_t index = 0; index < route.size(); ++index) {
        file << "Visit " << index + 1 << ' ' << route[index] << " photo: "
             << (photos[index].empty() ? "NO_PHOTO" : photos[index]) << '\n';
    }
    file.close();
    if (!file) throw runtime_error("Cannot finish report: " + path.string());
    return path.string();
}
