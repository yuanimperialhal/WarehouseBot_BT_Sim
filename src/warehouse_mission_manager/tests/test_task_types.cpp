#include <cassert>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include "warehouse_mission_manager/task_manager.hpp"

int main()
{
    const auto root = std::filesystem::temp_directory_path() /
        ("bt_task_types_" + std::to_string(getpid()));
    std::filesystem::create_directories(root);
    const auto ledger = (root / "tasks.txt").string();
    {
        TaskManager m(5, ledger);
        assert(m.submit({"T", "A", "B"}).code == "ACCEPTED");
        assert(m.submit({"I", "", "", "inspection"}).code == "ACCEPTED");
        assert(m.activeTask() == "T" && m.waitingCount() == 1);
        assert(m.submit({"T", "", "", "inspection"}).code == "ID_CONFLICT");
        assert(m.submit({"bad", "", "", "unknown"}).code == "INVALID_TASK");
        assert(m.submit({"bad", "A", "B", "inspection"}).code == "INVALID_TASK");
        m.finish("T", true);
        assert(m.activeOrder().type == "inspection");
        m.finish("I", true, "report=\"/tmp/report.txt\" photo_A=\"/tmp/A.jpg\"");
    }
    {
        TaskManager m(5, ledger);
        assert(m.submit({"I", "", "", "inspection"}).code == "EXISTING");
        assert(m.resultMessage("I").find("A.jpg") != std::string::npos);
        assert(m.submit({"I", "A", "B"}).code == "ID_CONFLICT");
    }
    {
        std::ofstream out(ledger);
        out << "BT_TASKS 1 1 0\n\"old\" \"A\" \"B\" \"SUCCEEDED\" \"RETURN_HOME delivered=true\"\n";
    }
    {
        TaskManager m(5, ledger);
        assert(m.submit({"old", "A", "B"}).code == "EXISTING");
        assert(m.resultMessage("old") == "RETURN_HOME delivered=true");
    }
    {
        std::ifstream in(ledger);
        std::string tag; int version; in >> tag >> version;
        assert(version == 2);
    }
    {
        std::ofstream out(ledger);
        out << "BT_TASKS 2 1 0\n\"bad\" \"\" \"\" \"unknown\" \"SUCCEEDED\" \"\"\n";
    }
    bool refused = false;
    try { TaskManager m(5, ledger); } catch (const std::runtime_error&) { refused = true; }
    assert(refused);
    {
        std::ofstream out(ledger);
        out << "BT_TASKS 2 3 0\n"
            << R"("active" "A" "C" "transport" "RUNNING" "")" << '\n'
            << R"("waiting" "C" "A" "transport" "QUEUED" "")" << '\n'
            << R"("done" "C" "A" "transport" "SUCCEEDED" "archived")" << '\n';
    }
    {
        TaskManager m(5, ledger, {"A", "D"});
        assert(m.needsRobotCheck());
        assert(m.resultMessage("done") == "archived");
        assert(m.state("waiting") == "FAILED");
        assert(m.submit({"new", "A", "C"}).code == "INVALID_TASK");
        assert(m.submit({"new", "D", "A"}).code == "ACCEPTED");
        m.resolveRecovery();
        assert(m.activeTask() == "new");
    }
    std::filesystem::remove_all(root);
}
