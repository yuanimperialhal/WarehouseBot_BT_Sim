#include <exception>
#include <iostream>
#include <sstream>
#include "warehouse_mission_manager/task_manager.hpp"

int main(int argc, char** argv)
{
    // argv[1] 就是启动命令中写在程序名后面的账本路径。
    if (argc > 2) {
        std::cerr << "Usage: mission_manager [history_file]\n";
        return 1;
    }

    std::string history_file;
    if (argc == 2) {
        history_file = argv[1];
    }

    try {
        // 把路径交给管理器，管理器才会读取、保存这本账。
        TaskManager manager(5, history_file);

        std::cout
            << "Commands: submit ID FROM TO | status ID | finish ID ok/fail"
            << " | checked | quit\n";

        std::string line;

        while (true) {
            std::cout << "> " << std::flush;
            if (!std::getline(std::cin, line)) {
                break;
            }

            std::istringstream input(line);
            std::string command, id, pickup, dropoff, outcome, extra;

            if (!(input >> command)) {
                continue;
            }

            if (command == "quit") {
                break;
            }

            if (command == "submit") {
                if (!(input >> id >> pickup >> dropoff) || (input >> extra)) {
                    std::cout << "Usage: submit ID FROM TO\n";
                    continue;
                }

                const Reply reply = manager.submit({id, pickup, dropoff});
                std::cout << reply.code << " " << reply.message << '\n';

            } else if (command == "finish") {
                if (!(input >> id >> outcome) || (input >> extra) ||
                    (outcome != "ok" && outcome != "fail")) {
                    std::cout << "Usage: finish ID ok/fail\n";
                    continue;
                }

                const Reply reply = manager.finish(id, outcome == "ok");
                std::cout << reply.code << " " << reply.message << '\n';

            } else if (command == "checked") {
                if (input >> extra) {
                    std::cout << "Usage: checked\n";
                    continue;
                }

                // 命令行中用这个命令模拟人工核对完成。
                const Reply reply = manager.resolveRecovery();
                std::cout << reply.code << " " << reply.message << '\n';

            } else if (command == "status") {
                if (!(input >> id) || (input >> extra)) {
                    std::cout << "Usage: status ID\n";
                    continue;
                }

                std::cout << id << " " << manager.state(id) << '\n';

            } else {
                std::cout << "Unknown command\n";
                continue;
            }

            std::string active = manager.activeTask();
            if (active.empty()) {
                active = "NONE";
            }

            std::cout << "active=" << active
                      << " waiting=" << manager.waitingCount() << '\n';
        }
    } catch (const std::exception& error) {
        // 文件打不开、账本损坏或写入失败时，打印原因后退出。
        std::cerr << "Stopped: " << error.what() << '\n';
        return 1;
    }

    return 0;
}