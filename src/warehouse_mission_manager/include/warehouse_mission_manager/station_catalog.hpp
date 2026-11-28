#pragma once
#include <map>
#include <regex>
#include <set>
#include <string>
#include <vector>

struct StationPoint {
    double x, y;
};

inline bool validStationName(const std::string& name)
{
    static const std::regex pattern("[A-Za-z][A-Za-z0-9_-]*");
    return name != "HOME" && std::regex_match(name, pattern);
}

// One immutable snapshot, shared by both trees for the lifetime of the server.
struct StationCatalog {
    std::map<std::string, StationPoint> stations;
    std::vector<std::string> route;
    StationPoint home;

    std::set<std::string> names() const
    {
        std::set<std::string> result;
        for (const auto& entry : stations) result.insert(entry.first);
        return result;
    }
};
