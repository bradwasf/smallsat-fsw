#pragma once

#include <string>
#include <vector>

namespace sil {

struct Condition {
    std::string signal;
    std::string op;
    std::string value;
    std::string text;
};

struct Action {
    double time_s{0.0};
    bool at_end{false};
    std::vector<std::string> words;
    int line{0};
};

struct WindowExpectation {
    double from_s{0.0};
    double to_s{0.0};
    bool to_end{false};
    Condition condition;
    int line{0};
};

struct Measure {
    std::string name;
    Condition condition;
    double after_s{0.0};
    double hold_s{0.0};
};

struct Stat {
    std::string name;
    double from_s{0.0};
    double to_s{0.0};
    bool to_end{false};
    std::string signal;
};

struct Setting {
    std::string key;
    std::vector<std::string> values;
    int line{0};
};

struct Scenario {
    std::string name;
    std::string description;
    double duration_s{0.0};
    std::vector<Setting> settings;
    std::vector<Action> actions;
    std::vector<WindowExpectation> windows;
    std::vector<Measure> measures;
    std::vector<Stat> stats;
};

Scenario load_scenario(const std::string& path);

}
