#include "sil/scenario.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>

namespace sil {

namespace {

std::vector<std::string> split(const std::string& line) {
    std::istringstream stream{line};
    std::vector<std::string> words;
    for (std::string word; stream >> word;) {
        if (word[0] == '#') {
            break;
        }
        words.push_back(word);
    }
    return words;
}

std::string join(const std::vector<std::string>& words, std::size_t first) {
    std::string out;
    for (std::size_t i = first; i < words.size(); ++i) {
        out += (i == first ? "" : " ") + words[i];
    }
    return out;
}

[[noreturn]] void fail(const std::string& path, int line, const std::string& message) {
    throw std::runtime_error(path + ":" + std::to_string(line) + ": " + message);
}

double number(const std::string& path, int line, const std::string& word) {
    try {
        std::size_t used = 0;
        const double value = std::stod(word, &used);
        if (used != word.size()) {
            fail(path, line, "not a number: " + word);
        }
        return value;
    } catch (const std::logic_error&) {
        fail(path, line, "not a number: " + word);
    }
}

Condition condition(const std::string& path, int line, const std::vector<std::string>& words, std::size_t first) {
    if (words.size() < first + 3) {
        fail(path, line, "expected <signal> <op> <value>");
    }
    return {words[first], words[first + 1], words[first + 2], join(words, first)};
}

}

Scenario load_scenario(const std::string& path) {
    std::ifstream file{path};
    if (!file) {
        throw std::runtime_error("cannot open scenario " + path);
    }
    Scenario scenario;
    int line_number = 0;
    for (std::string line; std::getline(file, line);) {
        ++line_number;
        const std::vector<std::string> words = split(line);
        if (words.empty()) {
            continue;
        }
        const std::string& keyword = words[0];
        if (keyword == "name") {
            scenario.name = join(words, 1);
        } else if (keyword == "description") {
            scenario.description = join(words, 1);
        } else if (keyword == "duration" && words.size() == 2) {
            scenario.duration_s = number(path, line_number, words[1]);
        } else if (keyword == "set" && words.size() >= 3) {
            scenario.settings.push_back({words[1], {words.begin() + 2, words.end()}, line_number});
        } else if (keyword == "at" && words.size() >= 3) {
            Action action;
            action.at_end = words[1] == "end";
            action.time_s = action.at_end ? 0.0 : number(path, line_number, words[1]);
            action.words.assign(words.begin() + 2, words.end());
            action.line = line_number;
            scenario.actions.push_back(action);
        } else if (keyword == "from" && words.size() >= 8 && words[2] == "to" && words[4] == "expect") {
            WindowExpectation window;
            window.from_s = number(path, line_number, words[1]);
            window.to_end = words[3] == "end";
            window.to_s = window.to_end ? 0.0 : number(path, line_number, words[3]);
            window.condition = condition(path, line_number, words, 5);
            window.line = line_number;
            scenario.windows.push_back(window);
        } else if (keyword == "measure" && words.size() >= 6) {
            Measure measure;
            measure.name = words[1];
            std::size_t next = 2;
            if (words[next] == "after" && words.size() >= next + 6) {
                measure.after_s = number(path, line_number, words[next + 1]);
                next += 2;
            }
            if (words[next] != "first") {
                fail(path, line_number, "expected: measure <name> [after <t>] first <signal> <op> <value> [hold <s>]");
            }
            measure.condition = condition(path, line_number, words, next + 1);
            next += 4;
            if (words.size() == next + 2 && words[next] == "hold") {
                measure.hold_s = number(path, line_number, words[next + 1]);
            } else if (words.size() != next) {
                fail(path, line_number, "expected: measure <name> [after <t>] first <signal> <op> <value> [hold <s>]");
            }
            scenario.measures.push_back(measure);
        } else if (keyword == "stat" && words.size() == 7 && words[2] == "from" && words[4] == "to") {
            Stat stat;
            stat.name = words[1];
            stat.from_s = number(path, line_number, words[3]);
            stat.to_end = words[5] == "end";
            stat.to_s = stat.to_end ? 0.0 : number(path, line_number, words[5]);
            stat.signal = words[6];
            scenario.stats.push_back(stat);
        } else {
            fail(path, line_number, "unrecognised directive: " + line);
        }
    }
    if (scenario.duration_s <= 0.0) {
        throw std::runtime_error(path + ": missing or non-positive duration");
    }
    for (Action& action : scenario.actions) {
        if (action.at_end) {
            action.time_s = scenario.duration_s;
        }
    }
    for (WindowExpectation& window : scenario.windows) {
        if (window.to_end) {
            window.to_s = scenario.duration_s;
        }
    }
    for (Stat& stat : scenario.stats) {
        if (stat.to_end) {
            stat.to_s = scenario.duration_s;
        }
    }
    return scenario;
}

}
