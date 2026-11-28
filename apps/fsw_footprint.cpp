#include <cstdio>

#include "fsw/app/flight_software.hpp"

int main() {
    using namespace fsw;
    std::printf("{\n");
    std::printf("  \"FlightSoftware\": %zu,\n", sizeof(app::FlightSoftware));
    std::printf("  \"TelemetryScheduler\": %zu,\n", sizeof(TelemetryScheduler));
    std::printf("  \"EventLog\": %zu,\n", sizeof(EventLog));
    std::printf("  \"CommandSequencer\": %zu,\n", sizeof(CommandSequencer));
    std::printf("  \"AppBus\": %zu,\n", sizeof(app::AppBus));
    std::printf("  \"CyclicExecutive\": %zu,\n", sizeof(CyclicExecutive));
    std::printf("  \"ParamTable\": %zu,\n", sizeof(ParamTable));
    std::printf("  \"Mekf\": %zu,\n", sizeof(gnc::Mekf));
    std::printf("  \"Fdir\": %zu,\n", sizeof(Fdir));
    std::printf("  \"ModeManager\": %zu\n", sizeof(ModeManager));
    std::printf("}\n");
    return 0;
}
