#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include "fuzz/seeds.hpp"

int main(int argc, char** argv) {
    if (argc != 2) {
        std::fprintf(stderr, "usage: fuzz_make_seeds <directory>\n");
        return 2;
    }
    const std::filesystem::path directory{argv[1]};
    std::filesystem::create_directories(directory);
    std::size_t index = 0;
    for (const fuzz::Bytes& seed : fuzz::seed_inputs()) {
        std::ofstream out{directory / ("seed_" + std::to_string(index++)), std::ios::binary};
        out.write(reinterpret_cast<const char*>(seed.data()), static_cast<std::streamsize>(seed.size()));
    }
    std::printf("wrote %zu seeds to %s\n", index, directory.string().c_str());
    return 0;
}
