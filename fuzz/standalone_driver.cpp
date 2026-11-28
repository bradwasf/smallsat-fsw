#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "fuzz/seeds.hpp"

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size);

namespace {

using fuzz::Bytes;

class Rng {
public:
    explicit Rng(std::uint64_t seed) : state_(seed * 0x9E3779B97F4A7C15ULL + 1U) {}
    std::uint64_t next() {
        state_ ^= state_ << 13U;
        state_ ^= state_ >> 7U;
        state_ ^= state_ << 17U;
        return state_;
    }
    std::size_t below(std::size_t bound) { return bound == 0 ? 0 : static_cast<std::size_t>(next() % bound); }

private:
    std::uint64_t state_;
};

Bytes mutate(Bytes input, Rng& rng, std::size_t max_len) {
    const std::size_t rounds = 1 + rng.below(4);
    for (std::size_t round = 0; round < rounds; ++round) {
        switch (rng.below(7)) {
            case 0:
                if (!input.empty()) {
                    input[rng.below(input.size())] ^= static_cast<std::uint8_t>(1U << rng.below(8));
                }
                break;
            case 1:
                if (!input.empty()) {
                    static const std::uint8_t kInteresting[] = {0x00, 0x01, 0x7F, 0x80, 0xFE, 0xFF};
                    input[rng.below(input.size())] =
                        rng.below(2) == 0 ? kInteresting[rng.below(6)] : static_cast<std::uint8_t>(rng.next());
                }
                break;
            case 2:
                input.resize(rng.below(input.size() + 1));
                break;
            case 3:
                input.insert(input.begin() + static_cast<std::ptrdiff_t>(rng.below(input.size() + 1)),
                             static_cast<std::uint8_t>(rng.next()));
                break;
            case 4:
                if (!input.empty()) {
                    input.erase(input.begin() + static_cast<std::ptrdiff_t>(rng.below(input.size())));
                }
                break;
            case 5: {
                if (!input.empty()) {
                    const std::size_t from = rng.below(input.size());
                    const std::size_t count = 1 + rng.below(input.size() - from);
                    const Bytes chunk(input.begin() + static_cast<std::ptrdiff_t>(from),
                                      input.begin() + static_cast<std::ptrdiff_t>(from + count));
                    input.insert(input.end(), chunk.begin(), chunk.end());
                }
                break;
            }
            default:
                for (std::size_t i = rng.below(16); i > 0; --i) {
                    input.push_back(static_cast<std::uint8_t>(rng.next()));
                }
                break;
        }
    }
    if (input.size() > max_len) {
        input.resize(max_len);
    }
    return input;
}

}

int main(int argc, char** argv) {
    std::uint64_t iterations = 100000;
    std::uint64_t seed = 1;
    std::size_t max_len = 700;
    std::vector<Bytes> corpus = fuzz::seed_inputs();

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--iterations" && i + 1 < argc) {
            iterations = std::strtoull(argv[++i], nullptr, 10);
        } else if (arg == "--seed" && i + 1 < argc) {
            seed = std::strtoull(argv[++i], nullptr, 10);
        } else if (arg == "--max-len" && i + 1 < argc) {
            max_len = std::strtoull(argv[++i], nullptr, 10);
        } else {
            std::ifstream file{arg, std::ios::binary};
            if (!file) {
                std::fprintf(stderr, "cannot open %s\n", arg.c_str());
                return 2;
            }
            corpus.emplace_back(std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{});
        }
    }

    for (const Bytes& input : corpus) {
        LLVMFuzzerTestOneInput(input.data(), input.size());
    }
    Rng rng{seed};
    for (std::uint64_t i = 0; i < iterations; ++i) {
        Bytes input;
        if (rng.below(4) == 0) {
            input.resize(rng.below(max_len));
            for (std::uint8_t& byte : input) {
                byte = static_cast<std::uint8_t>(rng.next());
            }
        } else {
            input = mutate(corpus[rng.below(corpus.size())], rng, max_len);
            if (rng.below(8) == 0) {
                const Bytes& other = corpus[rng.below(corpus.size())];
                input.insert(input.end(), other.begin(), other.end());
                if (input.size() > max_len) {
                    input.resize(max_len);
                }
            }
        }
        LLVMFuzzerTestOneInput(input.data(), input.size());
    }
    std::printf("%llu inputs (%zu corpus + %llu generated, seed %llu): no crash, no invariant violation\n",
                static_cast<unsigned long long>(corpus.size() + iterations), corpus.size(),
                static_cast<unsigned long long>(iterations), static_cast<unsigned long long>(seed));
    return 0;
}
