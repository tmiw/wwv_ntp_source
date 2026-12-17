#ifndef WWV_PIPEWIRE_INPUT_H
#define WWV_PIPEWIRE_INPUT_H

#include <chrono>
#include <deque>
#include <optional>
#include <string>
#include <vector>

struct pw_main_loop;
struct pw_stream;

class PipeWireInput
{
public:
    struct Timestamp
    {
        std::chrono::system_clock::time_point realtime;
        std::chrono::steady_clock::time_point monotonic;
    };
    using Deadline = std::optional<std::chrono::steady_clock::time_point>;

    struct Block
    {
        std::vector<unsigned char> pcm;
        std::optional<Timestamp> lastSample;
    };

    ~PipeWireInput();
    PipeWireInput() = default;
    PipeWireInput(const PipeWireInput&) = delete;
    PipeWireInput& operator=(const PipeWireInput&) = delete;

    bool open(const char* source, unsigned rate, bool timing);
    bool read(Block& block, Deadline deadline);
    const std::string& error() const { return errorMessage; }

private:
    void process();

    pw_main_loop* mainLoop = nullptr;
    pw_stream* stream = nullptr;
    unsigned sampleRate = 0;
    bool timestampAudio = false;
    bool initialized = false;
    std::deque<Block> ready;
    std::string errorMessage;
};

#endif
