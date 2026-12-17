#include "pipewire_input.h"

#ifdef WWV_HAVE_PIPEWIRE
#include <cerrno>
#include <climits>
#include <ctime>

#include <pipewire/pipewire.h>
#include <spa/param/audio/format-utils.h>
#include <spa/utils/result.h>
#include <utility>

namespace
{
constexpr auto SAMPLE_BYTES = sizeof(short);

std::optional<PipeWireInput::Timestamp> estimateLastSample(
    pw_stream* stream, unsigned rate)
{
    using namespace std::chrono;
    pw_time timing{};
    if (pw_stream_get_time_n(stream, &timing, sizeof(timing)) < 0 ||
        timing.now <= 0 || !timing.rate.num || !timing.rate.denom)
        return std::nullopt;

    const auto realtime = system_clock::now();
    const auto steadyNow = steady_clock::now();
    timespec monotonic{};
    if (clock_gettime(CLOCK_MONOTONIC, &monotonic) < 0)
        return std::nullopt;
    const auto monotonicNow = seconds{monotonic.tv_sec} + nanoseconds{monotonic.tv_nsec};
    const auto graphDelay = duration<double>{
        double(timing.delay) * timing.rate.num / timing.rate.denom};
    const auto converterDelay = duration<double>{double(timing.buffered) / rate};
    // Use graph time rather than callback arrival. This estimates timing at the
    // edge of PipeWire's graph, where the FLEX client publishes its audio.
    const auto displacement = nanoseconds{timing.now} - monotonicNow
        - duration_cast<nanoseconds>(graphDelay + converterDelay);
    return PipeWireInput::Timestamp{realtime + duration_cast<system_clock::duration>(displacement),
                                    steadyNow + duration_cast<steady_clock::duration>(displacement)};
}
}

PipeWireInput::~PipeWireInput()
{
    if (stream)
        pw_stream_destroy(stream);
    if (mainLoop)
        pw_main_loop_destroy(mainLoop);
    if (initialized)
        pw_deinit();
}

bool PipeWireInput::open(const char* source, unsigned rate, bool timing)
{
    sampleRate = rate;
    timestampAudio = timing;
    pw_init(nullptr, nullptr);
    initialized = true;
    mainLoop = pw_main_loop_new(nullptr);
    if (!mainLoop)
    {
        errorMessage = "Could not create PipeWire main loop.";
        return false;
    }

    static const auto events = [] {
        pw_stream_events callbacks{};
        callbacks.version = PW_VERSION_STREAM_EVENTS;
        callbacks.process = [](void* data) {
            static_cast<PipeWireInput*>(data)->process();
        };
        return callbacks;
    }();
    auto* properties = pw_properties_new(
        PW_KEY_MEDIA_TYPE, "Audio",
        PW_KEY_MEDIA_CATEGORY, "Capture",
        PW_KEY_MEDIA_ROLE, "Measurement",
        PW_KEY_TARGET_OBJECT, source,
        PW_KEY_NODE_LATENCY, "256/48000",
        "node.dont-fallback", "true",
        nullptr);
    if (!properties)
    {
        errorMessage = "Could not allocate PipeWire stream properties.";
        return false;
    }
    stream = pw_stream_new_simple(pw_main_loop_get_loop(mainLoop), "WWV RX",
                                  properties, &events, this);
    if (!stream)
    {
        errorMessage = "Could not create PipeWire capture stream.";
        return false;
    }

    unsigned char buffer[256];
    spa_pod_builder builder = SPA_POD_BUILDER_INIT(buffer, sizeof(buffer));
    spa_audio_info_raw format{};
    format.format = SPA_AUDIO_FORMAT_S16;
    format.rate = rate;
    format.channels = 1;
    format.position[0] = SPA_AUDIO_CHANNEL_MONO;
    const spa_pod* params[] = {spa_format_audio_raw_build(&builder, SPA_PARAM_EnumFormat, &format)};
    const auto flags = pw_stream_flags(PW_STREAM_FLAG_AUTOCONNECT |
        PW_STREAM_FLAG_MAP_BUFFERS | PW_STREAM_FLAG_DONT_RECONNECT);
    const int result = pw_stream_connect(stream, PW_DIRECTION_INPUT, PW_ID_ANY,
                                         flags, params, 1);
    if (result < 0)
    {
        errorMessage = std::string("Could not connect PipeWire capture: ") + spa_strerror(result);
        return false;
    }
    return true;
}

void PipeWireInput::process()
{
    if (!errorMessage.empty())
        return;

    Block block;
    if (timestampAudio)
        block.lastSample = estimateLastSample(stream, sampleRate);
    while (auto* input = pw_stream_dequeue_buffer(stream))
    {
        const auto* buffer = input->buffer;
        if (buffer->n_datas != 1 || !buffer->datas[0].data || !buffer->datas[0].chunk)
        {
            errorMessage = "PipeWire returned an invalid PCM buffer.";
        }
        else
        {
            const auto& data = buffer->datas[0];
            const auto& chunk = *data.chunk;
            const auto* header = static_cast<const spa_meta_header*>(
                spa_buffer_find_meta_data(buffer, SPA_META_Header, sizeof(spa_meta_header)));
            if (chunk.offset > data.maxsize || chunk.size > data.maxsize - chunk.offset ||
                chunk.size % SAMPLE_BYTES || (chunk.flags & SPA_CHUNK_FLAG_CORRUPTED) ||
                (header && (header->flags & (SPA_META_HEADER_FLAG_DISCONT |
                                              SPA_META_HEADER_FLAG_CORRUPTED))))
            {
                errorMessage = "PipeWire capture returned incomplete or discontinuous audio.";
            }
            else if (block.pcm.size() + chunk.size > sampleRate * SAMPLE_BYTES)
            {
                errorMessage = "PipeWire capture fell behind.";
            }
            else
            {
                auto* start = static_cast<const unsigned char*>(data.data) + chunk.offset;
                block.pcm.insert(block.pcm.end(), start, start + chunk.size);
            }
        }
        pw_stream_queue_buffer(stream, input);
        if (!errorMessage.empty())
            return;
    }
    if (!block.pcm.empty())
        ready.push_back(std::move(block));
}

bool PipeWireInput::read(Block& block, Deadline deadline)
{
    using namespace std::chrono;
    auto* loop = pw_main_loop_get_loop(mainLoop);
    while (errorMessage.empty())
    {
        int timeout = -1;
        if (deadline)
        {
            const auto remaining = ceil<milliseconds>(*deadline - steady_clock::now()).count();
            if (remaining <= 0)
                return false;
            timeout = remaining > INT_MAX ? INT_MAX : static_cast<int>(remaining);
        }
        const char* detail = nullptr;
        const auto state = pw_stream_get_state(stream, &detail);
        if (state == PW_STREAM_STATE_ERROR || state == PW_STREAM_STATE_UNCONNECTED)
        {
            errorMessage = std::string("PipeWire capture stopped: ") +
                (detail ? detail : pw_stream_state_as_string(state));
            return false;
        }
        if (!ready.empty())
        {
            block = std::move(ready.front());
            ready.pop_front();
            return true;
        }

        pw_loop_enter(loop);
        const int result = pw_loop_iterate(loop, timeout);
        pw_loop_leave(loop);
        if (result < 0 && result != -EINTR)
            errorMessage = std::string("Waiting for PipeWire audio: ") + spa_strerror(result);
    }
    return false;
}
#else
PipeWireInput::~PipeWireInput() = default;

bool PipeWireInput::open(const char*, unsigned, bool)
{
    errorMessage = "This build has no PipeWire support (libpipewire-0.3 development files required).";
    return false;
}

bool PipeWireInput::read(Block&, Deadline)
{
    return false;
}
#endif
