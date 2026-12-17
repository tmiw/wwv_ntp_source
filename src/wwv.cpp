#include <algorithm>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <climits>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <optional>
#include <string_view>
#include <vector>

#include <poll.h>
#include <unistd.h>
#include <iostream>
#include <iomanip>
#include <cmath>
#include <deque>

#include <q/fx/envelope.hpp>
#include <q/fx/dynamic.hpp>
#include <q/fx/noise_gate.hpp>
#include <q/fx/dc_block.hpp>
#include <q/fx/moving_average.hpp>

#include "filt.h"
#include "pipewire_input.h"

using namespace cycfi::q::literals;

const int SAMPLE_RATE = 8000;
const int NUM_BLOCKS_PER_10_MS = SAMPLE_RATE * 0.01; // number of samples corresponding to a 0 or 1 for the carrier

cycfi::q::fast_ave_envelope_follower follower(2_ms, SAMPLE_RATE);
cycfi::q::noise_gate ng(-32.5_dB);
cycfi::q::dc_block dcBlocker(60_Hz, SAMPLE_RATE);
cycfi::q::moving_average noiseAvg(200_ms, SAMPLE_RATE);

std::deque<char> carriersSeen;
std::deque<double> windowCoeffs;
int phasesRemaining = NUM_BLOCKS_PER_10_MS;
bool lookingForPhase = true;

enum 
{
    WAITING_FOR_BEGINNING, // Haven't seen the reference marker yet
    WAITING_FOR_DATA,      // Data bits in between position markers 
                           // (8 if we came from WAITING_FOR_BEGINNING, 
                           // 9 otherwise).
    WAITING_FOR_POSITION,  // Waiting for position marker
} currentState = WAITING_FOR_BEGINNING;
int dataBitsRemaining = 0;
int positionsRemaining = 0;

//=========================================================
// Predefined vectors indicating the possible "characters"
// WWV/WWVH can send using the 100 Hz subcarrier.
//
// Note: each 1 and 0 below is 10ms, making each row 70-100ms 
// long. 1 indicates the presence of the 100 Hz carrier, 0 
// otherwise. Characters are defined beginning from when 
// the carrier becomes high until when the next one should 
// be present.
//=========================================================
std::deque<char> ReferenceMarker = {
    // 0.770s position identifier (P0)
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1,
    
    // Additional zeros so that the hole below starts at next
    // second exactly (1.000 - 0.030 - 0.770 = 0.200s)
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    
    // 1.030s "hole"
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0,
};

std::deque<char> ReferenceMarkerProcessed;

std::deque<char> PositionMarker = {
    // 0.770s position identifier (P1-P5)
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1,
    
    // 0.230s gap before next character
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0,
};

std::deque<char> PositionMarkerProcessed;

std::deque<char> OneBit = {
    // 0.470s position identifier
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1, 
    
    // 0.530s gap before next character
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0,
};

std::deque<char> OneBitProcessed;

std::deque<char> ZeroBit = {
    // 0.170s position identifier
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    1, 1, 1, 1, 1, 1, 1,
    
    // 0.830s gap before next character
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0,
};

std::deque<char> ZeroBitProcessed;

bool fuzzyMatch(std::deque<char>& one, std::deque<char>& other)
{
    // Returns true if <= 12% of items in both don't match.
    // Note: 12% is from experimentation based on OTA recordings of WWV.
    int maxFailures = std::min(one.size(), other.size()) * 0.12;
    int numFailures = 0;
    
    for (std::deque<char>::iterator i = one.begin(), j = other.begin();
         i != one.end() && j != other.end();
         i++, j++)
     {
         if (*i != *j)
         {
             numFailures++;
             if (numFailures > maxFailures) return false;
         }
     }
     
     return true;
}

void processIncomingSample(short sample, bool alignOnPulse)
{
    auto floatSample = (float)sample / SHRT_MAX;    
    auto followOut = follower(floatSample);
    
    // Adjust moving average. Don't adjust thresholds yet.
    // That will be done whenever we have enough samples to
    // attempt a symbol decode.
    noiseAvg(followOut);
    
    auto gateVal = ng(followOut);
    
    carriersSeen.push_back(gateVal ? 1 : 0);
    
    if (alignOnPulse && carriersSeen.front() == 0)
    {
        // We should match on the first 1 we see to make the 
        // rest of the decode logic work reliably.
        carriersSeen.pop_front();
    }
}

// The R pattern begins at the preceding second's 100 Hz pulse and ends
// immediately before the first data pulse, 1.030 s into the decoded minute.
constexpr auto FIRST_DATA_PULSE = std::chrono::milliseconds(1030);

using AudioTime = std::chrono::system_clock::time_point;

// Temporary --what-if diagnostic for calibrating the R-based minute estimate.
class MinuteToneDetector
{
public:
    void push(short pcm, std::int64_t sample, AudioTime arrival)
    {
        // A 10 ms window contains ten cycles at 1 kHz.
        constexpr int WINDOW = SAMPLE_RATE / 100;
        constexpr double COEFFICIENT = 1.4142135623730951; // 2 cos(pi / 4)
        if (count == 0)
            windowStart = {sample, arrival};

        const double next = pcm + COEFFICIENT * previous - older;
        older = previous;
        previous = next;
        energy += double(pcm) * pcm;
        if (++count != WINDOW)
            return;

        const double power = previous * previous + older * older
            - COEFFICIENT * previous * older;
        const bool tone = energy >= WINDOW * 64 && 2 * power >= 0.25 * WINDOW * energy;
        count = 0;
        previous = older = energy = 0;

        if (tone)
        {
            if (toneWindows++ == 0)
                onset = windowStart;
        }
        else
        {
            // WWV's minute tone lasts 800 ms. Its ordinary ticks last 5 ms.
            if (sawQuiet && toneWindows >= 65 && toneWindows <= 95)
                candidates.push_back(onset);
            toneWindows = 0;
            sawQuiet = true;
        }

        while (!candidates.empty() && sample - candidates.front().sample > 65 * SAMPLE_RATE)
            candidates.pop_front();
    }

    std::optional<AudioTime> findNearReference(std::int64_t reference) const
    {
        std::optional<AudioTime> match;
        for (const auto& candidate : candidates)
        {
            const auto distance = reference - candidate.sample;
            if (distance < 0 || distance > 3 * SAMPLE_RATE)
                continue;
            if (match)
                return std::nullopt;
            match = candidate.arrival;
        }
        return match;
    }

private:
    struct Timestamp
    {
        std::int64_t sample;
        AudioTime arrival;
    };

    Timestamp windowStart{};
    Timestamp onset{};
    std::deque<Timestamp> candidates;
    int count = 0;
    int toneWindows = 0;
    double previous = 0;
    double older = 0;
    double energy = 0;
    bool sawQuiet = false;
};

void printUtcTimestamp(std::chrono::sys_time<std::chrono::milliseconds> timestamp)
{
    const auto seconds = std::chrono::floor<std::chrono::seconds>(timestamp);
    const auto millis = (timestamp - seconds).count();
    const std::time_t time = std::chrono::system_clock::to_time_t(seconds);
    std::tm utc{};
    gmtime_r(&time, &utc);
    std::cout << std::put_time(&utc, "%Y-%m-%d %H:%M:%S") << '.'
              << std::setfill('0') << std::setw(3) << millis << " UTC";
}

using UtcMinute = std::chrono::sys_time<std::chrono::minutes>;

constexpr std::uint64_t bitField(int start, int width)
{
    return ((std::uint64_t{1} << width) - 1) << start;
}

constexpr auto TIME_BITS = bitField(10, 4) | bitField(15, 3)
    | bitField(20, 4) | bitField(25, 2);
constexpr auto DATE_BITS = bitField(4, 4) | bitField(51, 4)
    | bitField(30, 4) | bitField(35, 4) | bitField(40, 2);

struct PartialFrame
{
    std::int64_t referenceSample;
    std::uint64_t known = 0;
    std::uint64_t ones = 0;
};

PartialFrame captureBits(const std::deque<char>& symbols, std::int64_t referenceSample)
{
    PartialFrame frame{referenceSample};
    for (size_t i = 0; i < symbols.size(); ++i)
    {
        const auto bit = std::uint64_t{1} << i;
        if (symbols[i] == '0' || symbols[i] == '1')
            frame.known |= bit;
        if (symbols[i] == '1')
            frame.ones |= bit;
    }
    frame.known &= TIME_BITS | DATE_BITS;
    return frame;
}

std::optional<UtcMinute> decodeTimeCode(const std::deque<char>& timeCodeSeen,
                                       const PartialFrame& frame)
{
    using namespace std::chrono;
    if (frame.known != (TIME_BITS | DATE_BITS))
        return std::nullopt;

    auto digit = [&](int start, int bits) {
        int value = 0;
        for (int i = 0; i < bits; ++i)
            if (timeCodeSeen[start + i] == '1')
                value += 1 << i;
        return value;
    };

    const int yearOnes = digit(4, 4);
    const int yearTens = digit(51, 4);
    const int dayOnes = digit(30, 4);
    const int dayTens = digit(35, 4);
    const int hourOnes = digit(20, 4);
    const int minuteOnes = digit(10, 4);
    if (yearOnes > 9 || yearTens > 9 || dayOnes > 9 || dayTens > 9 ||
        hourOnes > 9 || minuteOnes > 9)
        return std::nullopt;

    const int year = 2000 + yearOnes + 10 * yearTens;
    const int days = dayOnes + 10 * dayTens + 100 * digit(40, 2);
    const int hours = hourOnes + 10 * digit(25, 2);
    const int minutes = minuteOnes + 10 * digit(15, 3);
    const int daysInYear = std::chrono::year{year}.is_leap() ? 366 : 365;
    if (days < 1 || days > daysInYear || hours > 23 || minutes > 59)
        return std::nullopt;

    return sys_days{std::chrono::year{year}/January/1}
        + std::chrono::days(days - 1)
        + std::chrono::hours(hours) + std::chrono::minutes(minutes);
}

std::uint64_t encodeTime(int minuteOfDay)
{
    const int hour = minuteOfDay / 60;
    const int minute = minuteOfDay % 60;
    return (std::uint64_t(hour / 10) << 25) | (std::uint64_t(hour % 10) << 20)
        | (std::uint64_t(minute / 10) << 15) | (std::uint64_t(minute % 10) << 10);
}

std::uint64_t encodeDate(std::chrono::sys_days date)
{
    using namespace std::chrono;
    const auto year = year_month_day{date}.year();
    const int yearDigits = int(year) % 100;
    const int dayOfYear = (date - sys_days{year/January/1}).count() + 1;
    return (std::uint64_t(yearDigits / 10) << 51) | (std::uint64_t(yearDigits % 10) << 4)
        | (std::uint64_t(dayOfYear / 100) << 40)
        | (std::uint64_t(dayOfYear / 10 % 10) << 35)
        | (std::uint64_t(dayOfYear % 10) << 30);
}

std::optional<UtcMinute> combineFrames(const std::vector<PartialFrame>& frames)
{
    using namespace std::chrono;
    constexpr int MINUTES_PER_DAY = 24 * 60;
    constexpr int SAMPLES_PER_MINUTE = SAMPLE_RATE * 60;
    // Require observations across both the time and date fields before searching.
    std::uint64_t observed = 0;
    for (const auto& frame : frames)
        observed |= frame.known;
    if (frames.size() < 2 || !(observed & TIME_BITS) || !(observed & DATE_BITS))
        return std::nullopt;

    std::vector<int> minuteAges;
    for (const auto& frame : frames)
    {
        const auto samples = frames.back().referenceSample - frame.referenceSample;
        minuteAges.push_back((samples + SAMPLES_PER_MINUTE / 2) / SAMPLES_PER_MINUTE);
    }

    // For each candidate minute of day, test the time bits first. Date constraints
    // only change when a fragment crosses midnight as the candidate minute advances.
    std::optional<UtcMinute> match;
    std::vector<int> dayAges(frames.size());
    std::vector<int> previousDayAges;
    std::vector<sys_days> matchingDates;
    for (int minute = 0; minute < MINUTES_PER_DAY; ++minute)
    {
        bool timeMatches = true;
        for (size_t i = 0; i < frames.size(); ++i)
        {
            const int earlierMinute = minute - minuteAges[i];
            dayAges[i] = earlierMinute < 0;
            const auto expected = encodeTime(earlierMinute + dayAges[i] * MINUTES_PER_DAY);
            if ((expected ^ frames[i].ones) & frames[i].known & TIME_BITS)
            {
                timeMatches = false;
                break;
            }
        }
        if (!timeMatches)
            continue;

        if (dayAges != previousDayAges)
        {
            previousDayAges = dayAges;
            matchingDates.clear();
            for (auto date = sys_days{year{2000}/January/1};
                 date < sys_days{year{2100}/January/1}; date += days{1})
            {
                bool dateMatches = true;
                for (size_t i = 0; i < frames.size(); ++i)
                {
                    const auto earlierDate = date - days{dayAges[i]};
                    if (earlierDate < sys_days{year{2000}/January/1} ||
                        ((encodeDate(earlierDate) ^ frames[i].ones) &
                         frames[i].known & DATE_BITS))
                    {
                        dateMatches = false;
                        break;
                    }
                }
                if (dateMatches)
                    matchingDates.push_back(date);
                if (matchingDates.size() == 2)
                    return std::nullopt;
            }
        }

        if (!matchingDates.empty())
        {
            if (match)
                return std::nullopt;
            match = matchingDates.front() + minutes{minute};
        }
    }
    return match;
}

void printTimeCode(UtcMinute wwvMinute,
                   std::optional<std::chrono::system_clock::time_point> localMarker)
{
    using namespace std::chrono;
    const auto day = floor<days>(wwvMinute);
    const auto year = year_month_day{day}.year();
    const auto dayOfYear = (day - sys_days{year/January/1}).count() + 1;
    const hh_mm_ss time{wwvMinute - day};
    std::cout << "Date: Day " << dayOfYear << " of year " << int(year) << std::endl;
    std::cout << "Time (UTC): " << time.hours().count() << ":" << std::setfill('0')
              << std::setw(2) << time.minutes().count() << std::endl;
    if (localMarker)
    {
        const auto estimatedMarker = round<milliseconds>(*localMarker);
        const auto offset = duration<double>(wwvMinute - estimatedMarker).count();

        std::cout << "WWV frame start: ";
        printUtcTimestamp(wwvMinute);
        std::cout << "\nEstimated local clock at marker: ";
        printUtcTimestamp(estimatedMarker);
        std::cout << "\nRaw WWV minus local: " << std::showpos << std::fixed
                  << std::setprecision(3) << offset << " s"
                  << std::noshowpos << std::defaultfloat << std::setprecision(6)
                  << std::endl;
    }
}

void processMarkers(std::deque<char>& orig, std::deque<char>& processed)
{
    // Converts 10ms blocks into 1ms blocks.
    for (auto& item : orig)
    {
        for (int index = 0; index < NUM_BLOCKS_PER_10_MS; index++)
        {
            processed.push_back(item);
        }
    }
}

bool applyWwvTime(UtcMinute minute, std::chrono::steady_clock::time_point marker, bool preview)
{
    using namespace std::chrono;
    const auto target = minute + (steady_clock::now() - marker);
    if (preview)
    {
        std::cout << "Would set system clock to ";
        printUtcTimestamp(round<milliseconds>(target));
        std::cout << std::endl;
        return bool(std::cout);
    }

    const auto seconds = floor<std::chrono::seconds>(target);
    const timespec clockTime{static_cast<std::time_t>(seconds.time_since_epoch().count()),
                             static_cast<long>(duration_cast<nanoseconds>(target - seconds).count())};
    if (clock_settime(CLOCK_REALTIME, &clockTime) == -1)
    {
        std::perror("Setting system clock");
        return false;
    }

    std::cout << "Set system clock to ";
    printUtcTimestamp(round<milliseconds>(target));
    std::cout << std::endl;
    return true;
}

int main(int argc, char* argv[])
{
    using Clock = std::chrono::steady_clock;
    bool whatIf = false;
    bool setClock = false;
    bool fadeRecovery = false;
    bool combinePartials = false;
    const char* pipewireSource = nullptr;
    int timeoutSeconds = 0;
    const auto usageError = [] {
        std::cerr << "Usage: wwv [--timeout SECONDS] [--what-if] [--fade-recovery] [--combine-partials] [--pipewire SOURCE] [--set-clock]\n";
        return 1;
    };
    for (int i = 1; i < argc; ++i)
    {
        const std::string_view option(argv[i]);
        if (option == "--what-if" && !whatIf)
        {
            whatIf = true;
        }
        else if (option == "--set-clock" && !setClock)
        {
            setClock = true;
        }
        else if (option == "--fade-recovery" && !fadeRecovery)
        {
            fadeRecovery = true;
        }
        else if (option == "--combine-partials" && !combinePartials)
        {
            combinePartials = true;
        }
        else if (option == "--pipewire" && !pipewireSource && i + 1 < argc)
        {
            const std::string_view source(argv[++i]);
            if (source.empty() || source.starts_with('-') || source == "0")
                return usageError();
            pipewireSource = argv[i];
        }
        else if (option == "--timeout" && timeoutSeconds == 0 && i + 1 < argc)
        {
            const std::string_view value(argv[++i]);
            const auto end = value.data() + value.size();
            const auto result = std::from_chars(value.data(), end, timeoutSeconds);
            if (result.ec != std::errc{} || result.ptr != end || timeoutSeconds <= 0)
                return usageError();
        }
        else
        {
            return usageError();
        }
    }
    const bool timed = timeoutSeconds > 0;
    const bool trackTiming = whatIf || setClock;
    // Report a closed output pipe as an I/O error.
    if (std::signal(SIGPIPE, SIG_IGN) == SIG_ERR)
    {
        std::perror("Configuring output error handling");
        return 1;
    }

    const auto deadline = Clock::now() + std::chrono::seconds(timeoutSeconds);
    bool decoded = false;
    bool clockUpdateOk = true;

    short sampleShort = 0;
    std::deque<char> timeCodeSeen;
    
    cycfi::q::fast_rms_envelope_follower_db follower(1_s, SAMPLE_RATE);
    cycfi::q::moving_average volAvg(1_s, SAMPLE_RATE);

    processMarkers(ReferenceMarker, ReferenceMarkerProcessed);
    processMarkers(PositionMarker, PositionMarkerProcessed);
    processMarkers(OneBit, OneBitProcessed);
    processMarkers(ZeroBit, ZeroBitProcessed);
    
    Filter filt(BPF, 255, SAMPLE_RATE, 75, 150);
    if (filt.get_error_flag() != 0)
    {
        std::cerr << "Filter error: " << filt.get_error_flag() << std::endl;
        return 1;
    }

    PipeWireInput pipewire;
    PipeWireInput::Block captureBlock;
    if (pipewireSource && !pipewire.open(pipewireSource, SAMPLE_RATE, trackTiming))
    {
        std::cerr << pipewire.error() << '\n';
        return 1;
    }

    unsigned char stdinInput[4096];
    const unsigned char* input = stdinInput;
    size_t offset = 0;
    size_t end = 0;
    std::optional<PipeWireInput::Timestamp> blockLastSample;
    constexpr auto samplePeriod = std::chrono::microseconds(1000000 / SAMPLE_RATE);
    std::optional<AudioTime> localMarker;
    std::optional<Clock::time_point> monotonicMarker;
    MinuteToneDetector minuteTone;
    std::int64_t sampleIndex = 0;
    std::int64_t referenceSample = 0;
    std::vector<PartialFrame> partialFrames;
    auto finishFrame = [&](bool complete) {
        const auto frame = captureBits(timeCodeSeen, referenceSample);
        // A frame containing erasures needs an observed position marker to
        // confirm the fixed one-second slots still match the received signal.
        const bool aligned = !fadeRecovery ||
            std::find(timeCodeSeen.begin(), timeCodeSeen.end(), 'P') != timeCodeSeen.end();
        auto utc = complete && aligned ? decodeTimeCode(timeCodeSeen, frame) : std::nullopt;
        bool reconstructed = false;
        if (!utc && combinePartials && frame.known &&
            (!fadeRecovery || aligned || timeCodeSeen.size() <= 9))
        {
            // Compare against the last R and keep at most the last hour of audio.
            // Allow modest phase error at R while requiring a whole-minute spacing.
            constexpr auto samplesPerMinute = SAMPLE_RATE * 60;
            if (!partialFrames.empty())
            {
                const auto gap = referenceSample - partialFrames.back().referenceSample;
                const auto minutes = (gap + samplesPerMinute / 2) / samplesPerMinute;
                if (minutes == 0 || std::abs(gap - minutes * samplesPerMinute) > SAMPLE_RATE / 4)
                    partialFrames.clear();
            }
            std::erase_if(partialFrames, [&](const PartialFrame& earlier) {
                const auto gap = referenceSample - earlier.referenceSample;
                const auto minutes = (gap + samplesPerMinute / 2) / samplesPerMinute;
                return minutes >= 60 ||
                    std::abs(gap - minutes * samplesPerMinute) > SAMPLE_RATE / 4;
            });
            partialFrames.push_back(frame);
            utc = combineFrames(partialFrames);
            reconstructed = utc.has_value();
        }

        timeCodeSeen.clear();
        if (!utc || (timed && Clock::now() >= deadline))
            return false;

        if (setClock && !monotonicMarker)
        {
            std::cerr << "WWV minute has no capture timestamp.\n";
            return false;
        }
        if (reconstructed)
            std::cout << "Recovered UTC from partial WWV frames." << std::endl;
        printTimeCode(*utc, whatIf ? localMarker : std::nullopt);
        if (whatIf)
        {
            if (const auto onset = minuteTone.findNearReference(referenceSample))
            {
                std::cout << "WWV minute tone start (local clock): ";
                printUtcTimestamp(std::chrono::round<std::chrono::milliseconds>(*onset));
                std::cout << std::endl;
            }
        }
        if (setClock)
            clockUpdateOk = bool(std::cout) && applyWwvTime(*utc, *monotonicMarker, whatIf);
        partialFrames.clear();
        return true;
    };
    while (true)
    {
        if (end - offset < sizeof(sampleShort))
        {
            if (pipewireSource)
            {
                if (!pipewire.read(captureBlock, timed ? PipeWireInput::Deadline{deadline}
                                                       : std::nullopt))
                {
                    if (!pipewire.error().empty())
                    {
                        std::cerr << pipewire.error() << '\n';
                        return 1;
                    }
                    break;
                }
                input = captureBlock.pcm.data();
                offset = 0;
                end = captureBlock.pcm.size();
                blockLastSample = captureBlock.lastSample;
            }
            else
            {
                // Preserve a partial sample if a pipe returned an odd byte count.
                const size_t remaining = end - offset;
                std::memmove(stdinInput, stdinInput + offset, remaining);
                offset = 0;
                end = remaining;

                if (timed)
                {
                    const auto left = deadline - Clock::now();
                    if (left <= Clock::duration::zero())
                        break;
                    const auto millis = std::chrono::ceil<std::chrono::milliseconds>(left);
                    pollfd ready{STDIN_FILENO, POLLIN, 0};
                    const int result = poll(&ready, 1, millis.count() > INT_MAX
                        ? INT_MAX : static_cast<int>(millis.count()));
                    if (result == 0 || (result < 0 && errno == EINTR))
                        continue;
                    if (result < 0)
                    {
                        std::perror("Waiting for audio input");
                        return 1;
                    }
                }

                const ssize_t count = read(STDIN_FILENO, stdinInput + end, sizeof(stdinInput) - end);
                if (count < 0)
                {
                    if (errno == EINTR)
                        continue;
                    std::perror("Reading audio input");
                    return 1;
                }
                if (count == 0)
                {
                    if (remaining != 0)
                    {
                        std::cerr << "Audio input ended with an incomplete sample.\n";
                        return 1;
                    }
                    break;
                }
                if (trackTiming)
                    blockLastSample = PipeWireInput::Timestamp{
                        std::chrono::system_clock::now(), Clock::now()};
                end += count;
                if (end < sizeof(sampleShort))
                    continue;
            }
        }

        std::memcpy(&sampleShort, input + offset, sizeof(sampleShort));
        offset += sizeof(sampleShort);
        const auto samplesAfter = (end - offset) / sizeof(sampleShort);
        const auto timeBeforeBlockEnd = samplePeriod * static_cast<long>(samplesAfter);
        if (whatIf && blockLastSample)
            minuteTone.push(sampleShort, sampleIndex + 1,
                            blockLastSample->realtime - timeBeforeBlockEnd);
        // Block DC and amplify signal so that the decoder can pick it up.
        float blockedAudio = dcBlocker((double)sampleShort / SHRT_MAX);
        
        sampleShort = (short)filt.do_sample(blockedAudio * SHRT_MAX);
        
        auto followedEnv = follower((double)sampleShort / SHRT_MAX);
        auto dbRequiredtoAdd = -6_dB + -followedEnv;
        auto multiplier = cycfi::q::lin_double(dbRequiredtoAdd);

        sampleShort *= multiplier;
        
        ++sampleIndex;
        const bool fixedSlots = fadeRecovery || combinePartials;
        processIncomingSample(sampleShort, !fixedSlots || currentState == WAITING_FOR_BEGINNING);
        
        bool adjustNoiseGate = false;
        
        switch (currentState)
        {
            case WAITING_FOR_BEGINNING:
                if (carriersSeen.size() == ReferenceMarkerProcessed.size())
                {
                    adjustNoiseGate = true;
                    
                    int numCarriersToPop = 0;
                    if (fuzzyMatch(carriersSeen, ReferenceMarkerProcessed))
                    {
                        referenceSample = sampleIndex;
                        localMarker.reset();
                        monotonicMarker.reset();
                        if (blockLastSample)
                        {
                            const auto markerAge = timeBeforeBlockEnd + FIRST_DATA_PULSE - samplePeriod;
                            localMarker = blockLastSample->realtime - markerAge;
                            monotonicMarker = blockLastSample->monotonic - markerAge;
                        }
                        // Seen reference marker, now listen for first data bits
                        dataBitsRemaining = 8;
                        positionsRemaining = 5; // Expecting five more position bits
                        currentState = WAITING_FOR_DATA;
                    
                        std::cout << std::endl;
                        timeCodeSeen.push_back('R');
                        std::cout << "R";
                        
                        // Since we're sync'd up with the radio now, we can shortcut the
                        // rest of the matching.
                        numCarriersToPop = carriersSeen.size();
                        lookingForPhase = false;
                    }
                    else if (lookingForPhase && (
                        fuzzyMatch(carriersSeen, OneBitProcessed) || 
                        fuzzyMatch(carriersSeen, ZeroBitProcessed) ||
                        fuzzyMatch(carriersSeen, ReferenceMarkerProcessed)))
                    {
                        // Another way we can shortcut the phase search is finding 1, 0 or P.
                        // However, we still need to find R to start being able to read the time.
                        std::cout << "Locked onto WWV signal" << std::endl;
                        numCarriersToPop = OneBitProcessed.size();
                        lookingForPhase = false;
                    }
                    else
                    {
                        // The channel was too noisy to receive the reference marker
                        // (or we started listening in the middle of a time code).
                        // Only pop the beginning of the list in case of the latter.
                        carriersSeen.pop_front();
                    }
                    
                    if (!lookingForPhase)
                    {
                        for (int i = 0; i < numCarriersToPop; i++)
                        {
                            carriersSeen.pop_front();
                        }
                    }
                }
                break;
            case WAITING_FOR_DATA:
            case WAITING_FOR_POSITION:
                if (carriersSeen.size() == OneBitProcessed.size())
                {
                    adjustNoiseGate = true;
                    const bool position = currentState == WAITING_FOR_POSITION;
                    char symbol = '?';
                    if (position)
                    {
                        if (fuzzyMatch(carriersSeen, PositionMarkerProcessed))
                            symbol = 'P';
                    }
                    else if (fuzzyMatch(carriersSeen, OneBitProcessed))
                        symbol = '1';
                    else if (fuzzyMatch(carriersSeen, ZeroBitProcessed))
                        symbol = '0';

                    if (symbol == '?' && !fadeRecovery)
                    {
                        std::cout << std::endl << "lost sync during "
                                  << (position ? "position" : "data")
                                  << " wait" << std::endl;
                        if (finishFrame(false))
                        {
                            if (!std::cout || timed || setClock)
                                return std::cout && clockUpdateOk ? 0 : 1;
                            decoded = true;
                        }
                        currentState = WAITING_FOR_BEGINNING;
                        lookingForPhase = !position;
                    }
                    else
                    {
                        timeCodeSeen.push_back(symbol);
                        std::cout << symbol;
                        if (position)
                        {
                            // A matching marker confirms alignment at this slot.
                            dataBitsRemaining = 9;
                            positionsRemaining--;
                            currentState = WAITING_FOR_DATA;
                        }
                        else if (--dataBitsRemaining == 0)
                        {
                            if (positionsRemaining == 0)
                            {
                                std::cout << std::endl;
                                if (finishFrame(true))
                                {
                                    if (!std::cout || timed || setClock)
                                        return std::cout && clockUpdateOk ? 0 : 1;
                                    decoded = true;
                                }
                                else
                                    std::cerr << "Incomplete or invalid WWV date or time.\n";
                                currentState = WAITING_FOR_BEGINNING;
                            }
                            else
                                currentState = WAITING_FOR_POSITION;
                        }
                    }
                    carriersSeen.clear();
                }
                break;
        };
        
        if (adjustNoiseGate)
        {
            // Adjust noise gate threshold for next go-around.
            auto noiseLevelDB = cycfi::q::lin_to_db(noiseAvg());
            ng.release_threshold(noiseLevelDB);
        }
        
        if (std::fflush(stdout) == EOF)
            return 1;
    }
    
    if (combinePartials && !timeCodeSeen.empty() && (!timed || Clock::now() < deadline))
    {
        std::cout << std::endl;
        if (finishFrame(false))
        {
            if (!std::cout || !clockUpdateOk)
                return 1;
            decoded = true;
        }
    }

    if (!decoded)
    {
        std::cerr << (timed && Clock::now() >= deadline
            ? "Timed out waiting for a valid WWV frame.\n"
            : "Audio input ended before a valid WWV frame was decoded.\n");
    }
    return decoded ? 0 : 1;
}
