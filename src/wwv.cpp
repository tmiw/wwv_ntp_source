#include <cerrno>
#include <charconv>
#include <chrono>
#include <climits>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <optional>
#include <string_view>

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

void processIncomingSample(short sample)
{
    auto floatSample = (float)sample / SHRT_MAX;    
    auto followOut = follower(floatSample);
    
    // Adjust moving average. Don't adjust thresholds yet.
    // That will be done whenever we have enough samples to
    // attempt a symbol decode.
    noiseAvg(followOut);
    
    auto gateVal = ng(followOut);
    
    carriersSeen.push_back(gateVal ? 1 : 0);
    
    if (carriersSeen[0] == 0)
    {
        // We should match on the first 1 we see to make the 
        // rest of the decode logic work reliably.
        carriersSeen.pop_front();
    }
}

// The R pattern begins at the preceding second's 100 Hz pulse and ends
// immediately before the first data pulse, 1.030 s into the decoded minute.
constexpr auto FIRST_DATA_PULSE = std::chrono::milliseconds(1030);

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

bool printTimeCode(
    const std::deque<char>& timeCodeSeen,
    std::optional<std::chrono::system_clock::time_point> localMarker)
{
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
        return false;

    const int year = 2000 + yearOnes + 10 * yearTens;
    const int days = dayOnes + 10 * dayTens + 100 * digit(40, 2);
    const int hours = hourOnes + 10 * digit(25, 2);
    const int minutes = minuteOnes + 10 * digit(15, 3);
    const int daysInYear = std::chrono::year{year}.is_leap() ? 366 : 365;
    if (days < 1 || days > daysInYear || hours > 23 || minutes > 59)
        return false;

    std::cout << "Date: Day " << days << " of year " << year << std::endl;
    std::cout << "Time (UTC): " << hours << ":" << std::setfill('0')
              << std::setw(2) << minutes << std::endl;
    if (localMarker)
    {
        using namespace std::chrono;
        const auto wwvMinute = sys_days{std::chrono::year{year}/January/1}
            + std::chrono::days(days - 1)
            + std::chrono::hours(hours) + std::chrono::minutes(minutes);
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
    return true;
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

int main(int argc, char* argv[])
{
    using Clock = std::chrono::steady_clock;
    bool whatIf = false;
    int timeoutSeconds = 0;
    const auto usageError = [] {
        std::cerr << "Usage: wwv [--timeout SECONDS] [--what-if]\n";
        return 1;
    };
    for (int i = 1; i < argc; ++i)
    {
        const std::string_view option(argv[i]);
        if (option == "--what-if" && !whatIf)
        {
            whatIf = true;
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
    // Report a closed output pipe as an I/O error.
    if (std::signal(SIGPIPE, SIG_IGN) == SIG_ERR)
    {
        std::perror("Configuring output error handling");
        return 1;
    }

    const auto deadline = Clock::now() + std::chrono::seconds(timeoutSeconds);
    bool decoded = false;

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

    unsigned char input[4096];
    size_t offset = 0;
    size_t end = 0;
    std::chrono::system_clock::time_point blockReadTime;
    std::optional<std::chrono::system_clock::time_point> localMarker;
    while (true)
    {
        if (end - offset < sizeof(sampleShort))
        {
            // Preserve a partial sample if a pipe returned an odd byte count.
            const size_t remaining = end - offset;
            std::memmove(input, input + offset, remaining);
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

            const ssize_t count = read(STDIN_FILENO, input + end, sizeof(input) - end);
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
            if (whatIf)
                blockReadTime = std::chrono::system_clock::now();
            end += count;
            if (end < sizeof(sampleShort))
                continue;
        }

        std::memcpy(&sampleShort, input + offset, sizeof(sampleShort));
        offset += sizeof(sampleShort);
        // Block DC and amplify signal so that the decoder can pick it up.
        float blockedAudio = dcBlocker((double)sampleShort / SHRT_MAX);
        
        sampleShort = (short)filt.do_sample(blockedAudio * SHRT_MAX);
        
        auto followedEnv = follower((double)sampleShort / SHRT_MAX);
        auto dbRequiredtoAdd = -6_dB + -followedEnv;
        auto multiplier = cycfi::q::lin_double(dbRequiredtoAdd);

        sampleShort *= multiplier;
        
        processIncomingSample(sampleShort);
        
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
                        if (whatIf)
                        {
                            // Estimate the time of the sample just after R.
                            // Stdin supplies no hardware capture timestamps.
                            constexpr auto samplePeriod = std::chrono::microseconds(
                                1000000 / SAMPLE_RATE);
                            const auto samplesAfter = (end - offset) / sizeof(sampleShort);
                            localMarker = blockReadTime
                                - samplePeriod * static_cast<long>(samplesAfter)
                                + samplePeriod - FIRST_DATA_PULSE;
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
                if (carriersSeen.size() == OneBitProcessed.size()) // ZeroBit is the same size, or should be anyway
                {
                    adjustNoiseGate = true;
                    
                    bool found = false;
                    if (fuzzyMatch(carriersSeen, OneBitProcessed))
                    {
                        timeCodeSeen.push_back('1');
                        std::cout << "1";
                        found = true;
                    }
                    else if (fuzzyMatch(carriersSeen, ZeroBitProcessed))
                    {
                        timeCodeSeen.push_back('0');
                        std::cout << "0";
                        found = true;
                    }
                    
                    if (found)
                    {
                        dataBitsRemaining--;
                        if (dataBitsRemaining == 0)
                        {
                            if (positionsRemaining == 0)
                            {
                                // We should have a full timecode now, print it out for now
                                // TBD: do other things with it (e.g. generate Unix timestamp, inject into chrony)
                                std::cout << std::endl;
                                if (timed && Clock::now() >= deadline)
                                {
                                    std::cerr << "Timed out waiting for a valid WWV frame.\n";
                                    return 1;
                                }
                                if (printTimeCode(timeCodeSeen, localMarker))
                                {
                                    if (!std::cout)
                                        return 1;
                                    if (timed)
                                        return 0;
                                    decoded = true;
                                }
                                else
                                    std::cerr << "Invalid WWV date or time.\n";
                                timeCodeSeen.clear();
                                
                                currentState = WAITING_FOR_BEGINNING;
                            }
                            else
                            {
                                // We need to see another position marker now
                                currentState = WAITING_FOR_POSITION;
                            }
                        }
                    }
                    else
                    {
                        // We lost the WWV signal, so wait for another reference marker
                        currentState = WAITING_FOR_BEGINNING;
                        std::cout << std::endl << "lost sync during data wait" << std::endl;
                        lookingForPhase = true;
                        /*
                        std::cout << "Expected (0): ";
                        for (auto& x : ZeroBitProcessed)
                        {
                            std::cout << (x ? "1" : "0");
                        }
                        std::cout << std::endl;
                        std::cout << "Expected (1): ";
                        for (auto& x : OneBitProcessed)
                        {
                            std::cout << (x ? "1" : "0");
                        }
                        std::cout << std::endl;
                        std::cout << "Actual:       ";
                        for (auto& x : carriersSeen)
                        {
                            std::cout << (x ? "1" : "0");
                        }
                        std::cout << std::endl;
                        std::cout << "file idnex " << ftell(stdin) << std::endl;
                        */
                        timeCodeSeen.clear();
                    }
                    
                    carriersSeen.clear();
                }
                break;
            case WAITING_FOR_POSITION:
                if (carriersSeen.size() == PositionMarkerProcessed.size())
                {
                    adjustNoiseGate = true;
                    
                    if (fuzzyMatch(carriersSeen, PositionMarkerProcessed))
                    {
                        dataBitsRemaining = 9;
                        positionsRemaining--;
                        currentState = WAITING_FOR_DATA;
                
                        timeCodeSeen.push_back('P');
                        std::cout << "P";
                    }
                    else
                    {
                        // We lost the WWV signal, so wait for another reference marker
                        std::cout << std::endl << "lost sync during position wait" << std::endl;
                        currentState = WAITING_FOR_BEGINNING;
                        timeCodeSeen.clear();
                        
                        lookingForPhase = false;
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
    
    if (!decoded)
    {
        std::cerr << (timed && Clock::now() >= deadline
            ? "Timed out waiting for a valid WWV frame.\n"
            : "Audio input ended before a valid WWV frame was decoded.\n");
    }
    return decoded ? 0 : 1;
}
