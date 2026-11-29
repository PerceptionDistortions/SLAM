#pragma once

// RUN TELEMETRY FOR OFFLINE ANALYSIS (SLAM SENTINEL)
//
// Writes, into one output directory per run:
//   frames.jsonl              one JSON object per processed frame (counts, phase timings, status)
//   trajectory_frontend.tum   frontend pose per frame   (TUM: t tx ty tz qx qy qz qw)
//   trajectory_estimator.tum  estimator pose per frame  (TUM)
//
// Disabled unless Telemetry::instance().open(dir) is called, so default runs are unaffected.
// Process-wide like a logger: one instance, opened in main(). Not part of the SLAM data flow.

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace telemetry
{

enum class PoseStream
{
    Frontend,
    Estimator
};

class Telemetry
{
public:
    static Telemetry& instance()
    {
        static Telemetry telemetry;
        return telemetry;
    }

    bool open(const std::string& outputDir)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        std::error_code ec;
        std::filesystem::create_directories(outputDir, ec);
        if (ec) return false;

        const std::filesystem::path dir(outputDir);
        frames_.open(dir / "frames.jsonl", std::ios::out | std::ios::trunc);
        frontendPoses_.open(dir / "trajectory_frontend.tum", std::ios::out | std::ios::trunc);
        estimatorPoses_.open(dir / "trajectory_estimator.tum", std::ios::out | std::ios::trunc);

        enabled_ = frames_.is_open() && frontendPoses_.is_open() && estimatorPoses_.is_open();
        return enabled_;
    }

    bool enabled() const { return enabled_; }

    void writeFrame(const std::string& jsonLine)
    {
        if (!enabled_) return;
        std::lock_guard<std::mutex> lock(mutex_);
        // Flushed per frame so a killed or crashed run keeps everything written so far.
        frames_ << jsonLine << '\n' << std::flush;
    }

    void writePose(PoseStream stream, double timestampSeconds,
                   const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation)
    {
        if (!enabled_ || !position.allFinite() || !orientation.coeffs().allFinite()) return;
        std::lock_guard<std::mutex> lock(mutex_);
        std::ofstream& out = stream == PoseStream::Frontend ? frontendPoses_ : estimatorPoses_;
        const Eigen::Quaterniond q = orientation.normalized();
        out << std::fixed << std::setprecision(9) << timestampSeconds << ' '
            << position.x() << ' ' << position.y() << ' ' << position.z() << ' '
            << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n' << std::flush;
    }

    void close()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        frames_.close();
        frontendPoses_.close();
        estimatorPoses_.close();
        enabled_ = false;
    }

private:
    Telemetry() = default;
    ~Telemetry() { close(); }

    std::mutex mutex_;
    bool enabled_{false};
    std::ofstream frames_;
    std::ofstream frontendPoses_;
    std::ofstream estimatorPoses_;
};

class FrameRecord;

namespace detail
{
inline FrameRecord*& currentRecord()
{
    thread_local FrameRecord* record = nullptr;
    return record;
}
}

// ONE TELEMETRY RECORD PER FRAME (RAII)
// Created at the top of the frame processing function; written when it goes out of scope,
// so every early return is captured with whatever status was set last.
class FrameRecord
{
public:
    FrameRecord(long long frameId, double timestampSeconds)
        : start_(std::chrono::steady_clock::now()), lastLap_(start_)
    {
        previous_ = detail::currentRecord();
        detail::currentRecord() = this;
        set("frame_id", static_cast<double>(frameId));
        set("timestamp", timestampSeconds);
        set("status", std::string("aborted"));
    }

    ~FrameRecord()
    {
        const double totalMs = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start_).count();
        set("t_total_ms", totalMs);
        Telemetry::instance().writeFrame(toJson());
        detail::currentRecord() = previous_;
    }

    FrameRecord(const FrameRecord&) = delete;
    FrameRecord& operator=(const FrameRecord&) = delete;

    void set(const std::string& key, double value)
    {
        std::ostringstream ss;
        // 15 significant digits: 10 us resolution on epoch-second timestamps, no float noise on timings.
        if (std::isfinite(value)) ss << std::setprecision(15) << value;
        else ss << "null";
        put(key, ss.str());
    }

    void set(const std::string& key, int value) { set(key, static_cast<double>(value)); }
    void set(const std::string& key, std::size_t value) { set(key, static_cast<double>(value)); }
    void set(const std::string& key, bool value) { put(key, value ? "true" : "false"); }
    void set(const std::string& key, const char* value) { set(key, std::string(value)); }
    void set(const std::string& key, const std::string& value) { put(key, "\"" + escape(value) + "\""); }

    // FINAL OUTCOME OF THE FRAME: "ok" OR A FAILURE REASON
    void status(const std::string& value) { set("status", value); }

    // LAP TIMER: ADDS t_<phase>_ms = TIME SINCE THE PREVIOUS LAP (OR FRAME START)
    void lap(const std::string& phase)
    {
        const auto now = std::chrono::steady_clock::now();
        set("t_" + phase + "_ms", std::chrono::duration<double, std::milli>(now - lastLap_).count());
        lastLap_ = now;
    }

    // SCOPED PHASE TIMER: ADDS t_<name>_ms
    class Phase
    {
    public:
        Phase(FrameRecord& record, std::string name)
            : record_(record), name_(std::move(name)), start_(std::chrono::steady_clock::now()) {}
        ~Phase()
        {
            const double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start_).count();
            record_.set("t_" + name_ + "_ms", ms);
        }
        Phase(const Phase&) = delete;
        Phase& operator=(const Phase&) = delete;

    private:
        FrameRecord& record_;
        std::string name_;
        std::chrono::steady_clock::time_point start_;
    };

private:
    void put(const std::string& key, const std::string& serialized)
    {
        for (auto& entry : fields_)
        {
            if (entry.first == key)
            {
                entry.second = serialized;
                return;
            }
        }
        fields_.emplace_back(key, serialized);
    }

    std::string toJson() const
    {
        std::string json = "{";
        for (std::size_t i = 0; i < fields_.size(); ++i)
        {
            if (i > 0) json += ",";
            json += "\"" + escape(fields_[i].first) + "\":" + fields_[i].second;
        }
        json += "}";
        return json;
    }

    static std::string escape(const std::string& value)
    {
        std::string out;
        out.reserve(value.size());
        for (const char c : value)
        {
            switch (c)
            {
                case '"': out += "\\\""; break;
                case '\\': out += "\\\\"; break;
                case '\n': out += "\\n"; break;
                case '\t': out += "\\t"; break;
                default:
                    if (static_cast<unsigned char>(c) < 0x20)
                    {
                        char buffer[8];
                        std::snprintf(buffer, sizeof(buffer), "\\u%04x", c);
                        out += buffer;
                    }
                    else out += c;
            }
        }
        return out;
    }

    std::chrono::steady_clock::time_point start_;
    std::chrono::steady_clock::time_point lastLap_;
    std::vector<std::pair<std::string, std::string>> fields_;
    FrameRecord* previous_{nullptr};
};

// RECORD OF THE FRAME CURRENTLY BEING PROCESSED ON THIS THREAD, OR NULLPTR
// Lets helper functions add fields without passing the record through every signature.
inline FrameRecord* currentFrame() { return detail::currentRecord(); }

}  // namespace telemetry
