#pragma once

#include <ros/console.h>
#include <ros/time.h>

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <string>

namespace loose_vpr_common
{
inline void configureLogging()
{
    const char* value = std::getenv("FAVILOC_VERBOSITY");
    if (!value || !*value) return;
    const std::string name(value);
    using namespace ros::console::levels;
    Level level = Info;
    if (name == "DEBUG") level = Debug;
    else if (name == "WARN") level = Warn;
    else if (name == "ERROR") level = Error;
    else if (name == "FATAL") level = Fatal;
    else if (name != "INFO") ROS_WARN("Unknown verbosity '%s'; using INFO", value);
    if (ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME, level))
        ros::console::notifyLoggerLevelsChanged();
}

// One file per single-writer worker. Message stamps are sensor time;
// elapsed seconds use a monotonic wall clock independent of /clock.
class TimingWriter
{
public:
    explicit TimingWriter(const std::string& worker)
    {
        const char* dir = std::getenv("FAVILOC_TIMING_DIR");
        if (!dir || !*dir) return;
        const std::string path = std::string(dir) + "/timing_" + worker + ".csv";
        stream_.open(path);
        if (!stream_)
        {
            ROS_ERROR("Cannot record timing: %s", path.c_str());
            return;
        }
        stream_ << "timestamp,mode,seconds\n" << std::fixed << std::setprecision(9);
    }

    void write(const ros::Time& stamp, double seconds, const char* mode)
    {
        if (stream_.is_open())
            stream_ << stamp << ',' << mode << ',' << seconds << '\n';
    }

private:
    std::ofstream stream_;
};
}  // namespace loose_vpr_common
