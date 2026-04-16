#include "IMUSensor.h"

#include <chrono>
#include <cstring>
#include <ctime>
#include <iomanip>
#include <sstream>

namespace {
constexpr uint8_t FRAME_START = 0x55;
constexpr int     FRAME_LEN   = 11;

inline int16_t readInt16LE(const uint8_t* p) {
    return static_cast<int16_t>(p[0] | (p[1] << 8));
}

inline uint16_t readUint16LE(const uint8_t* p) {
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

inline uint32_t readUint32LE(const uint8_t* p) {
    return static_cast<uint32_t>(p[0])         |
           (static_cast<uint32_t>(p[1]) <<  8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

inline int32_t readInt32LE(const uint8_t* p) {
    return static_cast<int32_t>(readUint32LE(p));
}

// WitMotion encodes GPS coordinates as ddmm.mmmmm × 1e7 packed into a
// signed 32-bit integer (sign carries N/E vs S/W). Decompose into degrees
// plus fractional minutes.
inline double decodeCoord(int32_t raw) {
    double sign = raw < 0 ? -1.0 : 1.0;
    int64_t mag = (raw < 0) ? -static_cast<int64_t>(raw)
                            :  static_cast<int64_t>(raw);
    int64_t deg = mag / 10000000;
    double  min = static_cast<double>(mag % 10000000) / 100000.0;
    return sign * (static_cast<double>(deg) + min / 60.0);
}

std::string isoTimestamp() {
    using namespace std::chrono;
    auto now  = system_clock::now();
    auto t    = system_clock::to_time_t(now);
    auto ms   = duration_cast<milliseconds>(now.time_since_epoch()) % 1000;
    std::tm tm_{};
#ifdef _WIN32
    localtime_s(&tm_, &t);
#else
    localtime_r(&t, &tm_);
#endif
    std::ostringstream ss;
    ss << std::put_time(&tm_, "%Y-%m-%dT%H:%M:%S")
       << '.' << std::setw(3) << std::setfill('0') << ms.count();
    return ss.str();
}
}  // namespace

IMUSensor::IMUSensor()  = default;
IMUSensor::~IMUSensor() { close(); }

bool IMUSensor::open(const std::string& port, int baud, std::string& err) {
    close();
    if (!port_.open(port, baud, err)) {
        return false;
    }
    rawBytes_ = 0;
    frames_   = 0;
    buffer_.clear();
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        latest_ = {};
    }
    running_.store(true);
    reader_ = std::thread([this] { readerLoop(); });
    return true;
}

void IMUSensor::close() {
    stopRecording();
    running_.store(false);
    if (reader_.joinable()) {
        reader_.join();
    }
    port_.close();
}

IMUSensor::Snapshot IMUSensor::latest() const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    return latest_;
}

void IMUSensor::zeroAngles() {
    std::lock_guard<std::mutex> lock(stateMutex_);
    offsetX_ = latest_.angX;
    offsetY_ = latest_.angY;
    offsetZ_ = latest_.angZ;
}

void IMUSensor::getAngleOffsets(float& ox, float& oy, float& oz) const {
    std::lock_guard<std::mutex> lock(stateMutex_);
    ox = offsetX_;
    oy = offsetY_;
    oz = offsetZ_;
}

bool IMUSensor::recording() const {
    std::lock_guard<std::mutex> lock(csvMutex_);
    return csv_.is_open();
}

std::string IMUSensor::csvPath() const {
    std::lock_guard<std::mutex> lock(csvMutex_);
    return csvPath_;
}

bool IMUSensor::startRecording(const std::string& path, std::string& err) {
    stopRecording();
    std::lock_guard<std::mutex> lock(csvMutex_);
    csv_.open(path, std::ios::out | std::ios::trunc);
    if (!csv_.is_open()) {
        err = "failed to open " + path + " for writing";
        return false;
    }
    csv_ << "timestamp,AccX,AccY,AccZ,AsX,AsY,AsZ,HX,HY,HZ,AngX,AngY,AngZ,Temp,"
            "Longitude,Latitude,Altitude,Course,GroundSpeed,Satellites,PDOP,HDOP,VDOP\n";
    csv_.flush();
    csvPath_ = path;
    samples_ = 0;
    return true;
}

void IMUSensor::stopRecording() {
    std::lock_guard<std::mutex> lock(csvMutex_);
    if (csv_.is_open()) {
        csv_.flush();
        csv_.close();
    }
    csvPath_.clear();
}

void IMUSensor::readerLoop() {
    uint8_t chunk[256];
    while (running_.load()) {
        int n = port_.read(chunk, sizeof(chunk));
        if (n < 0) {
            running_.store(false);
            break;
        }
        if (n == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }
        rawBytes_.fetch_add(static_cast<uint64_t>(n));
        buffer_.insert(buffer_.end(), chunk, chunk + n);
        parseBuffer();
    }
}

void IMUSensor::parseBuffer() {
    bool anyUpdate = false;
    while (buffer_.size() >= FRAME_LEN) {
        if (buffer_[0] != FRAME_START) {
            buffer_.erase(buffer_.begin());
            continue;
        }
        uint32_t sum = 0;
        for (int i = 0; i < 10; ++i) sum += buffer_[i];
        if ((sum & 0xFF) != buffer_[10]) {
            buffer_.erase(buffer_.begin());
            continue;
        }
        if (handleFrame(buffer_.data())) {
            anyUpdate = true;
        }
        buffer_.erase(buffer_.begin(), buffer_.begin() + FRAME_LEN);
        frames_.fetch_add(1);
    }
    if (anyUpdate) {
        Snapshot copy;
        {
            std::lock_guard<std::mutex> lock(stateMutex_);
            copy = latest_;
        }
        writeCsvRow(copy);
    }
}

bool IMUSensor::handleFrame(const uint8_t* frame) {
    const uint8_t type = frame[1];
    std::lock_guard<std::mutex> lock(stateMutex_);
    switch (type) {
        case 0x51: {
            latest_.accX = readInt16LE(frame + 2) / 32768.0f * 16.0f;
            latest_.accY = readInt16LE(frame + 4) / 32768.0f * 16.0f;
            latest_.accZ = readInt16LE(frame + 6) / 32768.0f * 16.0f;
            latest_.temp = readInt16LE(frame + 8) / 100.0f;
            latest_.hasAcc = true;
            return true;
        }
        case 0x52: {
            latest_.gyroX = readInt16LE(frame + 2) / 32768.0f * 2000.0f;
            latest_.gyroY = readInt16LE(frame + 4) / 32768.0f * 2000.0f;
            latest_.gyroZ = readInt16LE(frame + 6) / 32768.0f * 2000.0f;
            latest_.temp  = readInt16LE(frame + 8) / 100.0f;
            latest_.hasGyro = true;
            return true;
        }
        case 0x53: {
            latest_.angX = readInt16LE(frame + 2) / 32768.0f * 180.0f;
            latest_.angY = readInt16LE(frame + 4) / 32768.0f * 180.0f;
            latest_.angZ = readInt16LE(frame + 6) / 32768.0f * 180.0f;
            latest_.hasAngle = true;
            return true;
        }
        case 0x54: {
            latest_.magX = static_cast<float>(readInt16LE(frame + 2));
            latest_.magY = static_cast<float>(readInt16LE(frame + 4));
            latest_.magZ = static_cast<float>(readInt16LE(frame + 6));
            latest_.hasMag = true;
            return true;
        }
        case 0x57: {
            latest_.longitude = decodeCoord(readInt32LE(frame + 2));
            latest_.latitude  = decodeCoord(readInt32LE(frame + 6));
            latest_.hasLocation = true;
            return true;
        }
        case 0x58: {
            // WIT standard protocol 0x58: GPSHeight (i16 /10 m),
            // GPSYaw (u16 /100 deg), GPSV (u32 /1000 km/h).
            latest_.altitude    = readInt16LE(frame + 2) / 10.0f;
            latest_.course      = readUint16LE(frame + 4) / 100.0f;
            latest_.groundSpeed = readUint32LE(frame + 6) / 1000.0f;
            latest_.hasMotion   = true;
            return true;
        }
        case 0x5A: {
            latest_.satellites = readUint16LE(frame + 2);
            latest_.pdop = readUint16LE(frame + 4) / 100.0f;
            latest_.hdop = readUint16LE(frame + 6) / 100.0f;
            latest_.vdop = readUint16LE(frame + 8) / 100.0f;
            latest_.hasFix = true;
            return true;
        }
        default:
            return false;
    }
}

void IMUSensor::writeCsvRow(const Snapshot& s) {
    std::lock_guard<std::mutex> lock(csvMutex_);
    if (!csv_.is_open()) return;

    auto writeFloat = [&](bool has, float value) {
        if (has) csv_ << value;
    };
    auto writeDouble = [&](bool has, double value) {
        if (has) csv_ << std::fixed << std::setprecision(7) << value
                      << std::defaultfloat;
    };
    auto writeInt = [&](bool has, int value) {
        if (has) csv_ << value;
    };

    csv_ << isoTimestamp() << ',';
    writeFloat (s.hasAcc,      s.accX);   csv_ << ',';
    writeFloat (s.hasAcc,      s.accY);   csv_ << ',';
    writeFloat (s.hasAcc,      s.accZ);   csv_ << ',';
    writeFloat (s.hasGyro,     s.gyroX);  csv_ << ',';
    writeFloat (s.hasGyro,     s.gyroY);  csv_ << ',';
    writeFloat (s.hasGyro,     s.gyroZ);  csv_ << ',';
    writeFloat (s.hasMag,      s.magX);   csv_ << ',';
    writeFloat (s.hasMag,      s.magY);   csv_ << ',';
    writeFloat (s.hasMag,      s.magZ);   csv_ << ',';
    writeFloat (s.hasAngle,    s.angX);   csv_ << ',';
    writeFloat (s.hasAngle,    s.angY);   csv_ << ',';
    writeFloat (s.hasAngle,    s.angZ);   csv_ << ',';
    writeFloat (s.hasAcc || s.hasGyro, s.temp);   csv_ << ',';
    writeDouble(s.hasLocation, s.longitude);      csv_ << ',';
    writeDouble(s.hasLocation, s.latitude);       csv_ << ',';
    writeFloat (s.hasMotion,   s.altitude);       csv_ << ',';
    writeFloat (s.hasMotion,   s.course);         csv_ << ',';
    writeFloat (s.hasMotion,   s.groundSpeed);    csv_ << ',';
    writeInt   (s.hasFix,      s.satellites);     csv_ << ',';
    writeFloat (s.hasFix,      s.pdop);           csv_ << ',';
    writeFloat (s.hasFix,      s.hdop);           csv_ << ',';
    writeFloat (s.hasFix,      s.vdop);
    csv_ << '\n';
    csv_.flush();
    samples_.fetch_add(1);
}
