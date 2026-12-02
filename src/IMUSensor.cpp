#include "IMUSensor.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <iomanip>
#include <random>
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

// ---------- synthetic JY901 frame encoding (simulation mode) ----------

constexpr double kSimPi = 3.14159265358979323846;

inline int16_t toI16(double v) {
    return static_cast<int16_t>(std::clamp(std::lround(v), -32768L, 32767L));
}

inline void putI16(uint8_t* p, int16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFF);
    p[1] = static_cast<uint8_t>((static_cast<uint16_t>(v) >> 8) & 0xFF);
}

inline void putU32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}

// Append one 11-byte WitMotion frame: 0x55, type, 8 data bytes, checksum.
void appendFrame(std::vector<uint8_t>& out, uint8_t type, const uint8_t data[8]) {
    uint8_t f[FRAME_LEN];
    f[0] = FRAME_START;
    f[1] = type;
    std::memcpy(f + 2, data, 8);
    uint32_t sum = 0;
    for (int i = 0; i < 10; ++i) sum += f[i];
    f[10] = static_cast<uint8_t>(sum & 0xFF);
    out.insert(out.end(), f, f + FRAME_LEN);
}

void appendXYZT(std::vector<uint8_t>& out, uint8_t type,
                int16_t x, int16_t y, int16_t z, int16_t t) {
    uint8_t d[8];
    putI16(d + 0, x);
    putI16(d + 2, y);
    putI16(d + 4, z);
    putI16(d + 6, t);
    appendFrame(out, type, d);
}

// Inverse of decodeCoord: degrees → signed ddmm.mmmmm × 1e7.
int32_t encodeCoord(double deg) {
    const double sign = deg < 0 ? -1.0 : 1.0;
    const double mag  = std::fabs(deg);
    const double whole = std::floor(mag);
    const double minutes = (mag - whole) * 60.0;
    const double raw = whole * 1e7 + minutes * 1e5;
    return static_cast<int32_t>(sign * std::round(raw));
}

double wrap180(double d) {
    d = std::fmod(d + 180.0, 360.0);
    if (d < 0) d += 360.0;
    return d - 180.0;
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
    simulated_.store(false);
    running_.store(true);
    reader_ = std::thread([this] { readerLoop(); });
    return true;
}

bool IMUSensor::openSimulated(std::string& /*err*/) {
    close();
    rawBytes_ = 0;
    frames_   = 0;
    buffer_.clear();
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        latest_ = {};
    }
    simulated_.store(true);
    running_.store(true);
    reader_ = std::thread([this] { simulatorLoop(); });
    return true;
}

void IMUSensor::close() {
    stopRecording();
    running_.store(false);
    if (reader_.joinable()) {
        reader_.join();
    }
    port_.close();
    simulated_.store(false);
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
        ingest(chunk, n);
    }
}

void IMUSensor::ingest(const uint8_t* data, int n) {
    rawBytes_.fetch_add(static_cast<uint64_t>(n));
    buffer_.insert(buffer_.end(), data, data + n);
    parseBuffer();
}

// Generates a smooth, physically consistent motion profile and encodes it as
// WitMotion frames:
//   - yaw turns continuously at 15 deg/s, pitch swings ±25°, roll ±15°
//   - gyro is the analytic rate of those angles
//   - accel is gravity rotated into the body frame
//   - mag is a fixed earth field rotated into the body frame, built so the
//     tilt-compensated compass heading agrees with the IMU-yaw source
//   - GPS walks a 20 m circle at ~3.8 km/h around a fixed base point
// IMU frames go out at 50 Hz, GPS frames at 1 Hz.
void IMUSensor::simulatorLoop() {
    using clock = std::chrono::steady_clock;
    const auto t0 = clock::now();
    auto next = t0;
    const auto period = std::chrono::milliseconds(20);  // 50 Hz

    std::mt19937 rng(12345);
    std::normal_distribution<double> noise(0.0, 1.0);

    constexpr double kYawRate   = 15.0;           // deg/s
    constexpr double kPitchAmp  = 25.0, kPitchPer = 7.0;  // deg, s
    constexpr double kRollAmp   = 15.0, kRollPer  = 5.0;
    constexpr double kMagHoriz  = 200.0;          // raw counts
    constexpr double kMagVert   = 300.0;
    constexpr double kBaseLat   = 51.4779;        // demo base point
    constexpr double kBaseLon   = -0.0015;
    constexpr double kWalkR     = 20.0;           // m
    constexpr double kWalkPer   = 120.0;          // s
    constexpr double kDeg2Rad   = kSimPi / 180.0;

    int tick = 0;
    std::vector<uint8_t> out;
    out.reserve(128);

    while (running_.load()) {
        const double t = std::chrono::duration<double>(clock::now() - t0).count();
        out.clear();

        // Orientation (WitMotion convention: X=roll, Y=pitch, Z=yaw).
        const double wP = 2.0 * kSimPi / kPitchPer;
        const double wR = 2.0 * kSimPi / kRollPer;
        const double roll  = kRollAmp  * std::sin(wR * t);
        const double pitch = kPitchAmp * std::sin(wP * t);
        const double yaw   = wrap180(kYawRate * t);

        const double gx = kRollAmp  * wR * std::cos(wR * t);
        const double gy = kPitchAmp * wP * std::cos(wP * t);
        const double gz = kYawRate;

        const double sr = std::sin(roll * kDeg2Rad),  cr = std::cos(roll * kDeg2Rad);
        const double sp = std::sin(pitch * kDeg2Rad), cp = std::cos(pitch * kDeg2Rad);

        // Gravity in body frame (g).
        const double ax = -sp;
        const double ay =  cp * sr;
        const double az =  cp * cr;

        // Earth field: level-frame components chosen so Compass's
        // atan2(-Yh, Xh) yields the same heading as its IMU-yaw source (-yaw).
        const double heading = -yaw * kDeg2Rad;
        const double Xh =  kMagHoriz * std::cos(heading);
        const double Yh = -kMagHoriz * std::sin(heading);
        const double Zv =  kMagVert;
        // Undo Compass's tilt compensation (Ry(pitch)·Rx(roll))ᵀ.
        const double x1 =  Xh * cp - Zv * sp;
        const double y1 =  Yh;
        const double z1 =  Xh * sp + Zv * cp;
        const double mx =  x1;
        const double my =  y1 * cr + z1 * sr;
        const double mz = -y1 * sr + z1 * cr;

        const double tempC = 24.5 + 0.3 * std::sin(t / 30.0);
        const int16_t tRaw = toI16(tempC * 100.0);

        appendXYZT(out, 0x51,
                   toI16((ax + 0.004 * noise(rng)) / 16.0 * 32768.0),
                   toI16((ay + 0.004 * noise(rng)) / 16.0 * 32768.0),
                   toI16((az + 0.004 * noise(rng)) / 16.0 * 32768.0), tRaw);
        appendXYZT(out, 0x52,
                   toI16((gx + 0.3 * noise(rng)) / 2000.0 * 32768.0),
                   toI16((gy + 0.3 * noise(rng)) / 2000.0 * 32768.0),
                   toI16((gz + 0.3 * noise(rng)) / 2000.0 * 32768.0), tRaw);
        appendXYZT(out, 0x53,
                   toI16(roll  / 180.0 * 32768.0),
                   toI16(pitch / 180.0 * 32768.0),
                   toI16(yaw   / 180.0 * 32768.0), 0);
        appendXYZT(out, 0x54,
                   toI16(mx + 1.5 * noise(rng)),
                   toI16(my + 1.5 * noise(rng)),
                   toI16(mz + 1.5 * noise(rng)), 0);

        if (tick % 50 == 0) {
            const double th = 2.0 * kSimPi * t / kWalkPer;
            const double dn = kWalkR * std::cos(th);
            const double de = kWalkR * std::sin(th);
            const double lat = kBaseLat + dn / 111320.0;
            const double lon = kBaseLon + de / (111320.0 * std::cos(kBaseLat * kDeg2Rad));
            const double speedKmh = kWalkR * (2.0 * kSimPi / kWalkPer) * 3.6;
            double course = std::fmod(th / kDeg2Rad + 90.0, 360.0);

            uint8_t d[8];
            putU32(d + 0, static_cast<uint32_t>(encodeCoord(lon)));
            putU32(d + 4, static_cast<uint32_t>(encodeCoord(lat)));
            appendFrame(out, 0x57, d);

            putI16(d + 0, toI16(45.0 * 10.0));
            putI16(d + 2, static_cast<int16_t>(static_cast<uint16_t>(std::lround(course * 100.0))));
            putU32(d + 4, static_cast<uint32_t>(std::lround(speedKmh * 1000.0)));
            appendFrame(out, 0x58, d);

            putI16(d + 0, 9);      // satellites
            putI16(d + 2, 160);    // PDOP 1.60
            putI16(d + 4, 90);     // HDOP 0.90
            putI16(d + 6, 130);    // VDOP 1.30
            appendFrame(out, 0x5A, d);
        }

        ingest(out.data(), static_cast<int>(out.size()));
        ++tick;

        next += period;
        std::this_thread::sleep_until(next);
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
