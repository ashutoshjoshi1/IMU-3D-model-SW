#pragma once

#include "SerialPort.h"

#include <atomic>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>

// Streaming parser for WitMotion JY901 / JY901S TTL-UART output, mirroring
// imu_sensor.py. Runs a background reader thread that feeds a rolling buffer
// and publishes the latest sample into a mutex-guarded snapshot.
class IMUSensor {
public:
    struct Snapshot {
        bool   hasAcc      = false;
        bool   hasGyro     = false;
        bool   hasMag      = false;
        bool   hasAngle    = false;
        bool   hasLocation = false;   // 0x57
        bool   hasMotion   = false;   // 0x58 altitude / course / ground speed
        bool   hasFix      = false;   // 0x5A satellites + DOPs
        float  accX = 0, accY = 0, accZ = 0;         // g
        float  gyroX = 0, gyroY = 0, gyroZ = 0;      // deg/s
        float  magX = 0, magY = 0, magZ = 0;         // raw
        float  angX = 0, angY = 0, angZ = 0;         // degrees
        float  temp = 0;                             // celsius
        double longitude = 0;                        // deg, +E / -W
        double latitude  = 0;                        // deg, +N / -S
        float  altitude  = 0;                        // metres
        float  course    = 0;                        // GPS heading deg
        float  groundSpeed = 0;                      // km/h
        int    satellites = 0;
        float  pdop = 0, hdop = 0, vdop = 0;
    };

    IMUSensor();
    ~IMUSensor();

    IMUSensor(const IMUSensor&) = delete;
    IMUSensor& operator=(const IMUSensor&) = delete;

    bool open(const std::string& port, int baud, std::string& err);
    // Start a synthetic JY901 stream instead of a serial port. The generated
    // bytes are real WitMotion frames fed through the same parser, so the
    // whole pipeline (parser, CSV, compass, renderer) runs without hardware.
    bool openSimulated(std::string& err);
    void close();
    bool isOpen() const { return running_.load(); }
    bool isSimulated() const { return simulated_.load(); }

    Snapshot latest() const;

    uint64_t rawByteCount() const { return rawBytes_.load(); }
    uint64_t frameCount()   const { return frames_.load();   }

    // CSV recording.
    bool startRecording(const std::string& path, std::string& err);
    void stopRecording();
    bool recording() const;
    std::string csvPath() const;
    uint64_t sampleCount() const { return samples_.load(); }

    // Zero-out current Euler angles relative to this moment. The renderer
    // subtracts these offsets when building its model matrix.
    void zeroAngles();
    void getAngleOffsets(float& ox, float& oy, float& oz) const;

private:
    void readerLoop();
    void simulatorLoop();
    void ingest(const uint8_t* data, int n);
    void parseBuffer();
    bool handleFrame(const uint8_t* frame);
    void writeCsvRow(const Snapshot& s);

    SerialPort              port_;
    std::thread             reader_;
    std::atomic<bool>       running_{false};
    std::atomic<bool>       simulated_{false};

    mutable std::mutex      stateMutex_;
    Snapshot                latest_;
    float                   offsetX_ = 0, offsetY_ = 0, offsetZ_ = 0;

    std::atomic<uint64_t>   rawBytes_{0};
    std::atomic<uint64_t>   frames_{0};
    std::atomic<uint64_t>   samples_{0};

    std::vector<uint8_t>    buffer_;

    mutable std::mutex      csvMutex_;
    std::ofstream           csv_;
    std::string             csvPath_;
};
