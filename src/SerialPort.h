#pragma once

#include <cstdint>
#include <string>
#include <vector>

// Minimal cross-platform serial port wrapper. Non-blocking reads.
class SerialPort {
public:
    SerialPort();
    ~SerialPort();

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    // Open `port` at `baud`. Returns true on success. Error message in `err`.
    bool open(const std::string& port, int baud, std::string& err);
    void close();
    bool isOpen() const;

    // Read up to `maxLen` bytes. Returns bytes read (0 if none available), -1 on error.
    int read(uint8_t* buffer, int maxLen);

    // Enumerate likely serial device names visible on the host.
    static std::vector<std::string> enumeratePorts();

private:
#ifdef _WIN32
    void* handle_;  // HANDLE
#else
    int fd_;
#endif
};
