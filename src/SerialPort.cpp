#include "SerialPort.h"

#include <algorithm>
#include <cstring>

#ifdef _WIN32
#  define WIN32_LEAN_AND_MEAN
#  include <windows.h>
#  include <setupapi.h>
#  pragma comment(lib, "setupapi.lib")
#else
#  include <dirent.h>
#  include <errno.h>
#  include <fcntl.h>
#  include <termios.h>
#  include <unistd.h>
#  include <sys/ioctl.h>
#endif

// ---------- Windows implementation ----------
#ifdef _WIN32

SerialPort::SerialPort() : handle_(INVALID_HANDLE_VALUE) {}
SerialPort::~SerialPort() { close(); }

bool SerialPort::isOpen() const {
    return handle_ != INVALID_HANDLE_VALUE && handle_ != nullptr;
}

bool SerialPort::open(const std::string& port, int baud, std::string& err) {
    close();

    std::string path = port;
    // Use "\\\\.\\COMx" form to reach COM10+.
    if (path.rfind("\\\\.\\", 0) != 0) {
        path = std::string("\\\\.\\") + port;
    }

    HANDLE h = CreateFileA(
        path.c_str(),
        GENERIC_READ | GENERIC_WRITE,
        0,
        nullptr,
        OPEN_EXISTING,
        0,
        nullptr);

    if (h == INVALID_HANDLE_VALUE) {
        err = "CreateFile failed for " + port;
        return false;
    }

    DCB dcb{};
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(h, &dcb)) {
        err = "GetCommState failed";
        CloseHandle(h);
        return false;
    }
    dcb.BaudRate = static_cast<DWORD>(baud);
    dcb.ByteSize = 8;
    dcb.Parity   = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary  = TRUE;
    dcb.fParity  = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl  = DTR_CONTROL_DISABLE;
    dcb.fRtsControl  = RTS_CONTROL_DISABLE;
    dcb.fOutX = FALSE;
    dcb.fInX  = FALSE;
    if (!SetCommState(h, &dcb)) {
        err = "SetCommState failed";
        CloseHandle(h);
        return false;
    }

    COMMTIMEOUTS to{};
    to.ReadIntervalTimeout         = MAXDWORD;
    to.ReadTotalTimeoutConstant    = 0;
    to.ReadTotalTimeoutMultiplier  = 0;
    to.WriteTotalTimeoutConstant   = 50;
    to.WriteTotalTimeoutMultiplier = 10;
    SetCommTimeouts(h, &to);

    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
    handle_ = h;
    return true;
}

void SerialPort::close() {
    if (isOpen()) {
        CloseHandle(static_cast<HANDLE>(handle_));
    }
    handle_ = INVALID_HANDLE_VALUE;
}

int SerialPort::read(uint8_t* buffer, int maxLen) {
    if (!isOpen() || maxLen <= 0) return 0;
    DWORD got = 0;
    if (!ReadFile(static_cast<HANDLE>(handle_), buffer,
                  static_cast<DWORD>(maxLen), &got, nullptr)) {
        return -1;
    }
    return static_cast<int>(got);
}

std::vector<std::string> SerialPort::enumeratePorts() {
    std::vector<std::string> ports;
    HKEY hKey;
    if (RegOpenKeyExA(HKEY_LOCAL_MACHINE,
                      "HARDWARE\\DEVICEMAP\\SERIALCOMM",
                      0, KEY_READ, &hKey) != ERROR_SUCCESS) {
        return ports;
    }
    DWORD index = 0;
    char name[256];
    BYTE data[256];
    for (;;) {
        DWORD nameLen = sizeof(name);
        DWORD dataLen = sizeof(data);
        DWORD type = 0;
        LONG r = RegEnumValueA(hKey, index++, name, &nameLen, nullptr,
                               &type, data, &dataLen);
        if (r == ERROR_NO_MORE_ITEMS) break;
        if (r == ERROR_SUCCESS && type == REG_SZ) {
            ports.emplace_back(reinterpret_cast<char*>(data));
        }
    }
    RegCloseKey(hKey);
    std::sort(ports.begin(), ports.end());
    return ports;
}

// ---------- POSIX implementation ----------
#else

SerialPort::SerialPort() : fd_(-1) {}
SerialPort::~SerialPort() { close(); }

bool SerialPort::isOpen() const { return fd_ >= 0; }

static speed_t baudConstant(int baud) {
    switch (baud) {
        case 9600:    return B9600;
        case 19200:   return B19200;
        case 38400:   return B38400;
        case 57600:   return B57600;
        case 115200:  return B115200;
        case 230400:  return B230400;
#ifdef B460800
        case 460800:  return B460800;
#endif
#ifdef B921600
        case 921600:  return B921600;
#endif
        default:      return B0;
    }
}

bool SerialPort::open(const std::string& port, int baud, std::string& err) {
    close();

    int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        err = "open() failed: " + std::string(std::strerror(errno));
        return false;
    }

    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
        err = "tcgetattr failed";
        ::close(fd);
        return false;
    }

    speed_t s = baudConstant(baud);
    if (s == B0) {
        err = "unsupported baud rate";
        ::close(fd);
        return false;
    }
    cfsetispeed(&tio, s);
    cfsetospeed(&tio, s);

    // 8N1, raw mode, no flow control.
    tio.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    tio.c_cflag |= CS8 | CLOCAL | CREAD;

    tio.c_lflag &= ~(ICANON | ECHO | ECHOE | ECHONL | ISIG);

    tio.c_iflag &= ~(IXON | IXOFF | IXANY | BRKINT | ICRNL | INLCR |
                     PARMRK | INPCK | ISTRIP);
    tio.c_oflag &= ~(OPOST | ONLCR);

    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        err = "tcsetattr failed";
        ::close(fd);
        return false;
    }
    tcflush(fd, TCIOFLUSH);

    fd_ = fd;
    return true;
}

void SerialPort::close() {
    if (fd_ >= 0) {
        ::close(fd_);
    }
    fd_ = -1;
}

int SerialPort::read(uint8_t* buffer, int maxLen) {
    if (!isOpen() || maxLen <= 0) return 0;
    ssize_t n = ::read(fd_, buffer, static_cast<size_t>(maxLen));
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
        return -1;
    }
    return static_cast<int>(n);
}

std::vector<std::string> SerialPort::enumeratePorts() {
    std::vector<std::string> ports;
    DIR* d = ::opendir("/dev");
    if (!d) return ports;

    while (dirent* entry = ::readdir(d)) {
        std::string name = entry->d_name;
#if defined(__APPLE__)
        if (name.rfind("cu.", 0) == 0) {
            ports.emplace_back("/dev/" + name);
        }
#else
        if (name.rfind("ttyUSB", 0) == 0 ||
            name.rfind("ttyACM", 0) == 0 ||
            name.rfind("ttyS", 0)   == 0) {
            ports.emplace_back("/dev/" + name);
        }
#endif
    }
    ::closedir(d);
    std::sort(ports.begin(), ports.end());
    return ports;
}

#endif
