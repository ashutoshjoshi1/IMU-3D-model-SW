#pragma once

#include <atomic>
#include <mutex>
#include <string>
#include <thread>

// Reverse geocoder backed by the OpenStreetMap Nominatim service. Requests
// run on a detached worker so the UI thread never blocks; poll `inFlight()`
// and read `lastResult()` to surface status.
//
// Compiled only when CMake finds libcurl. The rest of the app works unchanged
// if geocoding is disabled.
class Geocoder {
public:
    struct Result {
        bool        ok = false;
        std::string display;   // formatted address string from the server
        std::string road;
        std::string city;
        std::string state;
        std::string country;
        std::string error;     // populated when ok == false
    };

    Geocoder();
    ~Geocoder();

    Geocoder(const Geocoder&) = delete;
    Geocoder& operator=(const Geocoder&) = delete;

    // Fire off an async reverse-geocode. No-ops if a request is already in
    // flight. Nominatim's usage policy asks for <= 1 request per second; the
    // UI debounces this with a button so we don't enforce it here.
    void requestLookup(double lat, double lon);

    bool   inFlight() const { return inFlight_.load(); }
    Result lastResult() const;

private:
    void worker(double lat, double lon);

    std::atomic<bool>   inFlight_{false};
    mutable std::mutex  mutex_;
    Result              last_;
    std::thread         thread_;
};
