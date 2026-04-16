#include "Geocoder.h"

#include <curl/curl.h>
#include <nlohmann/json.hpp>

#include <cstdio>
#include <sstream>

namespace {

constexpr const char* kUserAgent =
    "imu3d-viewer/1.0 (https://github.com/local/imu3d)";

size_t writeCallback(char* ptr, size_t size, size_t nmemb, void* userdata) {
    auto* buf = static_cast<std::string*>(userdata);
    buf->append(ptr, size * nmemb);
    return size * nmemb;
}

std::string pickFirst(const nlohmann::json& obj,
                      std::initializer_list<const char*> keys) {
    for (const char* key : keys) {
        auto it = obj.find(key);
        if (it != obj.end() && it->is_string()) {
            return it->get<std::string>();
        }
    }
    return {};
}

}  // namespace

Geocoder::Geocoder() {
    curl_global_init(CURL_GLOBAL_DEFAULT);
}

Geocoder::~Geocoder() {
    if (thread_.joinable()) thread_.join();
    curl_global_cleanup();
}

Geocoder::Result Geocoder::lastResult() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_;
}

void Geocoder::requestLookup(double lat, double lon) {
    if (inFlight_.exchange(true)) return;
    if (thread_.joinable()) thread_.join();
    thread_ = std::thread(&Geocoder::worker, this, lat, lon);
}

void Geocoder::worker(double lat, double lon) {
    Result r;
    std::ostringstream url;
    url.precision(7);
    url << std::fixed
        << "https://nominatim.openstreetmap.org/reverse"
        << "?format=jsonv2&lat=" << lat << "&lon=" << lon
        << "&zoom=18&addressdetails=1";

    CURL* curl = curl_easy_init();
    if (!curl) {
        r.error = "curl_easy_init failed";
    } else {
        std::string payload;
        curl_easy_setopt(curl, CURLOPT_URL, url.str().c_str());
        curl_easy_setopt(curl, CURLOPT_USERAGENT, kUserAgent);
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, writeCallback);
        curl_easy_setopt(curl, CURLOPT_WRITEDATA, &payload);
        curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);
        curl_easy_setopt(curl, CURLOPT_TIMEOUT, 10L);
        curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 5L);

        CURLcode rc = curl_easy_perform(curl);
        long httpStatus = 0;
        curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &httpStatus);
        curl_easy_cleanup(curl);

        if (rc != CURLE_OK) {
            r.error = std::string("HTTP error: ") + curl_easy_strerror(rc);
        } else if (httpStatus != 200) {
            r.error = "HTTP status " + std::to_string(httpStatus);
        } else {
            try {
                auto json = nlohmann::json::parse(payload);
                if (json.contains("error")) {
                    r.error = json["error"].get<std::string>();
                } else {
                    r.display = json.value("display_name", std::string{});
                    if (json.contains("address")) {
                        const auto& addr = json["address"];
                        r.road    = pickFirst(addr, {"road", "pedestrian",
                                                     "footway", "path"});
                        r.city    = pickFirst(addr, {"city", "town", "village",
                                                     "hamlet", "suburb"});
                        r.state   = pickFirst(addr, {"state", "region",
                                                     "state_district"});
                        r.country = pickFirst(addr, {"country"});
                    }
                    r.ok = true;
                }
            } catch (const std::exception& ex) {
                r.error = std::string("parse error: ") + ex.what();
            }
        }
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        last_ = std::move(r);
    }
    inFlight_.store(false);
}
