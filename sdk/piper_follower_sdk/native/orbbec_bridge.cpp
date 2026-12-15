// Minimal C ABI bridge for Orbbec SDK v1.10.x DaBai DC1 aligned RGB-D capture.
#include <libobsensor/ObSensor.hpp>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace {
struct Camera {
    ob::Pipeline pipeline;
    uint32_t width, height;
    bool depth;

    Camera(const char *serial, const char *sdk_config, int w, int h, int fps,
           int depth_width, int depth_height)
        : pipeline(open_device(serial, sdk_config)),
          width(static_cast<uint32_t>(w)),
          height(static_cast<uint32_t>(h)),
          depth(depth_width > 0 && depth_height > 0) {
        auto config = std::make_shared<ob::Config>();
        config->enableVideoStream(OB_STREAM_COLOR, width, height, fps, OB_FORMAT_MJPG);
        if (depth) {
            config->enableVideoStream(OB_STREAM_DEPTH, depth_width, depth_height, fps, OB_FORMAT_Y11);
            config->setAlignMode(ALIGN_D2C_SW_MODE);
        }
        pipeline.start(config);
    }

    ~Camera() {
        try {
            pipeline.stop();
        } catch (...) {
        }
    }

    static std::shared_ptr<ob::Device> open_device(const char *serial, const char *sdk_config) {
        ob::Context::setLoggerSeverity(OB_LOG_SEVERITY_NONE);
        static ob::Context context(sdk_config);
        context.enableNetDeviceEnumeration(false);
        auto devices = context.queryDeviceList();
        for (uint32_t i = 0; i < devices->deviceCount(); ++i) {
            auto dev = devices->getDevice(i);
            if (!dev) continue;
            auto info = dev->getDeviceInfo();
            if (!info) continue;
            if (!serial || serial[0] == '\0' || !std::strcmp(info->serialNumber(), serial)) {
                return dev;
            }
        }
        throw std::runtime_error("Requested Orbbec DaBai DC1 serial was not found on USB");
    }
};

template <typename Result, typename Fn>
Result checked(Result failure, char *error, size_t length, Fn fn) {
    try {
        return fn();
    } catch (const ob::Error &e) {
        std::snprintf(error, length, "%s", e.getMessage());
    } catch (const std::exception &e) {
        std::snprintf(error, length, "%s", e.what());
    } catch (...) {
        std::snprintf(error, length, "Unknown Orbbec SDK error");
    }
    return failure;
}
}  // namespace

extern "C" {
void *dabai_open(const char *serial, const char *config, int w, int h, int fps,
                 int dw, int dh, char *error, size_t length) {
    return checked<void *>(nullptr, error, length, [&]() -> void * {
        return new Camera(serial, config, w, h, fps, dw, dh);
    });
}

void dabai_close(void *handle) {
    delete static_cast<Camera *>(handle);
}

int dabai_calibration(void *handle, double *out, char *error, size_t length) {
    return checked(-1, error, length, [&]() {
        auto &camera = *static_cast<Camera *>(handle);
        auto param = camera.pipeline.getCameraParam();
        const auto &k = param.rgbIntrinsic;
        if (param.isMirrored || k.width != static_cast<int>(camera.width) ||
            k.height != static_cast<int>(camera.height)) {
            throw std::runtime_error("Unsupported mirrored or mismatched SDK RGB calibration");
        }
        const auto &d = param.rgbDistortion;
        const double values[] = {k.fx, k.fy, k.cx, k.cy, d.k1, d.k2,
                                 d.p1, d.p2, d.k3, d.k4, d.k5, d.k6};
        std::copy(std::begin(values), std::end(values), out);
        return 0;
    });
}

int dabai_read(void *handle, unsigned timeout_ms, double after_ms,
               uint8_t *jpg, size_t jpg_capacity, float *metres, double *stamps,
               char *error, size_t length) {
    return checked(-1, error, length, [&]() {
        using namespace std::chrono;
        auto &camera = *static_cast<Camera *>(handle);
        const auto deadline = steady_clock::now() + milliseconds(timeout_ms);
        while (steady_clock::now() < deadline) {
            auto left = duration_cast<milliseconds>(deadline - steady_clock::now()).count();
            auto frames = camera.pipeline.waitForFrames(std::max<int64_t>(1, left));
            if (!frames) continue;
            auto color = frames->colorFrame();
            auto depth = camera.depth ? frames->depthFrame() : nullptr;
            if (!color || (camera.depth && !depth)) continue;
            const double color_ms = color->systemTimeStampUs() / 1000.0;
            const double depth_ms = depth ? depth->systemTimeStampUs() / 1000.0 : 0.0;
            if (color_ms < after_ms || (depth && depth_ms < after_ms)) continue;
            const size_t pixels = static_cast<size_t>(camera.width) * camera.height;
            if (color->format() != OB_FORMAT_MJPG || color->width() != camera.width ||
                color->height() != camera.height || color->dataSize() > jpg_capacity) {
                throw std::runtime_error("Unexpected DaBai DC1 color frame format or size");
            }
            stamps[0] = color_ms;
            if (depth) {
                if (depth->format() != OB_FORMAT_Y16 || depth->width() != camera.width ||
                    depth->height() != camera.height ||
                    depth->dataSize() != pixels * sizeof(uint16_t)) {
                    throw std::runtime_error("Orbbec SDK did not return color-aligned Y16 depth");
                }
                stamps[1] = depth_ms;
                const float unit = depth->getValueScale() * 0.001f;
                if (!(unit > 0.0f && unit <= 0.01f)) {
                    throw std::runtime_error("Invalid Orbbec depth value scale");
                }
                const auto *raw = static_cast<const uint16_t *>(depth->data());
                for (size_t i = 0; i < pixels; ++i) {
                    metres[i] = raw[i] * unit;
                }
            }
            std::memcpy(jpg, color->data(), color->dataSize());
            return static_cast<int>(color->dataSize());
        }
        return 0;
    });
}
}
