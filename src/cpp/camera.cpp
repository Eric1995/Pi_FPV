// camera.cpp - 摄像头类实现(libcamera)
// 双流 NV12 输出 + 运行时控制(曝光/增益/帧率/流帧率) + 抓拍。
// 无摄像头时降级 simulation 模式(周期性假帧, 便于无硬件联调)。
#include "camera.hpp"
#include <libcamera/camera.h>
#include <libcamera/camera_manager.h>
#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/formats.h>
#include <libcamera/framebuffer.h>
#include <libcamera/framebuffer_allocator.h>
#include <libcamera/geometry.h>
#include <libcamera/request.h>
#include <libcamera/stream.h>
#include <thread>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <cstring>
#include <cerrno>
#include <cstdio>
#include <unordered_map>
#include <utility>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <iostream>
#include <deque>
#include <dirent.h>
#include <algorithm>
#ifdef HAVE_JPEG
#include <jpeglib.h>
#include <memory>
#endif

namespace {

// 摄像头启动预热帧数: ISP/传感器启动初期数据接近全0, 会导致开头绿帧, 直接丢弃
constexpr uint32_t kCameraWarmupFrames = 15;   // ISP/传感器预热需要约500ms

class CameraImpl : public Camera {
public:
    ~CameraImpl() override {
        // 停止 JPEG 后台 worker(串行编码, 避免线程堆积)
        { std::lock_guard<std::mutex> lk(jpeg_mtx_); jpeg_run_.store(false); }
        jpeg_cv_.notify_all();
        if (jpeg_thread_.joinable()) jpeg_thread_.join();
        stop();
    }

    bool init(const AppConfig::CameraCfg& cam_cfg,
              const std::vector<AppConfig::StreamCfg>& streams) override {
        cam_cfg_ = cam_cfg;
        for (const auto& s : streams) {
            StreamState st;
            st.enabled = s.enabled;
            st.width = s.width;
            st.height = s.height;
            st.fps = s.fps;
            streams_.push_back(st);
        }
        sim_mode_ = !openCamera();
        if (sim_mode_) {
            std::cout << "[camera] no libcamera camera, simulation mode" << std::endl;
            return true;
        }
        if (!configureStreams()) {
            // 摄像头存在但配置失败(如 UVC 不支持双流): 降级 simulation, 保证管线可运行
            std::cout << "[camera] configure failed, simulation mode" << std::endl;
            camera_->release();
            camera_.reset();
            cm_->stop();
            sim_mode_ = true;
            return true;
        }
        // 预生成全分辨率拍照配置(节省热路径 generateConfiguration + validate, ~10ms)
        {
            auto still = camera_->generateConfiguration({ libcamera::StreamRole::StillCapture });
            if (still && still->size() >= 1) {
                still->at(0).bufferCount = 1;
                still->at(0).pixelFormat = libcamera::formats::NV12;
                if (still->validate() >= 0) still_cfg_ = std::move(still);
            }
        }
        // 应用配置的 ROI(数字变焦)
        if (!cam_cfg_.roi.empty()) {
            float x = 0, y = 0, w = 1, h = 1;
            if (std::sscanf(cam_cfg_.roi.c_str(), "%f,%f,%f,%f", &x, &y, &w, &h) == 4)
                setRoi(x, y, w, h);
        }
        return true;
    }
    void start() override {
        if (running_.exchange(true)) return;
        if (sim_mode_) {
            sim_thread_ = std::thread([this] { simLoop(); });
        } else {
            camera_->start();
            camera_started_ = true;
            for (auto* req : requests_) {
                applyRoi(req);   // 初始也应用 ROI(若已配置)
                camera_->queueRequest(req);   // Running 状态才能入队
            }
        }
    }

    void stop() override {
        running_.store(false);
        if (sim_thread_.joinable()) sim_thread_.join();

        {
            std::lock_guard<std::mutex> lk(camera_stop_mtx_);
            if (camera_ && camera_started_) {
                camera_->stop();
                camera_started_ = false;
            }
        }

        if (camera_) {
            camera_->requestCompleted.disconnect(this, &CameraImpl::onRequestCompleted);
        }

        // Release requests and buffers before releasing the camera/manager.
        for (auto* req : requests_) delete req;
        requests_.clear();
        for (auto& [buf, mvec] : mmaps_)
            for (auto& [p, len] : mvec) munmap(p, len);
        mmaps_.clear();
        buffer_fd_.clear();
        config_.reset();
        alloc_.reset();

        if (camera_) {
            camera_->release();
            camera_.reset();
        }
        if (cm_) {
            cm_->stop();
            cm_.reset();
        }
        for (auto& s : streams_) s.stream = nullptr;
    }

    void setFrameCallback(FrameCallback cb) override { cb_ = std::move(cb); }
    void setPhotoDir(const std::string& dir) override { photo_dir_ = dir; }

private:
    // 打开 libcamera 管理器与第一颗摄像头
    bool openCamera() {
        cm_ = std::make_unique<libcamera::CameraManager>();
        if (cm_->start() < 0) return false;
        const auto cams = cm_->cameras();
        if (cams.empty()) {
            cm_->stop();
            return false;
        }
        camera_ = cams[0];
        if (camera_->acquire() < 0) return false;
        // requestCompleted 信号只连接一次(configureStreams 可能多次调用, 重复 connect 会导致回调被重复触发)
        camera_->requestCompleted.connect(this, &CameraImpl::onRequestCompleted);
        return true;
    }

    // 配置双流 NV12 并创建循环请求
    bool configureStreams() {
        // 重新配置时清理旧 buffer/请求(首次为空, 无副作用)
        for (auto* r : requests_) delete r;
        requests_.clear();
        for (auto& [buf, mvec] : mmaps_)
            for (auto& [p, len] : mvec) munmap(p, len);
        mmaps_.clear();
        buffer_fd_.clear();
        alloc_.reset();
        config_.reset();
        std::vector<int> enabled;
        for (size_t i = 0; i < streams_.size(); ++i)
            if (streams_[i].enabled) enabled.push_back((int)i);
        if (enabled.empty()) return false;

        const auto roles = std::vector<libcamera::StreamRole>(enabled.size(),
                               libcamera::StreamRole::VideoRecording);
        config_ = camera_->generateConfiguration(roles);
        if (!config_ || config_->size() != enabled.size()) return false;

        // 抓拍流 = enabled 中分辨率最大者(存储路), 其 buffer 数据用于快速抓拍照片
        size_t cap_idx = enabled[0];
        for (size_t k = 1; k < enabled.size(); ++k)
            if (streams_[enabled[k]].width * streams_[enabled[k]].height >
                streams_[cap_idx].width * streams_[cap_idx].height)
                cap_idx = enabled[k];
        // 所有流多分配1个buffer(索引4)专供快速抓拍 req 使用(rpi vc4 要求 request 含全部流)
        for (size_t k = 0; k < enabled.size(); ++k) {
            auto& cfg = config_->at(k);
            auto& st = streams_[enabled[k]];
            cfg.size = {st.width, st.height};
            cfg.pixelFormat = libcamera::formats::NV12;
            cfg.bufferCount = 5;
        }
        if (config_->validate() < 0) return false;
        if (camera_->configure(config_.get()) < 0) return false;

        // 获取 ScalerCrop 参考区域(完整 sensor 输出), 供 ROI 数字变焦使用
        const auto scIt = camera_->controls().find(&libcamera::controls::ScalerCrop);
        if (scIt != camera_->controls().end()) {
            sensor_area_ = scIt->second.max().get<libcamera::Rectangle>();
            sensor_area_valid_ = sensor_area_.width > 0 && sensor_area_.height > 0;
        }

        alloc_ = std::make_unique<libcamera::FrameBufferAllocator>(camera_);
        for (size_t k = 0; k < enabled.size(); ++k) {
            auto* stream = config_->at(k).stream();
            streams_[enabled[k]].stream = stream;
            if (alloc_->allocate(stream) < 0) return false;
        }
        // 记录快速抓拍用流(第5个buffer)与尺寸
        cap_stream_ = streams_[cap_idx].stream;
        cap_w_ = streams_[cap_idx].width;
        cap_h_ = streams_[cap_idx].height;
        cap_buf_idx_ = 4;   // 循环请求用 buffer[0..3], 第5个(索引4)专供快速抓拍
        // 每个流取 4 个 buffer 创建循环请求
        const size_t buffers = 4;
        for (size_t i = 0; i < buffers; ++i) {
            libcamera::Request* req = camera_->createRequest().release();
            if (!req) return false;
            for (size_t k = 0; k < enabled.size(); ++k) {
                auto* stream = config_->at(k).stream();
                const auto& bufs = alloc_->buffers(stream);
                if (i >= bufs.size()) return false;
                if (req->addBuffer(stream, bufs[i].get()) < 0) return false;
            }
            // 初始控件: 应用配置的曝光/增益(固定曝光避免 AE 暗环境长曝光拖低 sensor 帧率)
            req->controls().set(libcamera::controls::AeEnable, cam_cfg_.exposure_us == 0);
            if (cam_cfg_.exposure_us)
                req->controls().set(libcamera::controls::ExposureTime, (int32_t)cam_cfg_.exposure_us);
            if (cam_cfg_.gain > 0.0f)
                req->controls().set(libcamera::controls::AnalogueGain, cam_cfg_.gain);
            requests_.push_back(req);   // 入队推迟到 start() 之后
        }
        return true;
    }
    // 请求完成回调(libcamera 内部线程): 出帧 + 应用控件 + 重新排队
    void onRequestCompleted(libcamera::Request* req) {
        if (req->status() == libcamera::Request::RequestCancelled)
            return;
        if (!running_.load()) return;
        // 拍照模式: 单帧完成即通知, 不处理视频出帧
        if (capturing_.load()) {
            if (req == cap_req_) {
                // 当前拍照 req: 快速抓拍拷贝视频流帧; 全像素拍照仅通知(帧由 triggerFullresCapture 拷贝)
                if (cap_stream_) {
                    const auto& buffers = req->buffers();
                    auto it = buffers.find(cap_stream_);
                    if (it != buffers.end()) {
                        const auto& bufs = alloc_->buffers(cap_stream_);
                        if (cap_buf_idx_ < bufs.size() && it->second == bufs[cap_buf_idx_].get()) {
                            capture_w_ = cap_w_; capture_h_ = cap_h_;
                            copyStillBuffer(it->second);
                        }
                    }
                }
                cap_req_ = nullptr;
                { std::lock_guard<std::mutex> lk(cap_mtx_); cap_done_.store(true); }
                cap_cv_.notify_all();
                return;
            }
        }
        // 拍照/切配置期间: 不处理视频帧、不编码、不重新排队, 让 pipeline 尽快空闲(stop 加速)
        if (capture_pending_.load()) return;
        const auto& buffers = req->buffers();
        for (const auto& [stream, buf] : buffers) {
            size_t idx = 0;
            for (; idx < streams_.size(); ++idx)
                if (streams_[idx].stream == stream) break;
            if (idx >= streams_.size()) continue;
            auto& st = streams_[idx];
            // 丢弃 ISP/传感器预热帧(启动初期数据接近全 0, 会编码成黑帧)
            if (st.warmup < kCameraWarmupFrames) {
                ++st.warmup;
                continue;
            }
            // DMA 零拷贝: 不拷贝帧数据到 fbuf, 编码器直接引用 dma-buf fd(QBUF DMABUF)
            auto fdIt = buffer_fd_.find(buf);
            if (fdIt == buffer_fd_.end()) {
                const auto& planes = buf->planes();
                if (planes.empty()) continue;
                buffer_fd_[buf] = planes[0].fd.get();
            }
            // 按流帧率抽帧
            const uint32_t div = std::max(1u, sensor_fps_.load() / std::max(1u, (uint32_t)st.fps));
            if (++st.send_cnt % div != 0) continue;
            if (cb_) {
                static std::vector<uint8_t> s_dummy;   // f.data 占位(编码器走 dmabuf 不读 data)
                const size_t total = (size_t)st.width * st.height * 3 / 2;
                if (s_dummy.size() < total) s_dummy.resize(total);
                Frame f;
                f.width = st.width; f.height = st.height; f.stride = st.width;
                f.size = total;   // 完整 NV12 大小
                f.sequence = st.seq++;
                f.timestamp_us = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
                f.data = s_dummy.data();
                f.dmabuf_fd = buffer_fd_[buf];
                f.dmabuf_size = total;   // 供编码器 QBUF 使用(编码器实际按 input_size_ 取)
                cb_(idx, f);
            }
        }
        // requeue 不再每帧重设控件(每帧写 sensor 曝光寄存器会拖低帧率);
        // 运行时曝光/增益变更由 setExposureUs/setGain 在下一轮配置应用
        std::lock_guard<std::mutex> lk(camera_stop_mtx_);
        if (!running_.load() || capture_pending_.load() || !camera_started_)
            return;
        req->reuse(libcamera::Request::ReuseBuffers);
        applyRoi(req);   // ScalerCrop 可动态设置(每帧生效, 无需重启)
        camera_->queueRequest(req);
    }

    // 应用 ROI(ScalerCrop 数字变焦)到 request; ScalerCrop 是动态控件,
    // 每帧从 request controls 读取并应用到 ISP, 无需重启 camera。
    void applyRoi(libcamera::Request* req) {
        std::lock_guard<std::mutex> lk(roi_mtx_);
        if (!roi_set_ || !sensor_area_valid_) return;
        int x = (int)(roi_x_ * sensor_area_.width);
        int y = (int)(roi_y_ * sensor_area_.height);
        const unsigned int w = std::max(1u, (unsigned int)(roi_w_ * sensor_area_.width));
        const unsigned int h = std::max(1u, (unsigned int)(roi_h_ * sensor_area_.height));
        libcamera::Rectangle crop(x, y, w, h);
        crop.translateBy(sensor_area_.topLeft());
        req->controls().set(libcamera::controls::ScalerCrop, crop);
    }


    // ---- 运行时控制 ----
    Result setExposureUs(uint32_t us) override {
        exposure_us_.store(us);
        ae_enable_.store(us == 0);   // 0=自动
        return Result::OK;
    }
    Result setGain(float g) override { gain_.store(g); return Result::OK; }
    Result setRoi(float x, float y, float w, float h) override {
        x = std::clamp(x, 0.0f, 1.0f);
        y = std::clamp(y, 0.0f, 1.0f);
        w = std::clamp(w, 0.0f, 1.0f);
        h = std::clamp(h, 0.0f, 1.0f);
        if (x + w > 1.0f) w = 1.0f - x;
        if (y + h > 1.0f) h = 1.0f - y;
        std::lock_guard<std::mutex> lk(roi_mtx_);
        roi_x_ = x; roi_y_ = y; roi_w_ = w; roi_h_ = h;
        roi_set_ = !(x == 0.0f && y == 0.0f && w >= 1.0f && h >= 1.0f);
        return Result::OK;
    }
    Result setSensorFps(uint32_t fps) override {
        if (fps < 1 || fps > 120) return Result::ERR_PARAM;
        sensor_fps_.store(fps);
        return Result::OK;
    }
    Result setStreamFps(size_t index, uint8_t fps) override {
        if (index >= streams_.size() || fps < 1 || fps > 120) return Result::ERR_PARAM;
        streams_[index].fps = fps;
        return Result::OK;
    }
    // 快速抓拍: 从视频流(抓拍流)直接取一帧, 零切换不中断视频, 约一帧周期(~20ms@56fps)
    Result triggerCapture() override {
        if (sim_mode_) {
            std::cout << "[camera] fast capture requested (simulation, no camera)" << std::endl;
            return Result::OK;
        }
        if (!camera_ || !running_.load()) return Result::ERR_NOT_INIT;
        if (!cap_stream_) return Result::ERR_CFG;
        const auto t0 = std::chrono::steady_clock::now();
        libcamera::Request* req = camera_->createRequest().release();
        if (!req) return Result::ERR_NOMEM;
        // 快速抓拍 req 需包含所有 active 流的 buffer(rpi vc4 要求), 用每流的第 cap_buf_idx_ 个 buffer
        for (size_t k = 0; k < streams_.size(); ++k) {
            auto* st = streams_[k].stream;
            if (!st) continue;
            const auto& bufs = alloc_->buffers(st);
            if (bufs.size() <= cap_buf_idx_) { delete req; return Result::ERR_CFG; }
            if (req->addBuffer(st, bufs[cap_buf_idx_].get()) < 0) { delete req; return Result::ERR_PROTO; }
        }
        // 锁定短曝光, 保证帧快速返回
        req->controls().set(libcamera::controls::AeEnable, false);
        req->controls().set(libcamera::controls::ExposureTime, 20000);   // 20ms
        applyRoi(req);   // 抓拍也应用当前 ROI(数字变焦)
        capturing_.store(true);
        cap_done_.store(false);
        cap_req_ = req;   // 记录拍照 req(区分于视频循环 req)
        camera_->queueRequest(req);   // 摄像头保持运行, 视频零中断
        {
            std::unique_lock<std::mutex> lk(cap_mtx_);
            const bool done = cap_cv_.wait_for(lk, std::chrono::milliseconds(500), [this] { return cap_done_.load(); });
            if (!done) std::cerr << "[camera] fast capture TIMEOUT" << std::endl;
        }
        capturing_.store(false);
        delete req;
        saveCapture();
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0).count();
        std::cerr << "[camera] fast capture saved, video uninterrupted in " << ms << "ms" << std::endl;
        return Result::OK;
    }

    // 全像素抓拍: 切 4608x2592 全像素模式抓拍一帧, 然后切回视频(中断 ~0.8s)
    Result triggerFullresCapture() override {
        if (sim_mode_) {
            std::cout << "[camera] fullres capture requested (simulation, no camera)" << std::endl;
            return Result::OK;
        }
        if (!camera_) return Result::ERR_NOT_INIT;
        const auto t0 = std::chrono::steady_clock::now();
        auto mark = [&t0](const char* tag) {
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - t0).count();
            std::cerr << "[camera] cap-" << tag << " +" << ms << "ms" << std::endl;
        };
        auto restoreVideo = [this]() -> bool {
            if (!configureStreams()) return false;
            camera_->start();
            for (auto* r : requests_) camera_->queueRequest(r);
            return true;
        };
        capture_pending_.store(true);   // 拍照期间禁止视频 requeue: 加速 stop, 消除 Stopping 竞态
        try {
            camera_->stop();
            mark("stop");
            // 全分辨率拍照: 使用 init 时预生成的配置, 跳过 generateConfiguration + validate
            if (!still_cfg_) { capture_pending_.store(false); restoreVideo(); return Result::ERR_CFG; }
            if (camera_->configure(still_cfg_.get()) < 0) { capture_pending_.store(false); restoreVideo(); return Result::ERR_CFG; }
            mark("still-configure");
            auto still_alloc = std::make_unique<libcamera::FrameBufferAllocator>(camera_);
            libcamera::Stream* s0 = still_cfg_->at(0).stream();
            if (still_alloc->allocate(s0) < 0) { capture_pending_.store(false); restoreVideo(); return Result::ERR_NOMEM; }
            mark("still-alloc");
            libcamera::Request* req = camera_->createRequest().release();
            if (!req) { capture_pending_.store(false); restoreVideo(); return Result::ERR_NOMEM; }
            const auto& bufs = still_alloc->buffers(s0);
            if (bufs.empty() || req->addBuffer(s0, bufs[0].get()) < 0) { capture_pending_.store(false); restoreVideo(); return Result::ERR_PROTO; }
            // 单帧拍照: 锁定短曝光(AE 自动在暗环境会用到 >1s 长曝光, 导致拍照与 stop 都变慢)
            req->controls().set(libcamera::controls::AeEnable, false);
            req->controls().set(libcamera::controls::ExposureTime, 20000);  // 固定20ms
            capturing_.store(true);
            cap_done_.store(false);
            cap_req_ = req;   // 记录全像素拍照 req
            camera_->start();
            camera_->queueRequest(req);
            mark("still-start");
            {
                std::unique_lock<std::mutex> lk(cap_mtx_);
                const bool done = cap_cv_.wait_for(lk, std::chrono::milliseconds(1500), [this] { return cap_done_.load(); });
                if (!done) std::cerr << "[camera] still frame TIMEOUT" << std::endl;
            }
            mark("still-frame");
            // 拷贝全分辨率帧并保存照片
            capture_w_ = still_cfg_->at(0).size.width;
            capture_h_ = still_cfg_->at(0).size.height;
            copyStillBuffer(bufs[0].get());
            saveCapture();
            camera_->stop();
            capturing_.store(false);
            delete req;
            still_alloc.reset();
            mark("still-stop");
            if (!restoreVideo()) { capture_pending_.store(false); return Result::ERR_CFG; }
            mark("video-restored");
            capture_pending_.store(false);
        } catch (const std::exception& e) {
            std::cerr << "[camera] capture exception: " << e.what() << std::endl;
            capturing_.store(false);
            capture_pending_.store(false);
            try { restoreVideo(); } catch (...) {}
            return Result::ERR_DEVICE;
        }
        return Result::OK;
    }

    // 从全分辨率拍照 buffer 拷贝 NV12 帧(Y+UV plane)到 capture_data_
    void copyStillBuffer(const libcamera::FrameBuffer* buf) {
        if (!buf || capture_w_ == 0 || capture_h_ == 0) return;
        capture_data_.assign((size_t)capture_w_ * capture_h_ * 3 / 2, 0);
        const auto& planes = buf->planes();
        const size_t ysize = (size_t)capture_w_ * capture_h_;
        auto copyPlane = [this, &planes](size_t pi, size_t off, size_t len) {
            const auto& pl = planes[pi];
            void* m = mmap(nullptr, pl.length, PROT_READ, MAP_SHARED, pl.fd.get(), pl.offset);
            if (m != MAP_FAILED) {
                std::memcpy(capture_data_.data() + off, m, std::min((size_t)pl.length, len));
                munmap(m, pl.length);
            }
        };
        copyPlane(0, 0, ysize);
        if (planes.size() > 1) copyPlane(1, ysize, capture_data_.size() - ysize);
    }

    // 保存照片: NV12 原始帧 + 后台串行 JPEG 编码(单 worker, 不阻塞快门, 不堆积线程)
    void saveCapture() {
        if (capture_data_.empty()) return;
        mkdir(photo_dir_.c_str(), 0755);   // 目录不存在时创建
        prunePhotos();
        const long long ts = (long long)std::chrono::system_clock::now().time_since_epoch().count();
#ifdef HAVE_JPEG
        // 照片入队(NV12 写文件 + JPEG 编码)由后台单 worker 串行处理,
        // 不阻塞拍照返回(避免 18MB NV12 磁盘写入拖慢全像素切换)
        JpegJob job;
        job.data = std::make_shared<std::vector<uint8_t>>(std::move(capture_data_));
        job.w = capture_w_; job.h = capture_h_; job.ts = ts;
        const size_t queued_size = job.data->size();   // move 前记录(打印用)
        {
            std::lock_guard<std::mutex> lk(jpeg_mtx_);
            if (jpeg_queue_.size() >= kMaxJpegQueue) jpeg_queue_.pop_front();   // 队列满丢最旧
            jpeg_queue_.push_back(std::move(job));
        }
        jpeg_cv_.notify_all();
        if (!jpeg_thread_.joinable()) jpeg_thread_ = std::thread([this] { jpegWorker(); });   // 懒启动
        std::cerr << "[camera] photo queued " << capture_w_ << "x" << capture_h_ << " " << queued_size << "B" << std::endl;
#else
        (void)ts;
        (void)capture_w_; (void)capture_h_;
#endif
    }

    // 限制照片目录文件数, 删除最旧的(文件名含时间戳, 字典序≈时间序)
    void prunePhotos() {
        DIR* d = opendir(photo_dir_.c_str());
        if (!d) return;
        std::vector<std::string> names;
        struct dirent* e;
        while ((e = readdir(d)) != nullptr) {
            std::string n = e->d_name;
            if (n.size() > 20 && (n.rfind(".nv12") != std::string::npos || n.rfind(".jpg") != std::string::npos))
                names.push_back(photo_dir_ + "/" + n);
        }
        closedir(d);
        if (names.size() <= kMaxPhotos) return;
        std::sort(names.begin(), names.end());
        for (size_t i = 0; i < names.size() - kMaxPhotos; ++i) ::remove(names[i].c_str());
    }

#ifdef HAVE_JPEG
    // 照片后台串行保存 worker: 单线程写 NV12 文件 + JPEG 编码, 避免线程堆积与拍照阻塞
    void jpegWorker() {
        while (true) {
            JpegJob job;
            {
                std::unique_lock<std::mutex> lk(jpeg_mtx_);
                jpeg_cv_.wait(lk, [this] { return !jpeg_queue_.empty() || !jpeg_run_.load(); });
                if (jpeg_queue_.empty()) { if (!jpeg_run_.load()) break; continue; }
                job = std::move(jpeg_queue_.front());
                jpeg_queue_.pop_front();
            }
            // 写 NV12 原始帧文件
            char nv_path[256];
            snprintf(nv_path, sizeof(nv_path), "%s/pifpv_capture_%lld_%ux%u.nv12",
                     photo_dir_.c_str(), job.ts, job.w, job.h);
            FILE* f = fopen(nv_path, "wb");
            if (f) {
                fwrite(job.data->data(), 1, job.data->size(), f);
                fclose(f);
                std::cerr << "[camera] photo saved: " << nv_path << " " << job.w << "x" << job.h
                          << " " << job.data->size() << "B" << std::endl;
            } else {
                std::cerr << "[camera] save photo failed: " << std::strerror(errno) << std::endl;
            }
            // JPEG 编码
            encodeJpegToFile(job.data, job.w, job.h, job.ts);
        }
    }

    // NV12 -> RGB 逐行 -> JPEG(质量90); 逐行转换避免全分辨率大 RGB 缓冲(Zero 2W 内存紧张)
    void encodeJpegToFile(std::shared_ptr<std::vector<uint8_t>> nv12, uint32_t w, uint32_t h, long long ts) {
        const size_t px = (size_t)w * h;
        if (!nv12 || nv12->size() < px * 3 / 2) return;
        char path[256];
        snprintf(path, sizeof(path), "%s/pifpv_capture_%lld_%ux%u.jpg", photo_dir_.c_str(), ts, w, h);
        try {
            jpeg_compress_struct cinfo{};
            jpeg_error_mgr jerr{};
            cinfo.err = jpeg_std_error(&jerr);
            jpeg_create_compress(&cinfo);
            FILE* f = fopen(path, "wb");
            if (!f) { jpeg_destroy_compress(&cinfo); return; }
            jpeg_stdio_dest(&cinfo, f);
            cinfo.image_width = w;
            cinfo.image_height = h;
            cinfo.input_components = 3;
            cinfo.in_color_space = JCS_RGB;
            jpeg_set_defaults(&cinfo);
            jpeg_set_quality(&cinfo, 90, TRUE);
            jpeg_start_compress(&cinfo, TRUE);

            const uint8_t* Y = nv12->data();
            const uint8_t* UV = nv12->data() + px;
            std::vector<uint8_t> rgb((size_t)w * 3);   // 单行 RGB 缓冲
            while (cinfo.next_scanline < h) {
                const uint32_t y = cinfo.next_scanline;
                const uint8_t* yline = Y + (size_t)y * w;
                const uint8_t* uvline = UV + (size_t)(y >> 1) * w;   // NV12 UV 行每行 w 字节(交错)
                for (uint32_t x = 0; x < w; x += 2) {
                    const int32_t d = uvline[x] - 128;      // U
                    const int32_t e = uvline[x + 1] - 128;  // V
                    for (int dy = 0; dy < 2; ++dy) {
                        const int32_t c = yline[x + dy] - 16;
                        int32_t r = (298 * c + 409 * e + 128) >> 8;
                        int32_t g = (298 * c - 100 * d - 208 * e + 128) >> 8;
                        int32_t b = (298 * c + 516 * d + 128) >> 8;
                        uint8_t* pxo = rgb.data() + ((size_t)(x + dy) * 3);
                        pxo[0] = (uint8_t)(r < 0 ? 0 : (r > 255 ? 255 : r));
                        pxo[1] = (uint8_t)(g < 0 ? 0 : (g > 255 ? 255 : g));
                        pxo[2] = (uint8_t)(b < 0 ? 0 : (b > 255 ? 255 : b));
                    }
                }
                JSAMPROW row = rgb.data();
                jpeg_write_scanlines(&cinfo, &row, 1);
            }
            jpeg_finish_compress(&cinfo);
            fclose(f);
            jpeg_destroy_compress(&cinfo);
            std::cerr << "[camera] photo jpeg: " << path << std::endl;
        } catch (const std::exception& e) {
            std::cerr << "[camera] jpeg encode failed: " << e.what() << std::endl;
        }
    }
#endif

    Result setControl(uint16_t, const uint8_t*, size_t) override { return Result::OK; }
    // ---- 查询 ----
    uint32_t exposureUs() const override { return exposure_us_.load(); }
    float    gain() const override { return gain_.load(); }
    uint32_t sensorFps() const override { return sensor_fps_.load(); }
    uint8_t  streamFps(size_t index) const override {
        return index < streams_.size() ? streams_[index].fps : 0;
    }
    size_t streamCount() const override { return streams_.size(); }
    bool streamEnabled(size_t index) const override {
        return index < streams_.size() && streams_[index].enabled;
    }
    bool roi(float& x, float& y, float& w, float& h) const override {
        std::lock_guard<std::mutex> lk(roi_mtx_);
        x = roi_x_; y = roi_y_; w = roi_w_; h = roi_h_;
        return roi_set_;
    }
    Status status() const override {
        Status s;
        s.fps = (uint8_t)sensor_fps_.load();
        s.exposure_us = exposure_us_.load();
        s.gain = gain_.load();
        s.capturing = false;
        return s;
    }
    // 模拟出帧(无摄像头时): 按全局帧率给每流发假帧(含抽帧)
    void simLoop() {
        const auto period = std::chrono::microseconds(1000000 / std::max(1u, sensor_fps_.load()));
        auto next = std::chrono::steady_clock::now();
        std::vector<uint8_t> dummy(1920 * 1080 * 3 / 2, 0);
        while (running_.load()) {
            if (cb_) {
                for (size_t i = 0; i < streams_.size(); ++i) {
                    auto& st = streams_[i];
                    if (!st.enabled) continue;
                    const uint32_t div = std::max(1u, sensor_fps_.load() / std::max(1u, (uint32_t)st.fps));
                    if (++st.send_cnt % div != 0) continue;
                    Frame f;
                    f.width = st.width; f.height = st.height; f.stride = st.width;
                    f.size = st.width * st.height * 3 / 2;
                    f.sequence = st.seq++;
                    f.timestamp_us = (int64_t)std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now().time_since_epoch()).count();
                    f.data = dummy.data();
                    cb_(i, f);
                }
            }
            next += period;
            const auto now = std::chrono::steady_clock::now();
            if (now < next) std::this_thread::sleep_until(next);
            else next = now;
        }
    }

    FrameCallback cb_;
    std::string photo_dir_ = "/tmp";   // 抓拍照片目录(默认临时目录)
    bool sim_mode_ = false;
    AppConfig::CameraCfg cam_cfg_;
    struct StreamState {
        bool enabled = false;
        uint32_t width = 640, height = 360;
        uint8_t fps = 30;
        libcamera::Stream* stream = nullptr;
        uint32_t seq = 0, send_cnt = 0, warmup = 0;
    };
    std::vector<StreamState> streams_;
    std::atomic<bool> running_{false};
    bool camera_started_ = false;
    std::mutex camera_stop_mtx_;
    std::thread sim_thread_;
    std::unique_ptr<libcamera::CameraManager> cm_;
    std::shared_ptr<libcamera::Camera> camera_;
    std::unique_ptr<libcamera::CameraConfiguration> config_;
    std::unique_ptr<libcamera::FrameBufferAllocator> alloc_;
    std::vector<libcamera::Request*> requests_;
    std::unordered_map<const libcamera::FrameBuffer*, std::vector<std::pair<uint8_t*, size_t>>> mmaps_;
    std::unordered_map<const libcamera::FrameBuffer*, int> buffer_fd_;   // buffer -> dma-buf fd(零拷贝)
    std::atomic<bool> capturing_{false};   // 是否正在拍照
    std::atomic<bool> cap_done_{false};    // 拍照单帧完成
    std::atomic<bool> capture_pending_{false};  // 拍照/切配置期间禁止视频 requeue
    std::mutex cap_mtx_;
    std::condition_variable cap_cv_;
    std::atomic<bool> ae_enable_{true};
    std::atomic<uint32_t> exposure_us_{0};
    std::atomic<float> gain_{0};
    std::atomic<uint32_t> sensor_fps_{30};
    // ---- ROI 数字变焦(ScalerCrop) ----
    libcamera::Rectangle sensor_area_{};   // ScalerCrop 参考区域(完整 sensor 输出)
    bool sensor_area_valid_ = false;
    mutable std::mutex roi_mtx_;
    float roi_x_ = 0.0f, roi_y_ = 0.0f, roi_w_ = 1.0f, roi_h_ = 1.0f;
    bool roi_set_ = false;   // 是否有生效的 ROI(非全帧)
    std::vector<std::vector<uint8_t>> frame_buf_;   // 每流一个完整 NV12 缓冲(多 plane 合并)
    std::vector<uint8_t> capture_data_;   // 全分辨率照片数据(NV12)
    uint32_t capture_w_ = 0, capture_h_ = 0;   // 照片尺寸
    libcamera::Stream* cap_stream_ = nullptr;   // 快速抓拍用视频流(分辨率最大者)
    uint32_t cap_w_ = 0, cap_h_ = 0;            // 快速抓拍流尺寸
    size_t cap_buf_idx_ = 4;                    // 快速抓拍专用 buffer 索引(第5个)
    libcamera::Request* cap_req_ = nullptr;     // 当前拍照 req(libcamera 复用 Stream 指针, 用 req 指针区分)
    std::unique_ptr<libcamera::CameraConfiguration> still_cfg_; // 预生成全分辨率拍照配置(init 时缓存)
    // ---- JPEG 后台串行编码 ----
    struct JpegJob {
        std::shared_ptr<std::vector<uint8_t>> data;
        uint32_t w = 0, h = 0;
        long long ts = 0;
    };
    std::mutex jpeg_mtx_;
    std::condition_variable jpeg_cv_;
    std::deque<JpegJob> jpeg_queue_;
    std::thread jpeg_thread_;
    std::atomic<bool> jpeg_run_{true};
    static constexpr size_t kMaxJpegQueue = 4;   // JPEG 编码队列上限(满则丢最旧)
    static constexpr size_t kMaxPhotos = 50;     // 照片目录保留上限(自动清理最旧)
};


} // namespace

std::unique_ptr<Camera> createCamera() { return std::make_unique<CameraImpl>(); }
