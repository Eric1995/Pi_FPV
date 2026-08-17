// encoder.cpp - 编码器类实现(v4l2_m2m H.264)
// 输入 NV12 帧 -> 硬件编码 -> 输出 H.264 码流回调。无设备时 simulation 透传。
#include "encoder.hpp"
#include <thread>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <chrono>
#include <cstring>
#include <cerrno>
#include <algorithm>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/poll.h>
#include <linux/videodev2.h>
#include <iostream>

#ifndef V4L2_CID_MPEG_VIDEO_BITRATE
#define V4L2_CID_MPEG_VIDEO_BITRATE 0x009909cf
#endif
#ifndef V4L2_CID_MPEG_VIDEO_GOP_SIZE
#define V4L2_CID_MPEG_VIDEO_GOP_SIZE 0x009909cb
#endif
#ifndef V4L2_CID_MPEG_VIDEO_BASE
#define V4L2_CID_MPEG_VIDEO_BASE 0x00990900
#endif
#ifndef V4L2_CID_MPEG_VIDEO_REPEAT_SEQ_HDR
#define V4L2_CID_MPEG_VIDEO_REPEAT_SEQ_HDR (V4L2_CID_MPEG_VIDEO_BASE + 256)
#endif

namespace {

class EncoderImpl : public Encoder {
public:
    ~EncoderImpl() override { stop(); }

    bool init(size_t index, const EncoderParams& params) override {
        index_ = index;
        params_ = params;
        fd_ = ::open(params.device.c_str(), O_RDWR, 0);
        if (fd_ < 0) {
            std::cout << "[encoder] " << params.device << " unavailable, simulation mode" << std::endl;
            sim_mode_ = true;
            enabled_ = true;
            return true;
        }
        if (!setupV4l2()) {
            std::cout << "[encoder] v4l2 setup failed, simulation mode" << std::endl;
            ::close(fd_);
            fd_ = -1;
            sim_mode_ = true;
            enabled_ = true;
            return true;
        }
        std::cout << "[encoder] idx=" << index << " " << params.width << "x" << params.height
                  << " V4L2 ready input_size=" << input_size_ << std::endl;
        enabled_ = true;
        return true;
    }
    void start() override {
        if (running_.exchange(true)) return;
        if (!sim_mode_) enc_thread_ = std::thread([this] { encLoop(); });
    }

    void stop() override {
        if (!running_.exchange(false)) return;
        if (enc_thread_.joinable()) enc_thread_.join();
        if (fd_ >= 0) {
            v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
            ioctl(fd_, VIDIOC_STREAMOFF, &t);
            t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            ioctl(fd_, VIDIOC_STREAMOFF, &t);
            for (auto m : out_mmap_) if (m) munmap(m, 0);
            out_mmap_.clear();
            ::close(fd_);
            fd_ = -1;
        }
    }

    void setEncodedCallback(EncodedCallback cb) override { cb_ = std::move(cb); }

    // 输入一帧: DMABUF 零拷贝直传摄像头 dma-buf 给编码器(simulation 时透传)
    void onFrame(const Frame& frame) override {
        if (frame.size == 0) return;   // 数据经 dmabuf_fd 零拷贝, 不依赖 frame.data
        if (sim_mode_) {
            if (cb_) {
                EncodedFrame ef;
                ef.size = frame.size;
                ef.sequence = seq_++;
                ef.is_keyframe = true;
                ef.data = frame.data;
                cb_(index_, ef);
            }
            ++frames_in_;
            return;
        }
        if (fd_ < 0) return;
        if (frame.dmabuf_fd < 0) { ++dropped_; return; }   // 无 dma-buf fd 无法零拷贝
        // 等待空闲输入 buffer(编码器 poll 线程回收后可用); 短超时丢帧保实时,
        // 避免长时间阻塞调用线程(libcamera 出帧线程)导致视频帧率被编码器拖累
        int index = -1;
        {
            std::unique_lock<std::mutex> lk(in_mtx_);
            if (!in_cv_.wait_for(lk, std::chrono::milliseconds(20),
                                 [this] { return !input_free_.empty(); })) {
                ++dropped_;
                return;
            }
            index = input_free_.front();
            input_free_.pop();
        }
        v4l2_plane planes[1]{};
        v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        buf.memory = V4L2_MEMORY_DMABUF;
        buf.index = index;
        buf.length = 1;
        buf.m.planes = planes;
        planes[0].m.fd = frame.dmabuf_fd;   // 零拷贝: 直接引用摄像头 dma-buf
        // 关键: bytesused 用编码器 S_FMT 确定的 input_size_(宽 16 对齐)而非帧原始尺寸;
        // libcamera 的 dma-buf(宽高都对齐)必然 >= 该值, 这样任意宽度(含854)都能匹配
        const size_t enc_size = input_size_ ? input_size_ : frame.size;
        planes[0].bytesused = enc_size;
        planes[0].length = enc_size;
        if (ioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
            { std::lock_guard<std::mutex> lk(in_mtx_); input_free_.push(index); }
            ++dropped_;
            return;
        }
        ++frames_in_;
    }

    // 编码线程: poll 输出队列 -> DQBUF 编码数据 -> 回调 -> 回收
    void encLoop() {
        while (running_.load()) {
            pollfd pfd{fd_, POLLIN, 0};
            if (poll(&pfd, 1, 500) <= 0) continue;
            // 回收编码器已处理完的输入 buffer(DMABUF), 供 onFrame 复用
            v4l2_plane in_planes[1]{};
            v4l2_buffer inbuf{};
            inbuf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
            inbuf.memory = V4L2_MEMORY_DMABUF;
            inbuf.length = 1;
            inbuf.m.planes = in_planes;
            if (ioctl(fd_, VIDIOC_DQBUF, &inbuf) == 0) {
                std::lock_guard<std::mutex> lk(in_mtx_);
                input_free_.push(inbuf.index);
                in_cv_.notify_all();
            }
            v4l2_plane planes[1]{};
            v4l2_buffer buf{};
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.length = 1;
            buf.m.planes = planes;
            if (ioctl(fd_, VIDIOC_DQBUF, &buf) < 0) continue;
            const size_t n = planes[0].bytesused;
            if (cb_ && n > 0) {
                EncodedFrame ef;
                ef.size = n;
                ef.sequence = seq_++;
                ef.is_keyframe = isKeyframe((const uint8_t*)out_mmap_[buf.index], n);
                ef.data = (const uint8_t*)out_mmap_[buf.index];
                cb_(index_, ef);
            }
            v4l2_buffer q = buf;
            ioctl(fd_, VIDIOC_QBUF, &q);
        }
    }
    // ---- 运行时控制 ----
    Result setBitrate(uint32_t b) override {
        if (sim_mode_ || fd_ < 0) { bitrate_ = b; return Result::OK; }
        v4l2_control c{};
        c.id = V4L2_CID_MPEG_VIDEO_BITRATE;
        c.value = (int)b;
        if (ioctl(fd_, VIDIOC_S_CTRL, &c) < 0) return Result::ERR_DEVICE;
        bitrate_ = b;
        return Result::OK;
    }
    Result setGop(uint32_t g) override {
        if (sim_mode_ || fd_ < 0) { gop_ = g; return Result::OK; }
        v4l2_control c{};
        c.id = V4L2_CID_MPEG_VIDEO_GOP_SIZE;
        c.value = (int)g;
        if (ioctl(fd_, VIDIOC_S_CTRL, &c) < 0) return Result::ERR_DEVICE;
        gop_ = g;
        return Result::OK;
    }
    Result setControl(uint32_t ctrl_id, int64_t value) override {
        if (sim_mode_ || fd_ < 0) return Result::OK;
        v4l2_control c{};
        c.id = ctrl_id;
        c.value = (int)value;
        return ioctl(fd_, VIDIOC_S_CTRL, &c) < 0 ? Result::ERR_DEVICE : Result::OK;
    }
    // 链路联动: 丢包>=15%时降码率(网络类回调)
    void onLinkChange(uint8_t loss_pct, int16_t rssi) override {
        last_loss_ = loss_pct;
        last_rssi_ = rssi;
        if (loss_pct >= 150) setBitrate(bitrate_ * 4 / 5);
    }
    Status status() const override {
        Status s;
        s.enabled = enabled_;
        s.fps = params_.fps;
        s.bitrate = bitrate_;
        s.curr_bitrate = bitrate_;
        s.gop = gop_;
        s.dropped = dropped_;
        return s;
    }
private:
    // 配置 m2m 输出(H.264)与输入(NV12)格式并分配 mmap buffers
    bool setupV4l2() {
        v4l2_format fmt{};
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        fmt.fmt.pix_mp.width = params_.width;
        fmt.fmt.pix_mp.height = params_.height;
        fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_H264;
        if (ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) return false;
        std::memset(&fmt, 0, sizeof(fmt));
        fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        fmt.fmt.pix_mp.width = params_.width;
        fmt.fmt.pix_mp.height = params_.height;
        fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
        // 关键: 设置 bytesperline = 帧 stride(854), 否则驱动默认对齐到 16 倍数(864)
        // 导致编码器 sizeimage 与摄像头 dma-buf(854) 尺寸不匹配、编码无输出
        fmt.fmt.pix_mp.plane_fmt[0].bytesperline = params_.width;
        if (ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) return false;
        input_size_ = fmt.fmt.pix_mp.plane_fmt[0].sizeimage;

        v4l2_requestbuffers rb{};
        rb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        rb.count = 4;
        rb.memory = V4L2_MEMORY_MMAP;
        if (ioctl(fd_, VIDIOC_REQBUFS, &rb) < 0) return false;
        for (unsigned i = 0; i < rb.count; ++i)
            if (!setupOutBuf(i)) return false;

        std::memset(&rb, 0, sizeof(rb));
        rb.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        rb.count = 4;
        rb.memory = V4L2_MEMORY_DMABUF;   // 零拷贝: 输入直接用摄像头 dma-buf, 不 mmap
        if (ioctl(fd_, VIDIOC_REQBUFS, &rb) < 0) return false;
        for (unsigned i = 0; i < rb.count; ++i) input_free_.push(i);   // 初始全部空闲

        v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
        if (ioctl(fd_, VIDIOC_STREAMON, &t) < 0) return false;
        t = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        if (ioctl(fd_, VIDIOC_STREAMON, &t) < 0) return false;
        // 使用编码器默认 SEPARATE 模式: SPS/PPS 作为独立参数集帧输出(干净可靠), 黑 IDR 由 fpv 层丢弃
        setBitrate(params_.bitrate);
        setGop(params_.gop);
        return true;
    }
    bool setupOutBuf(unsigned idx) {
        v4l2_plane planes[1]{};
        v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = idx;
        buf.length = 1;
        buf.m.planes = planes;
        if (ioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) return false;
        void* m = mmap(nullptr, planes[0].length, PROT_READ | PROT_WRITE,
                       MAP_SHARED, fd_, planes[0].m.mem_offset);
        if (m == MAP_FAILED) return false;
        out_mmap_.push_back((uint8_t*)m);
        out_sizes_.push_back(planes[0].length);
        return ioctl(fd_, VIDIOC_QBUF, &buf) >= 0;
    }


    // 检测 H.264 IDR 帧(NAL unit type 5)
    static bool isKeyframe(const uint8_t* d, size_t n) {
        for (size_t i = 0; i + 4 < n; ++i) {
            if (d[i] == 0 && d[i + 1] == 0 && d[i + 2] == 1 && (d[i + 3] & 0x1F) == 5) return true;
            if (d[i] == 0 && d[i + 1] == 0 && d[i + 2] == 0 && d[i + 3] == 1 && (d[i + 4] & 0x1F) == 5) return true;
        }
        return false;
    }

    size_t index_ = 0;
    EncoderParams params_;
    int fd_ = -1;
    bool sim_mode_ = false;
    bool enabled_ = false;
    size_t input_size_ = 0;
    std::vector<uint8_t*> out_mmap_;
    std::vector<size_t> out_sizes_;
    std::queue<unsigned> input_free_;   // DMABUF 输入空闲 buffer 队列(零拷贝)
    std::mutex in_mtx_;
    std::condition_variable in_cv_;
    std::atomic<bool> running_{false};
    std::thread enc_thread_;
    EncodedCallback cb_;
    uint32_t bitrate_ = 1000000;
    uint32_t gop_ = 30;
    uint32_t seq_ = 0;
    uint32_t frames_in_ = 0;
    std::atomic<uint32_t> dropped_{0};
    uint8_t last_loss_ = 0;
    int16_t last_rssi_ = 0;
};

} // namespace

std::unique_ptr<Encoder> createEncoder() { return std::make_unique<EncoderImpl>(); }
