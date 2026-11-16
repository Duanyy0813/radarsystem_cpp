#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <vector>

// 串口原始字节的「整帧切片」（纯 C++，无 Qt 依赖，便于离线单测）。
//
// 为什么需要它：
//   录制窗口的起点/终点几乎必然落在某个雷达帧的传输中途 —— 那一帧的头或尾字节
//   在窗口之外，huawei.dat 里就只剩一个残帧。残帧有两个害处：
//     1. 数据本身不完整（chirp 数凑不满 3072），下游做 FFT/CFAR 没有任何意义；
//     2. huawei_timestamps.csv 一行对应一帧，下游按第 i 行去 raw 里取第 i 帧时，残帧会让
//        后面所有帧整体错位一格 —— 这类错误不会报错，只会让结果全错。
//   所以 huawei.dat 只写整帧：帧首之前的字节、未收齐的帧尾一律丢弃。
//
// 帧边界判定与 RadarParser 完全一致（同一份串口协议）：
//   包 = "ICLH" + payloadLen(u16 小端 @+4) + payload + "ICLT"，每包 2 个 chirp；
//   chirp 头 4 字节（byte2/3 的低 12 位 = 采样数/2 - 1），尾 4 字节（byte2 高 4 位 = frameNum）；
//   frameNum 变化即帧边界，一帧固定 3072 chirps = 1536 包。
//
// 关键约定：一帧只有在「看到下一帧的首包」时才算收全（= 解析器收尾的时机）。
// 因此写进 raw 的帧集合与 huawei_timestamps.csv 的行严格一一对应：
//   多一帧会让 raw 末尾多出 csv 没有的一帧，少一帧会让下游错位。
class RawFrameSlicer
{
public:
    // 整帧出口。返回 false 表示落盘失败（调用方自行记录错误），切片器继续工作。
    using Sink = std::function<bool(const char *data, std::size_t size)>;

    // 与 RadarProtocol::kChirpsPerFrame 一致（128 多普勒循环 x 24 虚拟天线）。
    static constexpr int kChirpsPerFrame = 3072;
    static constexpr int kPacketsPerFrame = kChirpsPerFrame / 2; // 每包 2 chirp
    // payload 上限：128 采样时是 528 字节，留足余量挡住把随机字节当包头的情况
    static constexpr std::size_t kMaxPayload = 8192;

    void begin(Sink sink)
    {
        sink_ = std::move(sink);
        buf_.clear();
        scan_ = 0;
        frameStart_ = 0;
        curFrameNum_ = -1;
        packets_ = 0;
        framePlen_ = 0;
        frameOk_ = true;
        received_ = 0;
        written_ = 0;
        writtenFrames_ = 0;
        droppedBytes_ = 0;
        droppedFrames_ = 0;
        badPackets_ = 0;
        failedWrites_ = 0;
        frameEnds_.clear();
    }

    // 串口原始字节（可任意切分，切在包头中间也没关系）
    void append(const void *data, std::size_t size)
    {
        if (!data || size == 0) {
            return;
        }
        received_ += size;
        const char *p = static_cast<const char *>(data);
        buf_.insert(buf_.end(), p, p + size);
        drain();
    }

    // 收尾：最后一组即使凑满 1536 包也不写 —— huawei_timestamps.csv 里不会有这一行
    // （解析器要等到下一帧的首包才收尾），写了就比 csv 多一帧。
    void end()
    {
        if (curFrameNum_ >= 0) {
            ++droppedFrames_;
        }
        buf_.clear();
        buf_.shrink_to_fit();
        curFrameNum_ = -1;
        packets_ = 0;
        frameStart_ = 0;
        scan_ = 0;
        // 以「收到 - 写进文件」收口：帧首游离字节、残帧、收尾未成帧的尾巴、
        // 以及落盘失败的字节都算剔除，保证 written + dropped == received。
        droppedBytes_ = received_ - written_;
    }

    // 采集收尾时的对齐：只保留前 n 个已写出的帧，返回文件应保留的字节数。
    // 停止采集那一刻，串口字节已经到齐但解析结果还在管线里排队，raw 于是可能
    // 比 huawei_timestamps.csv 多一两帧。这种帧虽然完整，却没有对应的 csv 行，留着同样会让
    // 下游错位，所以由调用方把文件截到这个字节数。
    std::int64_t keepFrames(std::int64_t n)
    {
        if (n < 0) {
            n = 0;
        }
        if (n >= writtenFrames_) {
            return written_;
        }
        const std::int64_t bytes = (n == 0) ? 0 : frameEnds_[std::size_t(n - 1)];
        droppedFrames_ += writtenFrames_ - n;
        written_ = bytes;
        writtenFrames_ = n;
        frameEnds_.resize(std::size_t(n));
        droppedBytes_ = received_ - written_;
        return bytes;
    }

    // 第 i 帧（0 起）写完之后的累计字节数 = 该帧在文件里的结束位置。
    // 第 i 帧的起始字节 = frameEnd(i-1)。落盘时要在时间戳表里记每帧的
    // byteOffset，就用这两个值算 —— 不能用 written()，因为此刻文件里
    // 可能已经比 csv 多写了一两帧（收尾时才会截掉）。
    std::int64_t frameEnd(std::int64_t i) const
    {
        if (i < 0) {
            return 0;
        }
        if (std::size_t(i) >= frameEnds_.size()) {
            return written_;
        }
        return frameEnds_[std::size_t(i)];
    }

    // ---- 统计（metadata 与日志用）----
    std::int64_t received() const { return received_; }        // 收到多少字节
    std::int64_t written() const { return written_; }          // 真正写进 raw 的字节
    std::int64_t writtenFrames() const { return writtenFrames_; } // 完整帧数
    std::int64_t droppedBytes() const { return droppedBytes_; }   // 剔除的字节（首尾残帧）
    std::int64_t droppedFrames() const { return droppedFrames_; }  // 剔除的残帧组数
    std::int64_t badPackets() const { return badPackets_; }        // 校验不过的包
    std::int64_t failedWrites() const { return failedWrites_; }    // 出口写失败次数

private:
    static constexpr std::size_t kNone = static_cast<std::size_t>(-1);

    std::size_t findHead(std::size_t from) const
    {
        if (buf_.size() < 4 || from > buf_.size() - 4) {
            return kNone;
        }
        const char *hit = static_cast<const char *>(
            std::memchr(buf_.data() + from, 'I', buf_.size() - from));
        while (hit) {
            const std::size_t at = std::size_t(hit - buf_.data());
            if (buf_.size() - at >= 4 && std::memcmp(hit, "ICLH", 4) == 0) {
                return at;
            }
            if (buf_.size() - at < 5) {
                return at; // 可能是被切开的半截包头，等下一批
            }
            hit = static_cast<const char *>(
                std::memchr(hit + 1, 'I', buf_.size() - at - 1));
        }
        return kNone;
    }

    std::size_t le16(std::size_t at) const
    {
        return std::size_t(static_cast<unsigned char>(buf_[at]))
             | (std::size_t(static_cast<unsigned char>(buf_[at + 1])) << 8);
    }

    // 解包内第一个 chirp：采样数 + frameNum，同时校验包长自洽
    bool decodeFirstChirp(std::size_t payloadAt, std::size_t plen, int *samples, int *frameNum) const
    {
        if (payloadAt + 4 > buf_.size()) {
            return false;
        }
        const unsigned char *h = reinterpret_cast<const unsigned char *>(buf_.data() + payloadAt);
        const int sampleNum = ((((h[2] & 0x0F) << 8) | h[3]) + 1) * 2;
        const std::size_t tailAt = 4 + std::size_t(sampleNum) * 2;
        if (tailAt + 4 > plen) {
            return false;
        }
        // 包内恰好两个同尺寸 chirp：2 x (头 4 + 采样 2n + 尾 4)
        if (plen != std::size_t(4 * sampleNum + 16)) {
            return false;
        }
        *frameNum = ((h[tailAt + 2] >> 4) & 0x0F) + 1;
        *samples = sampleNum;
        return true;
    }

    void startFrame(std::size_t at, int frameNum, std::size_t plen)
    {
        frameStart_ = at;
        curFrameNum_ = frameNum;
        packets_ = 0;
        framePlen_ = plen;
        frameOk_ = true;
    }

    void closeFrame(std::size_t endPos)
    {
        const std::size_t bytes = endPos - frameStart_;
        const bool complete = frameOk_ && packets_ == kPacketsPerFrame;
        if (complete && sink_) {
            if (sink_(buf_.data() + frameStart_, bytes)) {
                written_ += std::int64_t(bytes);
                frameEnds_.push_back(written_);
                ++writtenFrames_;
            } else {
                ++failedWrites_;
            }
        } else {
            droppedBytes_ += std::int64_t(bytes);
            ++droppedFrames_;
        }
    }

    void compact(std::size_t pos)
    {
        // 当前帧的起始字节必须留在缓冲里（它还没定论）；没有帧在手上时只保留
        // 尾部几个字节用于跨批拼包头。
        const std::size_t keepFrom = (curFrameNum_ >= 0) ? frameStart_ : pos;
        if (keepFrom > 0) {
            buf_.erase(buf_.begin(), buf_.begin() + std::ptrdiff_t(keepFrom));
            pos -= keepFrom;
            frameStart_ = 0;
        }
        scan_ = pos;
    }

    void drain()
    {
        std::size_t pos = scan_;
        while (true) {
            const std::size_t i = findHead(pos);
            if (i == kNone) {
                // 没有任何包头：只留最后 3 字节（"ICLH" 可能被切在两批之间）
                pos = buf_.size() > 3 ? buf_.size() - 3 : 0;
                break;
            }
            if (buf_.size() - i < 8) {
                pos = i;
                break;
            }
            const std::size_t plen = le16(i + 4);
            if (plen < 24 || plen > kMaxPayload) {
                pos = i + 1; // 不像有效包头，跳过重新找
                continue;
            }
            const std::size_t total = 8 + plen + 4;
            if (buf_.size() - i < total) {
                pos = i; // 半包，等下一批
                break;
            }
            if (std::memcmp(buf_.data() + i + 8 + plen, "ICLT", 4) != 0) {
                ++badPackets_;
                pos = i + 1;
                continue;
            }
            int samples = 0;
            int frameNum = 0;
            if (!decodeFirstChirp(i + 8, plen, &samples, &frameNum)) {
                ++badPackets_;
                pos = i + 1;
                continue;
            }

            if (curFrameNum_ < 0) {
                // 窗口内看到的第一个帧组：起点多半在窗口之前（残帧），结束时按包数判定
                startFrame(i, frameNum, plen);
            } else if (frameNum != curFrameNum_) {
                closeFrame(i);
                startFrame(i, frameNum, plen);
            } else if (plen != framePlen_) {
                frameOk_ = false; // 同一帧内包长不一致 → 该帧数据有问题，整帧不写
            }
            if (packets_ >= 2 * kPacketsPerFrame) {
                // frameNum 卡住不长（固件异常）：整组作废，从当前包重新起帧，防止缓冲无限增长
                closeFrame(i);
                startFrame(i, frameNum, plen);
            }

            ++packets_;
            pos = i + total;
        }
        compact(pos);
    }

    Sink sink_;
    std::vector<char> buf_;
    std::vector<std::int64_t> frameEnds_; // 每写完一帧后的累计字节数（收尾对齐用）
    std::size_t scan_ = 0;        // buf_ 内的扫描游标
    std::size_t frameStart_ = 0;  // 当前帧首字节在 buf_ 内的位置
    int curFrameNum_ = -1;
    int packets_ = 0;             // 当前帧已累计的包数
    std::size_t framePlen_ = 0;   // 当前帧首包的 payloadLen（帧内必须一致）
    bool frameOk_ = true;

    std::int64_t received_ = 0;
    std::int64_t written_ = 0;
    std::int64_t writtenFrames_ = 0;
    std::int64_t droppedBytes_ = 0;
    std::int64_t droppedFrames_ = 0;
    std::int64_t badPackets_ = 0;
    std::int64_t failedWrites_ = 0;
};
