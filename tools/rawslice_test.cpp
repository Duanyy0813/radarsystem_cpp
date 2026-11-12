// RawFrameSlicer 离线验证：拿真实采集的 raw_serial.dat 过一遍切片器，
// 检查写出的文件是否「从帧边界开始、到帧边界结束、只含完整帧」。
//
// 编译（MSYS2 UCRT64）：
//   g++ -std=c++17 -O2 tools/rawslice_test.cpp -I src -o build/rawslice_test.exe
// 运行：
//   build/rawslice_test.exe build_rel/captures/capture_2026-11-12_20-29-52/raw_serial.dat
//
// 判据：
//   1. 输出里没有任何残帧（帧组包数全部 = 1536，首尾无游离字节）
//   2. frameNum 逐帧 +1（证明没漏帧、没错位）
//   3. 不同切分粒度（任意切包、4096 / 65536 / 1 MB）写出结果完全一致
#include "RawFrameSlice.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace
{
struct Frame
{
    int frameNum = 0;
    int packets = 0;
    std::size_t start = 0;
    std::size_t bytes = 0;
    bool payloadOk = true;
};

struct ScanResult
{
    std::size_t totalBytes = 0;
    std::size_t headResidue = 0;   // 首个 ICLH 之前的字节
    std::size_t tailResidue = 0;   // 最后一个完整包之后的字节
    int bags = 0;
    int badTails = 0;
    std::vector<Frame> frames;
};

ScanResult scan(const std::vector<char> &d)
{
    ScanResult r;
    r.totalBytes = d.size();
    std::size_t pos = 0;
    int curNum = -1;
    Frame cur;
    while (true) {
        const char *hit = nullptr;
        for (std::size_t i = pos; i + 4 <= d.size(); ++i) {
            if (std::memcmp(d.data() + i, "ICLH", 4) == 0) {
                hit = d.data() + i;
                break;
            }
        }
        if (!hit) {
            break;
        }
        const std::size_t i = std::size_t(hit - d.data());
        if (r.bags == 0) {
            r.headResidue = i;
        }
        if (i + 8 > d.size()) {
            break;
        }
        const std::size_t plen = std::size_t(static_cast<unsigned char>(d[i + 4]))
                               | (std::size_t(static_cast<unsigned char>(d[i + 5])) << 8);
        const std::size_t total = 8 + plen + 4;
        if (i + total > d.size()) {
            break;
        }
        bool ok = std::memcmp(d.data() + i + 8 + plen, "ICLT", 4) == 0;
        int frameNum = 0;
        if (ok) {
            const unsigned char *h = reinterpret_cast<const unsigned char *>(d.data() + i + 8);
            const int samples = ((((h[2] & 0x0F) << 8) | h[3]) + 1) * 2;
            const std::size_t toff = 4 + std::size_t(samples) * 2;
            if (toff + 4 > plen) {
                ok = false;
            } else {
                frameNum = ((h[toff + 2] >> 4) & 0x0F) + 1;
            }
        }
        if (!ok) {
            ++r.badTails;
            pos = i + 1;
            continue;
        }
        ++r.bags;
        if (curNum < 0) {
            cur = Frame{};
            cur.frameNum = frameNum;
            cur.start = i;
            curNum = frameNum;
        } else if (frameNum != curNum) {
            cur.bytes = i - cur.start;
            r.frames.push_back(cur);
            cur = Frame{};
            cur.frameNum = frameNum;
            cur.start = i;
            curNum = frameNum;
        }
        ++cur.packets;
        pos = i + total;
    }
    if (curNum >= 0) {
        cur.bytes = pos - cur.start;
        r.frames.push_back(cur);
    }
    r.tailResidue = r.totalBytes - pos;
    return r;
}

bool readFile(const char *path, std::vector<char> *out)
{
    FILE *f = std::fopen(path, "rb");
    if (!f) {
        return false;
    }
    std::fseek(f, 0, SEEK_END);
    const long n = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    out->resize(std::size_t(n));
    const bool ok = n == 0 || std::fread(out->data(), 1, std::size_t(n), f) == std::size_t(n);
    std::fclose(f);
    return ok;
}

constexpr std::size_t kFrameBytes = 3072 * (2 * 128 + 14); // 829,440
} // namespace

int main(int argc, char **argv)
{
    if (argc < 2) {
        std::printf("用法: %s <raw_serial.dat> [切分字节数...]\n", argv[0]);
        return 2;
    }
    std::vector<char> input;
    if (!readFile(argv[1], &input)) {
        std::printf("读取失败: %s\n", argv[1]);
        return 2;
    }

    const ScanResult in = scan(input);
    int partialIn = 0;
    for (const Frame &f : in.frames) {
        if (f.packets != RawFrameSlicer::kPacketsPerFrame) {
            ++partialIn;
        }
    }
    std::printf("输入 %s\n", argv[1]);
    std::printf("  %zu 字节 | 包 %d | 帧组 %zu 个（残帧 %d 个）| 包头前导 %zu B / 尾部残余 %zu B\n",
                input.size(), in.bags, in.frames.size(), partialIn, in.headResidue, in.tailResidue);

    std::vector<std::size_t> chunkSizes;
    for (int i = 2; i < argc; ++i) {
        chunkSizes.push_back(std::size_t(std::strtoull(argv[i], nullptr, 10)));
    }
    if (chunkSizes.empty()) {
        chunkSizes = {4096, 65536, 1u << 20};
    }

    int failures = 0;
    std::vector<char> reference;
    bool haveRef = false;
    for (std::size_t chunk : chunkSizes) {
        RawFrameSlicer slicer;
        std::vector<char> out;
        out.reserve(input.size());
        slicer.begin([&out](const char *data, std::size_t size) {
            out.insert(out.end(), data, data + size);
            return true;
        });
        // 主循环按固定粒度喂；另外再模拟一次「切在包头中间」的错位喂法
        for (std::size_t off = 0; off < input.size(); off += chunk) {
            const std::size_t n = std::min(chunk, input.size() - off);
            slicer.append(input.data() + off, n);
        }
        slicer.end();

        const ScanResult res = scan(out);
        int partial = 0;
        bool seqOk = true;
        for (std::size_t k = 0; k < res.frames.size(); ++k) {
            if (res.frames[k].packets != RawFrameSlicer::kPacketsPerFrame) {
                ++partial;
            }
            if (k > 0 && (((res.frames[k].frameNum - res.frames[k - 1].frameNum) % 16) + 16) % 16 != 1) {
                seqOk = false;
            }
        }
        const bool headOk = res.headResidue == 0 && res.tailResidue == 0;
        const bool countOk = std::int64_t(res.frames.size()) == slicer.writtenFrames();
        const bool sizeOk = out.size() == std::size_t(slicer.written()) && out.size() == res.frames.size() * kFrameBytes;
        const bool acctOk = slicer.written() + slicer.droppedBytes() == slicer.received()
                         && slicer.received() == std::int64_t(input.size());

        std::printf("\n切分 %zu B:\n", chunk);
        std::printf("  输出 %zu B = %zu 帧 | 写帧 %lld | 剔除 %lld B / %lld 组\n",
                    out.size(), res.frames.size(),
                    static_cast<long long>(slicer.writtenFrames()),
                    static_cast<long long>(slicer.droppedBytes()),
                    static_cast<long long>(slicer.droppedFrames()));
        std::printf("  [%s] 无残帧（帧组全部 %d 包）\n", partial == 0 ? " ok " : "FAIL", RawFrameSlicer::kPacketsPerFrame);
        std::printf("  [%s] 首尾无游离字节（前导 %zu / 残余 %zu）\n", headOk ? " ok " : "FAIL",
                    res.headResidue, res.tailResidue);
        std::printf("  [%s] frameNum 逐帧 +1\n", seqOk ? " ok " : "FAIL");
        std::printf("  [%s] 字节数 = 帧数 x %zu（%zu vs %zu）\n", sizeOk ? " ok " : "FAIL",
                    kFrameBytes, out.size(), res.frames.size() * kFrameBytes);
        std::printf("  [%s] 写帧数与统计一致（%zu vs %lld）\n", countOk ? " ok " : "FAIL",
                    res.frames.size(), static_cast<long long>(slicer.writtenFrames()));
        std::printf("  [%s] 写 + 剔除 = 收到（%lld + %lld vs %lld）\n", acctOk ? " ok " : "FAIL",
                    static_cast<long long>(slicer.written()),
                    static_cast<long long>(slicer.droppedBytes()),
                    static_cast<long long>(slicer.received()));
        if (!(partial == 0 && headOk && seqOk && sizeOk && countOk && acctOk)) {
            ++failures;
        }

        if (!haveRef) {
            reference = out;
            haveRef = true;
        } else if (out != reference) {
            std::printf("  [FAIL] 与首个切分粒度的输出不一致（切分不该影响结果）\n");
            ++failures;
        }
    }

    // 再按伪随机粒度喂一遍：串口到达的批次本来就不等长，而且经常切在包头中间
    {
        RawFrameSlicer slicer;
        std::vector<char> out;
        out.reserve(input.size());
        slicer.begin([&out](const char *data, std::size_t size) {
            out.insert(out.end(), data, data + size);
            return true;
        });
        unsigned int seed = 12345u;
        std::size_t off = 0;
        while (off < input.size()) {
            seed = seed * 1103515245u + 12345u;
            const std::size_t n = std::min<std::size_t>((seed >> 8) % 90000u + 1u, input.size() - off);
            slicer.append(input.data() + off, n);
            off += n;
        }
        slicer.end();
        const bool same = haveRef && out == reference;
        std::printf("\n随机切分（1..90000 B，含切在包头中间）:\n");
        std::printf("  [%s] 输出与固定粒度完全一致（%zu B / %lld 帧）\n", same ? " ok " : "FAIL",
                    out.size(), static_cast<long long>(slicer.writtenFrames()));
        if (!same) {
            ++failures;
        }
    }

    // 收尾对齐：keepFrames(n) 只保留前 n 帧，且统计仍然对得上账
    {
        RawFrameSlicer slicer;
        std::vector<char> out;
        slicer.begin([&out](const char *data, std::size_t size) {
            out.insert(out.end(), data, data + size);
            return true;
        });
        for (std::size_t off = 0; off < input.size(); off += 65536) {
            slicer.append(input.data() + off, std::min<std::size_t>(65536, input.size() - off));
        }
        slicer.end();
        const std::int64_t before = slicer.writtenFrames();
        const std::int64_t keep = 10;
        const std::int64_t bytes = slicer.keepFrames(keep);
        const bool ok = before > keep
                     && bytes == keep * std::int64_t(kFrameBytes)
                     && slicer.written() == bytes
                     && slicer.writtenFrames() == keep
                     && slicer.written() + slicer.droppedBytes() == slicer.received()
                     && slicer.droppedFrames() >= before - keep;
        std::printf("\n收尾对齐 keepFrames(%lld):\n", static_cast<long long>(keep));
        std::printf("  [%s] 只留 %lld 帧 / %lld 字节，剔除计账自洽\n", ok ? " ok " : "FAIL",
                    static_cast<long long>(slicer.writtenFrames()),
                    static_cast<long long>(bytes));
        if (!ok) {
            ++failures;
        }
    }

    std::printf("\n结果：%s\n", failures == 0 ? "全部正常" : "有失败项");
    return failures == 0 ? 0 : 1;
}
