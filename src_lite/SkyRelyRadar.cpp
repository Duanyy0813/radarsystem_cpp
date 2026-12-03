#include "SkyRelyRadar.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFont>
#include <QLinearGradient>
#include <QPainter>
#include <QRegularExpression>
#include <QSerialPort>
#include <QSerialPortInfo>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;

double idxToAngleDeg(int idx)
{
    double s = (idx < 64) ? (idx / 64.0) : ((idx - 128) / 64.0);
    s = std::max(-1.0, std::min(1.0, s));
    return std::asin(s) * 180.0 / kPi;
}

quint32 readU32(const char *p)
{
    return quint32(quint8(p[0])) | (quint32(quint8(p[1])) << 8)
           | (quint32(quint8(p[2])) << 16) | (quint32(quint8(p[3])) << 24);
}

// 高度着色：固定 -2 m（蓝）→ 0 m（绿）→ +2 m（红）。固定刻度比按帧内
// min/max 归一化更利于跨帧比较——人走进走出时颜色不会整体漂移。
QColor heightColor(double zM)
{
    double t = (zM + 2.0) / 4.0;
    t = std::max(0.0, std::min(1.0, t));
    if (t < 0.5) {
        const double u = t * 2.0;
        return QColor(int(56 + (86 - 56) * u),
                      int(126 + (200 - 126) * u),
                      int(220 + (118 - 220) * u));
    }
    const double u = (t - 0.5) * 2.0;
    return QColor(int(86 + (232 - 86) * u),
                  int(200 + (78 - 200) * u),
                  int(118 + (58 - 118) * u));
}

} // namespace

// ---------------------------------------------------------------------------
// SkyRelyParser
// ---------------------------------------------------------------------------

void SkyRelyParser::reset()
{
    buf_.clear();
    rangeRes_ = SkyRelyProtocol::kDefaultRangeRes;
    velRes_ = SkyRelyProtocol::kDefaultVelRes;
    status_.clear();
}

QStringList SkyRelyParser::takeStatusLines()
{
    const QStringList out = status_;
    status_.clear();
    return out;
}

void SkyRelyParser::scanText(const QByteArray &chunk)
{
    if (chunk.isEmpty()) {
        return;
    }
    const QString text = QString::fromLatin1(chunk);
    const QStringList lines = text.split(QRegularExpression(QStringLiteral("[\\r\\n]+")),
                                         Qt::SkipEmptyParts);
    static const QRegularExpression kv(QStringLiteral("^[A-Za-z][A-Za-z0-9_]*=\\S*$"));
    static const QRegularExpression number(QStringLiteral("([0-9]+(?:\\.[0-9]+)?)"));
    for (const QString &rawLine : lines) {
        const QString line = rawLine.trimmed();
        if (!kv.match(line).hasMatch()) {
            continue;
        }
        status_.append(line);
        auto valueAfter = [&](const QString &prefix) -> double {
            if (!line.startsWith(prefix)) {
                return -1.0;
            }
            const auto m = number.match(line.mid(prefix.size()));
            return m.hasMatch() ? m.captured(1).toDouble() : -1.0;
        };
        if (line.startsWith(QStringLiteral("RangeRes="))) {
            const double v = valueAfter(QStringLiteral("RangeRes="));
            if (v > 0.0) {
                rangeRes_ = float(v);
            }
        } else if (line.startsWith(QStringLiteral("VelRes="))) {
            const double v = valueAfter(QStringLiteral("VelRes="));
            if (v > 0.0) {
                velRes_ = float(v);
            }
        }
    }
}

bool SkyRelyParser::parseFrame(const QByteArray &raw, float rangeRes, float velRes,
                               SkyRelyFrame *out)
{
    if (raw.size() < 6 + 6) {
        return false;
    }
    if (quint8(raw.at(0)) != SkyRelyProtocol::kHead0
        || quint8(raw.at(1)) != SkyRelyProtocol::kHead1) {
        return false;
    }
    const quint32 len = readU32(raw.constData() + 2);
    if (int(len) != raw.size() - 6) {
        return false;
    }
    const char *p = raw.constData() + 6;
    // 只接受「单个 TLV、类型 1（目标点）」：点云模式的固定形态
    if (p[2] != 1 || p[3] != 1) {
        return false;
    }
    const int n = int(quint8(p[4])) | (int(quint8(p[5])) << 8);
    if (int(len) != 6 + n * SkyRelyProtocol::kTargetBytes) {
        return false;
    }

    SkyRelyFrame f;
    f.deviceTimeMs = quint16(quint8(p[0])) | (quint16(quint8(p[1])) << 8);
    f.rangeRes = rangeRes;
    f.velRes = velRes;
    f.pointCount = n;
    f.raw = raw;
    f.points.reserve(n);
    const char *q = p + 6;
    for (int i = 0; i < n; ++i, q += SkyRelyProtocol::kTargetBytes) {
        const int d1 = int(quint8(q[0])) | (int(quint8(q[1])) << 8);
        const int d2 = int(quint8(q[2]));
        const int d3 = int(quint8(q[3]));
        const int d4 = int(quint8(q[4]));
        const quint32 pow = readU32(q + 5);

        SkyRelyPoint pt;
        pt.range = float(d1) * rangeRes;
        pt.velocity = float(d2 - 32) * velRes;
        pt.azDeg = float(idxToAngleDeg(d3));
        pt.elDeg = float(idxToAngleDeg(d4));
        pt.power = pow;
        const double az = double(pt.azDeg) * kPi / 180.0;
        const double el = double(pt.elDeg) * kPi / 180.0;
        const double r = double(pt.range);
        pt.x = float(r * std::cos(el) * std::cos(az));
        pt.y = float(r * std::cos(el) * std::sin(az));
        pt.z = float(r * std::sin(el));
        f.points.append(pt);
    }
    if (out) {
        *out = f;
    }
    return true;
}

QVector<SkyRelyFrame> SkyRelyParser::feed(const QByteArray &data)
{
    QVector<SkyRelyFrame> frames;
    buf_.append(data);

    for (int guard = 0; guard < 1024; ++guard) {
        const int i = buf_.indexOf(QByteArray(1, char(SkyRelyProtocol::kHead0))
                                       + QByteArray(1, char(SkyRelyProtocol::kHead1)));
        if (i < 0) {
            // 没有帧头：保留末尾可能是半个帧头的 0x55，其余按状态文本处理
            if (!buf_.isEmpty()
                && quint8(buf_.at(buf_.size() - 1)) == SkyRelyProtocol::kHead0) {
                if (buf_.size() > 1) {
                    scanText(buf_.left(buf_.size() - 1));
                }
                buf_ = buf_.right(1);
            } else {
                scanText(buf_);
                buf_.clear();
            }
            break;
        }
        if (i > 0) {
            scanText(buf_.left(i));
            buf_.remove(0, i);
        }
        if (buf_.size() < 6) {
            break;
        }
        const quint32 len = readU32(buf_.constData() + 2);
        // 6 = time(2) + numTLV(1) + type(1) + num(2)，即「本帧 0 个目标」。
        // 空场景是完全合法的帧，不能当坏帧丢掉（否则界面一直停在等待首帧）。
        if (len < 6 || len > 65536) {
            buf_.remove(0, 1);
            continue;
        }
        const int total = int(6 + len);
        if (buf_.size() < total) {
            break;
        }
        SkyRelyFrame f;
        if (parseFrame(buf_.left(total), rangeRes_, velRes_, &f)) {
            frames.append(f);
            buf_.remove(0, total);
        } else {
            // 假帧头：丢一个字节重新同步
            buf_.remove(0, 1);
        }
    }
    return frames;
}

// ---------------------------------------------------------------------------
// 预览渲染
// ---------------------------------------------------------------------------

QImage renderSkyRelyCloud(const QVector<SkyRelyPoint> &points, float maxRangeM,
                          int size, const QString &overlay,
                          double yawDeg, double pitchDeg, double zoom,
                          const SkyRelyViewBox *viewBox)
{
    size = std::max(160, std::min(1024, size));
    const double maxR = (maxRangeM > 0.5f) ? double(maxRangeM) : 4.0;
    const double yaw = yawDeg * kPi / 180.0;
    const double pitch = std::max(-10.0, std::min(85.0, pitchDeg)) * kPi / 180.0;
    zoom = std::max(0.25, std::min(8.0, zoom));

    QImage img(size, size, QImage::Format_RGB32);
    img.fill(QColor(12, 14, 18));
    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing, true);

    // 相机：先绕 Z 轴偏航，再按俯仰压缩，屏幕 y 向上为+高度。
    const double cosY = std::cos(yaw), sinY = std::sin(yaw);
    const double sinP = std::sin(pitch), cosP = std::cos(pitch);
    auto pu = [&](double x, double y) { return x * cosY - y * sinY; };
    auto pv = [&](double x, double y) { return x * sinY + y * cosY; };
    auto pz = [&](double x, double y, double z) { return pv(x, y) * sinP + z * cosP; };

    // 取景：给定 viewBox 时用固定范围（比例不随点云/旋转变化），只画范围内
    // 的点；否则按当前帧自动取景（仅工作线程缩略图用）。自动取景只用
    // range ≤ maxR 的点（更远的不画），半径取 90% 分位，避免野点拉空画面。
    const bool fixedView = viewBox && viewBox->halfX > 0.0 && viewBox->halfY > 0.0;
    double cx = 0.0, cy = 0.0, cz = 0.0;
    double radius = 0.0;
    if (fixedView) {
        cx = viewBox->centerX;
        cy = viewBox->centerY;
        cz = viewBox->centerZ;
        // 包围球：任意旋转下这个长方体都完整入画
        radius = std::sqrt(viewBox->halfX * viewBox->halfX + viewBox->halfY * viewBox->halfY
                           + viewBox->halfZ * viewBox->halfZ);
    } else {
        int n = 0;
        for (const SkyRelyPoint &pt : points) {
            if (pt.range > maxR + 1e-3f) {
                continue;
            }
            cx += pt.x;
            cy += pt.y;
            cz += pt.z;
            ++n;
        }
        if (n > 0) {
            cx /= n;
            cy /= n;
            cz /= n;
        }
        const double cu = pu(cx, cy);
        const double ct = pz(cx, cy, cz);
        std::vector<double> dists;
        dists.reserve(size_t(n));
        for (const SkyRelyPoint &pt : points) {
            if (pt.range > maxR + 1e-3f) {
                continue;
            }
            const double du = pu(pt.x, pt.y) - cu;
            const double dt = pz(pt.x, pt.y, pt.z) - ct;
            dists.push_back(std::hypot(du, dt));
        }
        radius = 0.05;   // 点很少/全挤在一起时仍给一个能看清的最小视场
        if (!dists.empty()) {
            const size_t hi = size_t(std::max<size_t>(0, dists.size() * 90 / 100));
            std::nth_element(dists.begin(), dists.begin() + std::min(hi, dists.size() - 1),
                             dists.end());
            radius = std::max(radius, dists[std::min(hi, dists.size() - 1)]);
        }
    }
    const double cu = pu(cx, cy);
    const double ct = pz(cx, cy, cz);
    const double scale = size * 0.42 / radius * zoom;
    const double ox = size * 0.5;
    const double oy = size * 0.5;
    auto proj = [&](double x, double y, double z) {
        return QPointF(ox + (pu(x, y) - cu) * scale,
                       oy - (pz(x, y, z) - ct) * scale);
    };

    // XYZ 三面网格（参考 matplotlib 的 3D 画法）：底面 XY（z=zmin）+
    // 远端两面墙（x=xmax 的 YZ 面、y=ymax 的 XZ 面），三向都有刻度。
    const double zFloor = fixedView ? viewBox->centerZ - viewBox->halfZ : 0.0;
    const double zTop = fixedView ? viewBox->centerZ + viewBox->halfZ : 0.0;
    const double extent = fixedView
                              ? std::max(viewBox->halfX, viewBox->halfY) * 1.05
                              : radius * 1.15;
    double step = 0.25;
    for (double cand : {0.1, 0.2, 0.25, 0.5, 1.0, 2.0, 5.0}) {
        step = cand;
        if (extent / cand <= 6.0) {
            break;
        }
    }
    const double bx0 = fixedView ? viewBox->centerX - viewBox->halfX
                                 : std::round(cx / step) * step - extent;
    const double bx1 = fixedView ? viewBox->centerX + viewBox->halfX
                                 : std::round(cx / step) * step + extent;
    const double by0 = fixedView ? viewBox->centerY - viewBox->halfY
                                 : std::round(cy / step) * step - extent;
    const double by1 = fixedView ? viewBox->centerY + viewBox->halfY
                                 : std::round(cy / step) * step + extent;

    QPen grid(QColor(58, 64, 74));
    grid.setWidthF(1.0);
    p.setPen(grid);
    for (int i = int(std::floor(bx0 / step)); i <= int(std::ceil(bx1 / step)); ++i) {
        const double x = i * step;
        if (x < bx0 - 1e-9 || x > bx1 + 1e-9) {
            continue;
        }
        p.drawLine(proj(x, by0, zFloor), proj(x, by1, zFloor));
    }
    for (int j = int(std::floor(by0 / step)); j <= int(std::ceil(by1 / step)); ++j) {
        const double y = j * step;
        if (y < by0 - 1e-9 || y > by1 + 1e-9) {
            continue;
        }
        p.drawLine(proj(bx0, y, zFloor), proj(bx1, y, zFloor));
    }

    if (fixedView) {
        QPen wall(QColor(46, 52, 62));
        wall.setWidthF(1.0);
        p.setPen(wall);
        for (int i = int(std::floor(bx0 / step)); i <= int(std::ceil(bx1 / step)); ++i) {
            const double x = i * step;
            if (x < bx0 - 1e-9 || x > bx1 + 1e-9) {
                continue;
            }
            p.drawLine(proj(x, by1, zFloor), proj(x, by1, zTop));
        }
        for (int j = int(std::floor(by0 / step)); j <= int(std::ceil(by1 / step)); ++j) {
            const double y = j * step;
            if (y < by0 - 1e-9 || y > by1 + 1e-9) {
                continue;
            }
            p.drawLine(proj(bx1, y, zFloor), proj(bx1, y, zTop));
        }
        for (double z = zFloor; z <= zTop + 1e-9; z += 1.0) {
            p.drawLine(proj(bx0, by1, z), proj(bx1, by1, z));
            p.drawLine(proj(bx1, by0, z), proj(bx1, by1, z));
        }

        // 网格面外缘：底面四周 + 两面墙的顶边/竖边，界定显示体积。
        QPen frame(QColor(112, 118, 130));
        frame.setWidthF(1.2);
        p.setPen(frame);
        p.drawLine(proj(bx0, by0, zFloor), proj(bx1, by0, zFloor));
        p.drawLine(proj(bx1, by0, zFloor), proj(bx1, by1, zFloor));
        p.drawLine(proj(bx1, by1, zFloor), proj(bx0, by1, zFloor));
        p.drawLine(proj(bx0, by1, zFloor), proj(bx0, by0, zFloor));
        p.drawLine(proj(bx0, by1, zFloor), proj(bx0, by1, zTop));
        p.drawLine(proj(bx1, by0, zFloor), proj(bx1, by0, zTop));
        p.drawLine(proj(bx1, by1, zFloor), proj(bx1, by1, zTop));
        p.drawLine(proj(bx0, by1, zTop), proj(bx1, by1, zTop));
        p.drawLine(proj(bx1, by0, zTop), proj(bx1, by1, zTop));
    }

    // 照射方向：从雷达原点沿 +X（前向）指出去，带箭头，方便判断点云朝向。
    const QPointF origin = proj(0, 0, 0);
    const double beamLen = fixedView ? (viewBox->centerX + viewBox->halfX)
                                     : radius * 1.15;
    const QPointF tip = proj(beamLen, 0, 0);
    p.setPen(QPen(QColor(255, 168, 64), 2.0));
    p.drawLine(origin, tip);
    const double dx = tip.x() - origin.x();
    const double dy = tip.y() - origin.y();
    const double len = std::hypot(dx, dy);
    if (len > 1e-3) {
        const double ux = dx / len, uy = dy / len;
        const double head = std::max(6.0, size / 40.0);
        p.drawLine(tip, QPointF(tip.x() - ux * head + uy * head * 0.5,
                                tip.y() - uy * head - ux * head * 0.5));
        p.drawLine(tip, QPointF(tip.x() - ux * head - uy * head * 0.5,
                                tip.y() - uy * head + ux * head * 0.5));
    }

    // 雷达位置：只画红点（不加文字）
    if (origin.x() > -4 && origin.x() < size + 4 && origin.y() > -4 && origin.y() < size + 4) {
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(230, 64, 52));
        p.drawEllipse(origin, 5.0, 5.0);
    }

    // 按高度着色：固定尺寸方点（随图窗略微放大），不做光晕/大小区分。
    const int dot = std::max(5, size / 96);
    int drawn = 0;
    p.setRenderHint(QPainter::Antialiasing, false);
    for (const SkyRelyPoint &pt : points) {
        if (pt.range > maxR + 1e-3f) {
            continue;
        }
        if (fixedView && (std::abs(double(pt.x) - viewBox->centerX) > viewBox->halfX + 1e-3
                          || std::abs(double(pt.y) - viewBox->centerY) > viewBox->halfY + 1e-3
                          || std::abs(double(pt.z) - viewBox->centerZ) > viewBox->halfZ + 1e-3)) {
            continue;
        }
        const QPointF s = proj(pt.x, pt.y, pt.z);
        if (s.x() < -8 || s.x() > size + 8 || s.y() < -8 || s.y() > size + 8) {
            continue;
        }
        p.fillRect(QRect(int(s.x()) - dot / 2, int(s.y()) - dot / 2, dot, dot),
                   heightColor(double(pt.z)));
        ++drawn;
    }
    p.setRenderHint(QPainter::Antialiasing, true);

    QFont font = p.font();
    font.setPointSize(std::max(7, size / 48));
    p.setFont(font);

    // XYZ 坐标刻度：X 沿底面前缘、Y 沿底面左边、Z 沿右前竖边，
    // 轴名加粗放在轴端。
    if (fixedView) {
        QFont tickFont = font;
        tickFont.setPointSize(std::max(7, size / 62));
        tickFont.setBold(false);
        const QFontMetrics fm(tickFont);
        const int th = fm.height();
        p.setFont(tickFont);
        p.setPen(QColor(148, 154, 166));
        for (double x = bx0; x <= bx1 + 1e-9; x += step) {
            const QPointF s = proj(x, by0, zFloor);
            const QString t = QString::number(x, 'g', 3);
            p.drawText(QPointF(s.x() - fm.horizontalAdvance(t) / 2.0, s.y() + th + 1.0), t);
        }
        for (double y = by0; y <= by1 + 1e-9; y += step) {
            const QPointF s = proj(bx0, y, zFloor);
            const QString t = QString::number(y, 'g', 3);
            p.drawText(QPointF(s.x() - fm.horizontalAdvance(t) - 4.0, s.y() + th / 3.0), t);
        }
        for (double z = zFloor; z <= zTop + 1e-9; z += 1.0) {
            const QPointF s = proj(bx1, by0, z);
            const QString t = QString::number(z, 'g', 3);
            p.drawText(QPointF(s.x() + 4.0, s.y() + th / 3.0), t);
        }
        QFont axisFont = tickFont;
        axisFont.setBold(true);
        p.setFont(axisFont);
        p.setPen(QColor(196, 202, 214));
        const QFontMetrics afm(axisFont);
        const QPointF xEnd = proj(bx1 + step * 0.35, by0, zFloor);
        p.drawText(QPointF(xEnd.x(), xEnd.y() + afm.height()), QStringLiteral("X"));
        const QPointF yEnd = proj(bx0, by1 + step * 0.35, zFloor);
        p.drawText(QPointF(yEnd.x() - afm.horizontalAdvance(QStringLiteral("Y")) - 8.0,
                           yEnd.y() + afm.height() / 3.0),
                   QStringLiteral("Y"));
        const QPointF zEnd = proj(bx1, by0, zTop + 0.25);
        p.drawText(QPointF(zEnd.x() + 4.0, zEnd.y() + afm.height() / 3.0), QStringLiteral("Z"));
        p.setFont(font);
    }

    if (!overlay.isEmpty()) {
        const QFontMetrics fm(font);
        const int lines = overlay.count(QLatin1Char('\n')) + 1;
        const int boxH = lines * fm.height() + 8;
        p.fillRect(QRect(6, 6, size - 12, boxH), QColor(0, 0, 0, 145));
        p.setPen(QColor(214, 219, 228));
        p.drawText(QRect(12, 8, size - 24, boxH - 4), Qt::AlignLeft | Qt::AlignTop, overlay);
    }
    p.setPen(QColor(140, 146, 158));
    p.drawText(QRect(size - 190, size - 24, 184, 18),
               Qt::AlignRight | Qt::AlignVCenter,
               QStringLiteral("拖动旋转 · 滚轮缩放 · 双击复位"));

    // 高度色标：-2 m 蓝 → 0 m 绿 → +2 m 红
    const QRect bar(12, size - 18, 96, 6);
    QLinearGradient grad(bar.topLeft(), bar.topRight());
    grad.setColorAt(0.0, heightColor(-2.0));
    grad.setColorAt(0.5, heightColor(0.0));
    grad.setColorAt(1.0, heightColor(2.0));
    p.fillRect(bar, grad);
    p.setPen(QColor(170, 176, 188));
    p.drawText(QRect(12, size - 38, 130, 16), Qt::AlignLeft | Qt::AlignVCenter,
               QStringLiteral("高度 -2 m"));
    p.drawText(QRect(bar.right() - 20, size - 38, 30, 16),
               Qt::AlignRight | Qt::AlignVCenter, QStringLiteral("+2 m"));

    Q_UNUSED(drawn)
    return img;
}

// ---------------------------------------------------------------------------
// SkyRelyWorker
// ---------------------------------------------------------------------------

SkyRelyWorker::SkyRelyWorker(QObject *parent) : QObject(parent) {}

SkyRelyWorker::~SkyRelyWorker()
{
    releasePort(false, true);
}

void SkyRelyWorker::writeLine(const QByteArray &line, int settleMs)
{
    if (!port_ || !port_->isOpen()) {
        return;
    }
    const qint64 n = port_->write(line);
    if (n < 0) {
        emit info(QStringLiteral("[SkyRely] 写入失败: %1").arg(port_->errorString()));
    }
    // 事件驱动的 QSerialPort 写入是异步的：本线程紧接着 sleep 时写通知器
    // 跑不了，几条命令会被攒到事件循环恢复后一次性发出，固件会把它们当成
    // 同一条未知命令（回显 + AT+ERR）。这里必须等字节真正写出去。
    port_->flush();
    port_->waitForBytesWritten(500);
    if (settleMs > 0) {
        QThread::msleep(unsigned(settleMs));
    }
}

bool SkyRelyWorker::sendAndWait(const QByteArray &cmd, const QByteArray &expect,
                                int timeoutMs)
{
    if (!port_) {
        return false;
    }
    // 走正常 readyRead 通知路径（probe 阶段验证过 processEvents 能推进它），
    // 但读到的内容先攒进 handshakeRx_，不喂解析器。
    handshake_ = true;
    handshakeRx_.clear();
    writeLine(cmd, 0);
    QElapsedTimer t;
    t.start();
    bool ok = false;
    while (port_ && t.elapsed() < timeoutMs) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        if (handshakeRx_.contains(expect)) {
            ok = true;
            break;
        }
        QThread::msleep(10);
    }
    if (qEnvironmentVariableIsSet("RADAR_SKY_DEBUG")) {
        emit info(QStringLiteral("[SkyRely] cmd %1 -> %2（%3 ms, rx=%4）")
                      .arg(QString::fromLatin1(cmd.trimmed()))
                      .arg(ok ? QStringLiteral("OK") : QStringLiteral("TIMEOUT"))
                      .arg(t.elapsed())
                      .arg(QString::fromLatin1(handshakeRx_.right(64).toHex(' '))));
    }
    handshake_ = false;
    handshakeRx_.clear();
    return ok;
}

bool SkyRelyWorker::syncCommandMode(int timeoutMs)
{
    // 设备复位后 ~0.5–0.9 s 就会回到命令模式（实测），用 AT/AT+OK 确认。
    QElapsedTimer t;
    t.start();
    while (port_ && t.elapsed() < timeoutMs) {
        if (sendAndWait(QByteArray("AT\n"), QByteArray("AT+OK"), 400)) {
            port_->clear(QSerialPort::Input);
            return true;
        }
    }
    return false;
}

bool SkyRelyWorker::configureAndStart()
{
    // 官方固件（Usart_Protocol.c / main.c / App_Func.c）的语义：
    //   · 没有 STOP 命令。WorkMode=1 时收到任意字节都会 WDT_RstNow()，
    //     所以"停止"只能是复位；复位后 ~0.5–0.9 s 回到命令模式。
    //   · AT+START 立即进入工作模式，不需要重启。
    //   · AT+PROG=NN 立即生效（RAM 变量），不需要重启。
    //   · AT+TIME=N 写 flash + RAM，但 RTC 唤醒周期只在**开机**时按 flash
    //     配置（Func_Init → RTC_Wakeup_ms），所以只有 TIME 变化才需要再复位。
    //   · 开机时会主动打印完整参数表（TIME=/PROG=…），是唯一能读到当前
    //     配置的时机，顺便当作"启动完成"的信号。
    //
    // 因此打开流程固定为：复位 → 收开机参数表 → 只补写不一致的 PROG/TIME
    // →（TIME 变了才再复位一次）→ START。典型 1.5–2 s；不再有 15 s 慢路径。
    int prog = qEnvironmentVariableIntValue("RADAR_SKY_PROG");
    if (prog <= 0) {
        prog = 2; // 点云模式
    }
    int timeMs = qEnvironmentVariableIntValue("RADAR_SKY_TIME_MS");
    if (timeMs <= 0) {
        timeMs = SkyRelyProtocol::kDefaultTimeMs;
    }
    // 固件要求 "AT+PROG=" 后必须正好两位（RecLen-8 == 2），"AT+PROG=2" 会被
    // 当成未知命令，设备不会切到点云模式。
    const QByteArray progText = QByteArray::number(prog).rightJustified(2, '0');

    // 复位并在同一窗口里收开机参数表（复位命令本身在两种模式下都有效）。
    // 注意不能在前面加空行：固件按字节空闲超时切分命令，"\nAT+RESET" 会被
    // 并成一条未知命令，复位不会执行。
    auto resetAndReadBoot = [this](QString *info) -> bool {
        if (!port_) {
            return false;
        }
        port_->clear(QSerialPort::Input);
        parser_.reset();
        info->clear();
        // 复位后设备先吐纯文本参数表再回命令模式。这段时间必须占用
        // handshake 通道，否则 waitForReadyRead 触发的 readyRead 会把文本
        // 喂给点云解析器，我们反而读不到 TIME/PROG（会误判成未知配置，
        // 多写一次 flash 并多复位一次）。
        handshake_ = true;
        handshakeRx_.clear();
        writeLine(QByteArray("AT+RESET\n"), 0);
        QElapsedTimer t;
        t.start();
        bool dumpDone = false;
        while (port_ && t.elapsed() < 3000) {
            port_->waitForReadyRead(50);
            if (handshakeRx_.contains("bandWidth=")) {
                dumpDone = true;
            }
            if (dumpDone && t.elapsed() > 0) {
                break;
            }
        }
        *info = QString::fromLatin1(handshakeRx_);
        handshake_ = false;
        handshakeRx_.clear();
        return syncCommandMode(2500);
    };

    auto intValue = [](const QString &text, const QString &key) {
        const int i = text.lastIndexOf(key);
        if (i < 0) {
            return -1;
        }
        int j = i + key.size();
        int v = 0;
        bool any = false;
        while (j < text.size() && text.at(j).isDigit()) {
            v = v * 10 + text.at(j).digitValue();
            j++;
            any = true;
        }
        return any ? v : -1;
    };

    QString bootInfo;
    if (!resetAndReadBoot(&bootInfo)) {
        emit errorOccurred(QStringLiteral("[SkyRely] 复位后设备未响应 AT（被占用或未上电）"));
        return false;
    }
    int bootProg = intValue(bootInfo, QStringLiteral("PROG="));
    int bootTime = intValue(bootInfo, QStringLiteral("TIME="));
    QString version;
    const int vi = bootInfo.indexOf(QStringLiteral("SoftVerison="));
    if (vi >= 0) {
        const int eol = bootInfo.indexOf(QLatin1Char('\n'), vi);
        version = bootInfo.mid(vi + 12, (eol < 0 ? bootInfo.size() : eol) - vi - 12).trimmed();
    }
    emit info(QStringLiteral("[SkyRely] 设备参数：TIME=%1ms PROG=%2（期望 %3/%4）%5")
                  .arg(bootTime)
                  .arg(bootProg, 2, 10, QLatin1Char('0'))
                  .arg(timeMs)
                  .arg(prog)
                  .arg(version.isEmpty() ? QString()
                                         : QStringLiteral(" · %1").arg(version)));
    if (qEnvironmentVariableIsSet("RADAR_SKY_DEBUG")) {
        emit info(QStringLiteral("[SkyRely] 开机参数表：%1")
                      .arg(QString::fromLatin1(bootInfo.simplified().toLatin1())));
    }

    if (bootProg != prog) {
        if (!sendAndWait(QByteArray("AT+PROG=") + progText + "\n",
                         QByteArray("AT+OK="), 1200)) {
            emit errorOccurred(QStringLiteral("[SkyRely] 设置点云模式无响应（AT+PROG）"));
            return false;
        }
        QThread::msleep(250); // 固件按空闲切分命令，必须留足间隔
    }
    if (bootTime != timeMs) {
        if (!sendAndWait(QByteArray("AT+TIME=") + QByteArray::number(timeMs) + "\n",
                         QByteArray("AT+OK="), 1500)) {
            emit errorOccurred(QStringLiteral("[SkyRely] 设置测量间隔无响应（AT+TIME）"));
            return false;
        }
        QThread::msleep(250);
        // RTC 周期只在开机时配置 → 新 TIME 必须复位一次才生效
        if (!resetAndReadBoot(&bootInfo)) {
            emit errorOccurred(QStringLiteral("[SkyRely] 应用测量间隔后设备未恢复"));
            return false;
        }
    }

    // 静目标（角反标定）开关：AT+MEAN=00 不减当前帧静态目标，=01 恢复默认。
    // 只写 RAM，和 PROG 一样立即生效；老固件不支持时返回非 AT+OK，不阻断启动。
    {
        const QByteArray meanCmd = QByteArray("AT+MEAN=")
            + (keepStatic_ ? QByteArray("00") : QByteArray("01")) + QByteArray("\n");
        if (!sendAndWait(meanCmd, QByteArray("AT+OK"), 1200)) {
            emit info(QStringLiteral("[SkyRely] AT+MEAN 无应答：固件可能不支持静目标开关"
                                     "（标定模式下角反可能仍被扣除）"));
        } else {
            emit info(QStringLiteral("[SkyRely] 静目标：%1")
                          .arg(keepStatic_ ? QStringLiteral("不减（标定）")
                                           : QStringLiteral("减（默认）")));
        }
        QThread::msleep(250);
    }

    // START 前留一段空闲：USB-UART 里可能还压着上一条命令的字节，若在进入
    // 工作模式后才送到 MCU，会立刻触发看门狗复位（流刚起来就断）。
    QThread::msleep(300);
    if (port_) {
        port_->clear(QSerialPort::Input);
    }
    writeLine(QByteArray("AT+START\n"), 0);
    return true;
}

bool SkyRelyWorker::stopStreaming(int waitMs)
{
    if (!port_ || !port_->isOpen()) {
        return true;
    }
    // 工作模式下收到任意字节固件就 WDT_RstNow()，AT+RESET 在命令模式下
    // 也会走同一条复位路径。复位后 WorkMode=0，点云推流才会真正停下。
    // 先丢掉接收缓冲里的旧帧，避免把复位前已到达的数据当成"还在推流"。
    port_->clear(QSerialPort::Input);
    writeLine(QByteArray("AT+RESET\n"), 0);

    auto waitSilence = [this](int timeoutMs) {
        QElapsedTimer t;
        t.start();
        qint64 lastDataMs = 0;
        while (port_ && t.elapsed() < timeoutMs) {
            if (port_->waitForReadyRead(40)) {
                // 复位窗口里的残留帧直接丢弃，不能喂解析器
                if (!port_->readAll().isEmpty()) {
                    lastDataMs = t.elapsed();
                }
            } else if (t.elapsed() - lastDataMs >= 300) {
                // 连续 300 ms 没有新数据：流已停（正常帧间隔约 40 ms）
                return true;
            }
        }
        return t.elapsed() - lastDataMs >= 300;
    };

    if (waitSilence(waitMs)) {
        return true;
    }
    // 第一次字节可能压在 USB 缓冲里没送到 MCU，工作模式下补一个字节即可复位
    writeLine(QByteArray("AT+RESET\n"), 0);
    return waitSilence(1500);
}

void SkyRelyWorker::releasePort(bool notify, bool stopDevice)
{
    if (!port_) {
        return;
    }
    bool stopped = true;
    if (port_->isOpen()) {
        if (stopDevice) {
            stopped = stopStreaming(2500);
        }
        port_->flush();
        port_->close();
    }
    port_->deleteLater();
    port_ = nullptr;
    parser_.reset();
    stamps_.clear();
    probeFrameCount_ = 0;
    suppressFrames_ = true;
    if (notify) {
        emit stateChanged(false);
        if (stopDevice) {
            emit info(stopped
                          ? QStringLiteral("[SkyRely] 已发送 AT+RESET，雷达已停止推流；串口已关闭")
                          : QStringLiteral("[SkyRely] 串口已关闭，但未确认雷达停止推流"
                                           "（若仍在推流请断电或重开一次）"));
        } else {
            emit info(QStringLiteral("[SkyRely] 串口已关闭"));
        }
    }
}

void SkyRelyWorker::emitFrame(SkyRelyFrame frame)
{
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    if (qEnvironmentVariableIsSet("RADAR_SKY_DEBUG")) {
        emit info(QStringLiteral("[SkyRely] frame devT=%1 pts=%2 raw=%3B")
                      .arg(frame.deviceTimeMs)
                      .arg(frame.pointCount)
                      .arg(frame.raw.size()));
    }
    stamps_.append(now);
    while (!stamps_.isEmpty() && now - stamps_.first() > 1000) {
        stamps_.removeFirst();
    }
    if (frame.tsMs <= 0) {
        frame.tsMs = now;
    }
    // 工作线程只出数据：点云图由界面按当前视角和固定范围重绘（1 次/预览节拍），
    // 原来这里每帧再渲一遍 512² 缩略图，没有任何消费者，纯烧一个核。
    emit frameReady(frame);
}

void SkyRelyWorker::consume(const QByteArray &chunk, int *framesOut)
{
    if (qEnvironmentVariableIsSet("RADAR_SKY_DEBUG")) {
        emit info(QStringLiteral("[SkyRely] rx %1B %2")
                      .arg(chunk.size())
                      .arg(QString::fromLatin1(chunk.left(64).toHex(' '))));
    }
    const QVector<SkyRelyFrame> frames = parser_.feed(chunk);
    for (const QString &line : parser_.takeStatusLines()) {
        emit info(QStringLiteral("[SkyRely] 设备: %1").arg(line));
    }
    int got = 0;
    // 一次读到的多帧按设备 time 差回推各自的到达时刻，别全都压在同一毫秒上；
    // 必须按时间升序投递（对齐引擎要求 ts 单调），所以从后往前算时间、再正序发。
    const int n = frames.size();
    QVector<qint64> tss(n, 0);
    if (n > 0) {
        tss[n - 1] = QDateTime::currentMSecsSinceEpoch();
        for (int i = n - 2; i >= 0; --i) {
            const int dt = int(quint16(frames.at(i + 1).deviceTimeMs
                                       - frames.at(i).deviceTimeMs));
            tss[i] = tss[i + 1] - ((dt > 0 && dt < 200) ? dt : 40);
        }
    }
    for (int i = 0; i < n; ++i) {
        SkyRelyFrame f = frames.at(i);
        f.tsMs = tss.at(i);
        if (!suppressFrames_) {
            emitFrame(f);
        }
        ++got;
    }
    if (framesOut) {
        *framesOut += got;
    }
    probeFrameCount_ += got;
}

void SkyRelyWorker::onReadyRead()
{
    if (!port_) {
        return;
    }
    const QByteArray chunk = port_->readAll();
    if (chunk.isEmpty()) {
        return;
    }
    if (handshake_) {
        handshakeRx_ += chunk;
        return;
    }
    bytesIn_ += chunk.size();
    consume(chunk, nullptr);
}

bool SkyRelyWorker::probeFrames(int timeoutMs)
{
    // 探测阶段不向 UI/录制投帧；否则上层会在"还没确认启动"时就开录，
    // 而探测失败后的复位/重试会把这段采集打断。
    suppressFrames_ = true;
    QElapsedTimer t;
    t.start();
    const int before = probeFrameCount_;
    int waits = 0;
    int ready = 0;
    while (t.elapsed() < timeoutMs) {
        if (!port_) {
            break;
        }
        ++waits;
        // 把事件循环转一下：readyRead 通知器与串口读缓冲都靠它推进。
        // 这里可能被顺手排进来的 closePort 打断（port_ 被释放），所以之后要复查。
        QCoreApplication::processEvents(QEventLoop::AllEvents, 5);
        if (!port_) {
            break;
        }
        if (port_->waitForReadyRead(30)) {
            ++ready;
            const QByteArray chunk = port_->readAll();
            if (!chunk.isEmpty()) {
                bytesIn_ += chunk.size();
                consume(chunk, nullptr);
            }
        }
        // 连续 10 帧（约 400 ms @25fps）才算真的在推流。3 帧的门槛太低：
        // 复位前压在 USB 缓冲里的几条残帧就能骗过它，采集窗口打开后反而没数据。
        if (probeFrameCount_ - before >= 10) {
            return true;
        }
    }
    if (qEnvironmentVariableIsSet("RADAR_SKY_DEBUG")) {
        emit info(QStringLiteral("[SkyRely] probe 结束: waits=%1 ready=%2 avail=%3 bytes=%4")
                      .arg(waits)
                      .arg(ready)
                      .arg(port_ ? port_->bytesAvailable() : -1)
                      .arg(bytesIn_));
    }
    return probeFrameCount_ - before >= 10;
}

void SkyRelyWorker::openPort(const QString &portName, int baud)
{
    releasePort(false, true);
    if (portName.isEmpty()) {
        emit errorOccurred(QStringLiteral("[SkyRely] 未选择串口"));
        emit stateChanged(false);
        return;
    }
    lastPort_ = portName;
    lastBaud_ = baud;
    port_ = new QSerialPort(this);
    port_->setPortName(portName);
    const bool baudOk = port_->setBaudRate(baud);
    port_->setDataBits(QSerialPort::Data8);
    port_->setParity(QSerialPort::NoParity);
    port_->setStopBits(QSerialPort::OneStop);
    port_->setFlowControl(QSerialPort::NoFlowControl);
    if (!port_->open(QIODevice::ReadWrite)) {
        emit errorOccurred(QStringLiteral("[SkyRely] 打开 %1 失败: %2")
                               .arg(portName, port_->errorString()));
        port_->deleteLater();
        port_ = nullptr;
        emit stateChanged(false);
        return;
    }
    port_->setReadBufferSize(1 << 20);
    connect(port_, &QSerialPort::readyRead, this, &SkyRelyWorker::onReadyRead);
    parser_.reset();
    stamps_.clear();
    probeFrameCount_ = 0;
    bytesIn_ = 0;

    emit info(QStringLiteral("[SkyRely] %1 已打开，实际波特率 %2（设置%3）")
                  .arg(portName)
                  .arg(port_->baudRate())
                  .arg(baudOk ? QStringLiteral("成功") : QStringLiteral("失败")));
    // START 偶发被固件丢掉（命令行刚好处在空闲超时边界）。等不到帧就补发一次；
    // 此时设备没在推流，补发不会触发工作模式下"收到字节即复位"的行为。
    auto probeOrRestart = [this](int timeoutMs) {
        if (probeFrames(timeoutMs)) {
            return true;
        }
        emit info(QStringLiteral("[SkyRely] %1 ms 内无帧，补发 AT+START").arg(timeoutMs));
        writeLine(QByteArray("AT+START\n"), 0);
        return probeFrames(timeoutMs);
    };

    // 打开即复位：设备无论之前在推流还是命令模式，都能回到已知状态，同时
    // 拿到开机参数表（TIME/PROG 只在开机时打印）。典型 1.5–2 s 出流。
    if (!configureAndStart() || !probeOrRestart(1800)) {
        emit errorOccurred(QStringLiteral("[SkyRely] %1 未出帧（共收到 %2 B；"
                                          "检查设备是否上电/串口是否被占用）")
                               .arg(portName)
                               .arg(bytesIn_));
        releasePort(false, true);
        emit stateChanged(false);
        return;
    }

    // 已确认连续出帧：从这里开始才把帧投给 UI 和录制。
    suppressFrames_ = false;
    emit stateChanged(true);
    emit info(QStringLiteral("[SkyRely] 已开始推流（点云模式，约 25 fps）"));
}

void SkyRelyWorker::setKeepStaticTargets(bool on)
{
    if (keepStatic_ == on) {
        return;
    }
    keepStatic_ = on;
    if (!port_ || !port_->isOpen()) {
        emit info(QStringLiteral("[SkyRely] 静目标设置已记录：%1（下次打开点云生效）")
                      .arg(on ? QStringLiteral("不减（标定）")
                              : QStringLiteral("减（默认）")));
        return;
    }
    // 工作模式下收到任何字节都会触发固件复位；改 AT+MEAN 只能回到命令模式，
    // 所以这里直接复位重开一次串口（断流 2~4 s）。
    emit info(QStringLiteral("[SkyRely] 切换静目标设置，重新打开串口…"));
    const QString port = lastPort_;
    const int baud = lastBaud_;
    releasePort(false, true);
    openPort(port, baud);
}

void SkyRelyWorker::closePort()
{
    // 用户关闭/程序退出都要让雷达真正停下来：AT+RESET 后确认无新帧再关串口。
    releasePort(true, true);
}

// ---------------------------------------------------------------------------
// SkyRelyRadar
// ---------------------------------------------------------------------------

SkyRelyRadar::SkyRelyRadar(QObject *parent) : QObject(parent)
{
    qRegisterMetaType<SkyRelyFrame>("SkyRelyFrame");

    worker_ = new SkyRelyWorker();
    worker_->moveToThread(&thread_);
    connect(&thread_, &QThread::finished, worker_, &QObject::deleteLater);
    connect(worker_, &SkyRelyWorker::frameReady, this, &SkyRelyRadar::frameReady);
    connect(worker_, &SkyRelyWorker::frameReady, this, [this](const SkyRelyFrame &) {
        frames_.fetch_add(1, std::memory_order_relaxed);
    });
    connect(worker_, &SkyRelyWorker::info, this, &SkyRelyRadar::info);
    connect(worker_, &SkyRelyWorker::errorOccurred, this, &SkyRelyRadar::errorOccurred);
    connect(worker_, &SkyRelyWorker::stateChanged, this, [this](bool running) {
        running_.store(running, std::memory_order_release);
        if (!running) {
            requested_.store(false, std::memory_order_release);
        }
        emit stateChanged(running);
    });

    thread_.setObjectName(QStringLiteral("skyrely-serial"));
    // 2 Mbps 串口 + 512x512 绘图，普通优先级足够；不要和华为/TI 收包抢高优先级。
    thread_.start(QThread::NormalPriority);
}

SkyRelyRadar::~SkyRelyRadar()
{
    // 窗口析构后再删子对象：先断开信号，避免 closePort 直连槽访问已销毁控件。
    disconnect(this, nullptr, nullptr, nullptr);
    if (worker_ && thread_.isRunning()) {
        // 退出时也必须等复位/停流真正完成再结束线程，否则进程先退出会把
        // 复位命令丢在缓冲区里，设备继续推流。closePort 最多等两次停流超时
        // （2.5 s + 1.5 s），这里留足余量。
        QMetaObject::invokeMethod(worker_, "closePort", Qt::BlockingQueuedConnection);
    }
    thread_.quit();
    if (!thread_.wait(8000)) {
        // 运行中的 QThread 析构会 abort 进程；只在进程退出路径做最后兜底
        thread_.terminate();
        thread_.wait(1000);
    }
}

void SkyRelyRadar::start(const QString &portName, int baud)
{
    if (requested_.exchange(true)) {
        return;
    }
    frames_.store(0, std::memory_order_relaxed);
    QMetaObject::invokeMethod(worker_, "openPort", Qt::QueuedConnection,
                              Q_ARG(QString, portName), Q_ARG(int, baud));
}

void SkyRelyRadar::stop()
{
    if (!requested_.exchange(false)) {
        return;
    }
    QMetaObject::invokeMethod(worker_, "closePort", Qt::QueuedConnection);
}

void SkyRelyRadar::setKeepStaticTargets(bool on)
{
    QMetaObject::invokeMethod(worker_, "setKeepStaticTargets", Qt::QueuedConnection,
                              Q_ARG(bool, on));
}

QString SkyRelyRadar::autoPortName()
{
    const auto ports = QSerialPortInfo::availablePorts();
    for (const QSerialPortInfo &p : ports) {
        if (p.vendorIdentifier() == 0x10C4 && p.productIdentifier() == 0xEA60) {
            return p.portName();
        }
    }
    return QString();
}
