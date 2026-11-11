#include "PointCloud3DView.h"

#include <Q3DScatter>
#include <Q3DScene>
#include <Q3DCamera>
#include <Q3DInputHandler>
#include <Q3DTheme>
#include <QAbstract3DGraph>
#include <QAbstract3DSeries>
#include <QScatter3DSeries>
#include <QScatterDataProxy>
#include <QScatterDataArray>
#include <QScatterDataItem>
#include <QValue3DAxis>

#include <QComboBox>
#include <QDateTime>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

namespace
{
struct PresetEntry
{
    const char *label;
    Q3DCamera::CameraPreset preset;
};

// Viewpoints offered in the combo box. Index 0 is the default view.
const PresetEntry kPresets[] = {
    {"等轴测 右前 (Isometric Right)", Q3DCamera::CameraPresetIsometricRight},
    {"等轴测 右前上 (Isometric Right High)", Q3DCamera::CameraPresetIsometricRightHigh},
    {"等轴测 左前 (Isometric Left)", Q3DCamera::CameraPresetIsometricLeft},
    {"等轴测 左前上 (Isometric Left High)", Q3DCamera::CameraPresetIsometricLeftHigh},
    {"正前方 (Front)", Q3DCamera::CameraPresetFront},
    {"前方低位 (Front Low)", Q3DCamera::CameraPresetFrontLow},
    {"前方高位 (Front High)", Q3DCamera::CameraPresetFrontHigh},
    {"正左侧 (Left)", Q3DCamera::CameraPresetLeft},
    {"正右侧 (Right)", Q3DCamera::CameraPresetRight},
    {"正后方 (Behind)", Q3DCamera::CameraPresetBehind},
    {"正上方俯视 (Directly Above)", Q3DCamera::CameraPresetDirectlyAbove},
    {"上方 CW45", Q3DCamera::CameraPresetDirectlyAboveCW45},
    {"上方 CCW45", Q3DCamera::CameraPresetDirectlyAboveCCW45},
};

// Frame-count window offered in the "积累帧数" combo: how many of the most
// recent frames are drawn together. Index 0 (1 frame) is the default and keeps
// the previous replace-every-frame behaviour.
//
// Counting frames rather than wall-clock time was chosen deliberately: a frame
// here is one processed chirp block, so N frames is a fixed amount of data no
// matter whether the source runs at 5 fps or 30 fps, and a paused or stalled
// stream keeps exactly what is on screen instead of silently ageing it out.
struct WindowEntry
{
    const char *label;
    int frames;
};

const WindowEntry kWindows[] = {
    {"1 帧", 1},   {"2 帧", 2},   {"3 帧", 3},   {"4 帧", 4},   {"5 帧", 5},
    {"6 帧", 6},   {"7 帧", 7},   {"8 帧", 8},   {"9 帧", 9},   {"10 帧", 10},
};

QColor velocityColor(double t)
{
    // Cool -> warm ramp over t in [0,1]: blue -> cyan -> green -> yellow -> red.
    static const double kStops[5][4] = {
        {0.00, 0.10, 0.40, 0.90},
        {0.25, 0.10, 0.80, 0.95},
        {0.50, 0.15, 0.85, 0.25},
        {0.75, 0.98, 0.85, 0.15},
        {1.00, 0.95, 0.15, 0.10},
    };
    t = std::clamp(t, 0.0, 1.0);
    for (int i = 1; i < 5; ++i) {
        if (t <= kStops[i][0]) {
            const double lo = kStops[i - 1][0];
            const double f = (t - lo) / (kStops[i][0] - lo);
            return QColor::fromRgbF(kStops[i - 1][1] + f * (kStops[i][1] - kStops[i - 1][1]),
                                    kStops[i - 1][2] + f * (kStops[i][2] - kStops[i - 1][2]),
                                    kStops[i - 1][3] + f * (kStops[i][3] - kStops[i - 1][3]));
        }
    }
    return QColor(242, 38, 26);
}

// Qt Data Visualization renders the data-Y component as the VERTICAL direction
// and the data-Z component along the depth axis. The global frame we display is
// X/Y on the floor and Z as the height, so the global vector is handed to the
// scene as (x, z, y): global Z then grows upward and global Y runs along the
// depth axis, exactly as a room plan reads.
QVector3D toScene(const QVector3D &global)
{
    return QVector3D(global.x(), global.z(), global.y());
}

// The global frame documents Z = height above the floor, so anything that maps
// below Z = 0 is underneath the room: a ceiling radar at (0, 0, 3) looking
// straight down turns every return farther than 3 m into a "negative height"
// ghost. Such points are dropped before measuring or drawing the cloud.
constexpr double kFloorZ = 0.0;

// Combo label for an arbitrary frame count (used in the status line).
const char *windowLabelFor(int frames)
{
    for (const WindowEntry &entry : kWindows) {
        if (entry.frames == frames) {
            return entry.label;
        }
    }
    return "自定义";
}
} // namespace

PointCloud3DView::PointCloud3DView(QWidget *parent)
    : QWidget(parent)
{
    pose_ = loadRadarPose(&posePath_);

    createGraph();
    updateRadarMarker();

    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(4);

    // Q3DScatter derives from QWindow, so bridge it into the Widgets layout.
    // createWindowContainer() reparents the window and takes ownership of it.
    //
    // IMPORTANT: keep this minimum SMALL. The host is a NATIVE child window
    // (its own HWND), which paints on top of sibling widgets. If it is allowed
    // to claim (nearly) the whole view height, the control row below would be
    // laid out INSIDE the window's rectangle and be hidden by it — that is what
    // happened at the default 900x650 window: the layout needed 450 px
    // (420 container + 4 spacing + 26 controls) but only got 420, so Qt drew
    // the controls overlapping the container. A small minimum lets the stretch
    // give the container (viewHeight - 30) and reserve a clean 26 px band for
    // the controls at ANY window size, including the default one.
    QWidget *container = QWidget::createWindowContainer(graph_, this);
    container->setMinimumSize(320, 200);
    layout->addWidget(container, 1);

    auto *controlRow = new QHBoxLayout();
    controlRow->setContentsMargins(4, 0, 4, 0);
    controlRow->setSpacing(6);

    controlRow->addWidget(new QLabel(QStringLiteral("视角:"), this));
    presetCombo_ = new QComboBox(this);
    presetCombo_->setToolTip(QStringLiteral("切换到固定观察视角；也可直接用鼠标左键拖拽自由旋转、滚轮缩放。"));
    // The preset names are long (e.g. "等轴测 右前上 (Isometric Right High)").
    // Without this, QComboBox sizes itself to the longest item (~250 px) and
    // squeezes every other control at the default ~490 px view width.
    presetCombo_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    presetCombo_->setMinimumContentsLength(12);
    for (const PresetEntry &entry : kPresets) {
        presetCombo_->addItem(QString::fromUtf8(entry.label));
    }
    presetCombo_->setCurrentIndex(0);
    controlRow->addWidget(presetCombo_, 1);

    resetButton_ = new QPushButton(QStringLiteral("重置视角"), this);
    controlRow->addWidget(resetButton_);

    poseButton_ = new QPushButton(QStringLiteral("重载位姿"), this);
    poseButton_->setToolTip(QStringLiteral("重新读取 config/radar_pose.json（雷达安装位置与朝向）。"));
    controlRow->addWidget(poseButton_);

    // Frame-count sliding window: how many of the most recent frames are drawn
    // on top of each other. "1 帧" reproduces the historical
    // replace-every-frame behaviour.
    controlRow->addWidget(new QLabel(QStringLiteral("积累帧数:"), this));
    windowCombo_ = new QComboBox(this);
    windowCombo_->setToolTip(QStringLiteral(
        "把最近 N 帧点云叠加显示（按帧数滑窗，不按时间）。\n"
        "1 帧 = 只显示最新一帧；2~10 帧可积累运动轨迹、让点云更密。\n"
        "帧数固定，所以与数据帧率无关；数据暂停时画面保持不变。\n"
        "仅影响显示，TCP 输出的每帧数据不变。"));
    for (const WindowEntry &entry : kWindows) {
        windowCombo_->addItem(QString::fromUtf8(entry.label));
    }
    windowCombo_->setCurrentIndex(0);
    controlRow->addWidget(windowCombo_);
    layout->addLayout(controlRow);

    // The status line is long (point count, fps, box size, pose, velocity range),
    // so it gets its OWN full-width row instead of competing with the combos.
    // This also keeps the "积累帧数" combo reliably visible at the default
    // ~490 px view width, where a shared row used to truncate it.
    statusLabel_ = new QLabel(QStringLiteral("3D 点云: 等待数据（拖拽旋转 / 滚轮缩放）"), this);
    statusLabel_->setStyleSheet(QStringLiteral("color:#bbb; padding:0 6px;"));
    statusLabel_->setWordWrap(false);
    layout->addWidget(statusLabel_);

    connect(presetCombo_, &QComboBox::currentIndexChanged, this, &PointCloud3DView::onPresetChanged);
    connect(resetButton_, &QPushButton::clicked, this, &PointCloud3DView::resetView);
    connect(poseButton_, &QPushButton::clicked, this, &PointCloud3DView::reloadPose);
    connect(windowCombo_, &QComboBox::currentIndexChanged, this, &PointCloud3DView::onWindowChanged);

    setCameraPresetAt(0);
    // Centre the orbit pivot on the (still empty) box so the first frame is not
    // off-centre before any point cloud has arrived. Vertical = data-Y = global Z.
    if (Q3DCamera *camera = graph_->scene()->activeCamera()) {
        camera->setTarget(QVector3D(0.0f, float(0.5 * (zMin_ + zMax_)), 0.0f));
    }
    refreshStatus();
}

QSize PointCloud3DView::minimumSizeHint() const
{
    // 这里只报内部布局的实际下限（容器 200 + 控件行 + 状态行），约 250 px。
    // 可视区三个面板共同的高度下限由 MainWindow 统一设定（kPanelMinHeight），
    // 不在这里写死 —— 写死 420 会把整行顶高，左边的视频/RD 面板更矮，三个
    // 窗口就高度不齐了。
    return QSize(480, 300);
}

void PointCloud3DView::createGraph()
{
    graph_ = new Q3DScatter();

    // Ownership of the theme object transfers to the graph.
    auto *theme = new Q3DTheme(Q3DTheme::ThemeEbony);
    theme->setBackgroundEnabled(true);
    theme->setWindowColor(QColor(24, 26, 34));
    theme->setBackgroundColor(QColor(24, 26, 34));
    theme->setGridLineColor(QColor(120, 130, 150));
    theme->setLabelTextColor(QColor(210, 215, 225));
    theme->setLabelBackgroundEnabled(false);
    theme->setSingleHighlightColor(QColor(255, 255, 255));
    graph_->setActiveTheme(theme);

    axisX_ = new QValue3DAxis();
    axisY_ = new QValue3DAxis();
    axisZ_ = new QValue3DAxis();
    // Axes are the GLOBAL display frame the points are mapped into; the radar
    // local frame (lateral / elevation / range) is rotated away by the pose.
    // DataViz draws the data-Y component vertically, and points are handed to it
    // as (X, Z, Y) by toScene(), so the vertical axis carries global Z (height)
    // and the depth axis carries global Y.
    axisX_->setTitle(QStringLiteral("X 全局 (m)"));
    axisY_->setTitle(QStringLiteral("Z 高度 (m) · 颜色=速度"));
    axisZ_->setTitle(QStringLiteral("Y 全局 (m)"));
    for (QValue3DAxis *axis : {axisX_, axisY_, axisZ_}) {
        axis->setTitleVisible(true);
        axis->setAutoAdjustRange(false);
        axis->setSegmentCount(6);
        axis->setLabelFormat(QStringLiteral("%.1f"));
        axis->setLabelAutoRotation(30.0f);
    }
    // addAxis() hands ownership to the graph; setAxisX/Y/Z() selects the active one.
    graph_->addAxis(axisX_);
    graph_->setAxisX(axisX_);
    graph_->addAxis(axisY_);
    graph_->setAxisY(axisY_);
    graph_->addAxis(axisZ_);
    graph_->setAxisZ(axisZ_);
    ensureAxisRange();

    // QScatterDataItem has no per-item color, so the velocity ramp is encoded by
    // splitting the cloud into kColorBuckets uniformly-colored series.
    series_.reserve(kColorBuckets);
    proxies_.reserve(kColorBuckets);
    for (int i = 0; i < kColorBuckets; ++i) {
        auto *proxy = new QScatterDataProxy();
        auto *s = new QScatter3DSeries(proxy); // series takes ownership of proxy
        // Spheres instead of billboards: real clouds are only tens of points, and
        // shaded spheres give far better depth cues when orbiting.
        s->setItemSize(0.055f);
        s->setMesh(QAbstract3DSeries::MeshSphere);
        s->setMeshSmooth(true);
        s->setColorStyle(Q3DTheme::ColorStyleUniform);
        s->setBaseColor(velocityColor(kColorBuckets > 1 ? double(i) / double(kColorBuckets - 1) : 0.0));
        graph_->addSeries(s); // graph takes ownership of the series
        series_.push_back(s);
        proxies_.push_back(proxy);
    }

    // The radar marker lives in its own series so it can have its own (constant)
    // color and item size — the per-item color limitation again.
    markerProxy_ = new QScatterDataProxy();
    markerSeries_ = new QScatter3DSeries(markerProxy_);
    markerSeries_->setItemSize(0.09f);
    markerSeries_->setMesh(QAbstract3DSeries::MeshSphere);
    markerSeries_->setMeshSmooth(true);
    markerSeries_->setColorStyle(Q3DTheme::ColorStyleUniform);
    markerSeries_->setBaseColor(QColor(230, 40, 40)); // red: the radar's own position
    graph_->addSeries(markerSeries_);

    // Built-in orbit (left drag) + wheel zoom from the DataViz input handler.
    auto *input = new Q3DInputHandler();
    input->setRotationEnabled(true);
    input->setZoomEnabled(true);
    input->setZoomAtTargetEnabled(true);
    input->setSelectionEnabled(false);
    graph_->addInputHandler(input); // graph takes ownership
    graph_->setActiveInputHandler(input);

    graph_->setSelectionMode(QAbstract3DGraph::SelectionNone);
    graph_->setShadowQuality(QAbstract3DGraph::ShadowQualityNone);
    graph_->setReflection(false);
    graph_->setMeasureFps(true);

    connect(graph_, &QAbstract3DGraph::currentFpsChanged, this, &PointCloud3DView::onFpsMeasured);
}

void PointCloud3DView::resetExtents()
{
    // Seed the box around the configured sensor pose so the marker is visible even
    // before the first frame arrives (and a pose far from the origin is not clipped).
    horizExtent_ = std::max(1.0, std::max(std::abs(double(pose_.position.x())), std::abs(double(pose_.position.y()))));
    zMin_ = std::min(0.0, double(pose_.position.z()));
    zMax_ = std::max(1.0, double(pose_.position.z()));
    ensureAxisRange();
}

void PointCloud3DView::applyPose(const RadarPose &pose, const QString &path)
{
    pose_ = pose;
    posePath_ = path;
    resetExtents();
    updateRadarMarker();
    // Accumulated batches are stored in the GLOBAL frame of the pose they were
    // mapped with, so they must not survive a pose change — they would be drawn
    // in the old orientation. Redraw immediately so the stale points disappear
    // from the scene now, rather than lingering until the next frame arrives.
    clearHistory();
    // The velocity ramp is pose-independent (radial speed is rotation invariant)
    // but rescaling the box makes a fresh window appropriate.
    velInitialized_ = false;
    velMin_ = 0.0;
    velMax_ = 0.0;
    redrawHistory(); // clears the proxies and refreshes the status line
}

void PointCloud3DView::setAccumulationFrames(int frames)
{
    if (frames < 1) {
        frames = 1;
    }
    if (frames > int(kMaxHistoryFrames)) {
        frames = int(kMaxHistoryFrames);
    }
    if (windowCombo_ && windowCombo_->currentIndex() >= 0
        && kWindows[size_t(windowCombo_->currentIndex())].frames == frames) {
        return; // already selected; the combo signal handles it
    }
    if (windowCombo_) {
        const int idx = int(std::find_if(std::begin(kWindows), std::end(kWindows),
                                         [frames](const WindowEntry &e) { return e.frames == frames; })
                            - std::begin(kWindows));
        if (idx < int(std::size(kWindows))) {
            const QSignalBlocker blocker(windowCombo_);
            windowCombo_->setCurrentIndex(idx);
        }
    }
    setAccumulationFramesValue(frames);
}

// Shared by the combo and the programmatic setter: change the length, drop what
// fell out, and redraw immediately so the effect is visible on the current frame.
void PointCloud3DView::setAccumulationFramesValue(int frames)
{
    if (windowFrames_ == frames) {
        return;
    }
    windowFrames_ = frames;
    pruneHistory();
    redrawHistory();
}

void PointCloud3DView::onWindowChanged(int index)
{
    if (index < 0 || index >= int(std::size(kWindows))) {
        return;
    }
    setAccumulationFramesValue(kWindows[size_t(index)].frames);
}

void PointCloud3DView::setRadarPose(const RadarPose &pose)
{
    applyPose(pose, QString());
}

void PointCloud3DView::reloadPose()
{
    QString path;
    const RadarPose pose = loadRadarPose(&path);
    applyPose(pose, path);
}

// Draw the radar's own position as a single red dot in the global frame. The
// former amber dotted boresight ray is gone: it read as a row of stray "points"
// in the cloud and the orientation is already stated numerically in the status
// line and configurable in config/radar_pose.json.
void PointCloud3DView::updateRadarMarker()
{
    if (!markerProxy_) {
        return;
    }

    auto *array = new QScatterDataArray();
    array->append(QScatterDataItem(toScene(pose_.position)));
    markerProxy_->resetArray(array);
}

void PointCloud3DView::ensureAxisRange()
{
    const double half = std::max(0.1, horizExtent_ * 1.1);
    axisX_->setRange(float(-half), float(half));
    axisZ_->setRange(float(-half), float(half));
    // Global height is NOT symmetric: the sensor may sit above or below the
    // measured points, so track both ends explicitly. Drawn on the vertical
    // axis, which is the data-Y axis (see toScene()).
    const double pad = std::max(0.1, (zMax_ - zMin_) * 0.1);
    axisY_->setRange(float(zMin_ - pad), float(zMax_ + pad));
}

void PointCloud3DView::setCameraPresetAt(int index)
{
    if (!graph_ || index < 0 || index >= int(std::size(kPresets))) {
        return;
    }
    if (Q3DCamera *camera = graph_->scene()->activeCamera()) {
        camera->setCameraPreset(kPresets[index].preset);
    }
}

void PointCloud3DView::onPresetChanged(int index)
{
    setCameraPresetAt(index);
}

void PointCloud3DView::resetView()
{
    setCameraPresetAt(presetCombo_ ? presetCombo_->currentIndex() : 0);
}

void PointCloud3DView::onFpsMeasured(double fps)
{
    renderFps_ = fps;
    refreshStatus();
}

void PointCloud3DView::refreshStatus()
{
    if (!statusLabel_) {
        return;
    }
    const QString poseText = QStringLiteral("位姿 原(%1,%2,%3) 向(%4,%5,%6)")
                                 .arg(pose_.position.x(), 0, 'f', 1)
                                 .arg(pose_.position.y(), 0, 'f', 1)
                                 .arg(pose_.position.z(), 0, 'f', 1)
                                 .arg(pose_.direction.x(), 0, 'f', 2)
                                 .arg(pose_.direction.y(), 0, 'f', 2)
                                 .arg(pose_.direction.z(), 0, 'f', 2);
    if (framesReceived_ == 0) {
        statusLabel_->setText(QStringLiteral("3D 点云: 等待数据（拖拽旋转 / 滚轮缩放） · %1").arg(poseText));
        return;
    }
    // The floor filter hides part of the cloud, so say how much was dropped —
    // otherwise a small "点" count next to a non-empty detection stage looks like
    // a data bug.
    QString hidden;
    if (filteredOut_ > 0) {
        hidden = QStringLiteral("(地面以下滤除 %1)").arg(filteredOut_);
    }
    // With an accumulation window the scene holds more points than the newest
    // frame alone, so show both: what is drawn and over how many frames it was
    // accumulated.
    QString window;
    if (windowFrames_ > 1) {
        window = QStringLiteral(" · 积累 %1/%2 帧")
                     .arg(QString::fromUtf8(windowLabelFor(windowFrames_)))
                     .arg(int(history_.size()));
    }
    // Composed from pieces instead of one long %1..%10 format string: QString::arg
    // resolves the LOWEST marker first, so a "%10" next to "%1" is fragile.
    const QString box = QStringLiteral("%1×%2×%3 m")
                            .arg(2.0 * horizExtent_, 0, 'f', 1)
                            .arg(2.0 * horizExtent_, 0, 'f', 1)
                            .arg(zMax_ - zMin_, 0, 'f', 1);
    const QString speed = QStringLiteral("%1~%2 m/s")
                              .arg(velMin_, 0, 'f', 1)
                              .arg(velMax_, 0, 'f', 1);
    statusLabel_->setText(QStringLiteral("3D 点云: %1 点%2%3 · %4 fps · 框 %5 · %6 · 速度窗 %7")
                              .arg(drawnPointCount_)
                              .arg(hidden)
                              .arg(window)
                              .arg(renderFps_, 0, 'f', 1)
                              .arg(box)
                              .arg(poseText)
                              .arg(speed));
}

void PointCloud3DView::setRebuildInterval(int ms)
{
    rebuildIntervalMs_ = std::max(0, ms);
}

void PointCloud3DView::updatePointCloud(const PointCloudFrame &frame)
{
    ++framesReceived_;
    const int n = frame.points.size();

    // --- pass 0: map to global, then drop everything below the floor ---------
    // The filter runs AFTER the pose transform, i.e. on the global height, and
    // only in the display stage: the PointCloudFrame itself is left untouched in
    // radar-local coordinates, so the TCP JSON output is unaffected. A ceiling
    // radar at (0, 0, 3) looking straight down would otherwise turn every return
    // beyond 3 m into a "negative height" ghost floating underneath the room.
    Batch batch;
    batch.points.reserve(size_t(n));
    for (const PointCloudPoint &pt : frame.points) {
        const QVector3D global = pose_.map(QVector3D(pt.x, pt.y, pt.z));
        if (double(global.z()) < kFloorZ) {
            continue;
        }
        batch.points.push_back({global, double(pt.velocity)});
    }
    lastPointCount_ = int(batch.points.size());
    filteredOut_ = n - int(batch.points.size());

    // --- accumulate the most recent N frames --------------------------------
    // The window is counted in FRAMES, so arrival order is the whole ordering
    // requirement: history_ is a plain FIFO, oldest at the front, newest at the
    // back, and the window is simply its last N entries. No timestamps are
    // involved — that is what makes the accumulation independent of the frame
    // rate and keeps the picture intact when the stream pauses.
    //
    // An empty frame still becomes a batch (with zero points): it is one of the
    // N frames and it ages older frames out, otherwise a run of empty detections
    // would freeze the window on stale points.
    historyPoints_ += batch.points.size();
    history_.push_back(std::move(batch));
    pruneHistory();

    // 重建节流：场景重建（resetArray）要把点重新上传给 Q3DScatter，
    // 低配机上单次可达几十毫秒。间隔内到达的帧只进 history_，由 pending
    // 定时器在间隔结束时画一次最新状态——既降负载，也不会丢掉最后一帧。
    const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
    const qint64 elapsed = nowMs - lastRebuildMs_;
    if (elapsed >= rebuildIntervalMs_) {
        lastRebuildMs_ = nowMs;
        rebuildPending_ = false;
        redrawHistory();
    } else if (!rebuildPending_) {
        rebuildPending_ = true;
        QTimer::singleShot(int(rebuildIntervalMs_ - elapsed), this, [this]() {
            rebuildPending_ = false;
            lastRebuildMs_ = QDateTime::currentMSecsSinceEpoch();
            redrawHistory();
        });
    }
}

// Drop batches that fell out of the frame window (and enforce the point budget).
// Both cuts remove from the front, i.e. the oldest frames go first.
void PointCloud3DView::pruneHistory()
{
    auto dropOldest = [this] {
        historyPoints_ -= history_.front().points.size();
        history_.pop_front();
    };

    // Keep at most windowFrames_ batches. windowFrames_ == 1 therefore holds
    // exactly the newest frame — the historical replace-per-frame behaviour.
    while (history_.size() > size_t(windowFrames_)) {
        dropOldest();
    }
    // Hard ceiling even if windowFrames_ is ever raised past the combo range.
    while (history_.size() > kMaxHistoryFrames) {
        dropOldest();
    }
    // Memory/render guard for a pathological source with huge frames.
    while (history_.size() > 1 && historyPoints_ > kMaxHistoryPoints) {
        dropOldest();
    }
}

void PointCloud3DView::clearHistory()
{
    history_.clear();
    historyPoints_ = 0;
}

// Measure the accumulated window and push it into the scene. Kept separate from
// updatePointCloud() so the combo can redraw the existing history immediately
// when the window length changes, without waiting for the next frame.
void PointCloud3DView::redrawHistory()
{
    // Flatten the window into the point list to draw. With the default
    // single-frame window this is exactly the newest batch, i.e. the previous
    // replace-per-frame behaviour.
    std::vector<GlobalPoint> visible;
    visible.reserve(historyPoints_);
    for (const Batch &b : history_) {
        visible.insert(visible.end(), b.points.begin(), b.points.end());
    }
    drawnPointCount_ = int(visible.size());

    if (visible.empty()) {
        for (QScatterDataProxy *proxy : proxies_) {
            proxy->resetArray(new QScatterDataArray()); // proxy takes ownership
        }
        refreshStatus();
        return;
    }

    // --- pass 1: extents in the GLOBAL frame ---------------------------------
    // Points arrive in radar-local coordinates (x lateral, y elevation, z range)
    // and are mapped through the installation pose before being measured or drawn,
    // so the grid box always describes the real deployment space.
    double maxAbsXY = 0.0;
    double minZ = std::numeric_limits<double>::max();
    double maxZ = std::numeric_limits<double>::lowest();
    double maxAbsVel = 0.0;
    for (const GlobalPoint &gp : visible) {
        maxAbsXY = std::max({maxAbsXY, double(std::abs(gp.global.x())), double(std::abs(gp.global.y()))});
        minZ = std::min(minZ, double(gp.global.z()));
        maxZ = std::max(maxZ, double(gp.global.z()));
        maxAbsVel = std::max(maxAbsVel, std::abs(gp.velocity));
    }
    if (minZ > maxZ) { // unreachable for a non-empty cloud, but keep the box sane
        minZ = 0.0;
        maxZ = 1.0;
    }

    // The sensor itself is part of the scene (the red marker dot), so the box
    // must cover it too. A ceiling mount at z=3 looking down otherwise measures
    // a cloud that lives entirely below the grid and the marker falls outside.
    maxAbsXY = std::max(maxAbsXY, std::max(std::abs(double(pose_.position.x())), std::abs(double(pose_.position.y()))));
    minZ = std::min(minZ, double(pose_.position.z()));
    maxZ = std::max(maxZ, double(pose_.position.z()));

    // Symmetric velocity window (anchored at +/- max|v|, min 1 m/s) so the color
    // ramp stays stable across frames and symmetric speeds get symmetric colors.
    // Radial speed is rotation-invariant, so the pose does not affect it.
    velMax_ = std::max(velInitialized_ ? velMax_ : 0.0, std::max(1.0, maxAbsVel));
    velMin_ = -velMax_;
    velInitialized_ = true;

    // Grow the box monotonically so the grid does not rescale every frame. The
    // marker is a single fixed dot now, so it needs no redraw when the box grows.
    if (maxAbsXY > horizExtent_) {
        horizExtent_ = std::max(1.0, maxAbsXY * 1.1);
    }
    if (minZ < zMin_ || maxZ > zMax_) {
        zMin_ = std::min(zMin_, minZ * 1.1);
        zMax_ = std::max(zMax_, maxZ * 1.1);
    }
    ensureAxisRange();

    // --- pass 2: bucket the visible points by velocity ----------------------
    std::vector<std::unique_ptr<QScatterDataArray>> buckets;
    buckets.reserve(kColorBuckets);
    for (int i = 0; i < kColorBuckets; ++i) {
        buckets.push_back(std::make_unique<QScatterDataArray>());
    }

    const double span = std::max(1e-6, velMax_ - velMin_);
    for (const GlobalPoint &gp : visible) {
        double t = (gp.velocity - velMin_) / span;
        t = std::clamp(t, 0.0, 0.999999);
        int bucket = int(t * double(kColorBuckets));
        bucket = std::clamp(bucket, 0, kColorBuckets - 1);
        buckets[size_t(bucket)]->append(QScatterDataItem(toScene(gp.global)));
    }

    for (int i = 0; i < kColorBuckets; ++i) {
        proxies_[size_t(i)]->resetArray(buckets[size_t(i)].release());
    }

    // Keep the orbit pivot at the centre of the occupied global box. Vertical in
    // the scene is the data-Y axis, which carries global Z (see toScene()).
    if (Q3DCamera *camera = graph_->scene()->activeCamera()) {
        camera->setTarget(QVector3D(0.0f, float(0.5 * (zMin_ + zMax_)), 0.0f));
    }

    refreshStatus();
}
