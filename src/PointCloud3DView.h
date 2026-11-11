#pragma once

#include <QSize>
#include <QWidget>

#include <QVector>
#include <QVector3D>

#include <cstddef>
#include <deque>
#include <vector>

#include "PointCloudTypes.h"
#include "RadarPose.h"

class Q3DScatter;
class QScatter3DSeries;
class QScatterDataProxy;
class QValue3DAxis;
class QComboBox;
class QPushButton;
class QLabel;

// 3D point-cloud view built on the ready-made Qt Data Visualization module
// (Q3DScatter). It replaces the former 2D "XY Point Cloud" QLabel.
//
// Coordinate handling: the pipeline delivers points in the RADAR-LOCAL frame
// (x lateral, y elevation, z range along boresight). Before drawing, every
// point is mapped through the installation pose (see RadarPose.h) into the
// global display frame, so a ceiling-mounted sensor looking straight down at
// (0, 0, 3) shows the cloud where the subjects physically are. The pose comes
// from config/radar_pose.json and can be reloaded at runtime.
//
// The global frame is drawn the way a room is described: X and Y lie on the
// floor plane, Z is the height. Qt Data Visualization, however, renders the
// data-Y component as the VERTICAL direction and the data-Z component along the
// depth axis, so the global vector is handed to the scene as (X, Z, Y) — see
// toScene() in the .cpp. The axis titles/ranges follow that swap.
//
// Points whose GLOBAL height is below the floor (Z < 0) are filtered out before
// drawing: with a ceiling radar at (0, 0, 3) looking straight down, every return
// farther than 3 m would otherwise be mirrored into a negative height and appear
// as a ghost underneath the room. The filter is display-side only — the incoming
// PointCloudFrame stays radar-local, so the TCP JSON output is unchanged.
//
// Interaction:
//   - left mouse drag : rotate the camera around the scene (Q3DInputHandler)
//   - mouse wheel     : zoom in/out
//   - view preset combo + "重置视角": jump to fixed viewpoints
//   - "重载位姿": re-read config/radar_pose.json and rescale the box
//   - "积累帧数" combo : overlay the most recent N frames (1~10) in one scene
//
// Frame-count accumulation: by default each frame replaces the scene, so a
// single-frame cloud of a few dozen points is all you ever see. The combo keeps
// the last N frames drawn together, which shows the trajectory of a moving
// subject and densifies the point cloud. N is counted in FRAMES, not in
// milliseconds, so the result is the same amount of data at any frame rate and
// a paused stream simply stops changing instead of ageing out. Accumulation is
// display-side only and pose-aware: the stored batches are already mapped to the
// global frame, so reloading a different pose clears them (they would otherwise
// be drawn in the old orientation).
class PointCloud3DView : public QWidget
{
    Q_OBJECT

public:
    explicit PointCloud3DView(QWidget *parent = nullptr);

    QSize minimumSizeHint() const override;

    // Override the pose coming from the config file (used by tests / embedding).
    void setRadarPose(const RadarPose &pose);
    const RadarPose &radarPose() const { return pose_; }

    // Number of most-recent frames overlaid in the scene; 1 = draw only the
    // newest frame (the historical behaviour). Used by tests; the "积累帧数" combo
    // is the user-facing control. Clamped to 1~kMaxHistoryFrames.
    void setAccumulationFrames(int frames);
    int accumulationFrames() const { return windowFrames_; }

public slots:
    // Connected to ProcessingWorker::pointCloudReady (queued, GUI thread).
    void updatePointCloud(const PointCloudFrame &frame);

    // Re-apply the currently selected preset viewpoint.
    void resetView();

    // Re-read config/radar_pose.json and rebuild the marker + scaling.
    void reloadPose();

    // 场景重建的最小间隔（毫秒）。低配模式下主窗口会把它调大，减少
    // resetArray 的次数；不影响数据本身，只是画面刷得慢一些。
    void setRebuildInterval(int ms);

private slots:
    void onPresetChanged(int index);
    void onFpsMeasured(double fps);
    void onWindowChanged(int index);

private:
    // A point already mapped into the global display frame, with its radial
    // velocity (m/s) for the color ramp. Declared at class scope because the
    // accumulation history below stores it.
    struct GlobalPoint
    {
        QVector3D global;
        double velocity = 0.0;
    };

    // One frame's worth of visible points. Batches are kept in arrival order
    // (oldest at the front of history_), so the window is simply the last N of
    // them — no timestamps needed.
    struct Batch
    {
        std::vector<GlobalPoint> points;
    };

    void createGraph();
    void ensureAxisRange();
    void setCameraPresetAt(int index);
    void refreshStatus();
    void resetExtents();
    void updateRadarMarker();
    void applyPose(const RadarPose &pose, const QString &path);
    void clearHistory();
    void pruneHistory();
    void redrawHistory();
    void setAccumulationFramesValue(int frames);

    // One series/proxy per velocity bucket: QScatterDataItem carries no per-item
    // color, so the speed -> color ramp is encoded by splitting the cloud into
    // kColorBuckets uniformly-colored series.
    static constexpr int kColorBuckets = 12;

    Q3DScatter *graph_ = nullptr;
    QVector<QScatter3DSeries *> series_;
    QVector<QScatterDataProxy *> proxies_;
    QValue3DAxis *axisX_ = nullptr;
    QValue3DAxis *axisY_ = nullptr;
    QValue3DAxis *axisZ_ = nullptr;

    // Radar origin marker: one red dot at the configured global position.
    QScatterDataProxy *markerProxy_ = nullptr;
    QScatter3DSeries *markerSeries_ = nullptr;

    RadarPose pose_;
    QString posePath_;

    QComboBox *presetCombo_ = nullptr;
    QComboBox *windowCombo_ = nullptr;
    QPushButton *resetButton_ = nullptr;
    QPushButton *poseButton_ = nullptr;
    QLabel *statusLabel_ = nullptr;

    // --- frame-count accumulation -------------------------------------------
    // windowFrames_ == 1 keeps only the newest batch, i.e. the old
    // replace-per-frame behaviour. history_ is oldest-first, so pruning pops
    // from the front and the window is its last windowFrames_ entries.
    int windowFrames_ = 1;
    std::deque<Batch> history_;
    // Running sum of points held in history_, so the memory guard below does not
    // have to walk the deque on every frame.
    std::size_t historyPoints_ = 0;
    // Ceiling on how many batches are retained, even if a caller asks for more
    // than the combo offers.
    static constexpr std::size_t kMaxHistoryFrames = 10;
    // Memory/render guard: 10 frames is a handful of thousand points in practice,
    // but a pathological source with very large frames must not be able to grow
    // the history without bound. Oldest batches are dropped first.
    static constexpr std::size_t kMaxHistoryPoints = 50000;

    // Display extents in global meters, grown monotonically so the grid does not
    // jump on every frame. X/Y are symmetric about 0; Z keeps its own min/max so
    // a raised or lowered sensor still fills the box.
    double horizExtent_ = 1.0; // max |x| and |y|
    double zMin_ = 0.0;
    double zMax_ = 1.0;

    // Symmetric velocity window (m/s) driving the color ramp.
    double velMin_ = 0.0;
    double velMax_ = 0.0;
    bool velInitialized_ = false;

    qint64 framesReceived_ = 0;
    int lastPointCount_ = 0;
    int filteredOut_ = 0; // points dropped by the Z < 0 floor filter this frame
    int drawnPointCount_ = 0; // points actually in the scene (window >= 1 frame)
    double renderFps_ = 0.0;

    // 场景重建节流。Q3DScatter 每次 resetArray 都要重传顶点缓冲，
    // 低配机（尤其软件 OpenGL）单次重建能到几十毫秒，占满 GUI 线程后
    // 界面就会拖不动。这里保证两次重建至少间隔 rebuildIntervalMs_，
    // 期间的帧只入 history_，由 pending 定时器把最新状态画出来。
    qint64 rebuildIntervalMs_ = 80;
    qint64 lastRebuildMs_ = 0;
    bool rebuildPending_ = false;
};
