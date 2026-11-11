#pragma once

#include <QObject>
#include <QString>

class QTextToSpeech;

// 采集语音播报（基于 Qt TextToSpeech，Windows 下走系统 SAPI 音色）。
//
// 只在采集的「开始」和「结束」两个节点播报，采集过程中不播报倒计时
// （UI 上的大字倒计时照常走，只是不出声）。
// 中文音色可用时朗读中文短语；只有外语音色时退化为英文短语（外语引擎读中文会静音）；
// 完全没有音色时不播报，开始/结束各响一声系统提示音。
class CountdownAnnouncer : public QObject
{
    Q_OBJECT

public:
    explicit CountdownAnnouncer(QObject *parent = nullptr);
    ~CountdownAnnouncer() override;

    // 语音引擎是否可用（没有音色或初始化失败时为 false）
    bool isAvailable() const { return available_; }
    // 用户开关（UI 复选框）；关闭后所有播报静默
    bool isEnabled() const { return enabled_; }
    void setEnabled(bool on) { enabled_ = on; }
    // 引擎/音色描述，用于日志与 UI 提示
    QString statusText() const { return statusText_; }

public slots:
    // 只播报「开始采集」（不念总时长）。返回 true 表示确实开始朗读（调用方据此等
    // announcementFinished 再真正启动采集）；false 表示未朗读（关闭/无引擎）。
    bool announceStart();
    // 播报结束语：completed=true → 「采集完成」，false → 「采集已停止」
    void announceStop(bool completed);
    // 立刻止住当前朗读（取消采集时调用，避免提示语还在念）
    void stopSpeaking();

signals:
    void info(const QString &text);
    // 一句话念完（引擎回到 Ready）。用于「播完开始提示再启动真实采集」
    void announcementFinished();

private:
    void speak(const QString &text);
    void setupEngine();
    // 中文音色缺失时，中文短语会被静音，只能退化成英文短语
    bool pickChineseVoice();

    QTextToSpeech *tts_ = nullptr;
    bool enabled_ = true;
    bool available_ = false;
    bool chineseVoice_ = false;
    bool speaking_ = false; // 本轮 say 是否还在进行（Ready 即代表念完）
    QString statusText_;
};
