#include "CountdownAnnouncer.h"

#include <QApplication>
#include <QLocale>
#include <QTextToSpeech>
#include <QVoice>

CountdownAnnouncer::CountdownAnnouncer(QObject *parent)
    : QObject(parent)
{
    setupEngine();
}

CountdownAnnouncer::~CountdownAnnouncer() = default;

void CountdownAnnouncer::setupEngine()
{
    tts_ = new QTextToSpeech(this);
    if (tts_->state() == QTextToSpeech::Error) {
        available_ = false;
        statusText_ = QStringLiteral("语音不可用（未找到语音引擎）");
        emit info(QStringLiteral("[播报] %1，开始/结束改用系统提示音").arg(statusText_));
        return;
    }

    chineseVoice_ = pickChineseVoice();
    available_ = !tts_->availableVoices().isEmpty();
    if (!available_) {
        statusText_ = QStringLiteral("语音不可用（系统无音色）");
        emit info(QStringLiteral("[播报] %1，开始/结束改用系统提示音").arg(statusText_));
        return;
    }

    // 引擎念完一句话会回到 Ready，这是判断「开始提示播完」的唯一可靠信号
    connect(tts_, &QTextToSpeech::stateChanged, this, [this](QTextToSpeech::State state) {
        if (state == QTextToSpeech::Ready && speaking_) {
            speaking_ = false;
            emit announcementFinished();
        }
    });

    statusText_ = QStringLiteral("语音就绪：%1").arg(tts_->voice().name());
    // 提示语要短促，开录前不该等太久；略提速让「开始采集」更干脆
    tts_->setRate(0.2);
    emit info(QStringLiteral("[播报] %1%2")
                  .arg(statusText_,
                       chineseVoice_ ? QString()
                                     : QStringLiteral("（无中文音色，将改用英文短语）")));
}

// 优先选中文音色：系统若只装了外语引擎，朗读中文短语会静音，
// 那种情况下退化为英文短语。
bool CountdownAnnouncer::pickChineseVoice()
{
    const QList<QVoice> voices = tts_->availableVoices();
    for (const QVoice &voice : voices) {
        if (voice.locale().language() == QLocale::Chinese) {
            tts_->setVoice(voice);
            tts_->setLocale(voice.locale());
            return true;
        }
    }
    return false;
}

void CountdownAnnouncer::speak(const QString &text)
{
    if (!available_ || !enabled_ || text.isEmpty()) {
        return;
    }
    // 新句优先：先打断上一句，再重置标志（stop() 会让引擎回到 Ready，
    // 若不先清 speaking_ 会误发一次 announcementFinished）
    speaking_ = false;
    if (tts_->state() != QTextToSpeech::Ready) {
        tts_->stop();
    }
    speaking_ = true;
    tts_->say(text);
}

bool CountdownAnnouncer::announceStart()
{
    if (!enabled_) {
        return false;
    }
    if (!available_) {
        // 无语音时用提示音告知采集即将开始
        QApplication::beep();
        return false;
    }
    // 只念「开始采集」，不报总时长：总时长在 UI 倒计时与日志里都能看到，
    // 念出来只会延长开录前的等待
    const QString text = chineseVoice_ ? QStringLiteral("开始采集")
                                       : QStringLiteral("start capture");
    speak(text);
    return speaking_;
}

void CountdownAnnouncer::stopSpeaking()
{
    if (!tts_) {
        return;
    }
    // 先清标志：stop() 会让引擎回到 Ready，否则会误发 announcementFinished
    speaking_ = false;
    tts_->stop();
}

void CountdownAnnouncer::announceStop(bool completed)
{
    if (!enabled_) {
        return;
    }
    if (!available_) {
        QApplication::beep();
        return;
    }
    const QString text = chineseVoice_
                             ? (completed ? QStringLiteral("采集完成")
                                          : QStringLiteral("采集已停止"))
                             : (completed ? QStringLiteral("capture finished")
                                          : QStringLiteral("capture stopped"));
    speak(text);
}
