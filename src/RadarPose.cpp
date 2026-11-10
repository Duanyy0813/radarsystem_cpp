#include "RadarPose.h"

#include <QCoreApplication>
#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include <algorithm>
#include <cmath>

namespace
{
constexpr float kEps = 1e-6f;

QVector3D safeNormalize(const QVector3D &v, const QVector3D &fallback)
{
    const float len = v.length();
    if (len < kEps) {
        return fallback;
    }
    return v / len;
}

// Read "[x, y, z]" or {"x":..,"y":..,"z":..} from a JSON value.
bool readVector(const QJsonObject &root, const char *key, QVector3D &out, bool &present)
{
    present = false;
    const QJsonValue value = root.value(QString::fromLatin1(key));
    if (value.isArray()) {
        const QJsonArray arr = value.toArray();
        if (arr.size() >= 3) {
            out = QVector3D(float(arr.at(0).toDouble()), float(arr.at(1).toDouble()), float(arr.at(2).toDouble()));
            present = true;
            return true;
        }
        qWarning().noquote() << QStringLiteral("[Pose] \"%1\" must hold 3 numbers, ignored").arg(key);
        return false;
    }
    if (value.isObject()) {
        const QJsonObject obj = value.toObject();
        out = QVector3D(float(obj.value(QStringLiteral("x")).toDouble()),
                        float(obj.value(QStringLiteral("y")).toDouble()),
                        float(obj.value(QStringLiteral("z")).toDouble()));
        present = true;
        return true;
    }
    return true; // absent is fine
}

// Assemble the 4x4 whose COLUMNS are the local basis vectors (x, y, z) plus the
// translation. Qt's 16-float ctor takes entries row-major (m11,m12,...,m14,
// m21,...), so each basis vector contributes one entry per row.
QMatrix4x4 rotationFromBasis(const QVector3D &x, const QVector3D &y, const QVector3D &z, const QVector3D &t)
{
    return QMatrix4x4(x.x(), y.x(), z.x(), t.x(),
                      x.y(), y.y(), z.y(), t.y(),
                      x.z(), y.z(), z.z(), t.z(),
                      0.0f, 0.0f, 0.0f, 1.0f);
}
} // namespace

RadarPose makeRadarPose(const QVector3D &position, const QVector3D &direction, const QVector3D &upHint)
{
    // Local frame of the pipeline: +X lateral, +Y elevation, +Z range/boresight.
    // Global frame: right-handed XYZ, +Z = up. Columns of the rotation are the
    // local basis vectors expressed in global coordinates.
    const QVector3D zAxis = safeNormalize(direction, QVector3D(0.0f, 0.0f, 1.0f));

    // Roll around the boresight is the only freedom left. Prefer the local +Y
    // (elevation) axis to lie as close to `upHint` as possible; when the hint is
    // parallel to the boresight (or absent) fall back to a stable reference axis.
    QVector3D ref = upHint;
    QVector3D perp = ref - zAxis * QVector3D::dotProduct(ref, zAxis);
    if (perp.length() < 1e-3f) {
        ref = QVector3D(0.0f, 1.0f, 0.0f);
        perp = ref - zAxis * QVector3D::dotProduct(ref, zAxis);
    }
    if (perp.length() < 1e-3f) {
        ref = QVector3D(1.0f, 0.0f, 0.0f);
        perp = ref - zAxis * QVector3D::dotProduct(ref, zAxis);
    }

    RadarPose pose;
    pose.position = position;
    pose.direction = zAxis;
    pose.elevationAxis = safeNormalize(perp, QVector3D(0.0f, 1.0f, 0.0f));
    pose.lateralAxis = QVector3D::crossProduct(pose.elevationAxis, pose.direction); // x = y cross z => right-handed
    pose.localToGlobal = rotationFromBasis(pose.lateralAxis, pose.elevationAxis, pose.direction, position);
    return pose;
}

// Build the pose when the caller pins the lateral axis explicitly instead of an
// up hint: local +X is forced towards `lateral`, the rest follows.
static RadarPose makeRadarPoseFromLateral(const QVector3D &position, const QVector3D &direction, const QVector3D &lateral)
{
    const QVector3D zAxis = safeNormalize(direction, QVector3D(0.0f, 0.0f, 1.0f));
    QVector3D x = lateral - zAxis * QVector3D::dotProduct(lateral, zAxis);
    if (x.length() < 1e-3f) {
        return makeRadarPose(position, direction);
    }
    x.normalize();
    const QVector3D y = QVector3D::crossProduct(zAxis, x); // y = z cross x => right-handed

    RadarPose pose;
    pose.position = position;
    pose.direction = zAxis;
    pose.lateralAxis = x;
    pose.elevationAxis = y;
    pose.localToGlobal = rotationFromBasis(x, y, zAxis, position);
    return pose;
}

RadarPose loadRadarPose(QString *loadedPath)
{
    RadarPose pose = makeRadarPose(QVector3D(0.0f, 0.0f, 0.0f), QVector3D(0.0f, 0.0f, 1.0f));

    const QString appDir = QCoreApplication::applicationDirPath();
    const QStringList candidates = {
        QDir(appDir).filePath(QStringLiteral("radar_pose.json")),
        QDir(appDir).filePath(QStringLiteral("config/radar_pose.json")),
        QDir::current().filePath(QStringLiteral("radar_pose.json")),
        QDir::current().filePath(QStringLiteral("config/radar_pose.json"))
    };

    QString configPath;
    for (const QString &candidate : candidates) {
        if (QFileInfo::exists(candidate)) {
            configPath = candidate;
            break;
        }
    }

    if (configPath.isEmpty()) {
        qInfo().noquote() << QStringLiteral("[Pose] no radar_pose.json found, using identity pose (radar at origin, boresight +Z)");
        return pose;
    }

    QFile file(configPath);
    if (!file.open(QIODevice::ReadOnly)) {
        qWarning().noquote() << QStringLiteral("[Pose] failed to open %1, using identity pose").arg(configPath);
        return pose;
    }

    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject()) {
        qWarning().noquote()
            << QStringLiteral("[Pose] invalid JSON in %1 (%2), using identity pose")
                   .arg(configPath, parseError.errorString());
        return pose;
    }

    const QJsonObject root = document.object();

    QVector3D position(0.0f, 0.0f, 0.0f);
    QVector3D direction(0.0f, 0.0f, 1.0f);
    QVector3D up(0.0f, 0.0f, 1.0f);
    QVector3D lateral;
    bool hasLateral = false;
    bool ok = true;
    bool present = false;
    ok = readVector(root, "position", position, present) && ok;
    ok = readVector(root, "direction", direction, present) && ok;
    ok = readVector(root, "up", up, present) && ok;
    ok = readVector(root, "lateral", lateral, hasLateral) && ok;

    if (!ok) {
        qWarning().noquote() << QStringLiteral("[Pose] malformed entries in %1, using identity pose").arg(configPath);
        return makeRadarPose(QVector3D(0.0f, 0.0f, 0.0f), QVector3D(0.0f, 0.0f, 1.0f));
    }

    if (!hasLateral) {
        pose = makeRadarPose(position, direction, up);
    } else {
        pose = makeRadarPoseFromLateral(position, direction, lateral);
    }

    if (direction.length() < kEps) {
        qWarning().noquote() << QStringLiteral("[Pose] zero direction vector in %1, boresight forced to +Z").arg(configPath);
    }

    if (loadedPath) {
        *loadedPath = configPath;
    }
    qInfo().noquote()
        << QStringLiteral("[Pose] loaded %1 position=(%2, %3, %4) direction=(%5, %6, %7) localX=(%8, %9, %10) localY=(%11, %12, %13)")
               .arg(configPath)
               .arg(pose.position.x(), 0, 'f', 3)
               .arg(pose.position.y(), 0, 'f', 3)
               .arg(pose.position.z(), 0, 'f', 3)
               .arg(pose.direction.x(), 0, 'f', 3)
               .arg(pose.direction.y(), 0, 'f', 3)
               .arg(pose.direction.z(), 0, 'f', 3)
               .arg(pose.lateralAxis.x(), 0, 'f', 3)
               .arg(pose.lateralAxis.y(), 0, 'f', 3)
               .arg(pose.lateralAxis.z(), 0, 'f', 3)
               .arg(pose.elevationAxis.x(), 0, 'f', 3)
               .arg(pose.elevationAxis.y(), 0, 'f', 3)
               .arg(pose.elevationAxis.z(), 0, 'f', 3);
    return pose;
}
