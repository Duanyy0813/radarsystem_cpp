#pragma once

#include <QMatrix4x4>
#include <QString>
#include <QVector3D>

// Installation pose of the radar: where the sensor is mounted in the global
// (display) coordinate system and which way its boresight points.
//
// The detection pipeline emits points in the RADAR-LOCAL frame (see
// ProcessingWorker::buildXYCloudImage): x = lateral offset, y = elevation
// offset, z = range along the boresight. That frame is only meaningful if the
// sensor is sitting on the bench pointing along +Z. For real deployments the
// cloud has to be mapped into a GLOBAL frame first, e.g. a ceiling-mounted
// sensor at (0, 0, 3) facing straight down along (0, 0, -1), so the displayed
// points land where the people actually are.
//
// Global frame convention used by the display: right-handed XYZ with +Z = up
// (height above the floor in meters). Everything is in meters.
struct RadarPose
{
    // QVector3D's default constructor leaves the coordinates uninitialized, so
    // every member is given an explicit "sensor at the origin, boresight along
    // global +Z" default: the identity mapping, matching the historical display.
    QVector3D position{0.0f, 0.0f, 0.0f};
    QVector3D direction{0.0f, 0.0f, 1.0f};     // unit boresight, global coords (= local +Z)
    QVector3D lateralAxis{1.0f, 0.0f, 0.0f};   // unit global direction of local +X (roll-resolved)
    QVector3D elevationAxis{0.0f, 1.0f, 0.0f}; // unit global direction of local +Y (roll-resolved)
    // Rotation whose columns are the local X/Y/Z axes expressed in global
    // coordinates, plus `position` as translation.
    QMatrix4x4 localToGlobal;

    // Map one radar-local point into the global display frame.
    QVector3D map(const QVector3D &local) const
    {
        return localToGlobal.map(local);
    }
};

// Build a pose from a position plus a (not necessarily unit) boresight
// direction. `upHint` resolves the remaining roll freedom around the
// boresight: the local +X axis is placed as close to `upHint` as possible.
// Degenerate input (zero direction, or an up hint parallel to the boresight)
// is repaired automatically so the transform stays orthonormal.
RadarPose makeRadarPose(const QVector3D &position,
                        const QVector3D &direction,
                        const QVector3D &upHint = QVector3D(0.0f, 0.0f, 1.0f));

// Load config/radar_pose.json. Search order matches ProcessingWorker's CFAR
// config: app dir, app dir/config, current dir, current dir/config. Missing or
// malformed input never fails: it logs a warning and falls back to the identity
// pose (radar at the origin, boresight along global +Z), which reproduces the
// historical radar-local display.
RadarPose loadRadarPose(QString *loadedPath = nullptr);
