/*
* Copyright (C) 2026 German Aerospace Center (DLR/SC)
*
* Licensed under the Apache License, Version 2.0 (the "License");
* you may not use this file except in compliance with the License.
* You may obtain a copy of the License at
*
*     http://www.apache.org/licenses/LICENSE-2.0
*
* Unless required by applicable law or agreed to in writing, software
* distributed under the License is distributed on an "AS IS" BASIS,
* WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
* See the License for the specific language governing permissions and
* limitations under the License.
*/

#include "TIGLCreatorWindow.h"
#include "TIGLCreatorWidget.h"

#include <QApplication>
#include <QDebug>
#include <QEventLoop>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>
#include <QVariantAnimation>
#include <QWheelEvent>

#include <V3d_View.hxx>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{
constexpr double ZoomStep = 1.10;

void require(bool condition, const char* message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void requireNear(double actual, double expected, const char* message)
{
    const double tolerance = 1e-7 * std::max(1.0, std::abs(expected));
    if (std::abs(actual - expected) > tolerance) {
        qCritical() << message << "expected" << expected << "got" << actual;
        throw std::runtime_error(message);
    }
}

void wait(int milliseconds)
{
    QEventLoop loop;
    QTimer::singleShot(milliseconds, &loop, &QEventLoop::quit);
    loop.exec();
}

void sendWheel(TIGLCreatorWidget* viewer, QPoint angleDelta, QPoint pixelDelta = QPoint())
{
    const QPointF position(viewer->rect().center());
    QWheelEvent event(position,
                      QPointF(viewer->mapToGlobal(viewer->rect().center())),
                      pixelDelta,
                      angleDelta,
                      Qt::NoButton,
                      Qt::NoModifier,
                      Qt::NoScrollPhase,
                      false);
    QApplication::sendEvent(viewer, &event);
}

void runZoomChecks(TIGLCreatorWidget* viewer)
{
    require(viewer && !viewer->getView().IsNull(), "3D view unavailable");

    // A normal notch retains the original 10% sensitivity and is interpolated
    // instead of being applied as one immediate scale change.
    viewer->zoom(2.0);
    sendWheel(viewer, QPoint(0, 120));
    const double target = 2.0 * ZoomStep;
    require(viewer->getView()->Scale() < target, "wheel zoom was not animated");
    wait(400);
    requireNear(viewer->getView()->Scale(), target, "standard wheel notch has wrong zoom");

    // High-resolution wheel events must be proportional to their delta rather
    // than each producing a full notch of zoom.
    viewer->zoom(2.0);
    sendWheel(viewer, QPoint(0, 15));
    wait(400);
    requireNear(viewer->getView()->Scale(),
                2.0 * std::pow(ZoomStep, 15.0 / 120.0),
                "fractional wheel delta has wrong zoom");

    // Pixel-only events are used by high-resolution trackpads.
    viewer->zoom(2.0);
    sendWheel(viewer, QPoint(), QPoint(0, 30));
    wait(400);
    requireNear(viewer->getView()->Scale(),
                2.0 * std::pow(ZoomStep, 30.0 / 120.0),
                "pixel delta has wrong zoom");

    // Devices providing both deltas must not apply the same gesture twice.
    viewer->zoom(2.0);
    sendWheel(viewer, QPoint(0, 120), QPoint(0, 1200));
    wait(400);
    requireNear(viewer->getView()->Scale(), target, "angle and pixel deltas were double-counted");

    viewer->zoom(2.0);
    sendWheel(viewer, QPoint(0, -120));
    wait(400);
    requireNear(viewer->getView()->Scale(), 2.0 / ZoomStep, "reverse wheel has wrong zoom");

    // Events arriving during an animation accumulate instead of losing part of
    // the requested movement whenever the animation restarts. Reconfiguring the
    // animation must not emit intermediate values at its old playback time.
    viewer->zoom(2.0);
    sendWheel(viewer, QPoint(0, 120));
    wait(30);

    auto* zoomAnimation = viewer->findChild<QVariantAnimation*>();
    require(zoomAnimation, "zoom animation unavailable");
    QList<double> emittedScales;
    QMetaObject::Connection monitor = QObject::connect(
        zoomAnimation, &QVariantAnimation::valueChanged, viewer, [&](const QVariant&) {
            // The widget's slot runs first and applies the value to the view.
            emittedScales.append(viewer->getView()->Scale());
        });
    const double scaleBeforeRestart = viewer->getView()->Scale();
    sendWheel(viewer, QPoint(0, 120));
    wait(400);

    // Starting another gesture after the previous animation completed uses the
    // old end time as well and must be just as continuous.
    const double completedScale = viewer->getView()->Scale();
    sendWheel(viewer, QPoint(0, 120));
    wait(400);
    QObject::disconnect(monitor);

    require(!emittedScales.isEmpty(), "zoom animation did not emit scale changes");
    requireNear(completedScale, 2.0 * ZoomStep * ZoomStep, "second wheel event has wrong zoom");
    const double accumulatedTarget = 2.0 * ZoomStep * ZoomStep * ZoomStep;
    double previousScale = scaleBeforeRestart;
    for (double scale : emittedScales) {
        const double tolerance = 1e-7 * std::max(1.0, std::abs(previousScale));
        if (scale < previousScale - tolerance) {
            qCritical() << "zoom moved backwards during restart" << previousScale << scale;
            throw std::runtime_error("zoom moved backwards during restart");
        }
        require(scale <= accumulatedTarget + tolerance, "zoom overshot its target during restart");
        previousScale = scale;
    }
    requireNear(viewer->getView()->Scale(), accumulatedTarget, "rapid wheel events were not accumulated");

    viewer->zoom(2.0);
    sendWheel(viewer, QPoint());
    wait(200);
    requireNear(viewer->getView()->Scale(), 2.0, "empty wheel event changed zoom");

    // Explicit camera commands take precedence over an in-flight wheel zoom.
    viewer->zoom(2.0);
    sendWheel(viewer, QPoint(0, 120));
    wait(30);
    viewer->zoom(3.0);
    wait(400);
    requireNear(viewer->getView()->Scale(), 3.0, "direct zoom did not cancel animation");
}
}

int main(int argc, char** argv)
{
    QApplication application(argc, argv);
    QTemporaryDir settingsDirectory;
    if (!settingsDirectory.isValid()) {
        return 2;
    }
    QSettings::setPath(QSettings::NativeFormat, QSettings::UserScope, settingsDirectory.path());

    TIGLCreatorWindow window;
    window.show();
    int result = 0;
    QTimer::singleShot(20000, &application, [&]() {
        qCritical() << "zoom smoke watchdog expired";
        application.exit(20);
    });
    QTimer::singleShot(2000, &application, [&]() {
        try {
            runZoomChecks(window.getViewer());
        }
        catch (const std::exception& exception) {
            qCritical() << "zoom smoke failed:" << exception.what();
            result = 1;
        }
        application.exit(result);
    });
    return application.exec();
}
