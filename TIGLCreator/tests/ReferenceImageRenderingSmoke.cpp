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
#include "SmokeUtils.h"
#include "ReferenceImageManager.h"

#include <QApplication>
#include <QDateTime>
#include <QDragEnterEvent>
#include <QDockWidget>
#include <QDropEvent>
#include <QFile>
#include <QImage>
#include <QMimeData>
#include <QSettings>
#include <QTemporaryDir>
#include <QUndoStack>
#include <QTimer>
#include <QUrl>
#include <QDebug>

#include <V3d_View.hxx>
#include <Aspect_Window.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>

namespace
{
bool same(const ReferenceImageAlignment& a, const ReferenceImageAlignment& b)
{
    return a.view == b.view && a.visible == b.visible &&
           std::abs(a.x - b.x) < 1e-9 && std::abs(a.y - b.y) < 1e-9 &&
           std::abs(a.pixelsPerMeter - b.pixelsPerMeter) < 1e-9 && std::abs(a.rotation - b.rotation) < 1e-9;
}

struct ColorCentroid
{
    double x{0.0};
    double y{0.0};
    int count{0};
};

ColorCentroid colorCentroid(const QImage& image, const QColor& color)
{
    ColorCentroid result;
    double sumX = 0.0;
    double sumY = 0.0;
    for (int y = image.height() / 4; y < 3 * image.height() / 4; ++y) {
        for (int x = image.width() / 4; x < 3 * image.width() / 4; ++x) {
            if (image.pixelColor(x, y) == color) {
                sumX += x;
                sumY += y;
                ++result.count;
            }
        }
    }
    if (result.count > 0) {
        result.x = sumX / result.count;
        result.y = sumY / result.count;
    }
    return result;
}

bool quadrantsMatch(const QString& fileName, bool rotated)
{
    const QImage image(fileName);
    if (image.isNull()) {
        return false;
    }
    const ColorCentroid red = colorCentroid(image, QColor(255, 0, 0));
    const ColorCentroid green = colorCentroid(image, QColor(0, 255, 0));
    const ColorCentroid blue = colorCentroid(image, QColor(0, 0, 255));
    const ColorCentroid yellow = colorCentroid(image, QColor(255, 255, 0));
    if (red.count == 0 || green.count == 0 || blue.count == 0 || yellow.count == 0) {
        return false;
    }
    if (!rotated) {
        return red.x < green.x && blue.x < yellow.x && red.y < blue.y && green.y < yellow.y;
    }
    return green.x < yellow.x && red.x < blue.x && green.y < red.y && yellow.y < blue.y;
}

QPointF screenPoint(const Handle(V3d_View)& view, const gp_Pnt& point)
{
    Standard_Integer x = 0;
    Standard_Integer y = 0;
    view->Convert(point.X(), point.Y(), point.Z(), x, y);
    return QPointF(x, y);
}

void viewportWorldSize(const Handle(V3d_View)& view, double& width, double& height)
{
    int pixelWidth = 0;
    int pixelHeight = 0;
    view->Window()->Size(pixelWidth, pixelHeight);
    Standard_Real left = 0.0;
    Standard_Real right = 0.0;
    Standard_Real bottom = 0.0;
    Standard_Real top = 0.0;
    view->Convert(0, pixelHeight, left, bottom);
    view->Convert(pixelWidth, 0, right, top);
    width = std::abs(right - left);
    height = std::abs(top - bottom);
}

QPointF imagePoint(const Handle(V3d_View)& view,
                   const ReferenceImageAlignment& alignment,
                   int corner)
{
    Standard_Real px, py, pz, ux, uy, uz;
    view->Proj(px, py, pz);
    view->Up(ux, uy, uz);
    gp_Vec normal(px, py, pz);
    gp_Vec up(ux, uy, uz);
    normal.Normalize();
    up.Normalize();
    gp_Vec right = up.Crossed(normal);
    right.Normalize();
    up = normal.Crossed(right);
    up.Normalize();
    const double angle = alignment.rotation * 3.14159265358979323846 / 180.0;
    const gp_Vec xAxis(right.X() * std::cos(angle) + up.X() * std::sin(angle),
                       right.Y() * std::cos(angle) + up.Y() * std::sin(angle),
                       right.Z() * std::cos(angle) + up.Z() * std::sin(angle));
    const gp_Vec yAxis = normal.Crossed(xAxis);
    const double width = 64.0 / alignment.pixelsPerMeter;
    const double height = 32.0 / alignment.pixelsPerMeter;
    double sx = 0.0;
    double sy = 0.0;
    if (corner >= 0) {
        sx = (corner == 0 || corner == 3) ? -0.5 : 0.5;
        sy = (corner < 2) ? 0.5 : -0.5;
    }
    const gp_Pnt center(alignment.x * right.X() + alignment.y * up.X(),
                        alignment.x * right.Y() + alignment.y * up.Y(),
                        alignment.x * right.Z() + alignment.y * up.Z());
    const gp_Vec offset(xAxis.X() * sx * width + yAxis.X() * sy * height,
                        xAxis.Y() * sx * width + yAxis.Y() * sy * height,
                        xAxis.Z() * sx * width + yAxis.Z() * sy * height);
    return screenPoint(view, center.Translated(offset));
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
    QTimer::singleShot(15000, &application, [&]() {
        qCritical() << "smoke watchdog expired";
        application.exit(11);
    });
    QTimer::singleShot(2000, &application, [&]() {
        auto* manager = window.findChild<ReferenceImageManager*>();
        auto* undo = window.findChild<QUndoStack*>();
        if (!manager || !undo || !window.getViewer()) {
            qCritical() << "manager/undo/viewer unavailable";
            result = 2;
            application.exit(result);
            return;
        }

        const QString fileName = smokeOutputPath(QStringLiteral("reference-image-smoke.png"));
        QImage image(64, 32, QImage::Format_RGBA8888);
        image.fill(QColor(255, 0, 0, 255));
        for (int y = 0; y < image.height(); ++y) {
            for (int x = 0; x < image.width(); ++x) {
                QColor color;
                if (y < image.height() / 2) {
                    color = x < image.width() / 2 ? QColor(255, 0, 0) : QColor(0, 255, 0);
                }
                else {
                    color = x < image.width() / 2 ? QColor(0, 0, 255) : QColor(255, 255, 0);
                }
                image.setPixelColor(x, y, color);
            }
        }
        if (!image.save(fileName)) {
            qCritical() << "could not create smoke image";
            result = 3;
            application.exit(result);
            return;
        }
        QFile originalFile(fileName);
        if (!originalFile.open(QFile::ReadOnly)) {
            qCritical() << "could not read original smoke image bytes";
            result = 3;
            application.exit(result);
            return;
        }
        const QByteArray originalBytes = originalFile.readAll();
        originalFile.close();

        QObject::disconnect(manager, &ReferenceImageManager::errorOccurred, nullptr, nullptr);
        QObject::connect(manager, &ReferenceImageManager::errorOccurred,
                         [&](const QString& message) { qCritical() << "manager error:" << message; });
        window.getViewer()->viewFront();
        const int undoCountBeforeAdd = undo->count();
        const quint64 first = manager->addImage(fileName);
        if (first == 0 || manager->items().size() != 1 || undo->count() != undoCountBeforeAdd + 1) {
            qCritical() << "image add or single-command initial fit failed";
            result = 4;
            application.exit(result);
            return;
        }
        const Handle(V3d_View) initialView = window.getViewer()->getView();
        double initialViewportWidth = 0.0;
        double initialViewportHeight = 0.0;
        viewportWorldSize(initialView, initialViewportWidth, initialViewportHeight);
        const double expectedInitialPixelsPerMeter = std::max(
            64.0 / (0.8 * initialViewportWidth), 32.0 / (0.8 * initialViewportHeight));
        if (std::abs(manager->items().first().alignment.pixelsPerMeter - expectedInitialPixelsPerMeter) > 1e-6) {
            qCritical() << "new image was not automatically fitted to the standard view";
            result = 4;
            application.exit(result);
            return;
        }

        ReferenceImageAlignment expected = manager->items().first().alignment;
        expected.view = ReferenceImageView::Front;
        expected.x = 12.0;
        expected.y = -4.0;
        expected.pixelsPerMeter = 40.0;
        expected.rotation = 15.0;
        manager->editAlignment(first, expected);
        manager->removeImage(first);
        if (!manager->items().isEmpty()) {
            qCritical() << "remove failed";
            result = 5;
            application.exit(result);
            return;
        }
        undo->undo();
        if (manager->items().size() != 1 || !same(manager->items().first().alignment, expected)) {
            qCritical() << "undo remove did not restore alignment";
            result = 6;
            application.exit(result);
            return;
        }

        manager->removeImage(first);
        const quint64 second = manager->addImage(fileName);
        if (second == 0 || manager->items().size() != 1 ||
            !same(manager->items().first().alignment, expected)) {
            qCritical() << "byte-hash cache did not reapply alignment";
            result = 7;
            application.exit(result);
            return;
        }

        if (manager->pasteAlignment(second, QStringLiteral("not json"))) {
            qCritical() << "invalid paste accepted";
            result = 8;
            application.exit(result);
            return;
        }
        ReferenceImageAlignment pasted = expected;
        pasted.x = 99.0;
        if (!manager->pasteAlignment(second, pasted.toJson())) {
            qCritical() << "valid paste rejected";
            result = 9;
            application.exit(result);
            return;
        }
        manager->removeImage(second);
        const quint64 third = manager->addImage(fileName);
        if (third == 0 || manager->items().size() != 1 ||
            !same(manager->items().first().alignment, pasted)) {
            qCritical() << "paste did not update cache";
            result = 10;
            application.exit(result);
            return;
        }

        const ReferenceImageView visualViews[] = {
            ReferenceImageView::Front, ReferenceImageView::Back, ReferenceImageView::Left,
            ReferenceImageView::Right, ReferenceImageView::Top, ReferenceImageView::Bottom
        };
        const char* visualNames[] = {"front", "back", "left", "right", "top", "bottom"};
        for (int viewIndex = 0; viewIndex < 6; ++viewIndex) {
            switch (viewIndex) {
            case 0: window.getViewer()->viewFront(); break;
            case 1: window.getViewer()->viewBack(); break;
            case 2: window.getViewer()->viewLeft(); break;
            case 3: window.getViewer()->viewRight(); break;
            case 4: window.getViewer()->viewTop(); break;
            case 5: window.getViewer()->viewBottom(); break;
            }
            ReferenceImageAlignment visual = manager->items().first().alignment;
            visual.view = visualViews[viewIndex];
            visual.x = 0.0;
            visual.y = 0.0;
            visual.pixelsPerMeter = 100.0;
            visual.rotation = 0.0;
            manager->editAlignment(third, visual);
            manager->fitAlignment(third);
            const QString screenshotName = smokeOutputPath(QStringLiteral("asymmetric-%1.png")).arg(visualNames[viewIndex]);
            const bool screenshotOk = window.getViewer()->makeScreenshot(screenshotName, true, 400, 300);
            if (!screenshotOk || !quadrantsMatch(screenshotName, false)) {
                qCritical() << "asymmetric orientation assertion failed" << visualNames[viewIndex];
                result = 18;
                application.exit(result);
                return;
            }
        }

        window.getViewer()->viewFront();
        ReferenceImageAlignment rotated = manager->items().first().alignment;
        rotated.view = ReferenceImageView::Front;
        rotated.rotation = 90.0;
        manager->editAlignment(third, rotated);
        manager->fitAlignment(third);
        const QString rotatedScreenshot = smokeOutputPath(QStringLiteral("asymmetric-rot90.png"));
        const bool rotatedScreenshotOk = window.getViewer()->makeScreenshot(rotatedScreenshot, true, 400, 300);
        if (!rotatedScreenshotOk || !quadrantsMatch(rotatedScreenshot, true)) {
            qCritical() << "positive-rotation orientation assertion failed";
            result = 18;
            application.exit(result);
            return;
        }
        rotated.rotation = 0.0;
        manager->editAlignment(third, rotated);
        manager->fitAlignment(third);

        manager->setTransformMode(true);
        const ReferenceImageAlignment beforeMove = manager->items().first().alignment;
        const Handle(V3d_View) view = window.getViewer()->getView();
        const QPointF center = imagePoint(view, beforeMove, -1);
        const QPoint centerPixel = center.toPoint();
        if (!manager->handleMousePress(centerPixel)) {
            qCritical() << "move gesture was not accepted";
            result = 11;
            application.exit(result);
            return;
        }
        const QPoint moveTarget = centerPixel + QPoint(35, 20);
        manager->handleMouseMove(moveTarget);
        manager->handleMouseRelease(moveTarget);
        const ReferenceImageAlignment afterMove = manager->items().first().alignment;
        if (same(beforeMove, afterMove)) {
            qCritical() << "move gesture did not change alignment";
            result = 12;
            application.exit(result);
            return;
        }

        const QPointF corner = imagePoint(view, afterMove, 0);
        const QPoint cornerPixel = corner.toPoint();
        if (!manager->handleMousePress(cornerPixel)) {
            qCritical() << "resize gesture was not accepted";
            result = 13;
            application.exit(result);
            return;
        }
        const QPoint centerAfterMove = imagePoint(view, afterMove, -1).toPoint();
        const QPoint resizeTarget = cornerPixel + (cornerPixel - centerAfterMove);
        manager->handleMouseMove(resizeTarget);
        manager->handleMouseRelease(resizeTarget);
        const ReferenceImageAlignment afterResize = manager->items().first().alignment;
        if (afterResize.pixelsPerMeter >= afterMove.pixelsPerMeter) {
            qCritical() << "outward resize did not decrease pixels per meter";
            result = 14;
            application.exit(result);
            return;
        }
        manager->setTransformMode(false);

        // Changing bytes at the same path is a cache miss; restoring the exact
        // original bytes must restore the complete cached alignment.
        const ReferenceImageAlignment cachedAlignment = manager->items().first().alignment;
        QImage changedImage(64, 32, QImage::Format_RGBA8888);
        changedImage.fill(QColor(0, 255, 0));
        changedImage.setPixelColor(0, 0, QColor(1, 2,
            static_cast<int>(QDateTime::currentMSecsSinceEpoch() & 0xff)));
        if (!changedImage.save(fileName)) {
            qCritical() << "could not change smoke image bytes";
            result = 15;
            application.exit(result);
            return;
        }
        if (manager->addImage(fileName) == 0) {
            qCritical() << "changed-byte image was not added";
            result = 15;
            application.exit(result);
            return;
        }
        const ReferenceImageAlignment changedAlignment = manager->items().last().alignment;
        double changedViewportWidth = 0.0;
        double changedViewportHeight = 0.0;
        viewportWorldSize(window.getViewer()->getView(), changedViewportWidth, changedViewportHeight);
        const double expectedChangedPixelsPerMeter = std::max(
            64.0 / (0.8 * changedViewportWidth), 32.0 / (0.8 * changedViewportHeight));
        if (std::abs(changedAlignment.pixelsPerMeter - expectedChangedPixelsPerMeter) > 1e-6 ||
            changedAlignment.rotation != 0.0 || !changedAlignment.visible) {
            qCritical() << "different bytes did not receive an automatic initial fit";
            result = 16;
            application.exit(result);
            return;
        }
        QFile restoreFile(fileName);
        if (!restoreFile.open(QFile::WriteOnly) || restoreFile.write(originalBytes) != originalBytes.size()) {
            qCritical() << "could not restore original smoke image bytes";
            result = 17;
            application.exit(result);
            return;
        }
        restoreFile.close();
        if (manager->addImage(fileName) == 0 || !same(manager->items().last().alignment, cachedAlignment)) {
            qCritical() << "original bytes did not restore cached alignment";
            result = 17;
            application.exit(result);
            return;
        }

        // Reproduce changing Assigned view while remaining in the old camera,
        // then switching to the newly assigned view without fitting again.
        const QList<ReferenceImageManager::Item> existingItems = manager->items();
        for (const ReferenceImageManager::Item& item : existingItems) {
            manager->removeImage(item.id);
        }
        window.getViewer()->viewTop();
        const quint64 assignedId = manager->addImage(fileName);
        if (assignedId == 0) {
            qCritical() << "could not add assigned-view image";
            result = 19;
            application.exit(result);
            return;
        }
        ReferenceImageAlignment assigned = manager->items().first().alignment;
        assigned.view = ReferenceImageView::Top;
        assigned.x = 0.0;
        assigned.y = 0.0;
        assigned.pixelsPerMeter = 100.0;
        assigned.rotation = 0.0;
        assigned.visible = true;
        manager->editAlignment(assignedId, assigned);
        manager->fitAlignment(assignedId);
        for (int viewIndex = 0; viewIndex < 6; ++viewIndex) {
            assigned = manager->items().first().alignment;
            assigned.view = visualViews[viewIndex];
            manager->editAlignment(assignedId, assigned);
            switch (viewIndex) {
            case 0: window.getViewer()->viewFront(); break;
            case 1: window.getViewer()->viewBack(); break;
            case 2: window.getViewer()->viewLeft(); break;
            case 3: window.getViewer()->viewRight(); break;
            case 4: window.getViewer()->viewTop(); break;
            case 5: window.getViewer()->viewBottom(); break;
            }
            QApplication::processEvents();
            const QString screenshotName = smokeOutputPath(QStringLiteral("assigned-view-%1.png")).arg(visualNames[viewIndex]);
            const bool screenshotOk = window.getViewer()->makeScreenshot(screenshotName, true, 400, 300);
            if (!screenshotOk || !quadrantsMatch(screenshotName, false)) {
                qCritical() << "assigned-view change assertion failed" << visualNames[viewIndex];
                result = 19;
                application.exit(result);
                return;
            }
        }

        auto* dock = window.findChild<QDockWidget*>(QStringLiteral("referenceImagesDockWidget"));
        if (!dock) {
            qCritical() << "background images dock not found";
            result = 20;
            application.exit(result);
            return;
        }
        dock->hide();
        QMimeData mimeData;
        QList<QUrl> droppedUrls;
        droppedUrls.append(QUrl::fromLocalFile(fileName));
        mimeData.setUrls(droppedUrls);
        QDragEnterEvent dragEnter(QPoint(10, 10), Qt::CopyAction, &mimeData,
                                  Qt::LeftButton, Qt::NoModifier);
        QApplication::sendEvent(&window, &dragEnter);
        if (!dragEnter.isAccepted()) {
            qCritical() << "image drag was not accepted";
            result = 20;
            application.exit(result);
            return;
        }
        const int imagesBeforeDrop = manager->items().size();
        QDropEvent drop(QPointF(10, 10), Qt::CopyAction, &mimeData,
                        Qt::LeftButton, Qt::NoModifier);
        QApplication::sendEvent(&window, &drop);
        if (!drop.isAccepted() || manager->items().size() != imagesBeforeDrop + 1 || !dock->isVisible()) {
            qCritical() << "image drop did not import and show the background images dock";
            result = 20;
            application.exit(result);
            return;
        }

        qInfo() << "Reference image manager smoke test passed";
        application.exit(0);
    });
    return application.exec();
}
