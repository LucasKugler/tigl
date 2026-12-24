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
#include "ReferenceImageOwner.h"
#include "TIGLCreatorInputoutput.h"

#include <QApplication>
#include <QFile>
#include <QImage>
#include <QSettings>
#include <QTemporaryDir>
#include <QUndoStack>
#include <QTimer>
#include <QDebug>

#include <AIS_Shape.hxx>
#include <AIS_Point.hxx>
#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <TopExp_Explorer.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <Aspect_Window.hxx>
#include <Graphic3d_DisplayPriority.hxx>
#include <Graphic3d_ZLayerId.hxx>
#include <Quantity_Color.hxx>
#include <gp_Trsf.hxx>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{
void require(bool condition, const char* message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

int faceCount(const QString& fileName)
{
    TopoDS_Shape shape;
    BRep_Builder builder;
    require(BRepTools::Read(shape, fileName.toLocal8Bit().constData(), builder), "could not read exported BREP");
    int count = 0;
    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next()) {
        ++count;
    }
    return count;
}

bool hasDisplayedReference(const Handle(AIS_InteractiveContext)& context)
{
    AIS_ListOfInteractive objects;
    context->DisplayedObjects(objects);
    AIS_ListIteratorOfListOfInteractive iterator;
    for (iterator.Initialize(objects); iterator.More(); iterator.Next()) {
        if (isReferenceImageObject(iterator.Value()) && context->IsDisplayed(iterator.Value())) {
            return true;
        }
    }
    return false;
}

bool hasTopOsdHandle(const Handle(AIS_InteractiveContext)& context)
{
    AIS_ListOfInteractive objects;
    context->DisplayedObjects(objects);
    AIS_ListIteratorOfListOfInteractive iterator;
    for (iterator.Initialize(objects); iterator.More(); iterator.Next()) {
        if (isReferenceImageObject(iterator.Value()) &&
            !Handle(AIS_Point)::DownCast(iterator.Value()).IsNull() &&
            context->GetZLayer(iterator.Value()) == Graphic3d_ZLayerId_TopOSD) {
            return true;
        }
    }
    return false;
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

QPointF imageCenterScreen(const Handle(V3d_View)& view, const ReferenceImageAlignment& alignment)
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
    const gp_Pnt center(alignment.x * right.X() + alignment.y * up.X(),
                        alignment.x * right.Y() + alignment.y * up.Y(),
                        alignment.x * right.Z() + alignment.y * up.Z());
    Standard_Integer x = 0;
    Standard_Integer y = 0;
    view->Convert(center.X(), center.Y(), center.Z(), x, y);
    return QPointF(x, y);
}

double averageRedX(const QString& fileName)
{
    const QImage image(fileName);
    double sum = 0.0;
    int count = 0;
    for (int y = 0; y < image.height(); ++y) {
        for (int x = 0; x < image.width(); ++x) {
            const QColor color = image.pixelColor(x, y);
            if (color.red() > 200 && color.green() < 50 && color.blue() < 50) {
                sum += x;
                ++count;
            }
        }
    }
    require(count > 0, "no red pixels in positive-X screenshot");
    return sum / count;
}

int countRedPixels(const QString& fileName)
{
    const QImage image(fileName);
    require(!image.isNull(), "could not read occlusion screenshot");
    int count = 0;
    for (int y = 0; y < image.height(); ++y) {
        for (int x = 0; x < image.width(); ++x) {
            const QColor pixel = image.pixelColor(x, y);
            if (pixel.red() > 180 && pixel.green() < 100 && pixel.blue() < 100) {
                ++count;
            }
        }
    }
    return count;
}

QColor averageCenterColor(const QString& fileName)
{
    const QImage image(fileName);
    require(!image.isNull(), "could not read occlusion screenshot");
    const int x0 = image.width() * 45 / 100;
    const int x1 = image.width() * 55 / 100;
    const int y0 = image.height() * 35 / 100;
    const int y1 = image.height() * 45 / 100;
    double red = 0.0;
    double green = 0.0;
    double blue = 0.0;
    int count = 0;
    for (int y = y0; y < y1; ++y) {
        for (int x = x0; x < x1; ++x) {
            const QColor pixel = image.pixelColor(x, y);
            red += pixel.red();
            green += pixel.green();
            blue += pixel.blue();
            ++count;
        }
    }
    require(count > 0, "empty center region in occlusion screenshot");
    return QColor(static_cast<int>(red / count), static_cast<int>(green / count),
                  static_cast<int>(blue / count));
}

int redDominance(const QColor& color)
{
    return color.red() - (color.green() + color.blue()) / 2;
}

Handle(AIS_InteractiveObject) firstReference(const Handle(AIS_InteractiveContext)& context)
{
    AIS_ListOfInteractive objects;
    context->DisplayedObjects(objects);
    AIS_ListIteratorOfListOfInteractive iterator;
    for (iterator.Initialize(objects); iterator.More(); iterator.Next()) {
        if (isReferenceImageObject(iterator.Value())) {
            return iterator.Value();
        }
    }
    return Handle(AIS_InteractiveObject)();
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
    QTimer::singleShot(20000, &application, [&]() { application.exit(20); });
    QTimer::singleShot(2000, &application, [&]() {
        try {
            auto* manager = window.findChild<ReferenceImageManager*>();
            auto* undo = window.findChild<QUndoStack*>();
            require(manager && undo && window.getViewer() && window.getScene(), "missing creator objects");
            QObject::disconnect(manager, &ReferenceImageManager::errorOccurred, nullptr, nullptr);
            QObject::connect(manager, &ReferenceImageManager::errorOccurred,
                             [&](const QString& message) { qCritical() << "manager error:" << message; });

            const QString referencePath = smokeOutputPath(QStringLiteral("model-reference.png"));
            const QString secondPath = smokeOutputPath(QStringLiteral("model-reference-green.png"));
            const QString invalidPath = smokeOutputPath(QStringLiteral("model-invalid.txt"));
            QImage reference(64, 32, QImage::Format_RGBA8888);
            reference.fill(QColor(255, 0, 0));
            require(reference.save(referencePath), "could not write reference image");
            QImage green(64, 32, QImage::Format_RGBA8888);
            green.fill(QColor(0, 255, 0));
            require(green.save(secondPath), "could not write second image");
            QFile invalid(invalidPath);
            require(invalid.open(QFile::WriteOnly), "could not write invalid input");
            invalid.write("not an image");
            invalid.close();

            auto context = window.getScene()->getContext();
            Handle(AIS_Shape) model = new AIS_Shape(BRepPrimAPI_MakeBox(1.0, 2.0, 3.0).Shape());
            context->Display(model, Standard_False);
            context->SetDisplayMode(model, AIS_Shaded, Standard_False);
            window.getViewer()->viewFront();
            window.getViewer()->fitAll();
            const double modelScale = window.getViewer()->getView()->Scale();

            const int undoCountBeforeFirstAdd = undo->count();
            const quint64 first = manager->addImage(referencePath);
            require(first != 0 && undo->count() == undoCountBeforeFirstAdd + 1,
                    "first image add or initial-fit undo command failed");
            ReferenceImageAlignment alignment = manager->items().first().alignment;
            double initialViewportWidth = 0.0;
            double initialViewportHeight = 0.0;
            viewportWorldSize(window.getViewer()->getView(), initialViewportWidth, initialViewportHeight);
            const double expectedInitialPixelsPerMeter = std::max(
                64.0 / (0.8 * initialViewportWidth), 32.0 / (0.8 * initialViewportHeight));
            require(std::abs(alignment.pixelsPerMeter - expectedInitialPixelsPerMeter) < 1e-6,
                    "new image was not automatically fitted to the standard view");
            const Handle(AIS_Shape) initialShape = Handle(AIS_Shape)::DownCast(firstReference(context));
            require(!initialShape.IsNull(), "initial reference shape was not created");
            Bnd_Box initialBounds;
            BRepBndLib::Add(initialShape->Shape(), initialBounds);
            Standard_Real xmin = 0.0;
            Standard_Real ymin = 0.0;
            Standard_Real zmin = 0.0;
            Standard_Real xmax = 0.0;
            Standard_Real ymax = 0.0;
            Standard_Real zmax = 0.0;
            initialBounds.Get(xmin, ymin, zmin, xmax, ymax, zmax);
            const double initialWidth = std::max(std::abs(xmax - xmin), std::abs(ymax - ymin));
            const double initialHeight = std::abs(zmax - zmin);
            require(std::abs(initialWidth - 64.0 / alignment.pixelsPerMeter) < 1e-5 &&
                    std::abs(initialHeight - 32.0 / alignment.pixelsPerMeter) < 1e-5,
                    "image geometry does not use pixel dimensions divided by pixels per meter");
            alignment.view = ReferenceImageView::Front;
            alignment.pixelsPerMeter = 0.001;
            manager->editAlignment(first, alignment);

            // The reference must stay behind the model on either side of its plane.
            model->SetColor(Quantity_Color(0.0, 0.0, 1.0, Quantity_TOC_RGB));
            for (int side = 0; side < 2; ++side) {
                gp_Trsf placement;
                placement.SetTranslation(gp_Vec(side == 0 ? -10.0 : 10.0, 0.0, 0.0));
                model->SetLocalTransformation(placement);
                context->Redisplay(model, Standard_False, Standard_True);
                const QString path = smokeOutputPath(QStringLiteral("model-occlusion-%1.png")).arg(side);
                require(window.getViewer()->makeScreenshot(path, true, 400, 300),
                        "could not capture model occlusion");
                const QColor center = averageCenterColor(path);
                require(center.green() > 60 || center.blue() > 60,
                        "model did not occlude the reference image");
                require(countRedPixels(path) > 50,
                        "reference image is missing beside the model");
            }
            gp_Trsf identity;
            model->SetLocalTransformation(identity);
            context->Redisplay(model, Standard_False, Standard_True);
            const QString opaquePath = smokeOutputPath(QStringLiteral("model-opaque.png"));
            require(window.getViewer()->makeScreenshot(opaquePath, true, 400, 300),
                    "could not capture opaque model");
            const QColor opaqueCenter = averageCenterColor(opaquePath);
            context->SetTransparency(model, 0.5, Standard_False);
            context->Redisplay(model, Standard_False, Standard_True);
            const QString transparentPath = smokeOutputPath(QStringLiteral("model-transparent.png"));
            require(window.getViewer()->makeScreenshot(transparentPath, true, 400, 300),
                    "could not capture transparent model");
            const QColor transparentCenter = averageCenterColor(transparentPath);
            require(transparentCenter.red() > 120 &&
                    redDominance(transparentCenter) > redDominance(opaqueCenter) + 20,
                    "model transparency did not reveal the reference image");
            context->SetTransparency(model, 0.0, Standard_False);
            model->UnsetColor();
            context->Redisplay(model, Standard_False, Standard_True);

            manager->setTransformMode(true);
            require(hasTopOsdHandle(context), "transform handle is not in the TopOSD overlay layer");
            window.getViewer()->fitAll();
            require(std::abs(window.getViewer()->getView()->Scale() - modelScale) < 1e-6,
                    "reference plane or handles changed model fit");
            require(hasDisplayedReference(context), "reference was removed by fit");
            manager->setTransformMode(false);

            context->ClearSelected(Standard_False);
            TIGLCreatorInputOutput writer;
            const QString exportedPath = smokeOutputPath(QStringLiteral("model-only.brep"));
            require(writer.exportModel(exportedPath, TIGLCreatorInputOutput::FormatBREP, context),
                    "model export failed");
            require(faceCount(exportedPath) == 6, "reference plane leaked into no-selection export");

            const Handle(AIS_InteractiveObject) referenceObject = firstReference(context);
            require(!referenceObject.IsNull(), "reference object not found");
            require(referenceObject->HasDisplayMode() && referenceObject->DisplayMode() == 3,
                    "reference object does not own texture display mode 3");
            require(context->IsDisplayed(referenceObject, 3), "texture mode-3 presentation is not displayed");
            require(context->DisplayPriority(referenceObject) == Graphic3d_DisplayPriority_Bottom,
                    "mode-3 presentation does not have bottom priority");
            require(context->GetZLayer(referenceObject) == Graphic3d_ZLayerId_BotOSD,
                    "reference image is not in the BotOSD background layer");
            context->ClearSelected(Standard_False);
            context->Display(referenceObject, 3, 0, Standard_False);
            context->SetSelected(referenceObject, Standard_False);
            require(context->IsSelected(referenceObject), "forced reference selection was not applied");
            require(writer.exportModel(exportedPath, TIGLCreatorInputOutput::FormatBREP, context),
                    "reference-only selection export failed");
            require(faceCount(exportedPath) == 6, "reference-only selection suppressed model export");
            context->Display(referenceObject, 3, -1, Standard_False);
            window.getScene()->selectAll();
            for (context->InitSelected(); context->MoreSelected(); context->NextSelected()) {
                require(!isReferenceImageObject(context->SelectedInteractive()),
                        "selectAll selected a reference object");
            }
            window.getScene()->eraseSelected();
            require(hasDisplayedReference(context), "eraseSelected removed reference object");
            window.getScene()->deleteAllObjects();
            require(hasDisplayedReference(context), "deleteAllObjects removed reference object");

            undo->clear();
            const quint64 second = manager->addImage(secondPath);
            const quint64 third = manager->addImage(referencePath);
            require(second != 0 && third != 0 && manager->items().size() == 3, "could not create three images");
            manager->selectImage(second);
            manager->removeImage(second);
            undo->undo();
            const QList<ReferenceImageManager::Item> restored = manager->items();
            require(restored.size() == 3 && restored[0].id == first && restored[1].id == second && restored[2].id == third,
                    "remove/undo did not restore order");
            require(manager->selectedImage() == second, "remove/undo did not restore selection");

            require(undo->canRedo(), "expected redo state before invalid add");
            require(manager->addImage(invalidPath) == 0, "invalid image was added");
            require(undo->canRedo(), "failed add cleared redo");

            window.getViewer()->viewFront();
            alignment = manager->items().first().alignment;
            alignment.view = ReferenceImageView::Front;
            alignment.x = 3.0;
            alignment.y = 4.0;
            alignment.pixelsPerMeter = 2.0;
            alignment.rotation = 0.0;
            manager->editAlignment(first, alignment);
            window.getViewer()->getView()->SetUp(0.0, 1.0, 0.0);
            manager->updateFromView();
            manager->fitAlignment(first);
            const ReferenceImageAlignment afterTwist = manager->items().first().alignment;
            require(afterTwist.x == alignment.x && afterTwist.y == alignment.y && afterTwist.pixelsPerMeter == alignment.pixelsPerMeter,
                    "twisted camera was treated as standard");
            window.getViewer()->viewFront();

            alignment = manager->items().first().alignment;
            alignment.view = ReferenceImageView::Front;
            alignment.rotation = 90.0;
            alignment.pixelsPerMeter = 100.0;
            manager->editAlignment(first, alignment);
            manager->fitAlignment(first);
            const double rotatedPixelsPerMeter = manager->items().first().alignment.pixelsPerMeter;
            double viewportWidth = 0.0;
            double viewportHeight = 0.0;
            viewportWorldSize(window.getViewer()->getView(), viewportWidth, viewportHeight);
            const double expected = std::max(32.0 / (0.8 * viewportWidth),
                                             64.0 / (0.8 * viewportHeight));
            require(std::abs(rotatedPixelsPerMeter - expected) < 1e-6,
                    "rotated/DPR-aware fit is incorrect");

            // Two coplanar images: the later (green) image must win picking and rendering.
            window.getViewer()->viewFront();
            QList<ReferenceImageManager::Item> overlapItems = manager->items();
            ReferenceImageAlignment shared = overlapItems[0].alignment;
            shared.view = ReferenceImageView::Front;
            shared.x = 0.0;
            shared.y = 0.0;
            shared.rotation = 0.0;
            shared.pixelsPerMeter = 1.0;
            shared.visible = true;
            manager->editAlignment(first, shared);
            manager->editAlignment(second, shared);
            ReferenceImageAlignment hidden = overlapItems[2].alignment;
            hidden.visible = false;
            manager->editAlignment(third, hidden);
            manager->fitAlignment(first);
            shared = manager->items()[0].alignment;
            manager->editAlignment(second, shared);
            manager->setTransformMode(true);
            const QPoint center = imageCenterScreen(window.getViewer()->getView(), shared).toPoint();
            require(manager->handleMousePress(center), "overlap pick was not consumed");
            require(manager->selectedImage() == second, "picking did not follow topmost order");
            manager->handleMouseRelease(center);
            manager->setTransformMode(false);
            const QString stackingPath = smokeOutputPath(QStringLiteral("reference-stacking.png"));
            require(window.getViewer()->makeScreenshot(stackingPath, true, 400, 300),
                    "could not capture overlap");
            const QImage stacking(stackingPath);
            int greenPixels = 0;
            int redPixels = 0;
            for (int y = stacking.height() / 4; y < 3 * stacking.height() / 4; ++y) {
                for (int x = stacking.width() / 4; x < 3 * stacking.width() / 4; ++x) {
                    const QColor color = stacking.pixelColor(x, y);
                    if (color.green() > 200 && color.red() < 50 && color.blue() < 50) {
                        ++greenPixels;
                    }
                    if (color.red() > 200 && color.green() < 50 && color.blue() < 50) {
                        ++redPixels;
                    }
                }
            }
            require(greenPixels > redPixels, "rendering did not follow topmost order");

            // Positive logical X must move the rendered image towards screen right.
            ReferenceImageAlignment hiddenSecond = manager->items()[1].alignment;
            hiddenSecond.visible = false;
            manager->editAlignment(second, hiddenSecond);
            ReferenceImageAlignment positive = manager->items()[0].alignment;
            positive.view = ReferenceImageView::Front;
            positive.x = 0.0;
            positive.y = 0.0;
            positive.rotation = 0.0;
            positive.visible = true;
            manager->editAlignment(first, positive);
            manager->fitAlignment(first);
            const QString positiveZeroPath = smokeOutputPath(QStringLiteral("positive-x-zero.png"));
            require(window.getViewer()->makeScreenshot(positiveZeroPath, true, 400, 300),
                    "could not capture zero-X image");
            positive = manager->items()[0].alignment;
            positive.x += 64.0 / positive.pixelsPerMeter * 0.25;
            manager->editAlignment(first, positive);
            const QString positiveTwentyPath = smokeOutputPath(QStringLiteral("positive-x-twenty.png"));
            require(window.getViewer()->makeScreenshot(positiveTwentyPath, true, 400, 300),
                    "could not capture positive-X image");
            require(averageRedX(positiveTwentyPath) > averageRedX(positiveZeroPath) + 1.0,
                    "positive X did not move image towards screen right");

            // Global display-mode changes must preserve explicit model overrides
            // and update the default inherited by subsequently created objects.
            Handle(AIS_Shape) explicitMode = new AIS_Shape(BRepPrimAPI_MakeBox(1.0, 1.0, 1.0).Shape());
            context->Display(explicitMode, Standard_False);
            context->SetDisplayMode(explicitMode, AIS_WireFrame, Standard_False);
            context->Erase(referenceObject, Standard_False);
            setModelDisplayMode(context, AIS_Shaded, Standard_False);
            require(!context->IsDisplayed(referenceObject),
                    "global display-mode call made an erased reference visible");
            require(context->DisplayPriority(referenceObject) == Graphic3d_DisplayPriority_Bottom,
                    "global display-mode call changed mode-3 priority");
            require(context->GetZLayer(referenceObject) == Graphic3d_ZLayerId_BotOSD,
                    "global display-mode call changed the background layer");
            context->Display(referenceObject, 3, -1, Standard_False);
            require(explicitMode->HasDisplayMode() && explicitMode->DisplayMode() == AIS_WireFrame,
                    "global display-mode call overwrote an explicit model mode");
            require(context->DisplayMode() == AIS_Shaded,
                    "global display-mode call did not update the context default");
            Handle(AIS_Shape) futureModel = new AIS_Shape(BRepPrimAPI_MakeBox(1.0, 1.0, 1.0).Shape());
            context->Display(futureModel, Standard_False);
            require(!futureModel->HasDisplayMode() && context->IsDisplayed(futureModel, AIS_Shaded),
                    "new model object did not inherit the global default mode");
            require(referenceObject->DisplayMode() == 3,
                    "global display-mode call changed reference mode");
            context->Remove(explicitMode, Standard_False);
            context->Remove(futureModel, Standard_False);

            qInfo() << "Reference image model regression passed";
            application.exit(0);
        }
        catch (const std::exception& error) {
            qCritical() << "REGRESSION FAILURE:" << error.what();
            application.exit(1);
        }
    });
    return application.exec();
}
