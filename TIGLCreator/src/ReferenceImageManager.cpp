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

#include "ReferenceImageManager.h"
#include "ReferenceImageOwner.h"

#include "TIGLCreatorContext.h"
#include "TIGLCreatorWidget.h"

#include <QFile>
#include <QImage>
#include <QPolygonF>
#include <QSettings>
#include <QUndoCommand>
#include <QVector2D>
#include <QtMath>

#include <AIS_InteractiveContext.hxx>
#include <Aspect_Window.hxx>
#include <AIS_Point.hxx>
#include <AIS_TexturedShape.hxx>
#include <Aspect_TypeOfMarker.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <Geom_CartesianPoint.hxx>
#include <Graphic3d_AspectFillArea3d.hxx>
#include <Graphic3d_ZLayerId.hxx>
#include <Image_PixMap.hxx>
#include <Prs3d_Drawer.hxx>
#include <Prs3d_PointAspect.hxx>
#include <Prs3d_ShadingAspect.hxx>
#include <gp.hxx>
#include <gp_Ax3.hxx>
#include <gp_Pln.hxx>
#include <gp_Vec.hxx>
#include <Precision.hxx>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
const double MinimumPixelsPerMeter = 0.001;
const double MaximumPixelsPerMeter = 1000000.0;
const double HandlePickRadius = 12.0;

struct ReferenceImageRecord
{
    quint64 id{0};
    QString fileName;
    QByteArray bytes;
    QImage image;
    QString hash;
    ReferenceImageAlignment alignment;
    bool active{true};
    bool geometryDirty{true};
    bool hasRenderedBasis{false};
    ReferenceImageView renderedView{ReferenceImageView::Front};
    gp_Vec renderedRight;
    gp_Vec renderedUp;
    gp_Vec renderedNormal;
    Handle(AIS_TexturedShape) shape;
    Handle(ReferenceImageOwner) owner;
    QVector<Handle(AIS_Point)> handles;
};

bool nearlyEqual(double a, double b, double tolerance = 1.0e-7)
{
    return std::abs(a - b) <= tolerance;
}

bool alignmentEquals(const ReferenceImageAlignment& a, const ReferenceImageAlignment& b)
{
    return a.view == b.view && a.x == b.x && a.y == b.y &&
           a.pixelsPerMeter == b.pixelsPerMeter && a.rotation == b.rotation && a.visible == b.visible;
}

bool sameVector(const gp_Vec& a, const gp_Vec& b)
{
    return nearlyEqual(a.Dot(b), 1.0, 1.0e-6);
}

gp_Vec scaledVector(const gp_Vec& vector, double factor)
{
    return gp_Vec(vector.X() * factor, vector.Y() * factor, vector.Z() * factor);
}

gp_Vec sumVectors(const gp_Vec& a, const gp_Vec& b)
{
    return gp_Vec(a.X() + b.X(), a.Y() + b.Y(), a.Z() + b.Z());
}

gp_Pnt pointFromVector(const gp_Vec& vector)
{
    return gp_Pnt(vector.X(), vector.Y(), vector.Z());
}

bool viewBasis(const Handle(V3d_View)& view, gp_Vec& right, gp_Vec& up, gp_Vec& normal)
{
    if (view.IsNull()) {
        return false;
    }

    Standard_Real px = 0.0;
    Standard_Real py = 0.0;
    Standard_Real pz = 0.0;
    Standard_Real ux = 0.0;
    Standard_Real uy = 0.0;
    Standard_Real uz = 0.0;
    view->Proj(px, py, pz);
    view->Up(ux, uy, uz);

    // In a mapped V3d_View, Camera::Direction() is the opposite of Proj().
    // Proj() therefore points from the scene towards the eye and is the
    // correct front-face normal for the reference plane.
    normal = gp_Vec(px, py, pz);
    up = gp_Vec(ux, uy, uz);
    if (normal.Magnitude() < Precision::Confusion() || up.Magnitude() < Precision::Confusion()) {
        return false;
    }
    normal.Normalize();
    up.Normalize();
    right = up.Crossed(normal);
    if (right.Magnitude() < Precision::Confusion()) {
        return false;
    }
    right.Normalize();
    // Re-orthogonalize up to suppress small numerical errors from view rotations.
    up = normal.Crossed(right);
    up.Normalize();
    return true;
}

void imageAxes(const ReferenceImageRecord& record,
               const gp_Vec& right,
               const gp_Vec& up,
               const gp_Vec& normal,
               gp_Vec& xAxis,
               gp_Vec& yAxis)
{
    const double angle = qDegreesToRadians(record.alignment.rotation);
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    xAxis = sumVectors(scaledVector(right, c), scaledVector(up, s));
    yAxis = normal.Crossed(xAxis);
    yAxis.Normalize();
}

gp_Pnt imageCenter(const ReferenceImageRecord& record,
                   const gp_Vec& right,
                   const gp_Vec& up)
{
    return pointFromVector(sumVectors(scaledVector(right, record.alignment.x),
                                      scaledVector(up, record.alignment.y)));
}

void imageDimensions(const ReferenceImageRecord& record, double& width, double& height)
{
    const double imageWidth = record.image.width() > 0 ? record.image.width() : 1;
    const double imageHeight = record.image.height() > 0 ? record.image.height() : 1;
    width = imageWidth / record.alignment.pixelsPerMeter;
    height = imageHeight / record.alignment.pixelsPerMeter;
}

gp_Pnt imageCorner(const ReferenceImageRecord& record,
                   const gp_Vec& right,
                   const gp_Vec& up,
                   const gp_Vec& normal,
                   int corner)
{
    gp_Vec xAxis;
    gp_Vec yAxis;
    imageAxes(record, right, up, normal, xAxis, yAxis);
    double width = 0.0;
    double height = 0.0;
    imageDimensions(record, width, height);
    const double sx = (corner == 0 || corner == 3) ? -0.5 : 0.5;
    const double sy = (corner < 2) ? 0.5 : -0.5;
    const gp_Vec offset = sumVectors(scaledVector(xAxis, sx * width),
                                     scaledVector(yAxis, sy * height));
    return imageCenter(record, right, up).Translated(offset);
}

QPolygonF imageScreenPolygon(const Handle(V3d_View)& view, const ReferenceImageRecord& record)
{
    QPolygonF polygon;
    gp_Vec right;
    gp_Vec up;
    gp_Vec normal;
    if (!viewBasis(view, right, up, normal)) {
        return polygon;
    }
    for (int corner = 0; corner < 4; ++corner) {
        const gp_Pnt point = imageCorner(record, right, up, normal, corner);
        Standard_Integer x = 0;
        Standard_Integer y = 0;
        view->Convert(point.X(), point.Y(), point.Z(), x, y);
        polygon << QPointF(x, y);
    }
    return polygon;
}

QPointF screenPoint(const Handle(V3d_View)& view, const gp_Pnt& point)
{
    Standard_Integer x = 0;
    Standard_Integer y = 0;
    if (!view.IsNull()) {
        view->Convert(point.X(), point.Y(), point.Z(), x, y);
    }
    return QPointF(x, y);
}

Handle(Image_PixMap) pixmapFromImage(QImage image)
{
    image = image.convertToFormat(QImage::Format_RGBA8888);
    if (image.isNull()) {
        return Handle(Image_PixMap)();
    }
    // OCCT texture pixmaps use bottom-up row order.
    image = image.mirrored();
    Handle(Image_PixMap) wrapper = new Image_PixMap;
    if (!wrapper->InitWrapper(Image_Format_RGBA,
                              reinterpret_cast<Standard_Byte*>(image.bits()),
                              image.width(), image.height(), image.bytesPerLine())) {
        return Handle(Image_PixMap)();
    }
    Handle(Image_PixMap) result = new Image_PixMap;
    if (!result->InitCopy(*wrapper)) {
        return Handle(Image_PixMap)();
    }
    return result;
}

} // namespace

class ReferenceImageManagerPrivate
{
public:
    ReferenceImageManagerPrivate(TIGLCreatorWidget* widget,
                                 TIGLCreatorContext* context,
                                 QUndoStack* undoStack,
                                 ReferenceImageManager* manager)
        : widget(widget)
        , context(context)
        , aisContext(context ? context->getContext() : Handle(AIS_InteractiveContext)())
        , undoStack(undoStack)
        , manager(manager)
        , cache(new QSettings(QStringLiteral("DLR SC-HPC"), QStringLiteral("TiGLCreator"), manager))
        , alignmentCache(cache)
    {
    }

    ~ReferenceImageManagerPrivate()
    {
        for (auto it = records.begin(); it != records.end(); ++it) {
            if (!it->shape.IsNull() && !aisContext.IsNull()) {
                aisContext->Remove(it->shape, Standard_False);
            }
            for (const Handle(AIS_Point)& handle : it->handles) {
                if (!handle.IsNull() && !aisContext.IsNull()) {
                    aisContext->Remove(handle, Standard_False);
                }
            }
        }
    }

    TIGLCreatorWidget* widget;
    TIGLCreatorContext* context;
    Handle(AIS_InteractiveContext) aisContext;
    QUndoStack* undoStack;
    ReferenceImageManager* manager;
    Handle(V3d_View) view;
    QSettings* cache;
    ReferenceImageAlignmentCache alignmentCache;
    QHash<quint64, ReferenceImageRecord> records;
    QList<quint64> order;
    quint64 nextId{1};
    quint64 selectedId{0};
    bool hasStandardView{false};
    ReferenceImageView standardView{ReferenceImageView::Front};
    bool transformMode{false};
    int suspended{0};
    bool gestureActive{false};
    quint64 gestureId{0};
    int gestureCorner{-1};
    QPoint gestureStart;
    ReferenceImageAlignment gestureOriginal;
    bool gestureChanged{false};
};

// Undo commands deliberately operate on manager state, not on rendering handles.
class ReferenceImageAddCommand : public QUndoCommand
{
public:
    ReferenceImageAddCommand(ReferenceImageManager* manager,
                             quint64 id,
                             const ReferenceImageAlignment& initialAlignment,
                             bool fitInitialAlignment)
        : myManager(manager)
        , myId(id)
        , myInitialAlignment(initialAlignment)
        , myFitInitialAlignment(fitInitialAlignment)
    {
        setText(QObject::tr("Add reference image"));
    }

    void redo() override
    {
        myManager->setImageActiveDirect(myId, true);
        if (myFitInitialAlignment) {
            myManager->applyAlignmentDirect(myId, myInitialAlignment, true);
        }
    }
    void undo() override { myManager->setImageActiveDirect(myId, false); }

private:
    ReferenceImageManager* myManager;
    quint64 myId;
    ReferenceImageAlignment myInitialAlignment;
    bool myFitInitialAlignment;
};

class ReferenceImageRemoveCommand : public QUndoCommand
{
public:
    ReferenceImageRemoveCommand(ReferenceImageManager* manager, quint64 id)
        : myManager(manager)
        , myId(id)
        , myOrderIndex(manager->d->order.indexOf(id))
        , myPreviousSelection(manager->d->selectedId)
    {
        setText(QObject::tr("Remove reference image"));
    }

    void redo() override { myManager->setImageActiveDirect(myId, false); }
    void undo() override { myManager->restoreImageDirect(myId, myOrderIndex, myPreviousSelection); }

private:
    ReferenceImageManager* myManager;
    quint64 myId;
    int myOrderIndex;
    quint64 myPreviousSelection;
};

class ReferenceImageAlignmentCommand : public QUndoCommand
{
public:
    ReferenceImageAlignmentCommand(ReferenceImageManager* manager,
                                   quint64 id,
                                   const ReferenceImageAlignment& oldAlignment,
                                   const ReferenceImageAlignment& newAlignment)
        : myManager(manager), myId(id), myOld(oldAlignment), myNew(newAlignment)
    {
        setText(QObject::tr("Edit reference image alignment"));
    }

    void redo() override { myManager->applyAlignmentDirect(myId, myNew, true); }
    void undo() override { myManager->applyAlignmentDirect(myId, myOld, true); }

private:
    ReferenceImageManager* myManager;
    quint64 myId;
    ReferenceImageAlignment myOld;
    ReferenceImageAlignment myNew;
};

ReferenceImageManager::ReferenceImageManager(TIGLCreatorWidget* widget,
                                             TIGLCreatorContext* context,
                                             QUndoStack* undoStack,
                                             QObject* parent)
    : QObject(parent)
    , d(new ReferenceImageManagerPrivate(widget, context, undoStack, this))
{
}

ReferenceImageManager::~ReferenceImageManager()
{
    delete d;
}

ReferenceImageSuspension::ReferenceImageSuspension(ReferenceImageManager* manager)
    : myManager(manager)
{
    if (myManager) {
        myManager->suspendReferences();
    }
}

ReferenceImageSuspension::~ReferenceImageSuspension()
{
    if (myManager) {
        myManager->restoreReferences();
    }
}

void ReferenceImageManager::setView(const Handle(V3d_View)& view)
{
    d->view = view;
    d->hasStandardView = false;
    updateFromView();
}

bool ReferenceImageManager::currentStandardView(ReferenceImageView& view) const
{
    if (!d->view.IsNull() && d->hasStandardView) {
        view = d->standardView;
        return true;
    }
    return false;
}

void ReferenceImageManager::setStandardView(ReferenceImageView view)
{
    d->hasStandardView = true;
    d->standardView = view;
    refreshImages();
    refreshHandles();
}

void ReferenceImageManager::clearStandardView()
{
    d->hasStandardView = false;
    refreshImages();
    refreshHandles();
}

void ReferenceImageManager::suspendReferences()
{
    ++d->suspended;
    if (d->aisContext.IsNull()) {
        return;
    }
    for (auto it = d->records.begin(); it != d->records.end(); ++it) {
        ReferenceImageRecord& record = it.value();
        if (!record.shape.IsNull()) {
            d->aisContext->Remove(record.shape, Standard_False);
        }
        for (const Handle(AIS_Point)& handle : record.handles) {
            if (!handle.IsNull()) {
                d->aisContext->Remove(handle, Standard_False);
            }
        }
    }
}

void ReferenceImageManager::restoreReferences()
{
    if (d->suspended <= 0) {
        return;
    }
    --d->suspended;
    if (d->suspended == 0) {
        refreshImages();
        refreshHandles();
        redraw();
    }
}

void ReferenceImageManager::updateFromView()
{
    if (d->view.IsNull() || d->aisContext.IsNull()) {
        return;
    }

    Standard_Real px = 0.0;
    Standard_Real py = 0.0;
    Standard_Real pz = 0.0;
    Standard_Real ux = 0.0;
    Standard_Real uy = 0.0;
    Standard_Real uz = 0.0;
    d->view->Proj(px, py, pz);
    d->view->Up(ux, uy, uz);
    gp_Vec projection(px, py, pz);
    gp_Vec up(ux, uy, uz);
    if (projection.Magnitude() < Precision::Confusion() || up.Magnitude() < Precision::Confusion()) {
        d->hasStandardView = false;
        refreshImages();
        return;
    }
    projection.Normalize();
    up.Normalize();

    if (d->hasStandardView) {
        // The widget invalidates this state on every free-camera mutation. Check
        // both projection and up as a second guard for direct V3d_View users.
        gp_Vec expectedProjection;
        gp_Vec expectedUp;
        switch (d->standardView) {
        case ReferenceImageView::Front:
            expectedProjection = gp_Vec(-1, 0, 0); expectedUp = gp_Vec(0, 0, 1); break;
        case ReferenceImageView::Back:
            expectedProjection = gp_Vec(1, 0, 0); expectedUp = gp_Vec(0, 0, 1); break;
        case ReferenceImageView::Left:
            expectedProjection = gp_Vec(0, -1, 0); expectedUp = gp_Vec(0, 0, 1); break;
        case ReferenceImageView::Right:
            expectedProjection = gp_Vec(0, 1, 0); expectedUp = gp_Vec(0, 0, 1); break;
        case ReferenceImageView::Top:
            expectedProjection = gp_Vec(0, 0, 1); expectedUp = gp_Vec(0, 1, 0); break;
        case ReferenceImageView::Bottom:
            expectedProjection = gp_Vec(0, 0, -1); expectedUp = gp_Vec(0, -1, 0); break;
        }
        if (!sameVector(projection, expectedProjection) || !sameVector(up, expectedUp)) {
            d->hasStandardView = false;
        }
        refreshImages();
        return;
    }

    // This also covers camera changes made directly through V3d_View. Both
    // projection and up are checked so a twisted standard projection is custom.
    struct ExpectedView
    {
        ReferenceImageView view;
        gp_Vec projection;
        gp_Vec up;
    };
    const ExpectedView expected[] = {
        {ReferenceImageView::Front, gp_Vec(-1, 0, 0), gp_Vec(0, 0, 1)},
        {ReferenceImageView::Back, gp_Vec(1, 0, 0), gp_Vec(0, 0, 1)},
        {ReferenceImageView::Left, gp_Vec(0, -1, 0), gp_Vec(0, 0, 1)},
        {ReferenceImageView::Right, gp_Vec(0, 1, 0), gp_Vec(0, 0, 1)},
        {ReferenceImageView::Top, gp_Vec(0, 0, 1), gp_Vec(0, 1, 0)},
        {ReferenceImageView::Bottom, gp_Vec(0, 0, -1), gp_Vec(0, -1, 0)}
    };
    for (const ExpectedView& candidate : expected) {
        if (sameVector(projection, candidate.projection) && sameVector(up, candidate.up)) {
            d->hasStandardView = true;
            d->standardView = candidate.view;
            break;
        }
    }
    refreshImages();
}

QList<ReferenceImageManager::Item> ReferenceImageManager::items() const
{
    QList<Item> result;
    for (quint64 id : d->order) {
        const auto it = d->records.constFind(id);
        if (it != d->records.constEnd() && it->active) {
            Item item;
            item.id = id;
            item.fileName = it->fileName;
            item.alignment = it->alignment;
            result.append(item);
        }
    }
    return result;
}

quint64 ReferenceImageManager::selectedImage() const
{
    return d->selectedId;
}

void ReferenceImageManager::selectImage(quint64 id)
{
    if (id != 0 && (!d->records.contains(id) || !d->records.value(id).active)) {
        return;
    }
    if (d->selectedId != id) {
        d->selectedId = id;
        refreshHandles();
        emit selectionChanged(id);
        redraw();
    }
}

quint64 ReferenceImageManager::addImage(const QString& fileName)
{
    if (fileName.isEmpty() || !d->undoStack) {
        return 0;
    }
    // Complete all file decoding and OCCT setup before committing an undo
    // command. A failed add must not clear the existing redo stack.
    bool loadedFromCache = false;
    const quint64 id = addImageDirect(fileName, &loadedFromCache);
    if (id == 0) {
        return 0;
    }

    // Cached alignments remain authoritative. A genuinely new image is fitted
    // by the Add command itself, so fitting never creates a second undo step.
    ReferenceImageAlignment initialAlignment;
    const bool fitInitialAlignment = !loadedFromCache && fittedAlignment(id, initialAlignment);
    d->undoStack->push(new ReferenceImageAddCommand(this, id, initialAlignment, fitInitialAlignment));
    return id;
}

void ReferenceImageManager::removeImage(quint64 id)
{
    if (id == 0 || !d->records.contains(id) || !d->records.value(id).active || !d->undoStack) {
        return;
    }
    d->undoStack->push(new ReferenceImageRemoveCommand(this, id));
}

quint64 ReferenceImageManager::addImageDirect(const QString& fileName, bool* loadedFromCache)
{
    if (loadedFromCache) {
        *loadedFromCache = false;
    }
    QFile file(fileName);
    if (!file.open(QFile::ReadOnly)) {
        emit errorOccurred(tr("Could not read reference image '%1'.").arg(fileName));
        return 0;
    }
    const QByteArray bytes = file.readAll();
    QImage image = QImage::fromData(bytes);
    if (image.isNull() || image.width() <= 0 || image.height() <= 0) {
        emit errorOccurred(tr("'%1' is not a supported image.").arg(fileName));
        return 0;
    }

    ReferenceImageRecord record;
    record.id = d->nextId++;
    record.fileName = fileName;
    record.bytes = bytes;
    record.image = image;
    record.hash = ReferenceImageAlignmentCache::hashBytes(bytes);
    record.alignment.view = d->hasStandardView ? d->standardView : ReferenceImageView::Front;
    const bool cacheHit = d->alignmentCache.load(record.hash, record.alignment);
    if (loadedFromCache) {
        *loadedFromCache = cacheHit;
    }
    if (!cacheHit) {
        // A cache miss or malformed entry always falls back to default placement.
        record.alignment = ReferenceImageAlignment();
        record.alignment.view = d->hasStandardView ? d->standardView : ReferenceImageView::Front;
    }

    Handle(Image_PixMap) pixmap = pixmapFromImage(record.image);
    if (pixmap.IsNull()) {
        emit errorOccurred(tr("Could not prepare reference image '%1'.").arg(fileName));
        return 0;
    }

    gp_Pln plane(gp::XOY());
    BRepBuilderAPI_MakeFace faceMaker(plane, -0.5, 0.5, -0.5, 0.5);
    record.shape = new AIS_TexturedShape(faceMaker.Shape());
    record.owner = new ReferenceImageOwner;
    record.shape->SetOwner(record.owner);
    record.shape->SetTexturePixMap(pixmap);
    record.shape->SetTextureMapOn();
    record.shape->DisableTextureModulate();
    record.shape->Attributes()->SetupOwnShadingAspect();
#if OCC_VERSION_HEX >= VERSION_HEX_CODE(7,9,0)
    record.shape->Attributes()->ShadingAspect()->Aspect()->SetShadingModel(Graphic3d_TOSM_UNLIT);
#endif
    record.shape->SetDisplayMode(3);
    d->aisContext->SetZLayer(record.shape, Graphic3d_ZLayerId_BotOSD);
    d->aisContext->SetDisplayPriority(record.shape, Graphic3d_DisplayPriority_Bottom);
    for (int i = 0; i < 4; ++i) {
        Handle(Geom_CartesianPoint) point = new Geom_CartesianPoint(gp::Origin());
        Handle(AIS_Point) handle = new AIS_Point(point);
        handle->SetOwner(record.owner);
        d->aisContext->SetZLayer(handle, Graphic3d_ZLayerId_TopOSD);
        handle->SetMarker(Aspect_TOM_O);
        handle->SetColor(Quantity_NOC_YELLOW);
        handle->Attributes()->SetupOwnPointAspect();
        handle->Attributes()->PointAspect()->SetScale(1.5);
        record.handles.append(handle);
    }

    d->records.insert(record.id, record);
    d->order.append(record.id);
    if (d->selectedId == 0) {
        d->selectedId = record.id;
    }
    refreshImages();
    refreshHandles();
    emit imagesChanged();
    emit selectionChanged(d->selectedId);
    redraw();
    return record.id;
}

void ReferenceImageManager::setImageActiveDirect(quint64 id, bool active)
{
    auto it = d->records.find(id);
    if (it == d->records.end() || it->active == active) {
        return;
    }
    it->active = active;
    if (!active) {
        d->order.removeAll(id);
        if (d->selectedId == id) {
            d->selectedId = d->order.isEmpty() ? 0 : d->order.first();
        }
        if (!it->shape.IsNull() && !d->aisContext.IsNull()) {
            d->aisContext->Remove(it->shape, Standard_False);
        }
        for (const Handle(AIS_Point)& handle : it->handles) {
            if (!handle.IsNull() && !d->aisContext.IsNull()) {
                d->aisContext->Remove(handle, Standard_False);
            }
        }
    }
    else {
        if (!d->order.contains(id)) {
            d->order.append(id);
        }
        if (d->selectedId == 0) {
            d->selectedId = id;
        }
        it->geometryDirty = true;
    }
    refreshImages();
    refreshHandles();
    emit imagesChanged();
    emit selectionChanged(d->selectedId);
    redraw();
}

void ReferenceImageManager::restoreImageDirect(quint64 id, int orderIndex, quint64 previousSelection)
{
    auto it = d->records.find(id);
    if (it == d->records.end()) {
        return;
    }

    it->active = true;
    d->order.removeAll(id);
    const int restoredIndex = qBound(0, orderIndex, d->order.size());
    d->order.insert(restoredIndex, id);
    it->geometryDirty = true;

    if (previousSelection == 0) {
        d->selectedId = 0;
    }
    else {
        const auto selection = d->records.constFind(previousSelection);
        d->selectedId = selection != d->records.constEnd() && selection->active
                            ? previousSelection
                            : (d->order.isEmpty() ? 0 : d->order.first());
    }

    refreshImages();
    refreshHandles();
    emit imagesChanged();
    emit selectionChanged(d->selectedId);
    redraw();
}

bool ReferenceImageManager::validAlignment(const ReferenceImageAlignment& alignment) const
{
    switch (alignment.view) {
    case ReferenceImageView::Front:
    case ReferenceImageView::Back:
    case ReferenceImageView::Left:
    case ReferenceImageView::Right:
    case ReferenceImageView::Top:
    case ReferenceImageView::Bottom:
        break;
    default:
        return false;
    }
    return qIsFinite(alignment.x) && qIsFinite(alignment.y) &&
           qIsFinite(alignment.pixelsPerMeter) && qIsFinite(alignment.rotation) &&
           std::abs(alignment.x) <= 1e9 && std::abs(alignment.y) <= 1e9 &&
           alignment.pixelsPerMeter > 0.0 && alignment.pixelsPerMeter <= 1e6 &&
           std::abs(alignment.rotation) <= 1e6;
}

void ReferenceImageManager::applyAlignmentDirect(quint64 id,
                                                 const ReferenceImageAlignment& alignment,
                                                 bool updateCache)
{
    auto it = d->records.find(id);
    if (it == d->records.end() || !validAlignment(alignment)) {
        return;
    }
    it->alignment = alignment;
    it->geometryDirty = true;
    if (updateCache) {
        d->alignmentCache.save(it->hash, alignment);
    }
    refreshImages();
    refreshHandles();
    emit alignmentChanged(id);
    redraw();
}

void ReferenceImageManager::editAlignment(quint64 id, const ReferenceImageAlignment& alignment)
{
    auto it = d->records.constFind(id);
    if (it == d->records.constEnd() || !validAlignment(alignment) || alignmentEquals(it->alignment, alignment)) {
        return;
    }
    if (d->undoStack) {
        d->undoStack->push(new ReferenceImageAlignmentCommand(this, id, it->alignment, alignment));
    }
    else {
        applyAlignmentDirect(id, alignment, true);
    }
}

void ReferenceImageManager::resetAlignment(quint64 id)
{
    auto it = d->records.constFind(id);
    if (it == d->records.constEnd()) {
        return;
    }
    ReferenceImageAlignment alignment = it->alignment;
    alignment.x = 0.0;
    alignment.y = 0.0;
    alignment.pixelsPerMeter = ReferenceImageAlignment().pixelsPerMeter;
    alignment.rotation = 0.0;
    alignment.visible = true;
    if (alignmentEquals(it->alignment, alignment)) {
        applyAlignmentDirect(id, alignment, true);
    }
    else {
        editAlignment(id, alignment);
    }
}

bool ReferenceImageManager::fittedAlignment(quint64 id, ReferenceImageAlignment& alignment) const
{
    const auto it = d->records.constFind(id);
    if (it == d->records.constEnd() || d->view.IsNull() || !d->widget) {
        return false;
    }
    ReferenceImageView currentView;
    if (!currentStandardView(currentView) || currentView != it->alignment.view) {
        return false;
    }

    // Fit to the current orthographic viewport, independently of model geometry.
    // V3d_View::Convert() uses physical pixels, as does Aspect_Window::Size().
    int width = 0;
    int height = 0;
    const Handle(Aspect_Window) window = d->view->Window();
    if (!window.IsNull()) {
        window->Size(width, height);
    }
    if (width <= 0 || height <= 0) {
        const double dpr = d->widget->devicePixelRatioF();
        width = std::max(1, qRound(d->widget->width() * dpr));
        height = std::max(1, qRound(d->widget->height() * dpr));
    }
    Standard_Real viewLeft = 0.0;
    Standard_Real viewRight = 0.0;
    Standard_Real viewBottom = 0.0;
    Standard_Real viewTop = 0.0;
    d->view->Convert(0, height, viewLeft, viewBottom);
    d->view->Convert(width, 0, viewRight, viewTop);
    const double viewportWidth = std::abs(viewRight - viewLeft);
    const double viewportHeight = std::abs(viewTop - viewBottom);
    if (!qIsFinite(viewportWidth) || !qIsFinite(viewportHeight) ||
        viewportWidth <= 0.0 || viewportHeight <= 0.0) {
        return false;
    }

    const double imageWidth = it->image.width();
    const double imageHeight = it->image.height();
    const double angle = qDegreesToRadians(it->alignment.rotation);
    const double c = std::abs(std::cos(angle));
    const double s = std::abs(std::sin(angle));
    const double rotatedPixelWidth = imageWidth * c + imageHeight * s;
    const double rotatedPixelHeight = imageWidth * s + imageHeight * c;
    const double requiredPixelsPerMeter = std::max(
        rotatedPixelWidth / (0.8 * viewportWidth),
        rotatedPixelHeight / (0.8 * viewportHeight));
    if (!qIsFinite(requiredPixelsPerMeter)) {
        return false;
    }

    alignment = it->alignment;
    alignment.pixelsPerMeter = qBound(MinimumPixelsPerMeter,
                                      requiredPixelsPerMeter,
                                      MaximumPixelsPerMeter);
    gp_Vec right;
    gp_Vec up;
    gp_Vec normal;
    if (viewBasis(d->view, right, up, normal)) {
        Standard_Real ax = 0.0;
        Standard_Real ay = 0.0;
        Standard_Real az = 0.0;
        d->view->At(ax, ay, az);
        const gp_Vec at(ax, ay, az);
        const gp_Vec centered = sumVectors(at, scaledVector(normal, -at.Dot(normal)));
        alignment.x = centered.Dot(right);
        alignment.y = centered.Dot(up);
    }
    return true;
}

void ReferenceImageManager::fitAlignment(quint64 id)
{
    ReferenceImageAlignment alignment;
    if (!fittedAlignment(id, alignment)) {
        return;
    }
    const auto it = d->records.constFind(id);
    if (alignmentEquals(it->alignment, alignment)) {
        applyAlignmentDirect(id, alignment, true);
    }
    else {
        editAlignment(id, alignment);
    }
}

QString ReferenceImageManager::alignmentString(quint64 id) const
{
    const auto it = d->records.constFind(id);
    return it == d->records.constEnd() ? QString() : it->alignment.toJson();
}

bool ReferenceImageManager::pasteAlignment(quint64 id, const QString& text)
{
    ReferenceImageAlignment alignment;
    QString error;
    if (!ReferenceImageAlignment::fromJson(text, alignment, &error)) {
        emit errorOccurred(tr("Invalid reference-image alignment: %1").arg(error));
        return false;
    }
    const auto it = d->records.constFind(id);
    if (it == d->records.constEnd()) {
        return false;
    }
    if (alignmentEquals(it->alignment, alignment)) {
        // An explicit paste is also a cache write, even if the values are unchanged.
        applyAlignmentDirect(id, alignment, true);
    }
    else {
        editAlignment(id, alignment);
    }
    return true;
}

bool ReferenceImageManager::transformMode() const
{
    return d->transformMode;
}

void ReferenceImageManager::setTransformMode(bool enabled)
{
    if (d->transformMode == enabled) {
        return;
    }
    d->transformMode = enabled;
    if (!enabled) {
        if (d->gestureActive) {
            const auto it = d->records.constFind(d->gestureId);
            if (it != d->records.constEnd()) {
                // Cancelling transform mode restores the pre-gesture alignment and cache.
                applyAlignmentDirect(d->gestureId, d->gestureOriginal, true);
            }
        }
        d->gestureActive = false;
        d->gestureChanged = false;
        d->gestureId = 0;
        d->gestureCorner = -1;
    }
    refreshHandles();
    emit transformModeChanged(enabled);
    redraw();
}

bool ReferenceImageManager::isTransformGestureActive() const
{
    return d->gestureActive;
}

bool ReferenceImageManager::handleMousePress(const QPoint& position)
{
    if (!d->transformMode || d->gestureActive || d->view.IsNull()) {
        return false;
    }
    ReferenceImageView currentView;
    if (!currentStandardView(currentView)) {
        return false;
    }

    // Handles have priority over the image body.
    const auto selected = d->records.constFind(d->selectedId);
    if (selected != d->records.constEnd() && selected->active && selected->alignment.visible &&
        selected->alignment.view == currentView) {
        gp_Vec right;
        gp_Vec up;
        gp_Vec normal;
        if (viewBasis(d->view, right, up, normal)) {
            for (int corner = 0; corner < 4; ++corner) {
                const QPointF handlePosition = screenPoint(d->view, imageCorner(*selected, right, up, normal, corner));
                if ((handlePosition - QPointF(position)).manhattanLength() <= HandlePickRadius) {
                    d->gestureActive = true;
                    d->gestureId = selected->id;
                    d->gestureCorner = corner;
                    d->gestureStart = position;
                    d->gestureOriginal = selected->alignment;
                    d->gestureChanged = false;
                    return true;
                }
            }
        }
    }

    // Pick the topmost visible image body, then begin a move gesture.
    for (auto it = d->order.constEnd(); it != d->order.constBegin();) {
        --it;
        const auto record = d->records.constFind(*it);
        if (record == d->records.constEnd() || !record->active || !record->alignment.visible ||
            record->alignment.view != currentView) {
            continue;
        }
        if (imageScreenPolygon(d->view, *record).containsPoint(QPointF(position), Qt::OddEvenFill)) {
            selectImage(record->id);
            d->gestureActive = true;
            d->gestureId = record->id;
            d->gestureCorner = -1;
            d->gestureStart = position;
            d->gestureOriginal = record->alignment;
            d->gestureChanged = false;
            return true;
        }
    }
    return false;
}

bool ReferenceImageManager::handleMouseMove(const QPoint& position)
{
    if (!d->gestureActive) {
        return false;
    }
    auto it = d->records.find(d->gestureId);
    if (it == d->records.end()) {
        d->gestureActive = false;
        return true;
    }

    ReferenceImageRecord original = *it;
    original.alignment = d->gestureOriginal;
    ReferenceImageAlignment alignment = d->gestureOriginal;
    gp_Vec right;
    gp_Vec up;
    gp_Vec normal;
    if (!viewBasis(d->view, right, up, normal)) {
        return true;
    }

    if (d->gestureCorner < 0) {
        // Solve the pixel delta in the actual screen basis. This remains correct
        // for either pixel-Y convention and for device-pixel-ratio scaling.
        const gp_Pnt center = imageCenter(original, right, up);
        const QPointF origin = screenPoint(d->view, center);
        const QPointF rightVector = screenPoint(d->view, center.Translated(right)) - origin;
        const QPointF upVector = screenPoint(d->view, center.Translated(up)) - origin;
        const QPointF delta = QPointF(position) - QPointF(d->gestureStart);
        const double determinant = rightVector.x() * upVector.y() - rightVector.y() * upVector.x();
        if (std::abs(determinant) > 1.0e-12) {
            alignment.x = d->gestureOriginal.x +
                          (delta.x() * upVector.y() - delta.y() * upVector.x()) / determinant;
            alignment.y = d->gestureOriginal.y +
                          (rightVector.x() * delta.y() - rightVector.y() * delta.x()) / determinant;
        }
    }
    else {
        const QPointF center = screenPoint(d->view, imageCenter(original, right, up));
        const QPointF initialCorner = screenPoint(
            d->view, imageCorner(original, right, up, normal, d->gestureCorner));
        const QVector2D initialVector = QVector2D(initialCorner - center);
        const QVector2D currentVector = QVector2D(QPointF(position) - center);
        const double denominator = QVector2D::dotProduct(initialVector, initialVector);
        if (denominator > 0.0) {
            const double factor = QVector2D::dotProduct(currentVector, initialVector) / denominator;
            if (factor > 0.0 && qIsFinite(factor)) {
                // Outward dragging increases the factor and therefore decreases
                // px/m, making the image larger in world space.
                alignment.pixelsPerMeter = qBound(MinimumPixelsPerMeter,
                                                  d->gestureOriginal.pixelsPerMeter / factor,
                                                  MaximumPixelsPerMeter);
            }
        }
    }

    if (!validAlignment(alignment)) {
        return true;
    }
    d->gestureChanged = !alignmentEquals(alignment, d->gestureOriginal);
    if (!alignmentEquals(it->alignment, alignment)) {
        applyAlignmentDirect(d->gestureId, alignment, false);
    }
    return true;
}

bool ReferenceImageManager::handleMouseRelease(const QPoint& position)
{
    if (!d->gestureActive) {
        return false;
    }
    handleMouseMove(position);
    const quint64 id = d->gestureId;
    const ReferenceImageAlignment original = d->gestureOriginal;
    const bool changed = d->gestureChanged;
    d->gestureActive = false;
    d->gestureChanged = false;
    d->gestureId = 0;
    d->gestureCorner = -1;
    if (changed) {
        auto it = d->records.constFind(id);
        if (it != d->records.constEnd() && d->undoStack) {
            d->undoStack->push(new ReferenceImageAlignmentCommand(this, id, original, it->alignment));
        }
        else if (it != d->records.constEnd()) {
            d->alignmentCache.save(it->hash, it->alignment);
        }
    }
    return true;
}

void ReferenceImageManager::refreshImages()
{
    if (d->suspended > 0) {
        return;
    }
    if (d->aisContext.IsNull() || d->view.IsNull()) {
        return;
    }
    ReferenceImageView currentView;
    const bool hasCurrentView = currentStandardView(currentView);
    gp_Vec right;
    gp_Vec up;
    gp_Vec normal;
    const bool haveBasis = hasCurrentView && viewBasis(d->view, right, up, normal);

    for (auto it = d->records.begin(); it != d->records.end(); ++it) {
        ReferenceImageRecord& record = it.value();
        const bool show = record.active && record.alignment.visible && hasCurrentView && haveBasis &&
                          record.alignment.view == currentView;
        if (!show) {
            if (!record.shape.IsNull() && d->aisContext->IsDisplayed(record.shape)) {
                d->aisContext->Erase(record.shape, Standard_False);
            }
            continue;
        }

        // BotOSD draws without depth test or depth write, so model geometry always
        // occludes the image. Map bottom-to-top order onto the available priorities.
        const int stackOrder = d->order.indexOf(record.id);
        const int priority = qBound(static_cast<int>(Graphic3d_DisplayPriority_Bottom),
                                    stackOrder,
                                    static_cast<int>(Graphic3d_DisplayPriority_Topmost));
        record.shape->SetDisplayMode(3);
        d->aisContext->SetZLayer(record.shape, Graphic3d_ZLayerId_BotOSD);
        d->aisContext->SetDisplayPriority(record.shape, static_cast<Graphic3d_DisplayPriority>(priority));

        const bool basisChanged = !record.hasRenderedBasis || record.renderedView != currentView ||
                                  !sameVector(record.renderedRight, right) ||
                                  !sameVector(record.renderedUp, up) ||
                                  !sameVector(record.renderedNormal, normal);
        if (record.geometryDirty || basisChanged) {
            gp_Vec xAxis;
            gp_Vec yAxis;
            imageAxes(record, right, up, normal, xAxis, yAxis);
            double width = 0.0;
            double height = 0.0;
            imageDimensions(record, width, height);
            const gp_Pnt center = imageCenter(record, right, up);
            const gp_Ax3 axes(center, gp_Dir(normal), gp_Dir(xAxis));
            const gp_Pln plane(axes);
            BRepBuilderAPI_MakeFace faceMaker(plane, -width / 2.0, width / 2.0,
                                               -height / 2.0, height / 2.0);
            record.shape->SetShape(faceMaker.Shape());
            record.renderedRight = right;
            record.renderedUp = up;
            record.renderedNormal = normal;
            record.renderedView = currentView;
            record.hasRenderedBasis = true;
            record.geometryDirty = false;
            // SetShape() does not invalidate an existing presentation. Recompute it
            // even while the object is erased; otherwise Display() reuses the old
            // view's geometry when Assigned view changes.
            if (record.shape->HasPresentation()) {
                d->aisContext->RecomputePrsOnly(record.shape, Standard_False, Standard_True);
            }
        }
        if (!d->aisContext->IsDisplayed(record.shape)) {
            d->aisContext->Display(record.shape, 3, -1, Standard_False);
        }
        else {
            d->aisContext->SetDisplayMode(record.shape, 3, Standard_False);
        }
        record.shape->SynchronizeAspects();
    }
    refreshHandles();
}

void ReferenceImageManager::refreshHandles()
{
    if (d->suspended > 0) {
        return;
    }
    if (d->aisContext.IsNull() || d->view.IsNull()) {
        return;
    }
    ReferenceImageView currentView;
    const bool showHandles = d->transformMode && currentStandardView(currentView);
    gp_Vec right;
    gp_Vec up;
    gp_Vec normal;
    const bool haveBasis = showHandles && viewBasis(d->view, right, up, normal);

    for (auto it = d->records.begin(); it != d->records.end(); ++it) {
        ReferenceImageRecord& record = it.value();
        const bool show = showHandles && haveBasis && record.active && record.alignment.visible &&
                          record.alignment.view == currentView && record.id == d->selectedId;
        for (int corner = 0; corner < record.handles.size(); ++corner) {
            Handle(AIS_Point)& handle = record.handles[corner];
            if (handle.IsNull()) {
                continue;
            }
            if (!show) {
                if (d->aisContext->IsDisplayed(handle)) {
                    d->aisContext->Erase(handle, Standard_False);
                }
                continue;
            }
            const gp_Pnt point = imageCorner(record, right, up, normal, corner);
            handle->SetComponent(new Geom_CartesianPoint(point));
            if (!d->aisContext->IsDisplayed(handle)) {
                d->aisContext->Display(handle, 0, -1, Standard_False);
            }
            else {
                d->aisContext->Redisplay(handle, Standard_False, Standard_True);
            }
        }
    }
}

void ReferenceImageManager::redraw()
{
    if (d->widget) {
        d->widget->redraw();
    }
}
