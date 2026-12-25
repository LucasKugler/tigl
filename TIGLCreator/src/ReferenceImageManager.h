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

#ifndef TIGLCREATORREFERENCEIMAGEMANAGER_H
#define TIGLCREATORREFERENCEIMAGEMANAGER_H

#include <QObject>
#include <QList>
#include <QPoint>
#include <QString>

#include <V3d_View.hxx>

#include "ReferenceImageAlignment.h"

class QUndoStack;
class TIGLCreatorContext;
class TIGLCreatorWidget;
class ReferenceImageManagerPrivate;
class ReferenceImageAddCommand;
class ReferenceImageRemoveCommand;
class ReferenceImageAlignmentCommand;
class ReferenceImageManager;

/** Temporarily removes reference presentations during model-wide view operations. */
class ReferenceImageSuspension
{
public:
    explicit ReferenceImageSuspension(ReferenceImageManager* manager);
    ~ReferenceImageSuspension();

private:
    ReferenceImageManager* myManager;
};

/** Owns world-space reference images and their persistent alignment state. */
class ReferenceImageManager : public QObject
{
    Q_OBJECT

public:
    struct Item
    {
        quint64 id{0};
        QString fileName;
        ReferenceImageAlignment alignment;
    };

    explicit ReferenceImageManager(TIGLCreatorWidget* widget,
                                   TIGLCreatorContext* context,
                                   QUndoStack* undoStack,
                                   QObject* parent = nullptr);
    ~ReferenceImageManager() override;

    void setView(const Handle(V3d_View)& view);
    void setStandardView(ReferenceImageView view);
    void clearStandardView();
    void updateFromView();

    QList<Item> items() const;
    quint64 selectedImage() const;
    void selectImage(quint64 id);

    /** Adds/removes an image through the application undo stack. Returns 0 on failure. */
    quint64 addImage(const QString& fileName);
    void removeImage(quint64 id);

    void editAlignment(quint64 id, const ReferenceImageAlignment& alignment);
    void resetAlignment(quint64 id);
    void fitAlignment(quint64 id);
    QString alignmentString(quint64 id) const;
    bool pasteAlignment(quint64 id, const QString& text);

    bool transformMode() const;
    void setTransformMode(bool enabled);
    bool isTransformGestureActive() const;

    /** Mouse entry points return true when the reference-image gesture consumed the event. */
    bool handleMousePress(const QPoint& position);
    bool handleMouseMove(const QPoint& position);
    bool handleMouseRelease(const QPoint& position);

signals:
    void imagesChanged();
    void selectionChanged(quint64 id);
    void alignmentChanged(quint64 id);
    void transformModeChanged(bool enabled);
    void errorOccurred(const QString& message);

private:
    // Internal entry points used by the undo commands.
    quint64 addImageDirect(const QString& fileName, bool* loadedFromCache = nullptr);
    bool fittedAlignment(quint64 id, ReferenceImageAlignment& alignment) const;
    void setImageActiveDirect(quint64 id, bool active);
    void restoreImageDirect(quint64 id, int orderIndex, quint64 previousSelection);
    void applyAlignmentDirect(quint64 id,
                              const ReferenceImageAlignment& alignment,
                              bool updateCache);

    bool currentStandardView(ReferenceImageView& view) const;
    void refreshImages();
    void refreshHandles();
    void redraw();
    bool validAlignment(const ReferenceImageAlignment& alignment) const;
    void suspendReferences();
    void restoreReferences();

    ReferenceImageManagerPrivate* d;

    friend class ReferenceImageAddCommand;
    friend class ReferenceImageRemoveCommand;
    friend class ReferenceImageAlignmentCommand;
    friend class ReferenceImageSuspension;
};

#endif // TIGLCREATORREFERENCEIMAGEMANAGER_H
