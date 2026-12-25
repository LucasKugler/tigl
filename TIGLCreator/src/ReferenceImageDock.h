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

#ifndef TIGLCREATORREFERENCEIMAGEDOCK_H
#define TIGLCREATORREFERENCEIMAGEDOCK_H

#include <QDockWidget>

#include "ReferenceImageManager.h"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QListWidget;
class QPushButton;

/** Practical manager UI for world-anchored reference images. */
class ReferenceImageDock : public QDockWidget
{
    Q_OBJECT

public:
    explicit ReferenceImageDock(ReferenceImageManager* manager, QWidget* parent = nullptr);

private slots:
    void addImage();
    void removeImage();
    void copyAlignment();
    void pasteAlignment();
    void reloadImages();
    void updateEditors();
    void editView(int index);
    void editVisibility(bool visible);
    void editPosition();
    void editPixelsPerMeter();
    void editRotation();
    void editTransformMode(bool enabled);

private:
    ReferenceImageAlignment currentAlignment() const;
    void setEditorsEnabled(bool enabled);
    void showError(const QString& message);

    ReferenceImageManager* myManager;
    QListWidget* myList;
    QPushButton* myRemoveButton;
    QComboBox* myView;
    QCheckBox* myVisible;
    QDoubleSpinBox* myX;
    QDoubleSpinBox* myY;
    QDoubleSpinBox* myPixelsPerMeter;
    QDoubleSpinBox* myRotation;
    QCheckBox* myTransformMode;
    bool myUpdating{false};
};

#endif // TIGLCREATORREFERENCEIMAGEDOCK_H
