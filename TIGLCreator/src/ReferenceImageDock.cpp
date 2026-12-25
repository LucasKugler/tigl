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

#include "ReferenceImageDock.h"

#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QKeySequence>
#include <QHBoxLayout>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QShortcut>
#include <QVBoxLayout>

namespace
{
QString viewDisplayName(ReferenceImageView view)
{
    switch (view) {
    case ReferenceImageView::Front: return ReferenceImageDock::tr("Front");
    case ReferenceImageView::Back: return ReferenceImageDock::tr("Back");
    case ReferenceImageView::Left: return ReferenceImageDock::tr("Left");
    case ReferenceImageView::Right: return ReferenceImageDock::tr("Right");
    case ReferenceImageView::Top: return ReferenceImageDock::tr("Top");
    case ReferenceImageView::Bottom: return ReferenceImageDock::tr("Bottom");
    }
    return QString();
}
}

ReferenceImageDock::ReferenceImageDock(ReferenceImageManager* manager, QWidget* parent)
    : QDockWidget(parent)
    , myManager(manager)
    , myList(new QListWidget(this))
    , myRemoveButton(new QPushButton(tr("Remove"), this))
    , myView(new QComboBox(this))
    , myVisible(new QCheckBox(tr("Visible"), this))
    , myX(new QDoubleSpinBox(this))
    , myY(new QDoubleSpinBox(this))
    , myPixelsPerMeter(new QDoubleSpinBox(this))
    , myRotation(new QDoubleSpinBox(this))
    , myTransformMode(new QCheckBox(tr("Drag/resize in viewport"), this))
{
    setObjectName(QStringLiteral("referenceImagesDockWidget"));
    setWindowTitle(tr("Background Images"));
    setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);

    QWidget* content = new QWidget(this);
    QVBoxLayout* mainLayout = new QVBoxLayout(content);
    QHBoxLayout* buttonLayout = new QHBoxLayout;
    QPushButton* addButton = new QPushButton(tr("Add..."), content);
    buttonLayout->addWidget(addButton);
    buttonLayout->addWidget(myRemoveButton);
    mainLayout->addLayout(buttonLayout);
    mainLayout->addWidget(myList);

    for (int view = static_cast<int>(ReferenceImageView::Front);
         view <= static_cast<int>(ReferenceImageView::Bottom); ++view) {
        const ReferenceImageView value = static_cast<ReferenceImageView>(view);
        myView->addItem(viewDisplayName(value), static_cast<int>(value));
    }

    const auto setupPosition = [this](QDoubleSpinBox* editor) {
        editor->setRange(-1.0e9, 1.0e9);
        editor->setDecimals(6);
        editor->setKeyboardTracking(false);
    };
    setupPosition(myX);
    setupPosition(myY);
    myPixelsPerMeter->setRange(0.001, 1000000.0);
    myPixelsPerMeter->setDecimals(3);
    myPixelsPerMeter->setSuffix(tr(" px/m"));
    myPixelsPerMeter->setKeyboardTracking(false);
    myRotation->setRange(-1.0e6, 1.0e6);
    myRotation->setDecimals(3);
    myRotation->setSuffix(tr(" °"));
    myRotation->setKeyboardTracking(false);

    QFormLayout* form = new QFormLayout;
    form->addRow(tr("Assigned view"), myView);
    form->addRow(tr("Position X"), myX);
    form->addRow(tr("Position Y"), myY);
    form->addRow(tr("Scale (px/m)"), myPixelsPerMeter);
    form->addRow(tr("Rotation"), myRotation);
    QHBoxLayout* visibilityLayout = new QHBoxLayout;
    visibilityLayout->addWidget(myVisible);
    visibilityLayout->addWidget(myTransformMode);
    visibilityLayout->addStretch();
    form->addRow(QString(), visibilityLayout);
    mainLayout->addLayout(form);
    setWidget(content);

    connect(addButton, &QPushButton::clicked, this, &ReferenceImageDock::addImage);
    connect(myRemoveButton, &QPushButton::clicked, this, &ReferenceImageDock::removeImage);
    QShortcut* copyShortcut = new QShortcut(QKeySequence(QKeySequence::Copy), myList);
    copyShortcut->setContext(Qt::WidgetWithChildrenShortcut);
    connect(copyShortcut, &QShortcut::activated, this, &ReferenceImageDock::copyAlignment);
    QShortcut* pasteShortcut = new QShortcut(QKeySequence(QKeySequence::Paste), myList);
    pasteShortcut->setContext(Qt::WidgetWithChildrenShortcut);
    connect(pasteShortcut, &QShortcut::activated, this, &ReferenceImageDock::pasteAlignment);
    connect(myList, &QListWidget::currentRowChanged, this, [this](int) {
        if (myUpdating || !myList->currentItem()) {
            return;
        }
        myManager->selectImage(myList->currentItem()->data(Qt::UserRole).toULongLong());
    });
    connect(myView, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &ReferenceImageDock::editView);
    connect(myVisible, &QCheckBox::toggled, this, &ReferenceImageDock::editVisibility);
    connect(myX, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &ReferenceImageDock::editPosition);
    connect(myY, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &ReferenceImageDock::editPosition);
    connect(myPixelsPerMeter, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &ReferenceImageDock::editPixelsPerMeter);
    connect(myRotation, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this, &ReferenceImageDock::editRotation);
    connect(myTransformMode, &QCheckBox::toggled,
            this, &ReferenceImageDock::editTransformMode);

    connect(myManager, &ReferenceImageManager::imagesChanged,
            this, &ReferenceImageDock::reloadImages);
    connect(myManager, &ReferenceImageManager::selectionChanged,
            this, [this](quint64) { updateEditors(); });
    connect(myManager, &ReferenceImageManager::alignmentChanged,
            this, [this](quint64) { updateEditors(); });
    connect(myManager, &ReferenceImageManager::transformModeChanged,
            this, [this](bool enabled) {
                const QSignalBlocker blocker(myTransformMode);
                myTransformMode->setChecked(enabled);
            });
    connect(myManager, &ReferenceImageManager::errorOccurred,
            this, &ReferenceImageDock::showError);

    reloadImages();
}

ReferenceImageAlignment ReferenceImageDock::currentAlignment() const
{
    const quint64 id = myManager->selectedImage();
    const QList<ReferenceImageManager::Item> images = myManager->items();
    for (const ReferenceImageManager::Item& item : images) {
        if (item.id == id) {
            return item.alignment;
        }
    }
    return ReferenceImageAlignment();
}

void ReferenceImageDock::setEditorsEnabled(bool enabled)
{
    myRemoveButton->setEnabled(enabled);
    myView->setEnabled(enabled);
    myVisible->setEnabled(enabled);
    myX->setEnabled(enabled);
    myY->setEnabled(enabled);
    myPixelsPerMeter->setEnabled(enabled);
    myRotation->setEnabled(enabled);
    myTransformMode->setEnabled(enabled);
}

void ReferenceImageDock::reloadImages()
{
    myUpdating = true;
    const QSignalBlocker listBlocker(myList);
    myList->clear();
    const quint64 selected = myManager->selectedImage();
    int selectedRow = -1;
    const QList<ReferenceImageManager::Item> images = myManager->items();
    for (int row = 0; row < images.size(); ++row) {
        const ReferenceImageManager::Item& item = images.at(row);
        QListWidgetItem* listItem = new QListWidgetItem(
            QStringLiteral("%1  [%2]").arg(QFileInfo(item.fileName).fileName(),
                                           viewDisplayName(item.alignment.view)), myList);
        listItem->setData(Qt::UserRole, QVariant::fromValue<qulonglong>(item.id));
        if (item.id == selected) {
            selectedRow = row;
        }
    }
    if (selectedRow >= 0) {
        myList->setCurrentRow(selectedRow);
    }
    myUpdating = false;
    updateEditors();
}

void ReferenceImageDock::updateEditors()
{
    const bool hasSelection = myManager->selectedImage() != 0 && !myManager->items().isEmpty();
    setEditorsEnabled(hasSelection);
    if (!hasSelection) {
        return;
    }

    const quint64 id = myManager->selectedImage();
    int row = -1;
    for (int i = 0; i < myList->count(); ++i) {
        if (myList->item(i)->data(Qt::UserRole).toULongLong() == id) {
            row = i;
            break;
        }
    }
    if (row >= 0 && myList->currentRow() != row) {
        const QSignalBlocker blocker(myList);
        myList->setCurrentRow(row);
    }

    myUpdating = true;
    const ReferenceImageAlignment alignment = currentAlignment();
    if (row >= 0) {
        for (const ReferenceImageManager::Item& item : myManager->items()) {
            if (item.id == id) {
                myList->item(row)->setText(QStringLiteral("%1  [%2]").arg(
                    QFileInfo(item.fileName).fileName(), viewDisplayName(alignment.view)));
                break;
            }
        }
    }
    const QSignalBlocker viewBlocker(myView);
    const QSignalBlocker visibleBlocker(myVisible);
    const QSignalBlocker xBlocker(myX);
    const QSignalBlocker yBlocker(myY);
    const QSignalBlocker pixelsPerMeterBlocker(myPixelsPerMeter);
    const QSignalBlocker rotationBlocker(myRotation);
    const QSignalBlocker transformBlocker(myTransformMode);
    myView->setCurrentIndex(myView->findData(static_cast<int>(alignment.view)));
    myVisible->setChecked(alignment.visible);
    myX->setValue(alignment.x);
    myY->setValue(alignment.y);
    myPixelsPerMeter->setValue(alignment.pixelsPerMeter);
    myRotation->setValue(alignment.rotation);
    myTransformMode->setChecked(myManager->transformMode());
    myUpdating = false;
}

void ReferenceImageDock::addImage()
{
    const QString fileName = QFileDialog::getOpenFileName(
        this, tr("Add Background Image"), QString(),
        tr("Images (*.png *.jpg *.jpeg *.bmp *.gif);;All files (*)"));
    if (!fileName.isEmpty()) {
        myManager->addImage(fileName);
    }
}

void ReferenceImageDock::removeImage()
{
    myManager->removeImage(myManager->selectedImage());
}

void ReferenceImageDock::copyAlignment()
{
    const QString text = myManager->alignmentString(myManager->selectedImage());
    if (!text.isEmpty()) {
        QApplication::clipboard()->setText(text);
    }
}

void ReferenceImageDock::pasteAlignment()
{
    const QString text = QApplication::clipboard()->text();
    if (!text.isEmpty()) {
        myManager->pasteAlignment(myManager->selectedImage(), text);
    }
}

void ReferenceImageDock::editView(int index)
{
    if (myUpdating || index < 0) {
        return;
    }
    ReferenceImageAlignment alignment = currentAlignment();
    alignment.view = static_cast<ReferenceImageView>(myView->itemData(index).toInt());
    myManager->editAlignment(myManager->selectedImage(), alignment);
}

void ReferenceImageDock::editVisibility(bool visible)
{
    if (myUpdating) {
        return;
    }
    ReferenceImageAlignment alignment = currentAlignment();
    alignment.visible = visible;
    myManager->editAlignment(myManager->selectedImage(), alignment);
}

void ReferenceImageDock::editPosition()
{
    if (myUpdating) {
        return;
    }
    ReferenceImageAlignment alignment = currentAlignment();
    alignment.x = myX->value();
    alignment.y = myY->value();
    myManager->editAlignment(myManager->selectedImage(), alignment);
}

void ReferenceImageDock::editPixelsPerMeter()
{
    if (myUpdating) {
        return;
    }
    ReferenceImageAlignment alignment = currentAlignment();
    alignment.pixelsPerMeter = myPixelsPerMeter->value();
    myManager->editAlignment(myManager->selectedImage(), alignment);
}

void ReferenceImageDock::editRotation()
{
    if (myUpdating) {
        return;
    }
    ReferenceImageAlignment alignment = currentAlignment();
    alignment.rotation = myRotation->value();
    myManager->editAlignment(myManager->selectedImage(), alignment);
}

void ReferenceImageDock::editTransformMode(bool enabled)
{
    if (!myUpdating) {
        myManager->setTransformMode(enabled);
    }
}

void ReferenceImageDock::showError(const QString& message)
{
    QMessageBox::warning(this, tr("Background Images"), message);
}
