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

#ifndef REFERENCEIMAGEALIGNMENT_H
#define REFERENCEIMAGEALIGNMENT_H

#include <QByteArray>
#include <QString>

class QSettings;

enum class ReferenceImageView { Front, Back, Left, Right, Top, Bottom };

struct ReferenceImageAlignment
{
    ReferenceImageView view{ReferenceImageView::Front};
    double x{0};
    double y{0};
    double pixelsPerMeter{100.0};
    double rotation{0};
    bool visible{true};

    QString toJson() const;
    static bool fromJson(const QString& text, ReferenceImageAlignment& result, QString* errorMessage = nullptr);
};

class ReferenceImageAlignmentCache
{
public:
    explicit ReferenceImageAlignmentCache(QSettings* settings);

    bool load(const QString& sha256Hex, ReferenceImageAlignment& alignment) const;
    void save(const QString& sha256Hex, const ReferenceImageAlignment& alignment);

    static QString hashBytes(const QByteArray& bytes);

private:
    QSettings* _settings;
};

#endif /* REFERENCEIMAGEALIGNMENT_H */
