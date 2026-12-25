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

#include "ReferenceImageAlignment.h"

#include <QCoreApplication>
#include <QDebug>
#include <QSettings>
#include <QTemporaryDir>

#include <cmath>

namespace
{
int failures = 0;

void expect(bool condition, const char* message)
{
    if (!condition) {
        ++failures;
        qCritical() << message;
    }
}

bool equalAlignment(const ReferenceImageAlignment& a, const ReferenceImageAlignment& b)
{
    return a.view == b.view && a.visible == b.visible &&
           std::abs(a.x - b.x) < 1.0e-12 && std::abs(a.y - b.y) < 1.0e-12 &&
           std::abs(a.pixelsPerMeter - b.pixelsPerMeter) < 1.0e-12 &&
           std::abs(a.rotation - b.rotation) < 1.0e-12;
}
}

int main(int argc, char** argv)
{
    QCoreApplication application(argc, argv);

    ReferenceImageAlignment original;
    expect(original.pixelsPerMeter == 100.0, "default scale must be 100 pixels per meter");
    original.view = ReferenceImageView::Right;
    original.x = 12.5;
    original.y = -7.25;
    original.pixelsPerMeter = 275.0;
    original.rotation = 33.0;
    original.visible = false;

    const QString json = original.toJson();
    ReferenceImageAlignment parsed;
    QString error;
    expect(ReferenceImageAlignment::fromJson(json, parsed, &error), "valid alignment should parse");
    expect(equalAlignment(original, parsed), "alignment should round-trip without changes");
    expect(json.contains(QStringLiteral("\"version\":2")), "alignment must use JSON version 2");
    expect(json.contains(QStringLiteral("pixelsPerMeter")), "alignment must serialize pixelsPerMeter");
    expect(!json.contains(QStringLiteral("scale")), "alignment must not serialize the old scale field");
    expect(!json.contains(QStringLiteral("fileName")), "alignment must not contain file paths");
    expect(!json.contains(QStringLiteral("locked")), "locked must not be serialized");
    expect(!json.contains(QStringLiteral("opacity")), "opacity must not be serialized");
    ReferenceImageAlignment invalid;
    expect(!ReferenceImageAlignment::fromJson(
               QStringLiteral("{\"version\":2,\"view\":\"front\",\"x\":0,\"y\":0,\"pixelsPerMeter\":100,\"rotation\":0,\"visible\":true,\"locked\":false}"),
               invalid), "removed fields must be rejected");
    expect(!ReferenceImageAlignment::fromJson(QStringLiteral("{}"), invalid), "missing fields must fail");
    expect(!ReferenceImageAlignment::fromJson(
               QStringLiteral("{\"version\":1,\"view\":\"front\",\"x\":0,\"y\":0,\"pixelsPerMeter\":100,\"rotation\":0,\"visible\":true}"),
               invalid), "version 1 must be rejected");
    expect(!ReferenceImageAlignment::fromJson(
               QStringLiteral("{\"version\":1,\"view\":\"front\",\"x\":0,\"y\":0,\"scale\":1,\"rotation\":0,\"visible\":true}"),
               invalid), "old version-1 scale data must not be reinterpreted");
    expect(!ReferenceImageAlignment::fromJson(
               QStringLiteral("{\"version\":2,\"view\":\"front\",\"x\":0,\"y\":0,\"scale\":1,\"rotation\":0,\"visible\":true}"),
               invalid), "old scale fields must be rejected in version 2");
    expect(!ReferenceImageAlignment::fromJson(
               QStringLiteral("{\"version\":2,\"view\":\"side\",\"x\":0,\"y\":0,\"pixelsPerMeter\":100,\"rotation\":0,\"visible\":true}"),
               invalid), "unknown views must fail");
    expect(!ReferenceImageAlignment::fromJson(
               QStringLiteral("{\"version\":2,\"view\":\"front\",\"x\":0,\"y\":0,\"pixelsPerMeter\":0,\"rotation\":0,\"visible\":true}"),
               invalid), "non-positive pixels-per-meter values must fail");
    expect(!ReferenceImageAlignment::fromJson(
               QStringLiteral("{\"version\":2,\"view\":\"front\",\"x\":0,\"y\":0,\"pixelsPerMeter\":100,\"rotation\":0,\"opacity\":2,\"visible\":true}"),
               invalid), "removed opacity field must be rejected");
    QString unknownFieldJson = json;
    unknownFieldJson.chop(1);
    unknownFieldJson += QStringLiteral(",\"unexpected\":1}");
    expect(!ReferenceImageAlignment::fromJson(unknownFieldJson, invalid), "unknown fields must fail");
    expect(!ReferenceImageAlignment::fromJson(QString(70 * 1024, QLatin1Char('x')), invalid),
           "oversized payloads must fail");

    expect(ReferenceImageAlignmentCache::hashBytes(QByteArray("abc")) ==
               QStringLiteral("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"),
           "SHA-256 must hash exact bytes");

    QTemporaryDir directory;
    expect(directory.isValid(), "temporary directory should be created");
    QSettings settings(directory.filePath(QStringLiteral("cache.ini")), QSettings::IniFormat);
    ReferenceImageAlignmentCache cache(&settings);
    const QString hash = ReferenceImageAlignmentCache::hashBytes(QByteArray("image bytes"));
    cache.save(hash, original);
    ReferenceImageAlignment cached;
    expect(cache.load(hash, cached), "saved alignment should load");
    expect(equalAlignment(original, cached), "cache should preserve the complete alignment");
    expect(!cache.load(ReferenceImageAlignmentCache::hashBytes(QByteArray("different bytes")), cached),
           "different bytes must be a cache miss");

    // Removing an unrelated scene key is deliberately not a cache-clearing operation.
    settings.setValue(QStringLiteral("scene/key"), 1);
    settings.remove(QStringLiteral("scene/key"));
    expect(cache.load(hash, cached) && equalAlignment(original, cached),
           "removing scene state must not erase the image cache");

    settings.setValue(QStringLiteral("referenceImageCache/") + hash, QStringLiteral("not json"));
    ReferenceImageAlignment unchanged = original;
    expect(!cache.load(hash, unchanged), "malformed cache data must be rejected");
    expect(equalAlignment(original, unchanged), "failed cache load must not modify alignment");

    settings.setValue(QStringLiteral("referenceImageCache/") + hash,
                      QStringLiteral("{\"version\":1,\"view\":\"front\",\"x\":0,\"y\":0,\"scale\":1,\"rotation\":0,\"visible\":true}"));
    expect(!cache.load(hash, unchanged), "old version-1 cache data must be rejected");
    expect(equalAlignment(original, unchanged), "rejected cache data must not modify alignment");

    if (failures == 0) {
        qInfo() << "ReferenceImageAlignment tests passed";
    }
    return failures == 0 ? 0 : 1;
}
