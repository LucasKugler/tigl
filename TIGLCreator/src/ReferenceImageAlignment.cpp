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

#include <QCryptographicHash>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QJsonValue>
#include <QSettings>
#include <QtGlobal>

namespace
{

const int MaxJsonPayloadSize = 64 * 1024;
const char* const CacheKeyPrefix = "referenceImageCache/";

bool fail(QString* errorMessage, const QString& message)
{
    if (errorMessage) {
        *errorMessage = message;
    }
    return false;
}

bool isKnownKey(const QString& key)
{
    static const char* const requiredKeys[] = {
        "version", "view", "x", "y", "pixelsPerMeter", "rotation", "visible"
    };

    for (const char* requiredKey : requiredKeys) {
        if (key == QLatin1String(requiredKey)) {
            return true;
        }
    }
    return false;
}

bool readNumber(const QJsonObject& object, const char* key, double& value, QString* errorMessage)
{
    const QJsonValue jsonValue = object.value(QLatin1String(key));
    if (!jsonValue.isDouble()) {
        return fail(errorMessage, QStringLiteral("Field '%1' must be a number").arg(QLatin1String(key)));
    }

    value = jsonValue.toDouble();
    if (!qIsFinite(value)) {
        return fail(errorMessage, QStringLiteral("Field '%1' must be finite").arg(QLatin1String(key)));
    }
    return true;
}

QString viewToString(ReferenceImageView view)
{
    switch (view) {
    case ReferenceImageView::Front:
        return QStringLiteral("front");
    case ReferenceImageView::Back:
        return QStringLiteral("back");
    case ReferenceImageView::Left:
        return QStringLiteral("left");
    case ReferenceImageView::Right:
        return QStringLiteral("right");
    case ReferenceImageView::Top:
        return QStringLiteral("top");
    case ReferenceImageView::Bottom:
        return QStringLiteral("bottom");
    }
    return QString();
}

bool viewFromString(const QString& text, ReferenceImageView& view)
{
    if (text == QLatin1String("front")) {
        view = ReferenceImageView::Front;
    }
    else if (text == QLatin1String("back")) {
        view = ReferenceImageView::Back;
    }
    else if (text == QLatin1String("left")) {
        view = ReferenceImageView::Left;
    }
    else if (text == QLatin1String("right")) {
        view = ReferenceImageView::Right;
    }
    else if (text == QLatin1String("top")) {
        view = ReferenceImageView::Top;
    }
    else if (text == QLatin1String("bottom")) {
        view = ReferenceImageView::Bottom;
    }
    else {
        return false;
    }
    return true;
}

bool isValidSha256Hex(const QString& sha256Hex)
{
    if (sha256Hex.size() != 64) {
        return false;
    }

    for (const QChar character : sha256Hex) {
        const ushort value = character.unicode();
        const bool isDigit = value >= '0' && value <= '9';
        const bool isLowercaseHex = value >= 'a' && value <= 'f';
        if (!isDigit && !isLowercaseHex) {
            return false;
        }
    }
    return true;
}

QString cacheKey(const QString& sha256Hex)
{
    return QLatin1String(CacheKeyPrefix) + sha256Hex;
}

} // namespace

QString ReferenceImageAlignment::toJson() const
{
    QJsonObject object;
    object.insert(QStringLiteral("version"), 2);
    object.insert(QStringLiteral("view"), viewToString(view));
    object.insert(QStringLiteral("x"), x);
    object.insert(QStringLiteral("y"), y);
    object.insert(QStringLiteral("pixelsPerMeter"), pixelsPerMeter);
    object.insert(QStringLiteral("rotation"), rotation);
    object.insert(QStringLiteral("visible"), visible);

    return QString::fromUtf8(QJsonDocument(object).toJson(QJsonDocument::Compact));
}

bool ReferenceImageAlignment::fromJson(const QString& text, ReferenceImageAlignment& result, QString* errorMessage)
{
    if (errorMessage) {
        errorMessage->clear();
    }

    const QByteArray payload = text.toUtf8();
    if (payload.size() > MaxJsonPayloadSize) {
        return fail(errorMessage, QStringLiteral("JSON payload exceeds 64 KiB"));
    }

    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(payload, &parseError);
    if (parseError.error != QJsonParseError::NoError) {
        return fail(errorMessage, QStringLiteral("Invalid JSON: %1").arg(parseError.errorString()));
    }
    if (!document.isObject()) {
        return fail(errorMessage, QStringLiteral("JSON root must be an object"));
    }

    const QJsonObject object = document.object();
    for (auto it = object.constBegin(); it != object.constEnd(); ++it) {
        if (!isKnownKey(it.key())) {
            return fail(errorMessage, QStringLiteral("Unknown field '%1'").arg(it.key()));
        }
    }

    static const char* const requiredKeys[] = {
        "version", "view", "x", "y", "pixelsPerMeter", "rotation", "visible"
    };
    for (const char* requiredKey : requiredKeys) {
        if (!object.contains(QLatin1String(requiredKey))) {
            return fail(errorMessage, QStringLiteral("Missing required field '%1'").arg(QLatin1String(requiredKey)));
        }
    }

    double version = 0.0;
    if (!readNumber(object, "version", version, errorMessage)) {
        return false;
    }
    if (version != 2.0) {
        return fail(errorMessage, QStringLiteral("Field 'version' must be integer 2"));
    }

    const QJsonValue viewValue = object.value(QStringLiteral("view"));
    if (!viewValue.isString()) {
        return fail(errorMessage, QStringLiteral("Field 'view' must be a string"));
    }

    ReferenceImageAlignment parsed;
    if (!viewFromString(viewValue.toString(), parsed.view)) {
        return fail(errorMessage, QStringLiteral("Field 'view' has an invalid value"));
    }

    if (!readNumber(object, "x", parsed.x, errorMessage) ||
        !readNumber(object, "y", parsed.y, errorMessage) ||
        !readNumber(object, "pixelsPerMeter", parsed.pixelsPerMeter, errorMessage) ||
        !readNumber(object, "rotation", parsed.rotation, errorMessage)) {
        return false;
    }

    if (parsed.x < -1e9 || parsed.x > 1e9 || parsed.y < -1e9 || parsed.y > 1e9) {
        return fail(errorMessage, QStringLiteral("Position values must be between -1e9 and 1e9"));
    }
    if (parsed.pixelsPerMeter <= 0.0 || parsed.pixelsPerMeter > 1e6) {
        return fail(errorMessage, QStringLiteral("Field 'pixelsPerMeter' must be greater than 0 and at most 1e6"));
    }
    if (parsed.rotation < -1e6 || parsed.rotation > 1e6) {
        return fail(errorMessage, QStringLiteral("Field 'rotation' must be between -1e6 and 1e6"));
    }
    const QJsonValue visibleValue = object.value(QStringLiteral("visible"));
    if (!visibleValue.isBool()) {
        return fail(errorMessage, QStringLiteral("Field 'visible' must be a boolean"));
    }
    parsed.visible = visibleValue.toBool();

    result = parsed;
    return true;
}

ReferenceImageAlignmentCache::ReferenceImageAlignmentCache(QSettings* settings)
    : _settings(settings)
{
}

bool ReferenceImageAlignmentCache::load(const QString& sha256Hex, ReferenceImageAlignment& alignment) const
{
    if (!_settings || !isValidSha256Hex(sha256Hex)) {
        return false;
    }

    ReferenceImageAlignment parsed;
    QString errorMessage;
    if (!ReferenceImageAlignment::fromJson(_settings->value(cacheKey(sha256Hex)).toString(), parsed, &errorMessage)) {
        return false;
    }

    alignment = parsed;
    return true;
}

void ReferenceImageAlignmentCache::save(const QString& sha256Hex, const ReferenceImageAlignment& alignment)
{
    if (!_settings || !isValidSha256Hex(sha256Hex)) {
        return;
    }

    const QString json = alignment.toJson();
    ReferenceImageAlignment validated;
    if (!ReferenceImageAlignment::fromJson(json, validated)) {
        return;
    }

    _settings->setValue(cacheKey(sha256Hex), json);
    _settings->sync();
}

QString ReferenceImageAlignmentCache::hashBytes(const QByteArray& bytes)
{
    const QByteArray hash = QCryptographicHash::hash(bytes, QCryptographicHash::Sha256).toHex();
    return QString::fromLatin1(hash);
}
