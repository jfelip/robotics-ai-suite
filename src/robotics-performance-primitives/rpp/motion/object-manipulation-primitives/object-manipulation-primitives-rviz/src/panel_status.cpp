// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "object_manipulation_primitives_rviz/panel_status.hpp"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QStringList>

namespace object_manipulation_primitives_rviz
{
namespace
{
bool readObject(const QString & json, QJsonObject & object, QString & error)
{
  QJsonParseError parse_error;
  const auto document = QJsonDocument::fromJson(json.toUtf8(), &parse_error);
  if (parse_error.error != QJsonParseError::NoError || !document.isObject()) {
    error = "INVALID JSON: " + (parse_error.error == QJsonParseError::NoError
                                  ? QString("expected object")
                                  : parse_error.errorString());
    return false;
  }
  object = document.object();
  return true;
}

bool hasStatusFields(const QJsonObject & object)
{
  const auto requested = object.value("requested_mode");
  return object.value("mode").isString() && !object.value("mode").toString().isEmpty() &&
         object.value("transitioning").isBool() && object.value("message").isString() &&
         object.value("failures").isArray() && (requested.isNull() || requested.isString());
}

bool readFailures(const QJsonObject & object, QStringList & failures)
{
  for (const auto & failure : object.value("failures").toArray()) {
    if (!failure.isString()) {
      return false;
    }
    failures.append(failure.toString());
  }
  return true;
}

StatusDisplay modeDisplay(
  const ModeDisplay & mode, const QString & requested, const QString & message,
  const QStringList & failures)
{
  StatusDisplay display;
  display.text = mode.transitioning
                   ? QString("Mode: TRANSITIONING %1 -> %2").arg(mode.mode, requested)
                   : "Mode: " + mode.mode;
  display.tone = mode.transitioning ? "warning" : (mode.mode == "independent" ? "info" : "success");
  if (!message.isEmpty()) {
    display.text += " — " + message;
  }
  if (mode.mode == "fault" || !failures.isEmpty()) {
    display.tone = "error";
    if (!failures.isEmpty()) {
      display.text += " | Failures: " + failures.join("; ");
    }
  }
  display.detail = display.text;
  return display;
}
}  // namespace

ModeDisplay parseModeStatus(const QString & json)
{
  ModeDisplay result;
  QJsonObject object;
  QString error;
  if (!readObject(json, object, error)) {
    result.display = {"Mode: " + error, "error", {}};
    return result;
  }
  if (!hasStatusFields(object)) {
    result.display = {"Mode: MISSING/INVALID STATUS FIELDS", "error", {}};
    return result;
  }
  QStringList failures;
  if (!readFailures(object, failures)) {
    result.display = {"Mode: INVALID failures", "error", {}};
    return result;
  }
  result.mode = object.value("mode").toString();
  result.transitioning = object.value("transitioning").toBool();
  const auto requested = object.value("requested_mode").toString();
  if (result.transitioning && requested.isEmpty()) {
    result.display = {"Mode: MISSING requested_mode during transition", "error", {}};
    return result;
  }
  result.valid = true;
  result.display = modeDisplay(result, requested, object.value("message").toString(), failures);
  return result;
}

}  // namespace object_manipulation_primitives_rviz
