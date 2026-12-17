#include "tcpserver.h"
#include "corneawidget.h"
#include <QCoreApplication>

#include <QHostAddress>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QDateTime>
#include <QElapsedTimer>
#include <QImage>
#include <QtConcurrent>
#include <QThreadPool>
#include <cmath>

namespace {
std::atomic<quint64> g_requestSequence{1};

QString ensureRequestId(QJsonObject &command)
{
    QString requestId = command.value(QStringLiteral("requestId"))
                            .toString().trimmed();
    if (requestId.isEmpty()) {
        requestId = QStringLiteral("cc-%1-%2")
            .arg(QDateTime::currentMSecsSinceEpoch())
            .arg(g_requestSequence.fetch_add(1, std::memory_order_relaxed));
        command[QStringLiteral("requestId")] = requestId;
    }
    return requestId;
}

void applyApiResultMetadata(QJsonObject &response, const ApiResult &result,
                            const QString &serial, const QString &requestId)
{
    const QString effectiveRequestId = result.requestId.isEmpty()
        ? requestId : result.requestId;
    if (!effectiveRequestId.isEmpty()) response[QStringLiteral("requestId")] = effectiveRequestId;
    if (!serial.isEmpty()) response[QStringLiteral("serial")] = serial;
    if (!result.serial.isEmpty()) response[QStringLiteral("serial")] = result.serial;
    if (!result.errorCode.isEmpty()) response[QStringLiteral("errorCode")] = result.errorCode;
    if (result.timeoutMs > 0) response[QStringLiteral("timeout_ms")] = result.timeoutMs;
    if (!result.deviceState.isEmpty()) response[QStringLiteral("deviceState")] = result.deviceState;
    if (!result.temperatureHealth.isEmpty()) {
        response[QStringLiteral("temperatureHealth")] = result.temperatureHealth;
        response[QStringLiteral("temperature_health")] = result.temperatureHealth;
        response[QStringLiteral("temperature")] = result.temperature;
        response[QStringLiteral("temperatureAgeMs")] = result.temperatureAgeMs;
    }
}
}

TcpServer::TcpServer(CorneaWidget *corneaWidget, QObject *parent)
    : QObject(parent)
    , m_server(new QTcpServer(this))
    , m_corneaWidget(corneaWidget)
    , m_asyncGuard(std::make_shared<std::atomic<bool>>(true))
{
    connect(m_server, &QTcpServer::newConnection, this, &TcpServer::onNewConnection);
}

TcpServer::~TcpServer()
{
    m_asyncGuard->store(false);
    stop();
    // Wait for in-flight QtConcurrent tasks that captured 'this' to complete
    // before destroying. TcpServer is destroyed before PythonBridge (reverse
    // member declaration order), so dispatched Python calls still work here.
    QThreadPool::globalInstance()->waitForDone();
}

bool TcpServer::start(quint16 port)
{
    if (m_server->isListening()) {
        return true;
    }

    if (m_server->listen(QHostAddress::Any, port)) {
        emit logMessage(QString("TCP server started on port %1").arg(port));
        return true;
    } else {
        emit logMessage(QString("TCP server failed to start: %1").arg(m_server->errorString()));
        return false;
    }
}

void TcpServer::stop()
{
    // Disconnect all clients — disconnect signals first to prevent stale events
    for (QTcpSocket *client : m_clients) {
        client->disconnect(this);
        client->disconnectFromHost();
        client->deleteLater();
    }
    m_clients.clear();
    m_buffers.clear();

    if (m_server->isListening()) {
        m_server->close();
        emit logMessage("TCP server stopped");
    }
}

bool TcpServer::isRunning() const
{
    return m_server->isListening();
}

quint16 TcpServer::port() const
{
    return m_server->serverPort();
}

void TcpServer::onNewConnection()
{
    while (m_server->hasPendingConnections()) {
        QTcpSocket *client = m_server->nextPendingConnection();
        m_clients.append(client);
        m_buffers[client] = QByteArray();

        connect(client, &QTcpSocket::disconnected, this, &TcpServer::onClientDisconnected);
        connect(client, &QTcpSocket::readyRead, this, &TcpServer::onReadyRead);

        QString address = QString("%1:%2").arg(client->peerAddress().toString()).arg(client->peerPort());
        emit clientConnected(address);
        emit logMessage(QString("Client connected: %1").arg(address));
    }
}

void TcpServer::onClientDisconnected()
{
    QTcpSocket *client = qobject_cast<QTcpSocket*>(sender());
    if (client) {
        QString address = QString("%1:%2").arg(client->peerAddress().toString()).arg(client->peerPort());

        // Disconnect all signals FIRST to prevent stale readyRead delivery
        client->disconnect(this);

        m_clients.removeOne(client);
        m_buffers.remove(client);
        client->deleteLater();

        emit clientDisconnected(address);
        emit logMessage(QString("Client disconnected: %1").arg(address));
    }
}

void TcpServer::onReadyRead()
{
    QTcpSocket *client = qobject_cast<QTcpSocket*>(sender());
    if (!client) return;

    // Append to buffer
    m_buffers[client].append(client->readAll());

    // Process complete lines (commands end with \n)
    while (m_clients.contains(client)) {
        int idx = m_buffers[client].indexOf('\n');
        if (idx < 0) break;

        QByteArray line = m_buffers[client].left(idx).trimmed();
        m_buffers[client].remove(0, idx + 1);

        if (line.isEmpty()) continue;

        emit commandReceived(QString::fromUtf8(line));

        // Parse JSON command
        QJsonParseError parseError;
        QJsonDocument doc = QJsonDocument::fromJson(line, &parseError);

        if (parseError.error != QJsonParseError::NoError) {
            sendResponse(client, makeError(QString("JSON parse error: %1").arg(parseError.errorString())));
            continue;
        }
        if (!doc.isObject()) {
            sendResponse(client, makeError("Invalid command format: expected JSON object"));
            continue;
        }

        QJsonObject cmd = doc.object();
        const QString requestId = ensureRequestId(cmd);
        QString cmdName = cmd["cmd"].toString().toLower();

        // Log received command. Filter removed 2026-05-16 for libusb stress
        // diagnosis — we need to see every cmd including getTemperature so the
        // [FREQ/1s] op-frequency log lines can be correlated with TCP traffic.
        {
            QString cmdStr = QJsonDocument(cmd).toJson(QJsonDocument::Compact);
            qInfo() << "[TCP] RX <<" << cmdStr;
        }

        // Echo back cmd and serial in every response so clients can match
        // responses to requests without relying on FIFO ordering
        QString origCmd = cmd["cmd"].toString();
        QString origSerial = cmd["serial"].toString();

        if (isAsyncCommand(cmdName)) {
            // Heavy PythonBridge commands: run in thread pool, respond when done
            auto guard = m_asyncGuard;
            QPointer<QTcpSocket> clientPtr(client);
            bool isExclusive = (cmdName == "poweron" || cmdName == "poweroff");

            QtConcurrent::run([this, guard, clientPtr, cmd, origCmd, origSerial,
                               requestId, isExclusive]() {
                if (!guard->load()) return;

                // powerOn/powerOff resets shared SPI/I2C controllers — take exclusive
                // lock so no sendImage/getTemp runs during initialization.
                // Other commands take shared lock — can run concurrently with each other.
                bool lockHeld = false;
                bool lockTimedOut = false;
                if (m_serializeUsb) {
                    if (isExclusive) {
                        qInfo() << "[TCP] Waiting for exclusive lock:" << origCmd;
                        lockHeld = m_deviceLock.tryLockForWrite(
                            m_corneaWidget->powerDeadlineMs());
                        lockTimedOut = !lockHeld;
                        if (lockHeld) {
                            qInfo() << "[TCP] Acquired exclusive lock:" << origCmd;
                        }
                    } else {
                        m_deviceLock.lockForRead();
                        lockHeld = true;
                    }
                }

                QJsonObject response;
                if (lockTimedOut) {
                    const QString timeout = QStringLiteral(
                        "COMMAND_TIMEOUT: exclusive device lock exceeded driver deadline");
                    m_corneaWidget->markPowerStateUnknownBySerial(
                        origSerial, timeout);
                    response = makeError(timeout);
                    response["timeout_ms"] = m_corneaWidget->powerDeadlineMs();
                    response["deviceState"] = QStringLiteral("unknown");
                } else {
                    try {
                        response = processCommand(cmd);
                    } catch (const std::exception &e) {
                        response = makeError(QString("Exception: %1").arg(e.what()));
                    } catch (...) {
                        response = makeError("Unknown exception in async command");
                    }
                }

                if (lockHeld) {
                    m_deviceLock.unlock();
                }
                if (lockHeld && isExclusive) {
                    qInfo() << "[TCP] Released exclusive lock:" << origCmd;
                }

                // Always echo cmd+serial so client can match response
                response["cmd"] = origCmd;
                if (!origSerial.isEmpty()) response["serial"] = origSerial;
                response["requestId"] = requestId;

                QMetaObject::invokeMethod(this, [this, guard, clientPtr, response]() {
                    if (!guard->load()) return;
                    if (clientPtr && m_clients.contains(clientPtr.data())) {
                        sendResponse(clientPtr.data(), response);
                    }
                }, Qt::QueuedConnection);
            });
        } else {
            // Light commands: process on main thread
            QJsonObject response = processCommand(cmd);
            response["cmd"] = origCmd;
            if (!origSerial.isEmpty()) response["serial"] = origSerial;
            response["requestId"] = requestId;
            sendResponse(client, response);
        }
    }
}

bool TcpServer::isAsyncCommand(const QString &cmdName)
{
    static const QSet<QString> asyncCommands = {
        "poweron", "poweroff",
        "sendimage", "sendimagebyname",
        "gettemperature", "getpanelid",
        "getversions",
        "setbrightness", "getpower"
    };
    return asyncCommands.contains(cmdName);
}

QJsonObject TcpServer::processCommand(const QJsonObject &cmd)
{
    QString cmdName = cmd["cmd"].toString().toLower();

    if (cmdName == "poweron") {
        return handlePowerOn(cmd);
    } else if (cmdName == "poweroff") {
        return handlePowerOff(cmd);
    } else if (cmdName == "sendimage") {
        return handleSendImage(cmd);
    } else if (cmdName == "setbrightness") {
        return handleSetBrightness(cmd);
    } else if (cmdName == "setflip") {
        return handleSetFlip(cmd);
    } else if (cmdName == "isconnected") {
        return handleIsConnected(cmd);
    } else if (cmdName == "getpanelid") {
        return handleGetPanelId(cmd);
    } else if (cmdName == "gettemperature") {
        return handleGetTemperature(cmd);
    } else if (cmdName == "getpower") {
        return handleGetPower(cmd);
    } else if (cmdName == "getversions") {
        return handleGetVersions(cmd);
    } else if (cmdName == "getstatus") {
        return handleGetStatus(cmd);
    } else if (cmdName == "listdevices") {
        return handleListDevices(cmd);
    } else if (cmdName == "refreshdevices") {
        return handleRefreshDevices(cmd);
    } else if (cmdName == "listimages") {
        return handleListImages(cmd);
    } else if (cmdName == "sendimagebyname") {
        return handleSendImageByName(cmd);
    } else {
        return makeError(QString("Unknown command: %1").arg(cmdName));
    }
}

QJsonObject TcpServer::handlePowerOn(const QJsonObject &params)
{
    QString serial = params["serial"].toString();
    if (serial.isEmpty()) {
        return makeError("Missing 'serial' parameter");
    }

    QString variant = params["variant"].toString();
    const QString requestId = params.value(QStringLiteral("requestId")).toString();
    QElapsedTimer powerClock;
    powerClock.start();
    ApiResult power = m_corneaWidget->powerOnBySerialEx(serial, variant, requestId);
    if (!power.success) {
        QJsonObject response = makeError(power.error);
        applyApiResultMetadata(response, power, serial, requestId);
        return response;
    }

    // Apply a safe default brightness synchronously before returning. RJ1
    // hardware powers up at ~0.5 (full default) on every fresh connect; the
    // GUI path masks that by hooking the `connected` signal and calling
    // setBrightness from onControllerConnected — but that slot fires on the
    // GUI thread via QueuedConnection, so a TCP client that immediately
    // chains powerOn → sendImage races ahead with the hardware default
    // still in effect and trips the APL_EXCEEDED guard (0.5 brightness × any
    // non-trivial pattern > 0.06 limit). Call setBrightness directly on the
    // worker thread so the brightness is settled before this response goes
    // back. Optional "brightness" param lets the client override.
    constexpr double kDefaultBrightness = 0.03;
    double level = params.contains("brightness")
        ? params["brightness"].toDouble(kDefaultBrightness)
        : kDefaultBrightness;
    const int remainingPowerMs = qMax(0, m_corneaWidget->powerDeadlineMs()
                                         - int(powerClock.elapsed()));
    if (remainingPowerMs <= 0) {
        const QString timeout = QStringLiteral(
            "COMMAND_TIMEOUT: Power ON post-transition work exceeded driver deadline");
        m_corneaWidget->markPowerStateUnknownBySerial(serial, timeout);
        QJsonObject response = makeError(timeout);
        response["timeout_ms"] = m_corneaWidget->powerDeadlineMs();
        response["deviceState"] = QStringLiteral("unknown");
        response["serial"] = serial;
        response["requestId"] = requestId;
        return response;
    }
    ApiResult brightness = m_corneaWidget->setBrightnessBySerialEx(
        serial, level, false, remainingPowerMs);
    if (!brightness.success) {
        if (brightness.errorCode == QStringLiteral("COMMAND_TIMEOUT")
            || brightness.errorCode == QStringLiteral("TEMPERATURE_CHECK_PENDING")
            || brightness.errorCode == QStringLiteral("TEMPERATURE_INVALID")
            || brightness.errorCode == QStringLiteral("RECOVERY_IN_PROGRESS")
            || brightness.errorCode == QStringLiteral("RECOVERY_FAILED")) {
            if (brightness.errorCode == QStringLiteral("COMMAND_TIMEOUT")
                || brightness.errorCode == QStringLiteral("RECOVERY_IN_PROGRESS")
                || brightness.errorCode == QStringLiteral("RECOVERY_FAILED")) {
                m_corneaWidget->markPowerStateUnknownBySerial(serial, brightness.error);
            }
            QJsonObject response = makeError(brightness.error);
            applyApiResultMetadata(response, brightness, serial, requestId);
            return response;
        }
        QJsonObject response = makeSuccess();
        response["warning"] = true;
        response["warningCode"] = QStringLiteral("BRIGHTNESS_SET_FAILED");
        response["warningMessage"] = brightness.error.isEmpty()
            ? m_corneaWidget->lastErrorForSerial(serial) : brightness.error;
        response["deviceState"] = brightness.deviceState.isEmpty()
            ? m_corneaWidget->deviceStateBySerial(serial) : brightness.deviceState;
        response["requestId"] = requestId;
        response["serial"] = serial;
        return response;
    }

    QJsonObject response = makeSuccess();
    response["deviceState"] = power.deviceState.isEmpty()
        ? m_corneaWidget->deviceStateBySerial(serial) : power.deviceState;
    applyApiResultMetadata(response, power, serial, requestId);
    return response;
}

QJsonObject TcpServer::handlePowerOff(const QJsonObject &params)
{
    QString serial = params["serial"].toString();
    if (serial.isEmpty()) {
        return makeError("Missing 'serial' parameter");
    }

    const QString requestId = params.value(QStringLiteral("requestId")).toString();
    ApiResult power = m_corneaWidget->powerOffBySerialEx(serial, requestId);
    if (power.success) {
        QJsonObject response = makeSuccess();
        response["deviceState"] = power.deviceState.isEmpty()
            ? m_corneaWidget->deviceStateBySerial(serial) : power.deviceState;
        applyApiResultMetadata(response, power, serial, requestId);
        return response;
    }
    QJsonObject response = makeError(power.error);
    applyApiResultMetadata(response, power, serial, requestId);
    return response;
}

QJsonObject TcpServer::handleSendImage(const QJsonObject &params)
{
    QString serial = params["serial"].toString();
    QString path = params["path"].toString();

    if (serial.isEmpty()) {
        return makeError("Missing 'serial' parameter");
    }
    if (path.isEmpty()) {
        return makeError("Missing 'path' parameter");
    }

    ApiResult result = m_corneaWidget->sendImageBySerialEx(serial, path);
    if (result.success) {
        QJsonObject response = makeSuccess();
        applyApiResultMetadata(response, result, serial,
                               params.value(QStringLiteral("requestId")).toString());
        return response;
    } else {
        QJsonObject response = makeError(result.error);
        applyApiResultMetadata(response, result, serial,
                               params.value(QStringLiteral("requestId")).toString());
        return response;
    }
}

QJsonObject TcpServer::handleSetBrightness(const QJsonObject &params)
{
    QString serial = params["serial"].toString();
    if (serial.isEmpty()) {
        return makeError("Missing 'serial' parameter");
    }

    if (!params.contains("level")) {
        return makeError("Missing 'level' parameter");
    }
    double level = params["level"].toDouble();

    // Set brightness and start background protection monitoring. Transport
    // failures use the same per-serial recovery coordinator as Power/image.
    ApiResult result = m_corneaWidget->setBrightnessBySerialEx(serial, level);
    if (result.success) {
        QJsonObject response = makeSuccess();
        applyApiResultMetadata(response, result, serial,
                               params.value(QStringLiteral("requestId")).toString());
        return response;
    }
    QJsonObject response = makeError(result.error);
    applyApiResultMetadata(response, result, serial,
                           params.value(QStringLiteral("requestId")).toString());
    return response;
}

QJsonObject TcpServer::handleSetFlip(const QJsonObject &params)
{
    QString serial = params["serial"].toString();
    if (serial.isEmpty()) {
        return makeError("Missing 'serial' parameter");
    }

    bool xFlip = params["x"].toBool(false);
    bool yFlip = params["y"].toBool(false);

    bool result = m_corneaWidget->setFlipBySerial(serial, xFlip, yFlip);
    if (result) {
        return makeSuccess();
    } else {
        return makeError(QString("Failed to set flip for device: %1").arg(serial));
    }
}

QJsonObject TcpServer::handleIsConnected(const QJsonObject &params)
{
    QString serial = params["serial"].toString();
    if (serial.isEmpty()) {
        return makeError("Missing 'serial' parameter");
    }

    bool connected = m_corneaWidget->isConnectedBySerial(serial);
    QJsonObject data;
    data["connected"] = connected;
    return makeSuccess(data);
}

QJsonObject TcpServer::handleGetPanelId(const QJsonObject &params)
{
    QString serial = params["serial"].toString();
    if (serial.isEmpty()) {
        return makeError("Missing 'serial' parameter");
    }

    QString panelId = m_corneaWidget->getPanelIdBySerial(serial);
    QJsonObject data;
    data["panelId"] = panelId;
    return makeSuccess(data);
}

QJsonObject TcpServer::handleGetTemperature(const QJsonObject &params)
{
    QString serial = params["serial"].toString();
    if (serial.isEmpty()) {
        return makeError("Missing 'serial' parameter");
    }

    const QString requestId = params.value(QStringLiteral("requestId")).toString();
    double temp = m_corneaWidget->getTemperatureBySerial(serial);
    const QVariantMap status = m_corneaWidget->temperatureStatusBySerial(serial);
    const QString health = status.value("temperatureHealth", "Unknown").toString();
    const bool invalidCandidate = !std::isfinite(temp) || temp <= -30.0;
    if (health == QStringLiteral("Invalid") || invalidCandidate
        || health == QStringLiteral("Suspect")) {
        const bool pending = health == QStringLiteral("Suspect");
        QJsonObject response = makeError(pending
            ? QString("TEMPERATURE_CHECK_PENDING: RJ1 confirmation pending at %1 C")
                  .arg(temp, 0, 'f', 1)
            : QString("TEMPERATURE_INVALID: INVALID_TEMPERATURE: invalid RJ1 temperature %1 C")
                  .arg(temp, 0, 'f', 1));
        response["errorCode"] = pending
            ? QStringLiteral("TEMPERATURE_CHECK_PENDING")
            : QStringLiteral("TEMPERATURE_INVALID");
        response["serial"] = serial;
        response["requestId"] = requestId;
        response["deviceState"] = m_corneaWidget->deviceStateBySerial(serial);
        response["temperatureHealth"] = health;
        response["temperature_health"] = health;
        response["temperature"] = temp;
        response["temperatureAgeMs"] = status.value("temperatureAgeMs", -1).toLongLong();
        return response;
    }

    QJsonObject data;
    data["temperature"] = temp;
    data["temperatureHealth"] = status.value("temperatureHealth", "Unknown").toString();
    data["temperature_health"] = status.value("temperature_health", "Unknown").toString();
    data["temperatureAgeMs"] = status.value("temperatureAgeMs", -1).toLongLong();
    data["lastValidTemperature"] = status.value("lastValidTemperature", -999.0).toDouble();
    data["lastValidAgeMs"] = status.value("lastValidAgeMs", -1).toLongLong();
    data["temperatureGeneration"] = static_cast<qint64>(status.value("temperatureGeneration", 0).toULongLong());
    QJsonObject response = makeSuccess(data);
    response["requestId"] = requestId;
    response["serial"] = serial;
    response["deviceState"] = m_corneaWidget->deviceStateBySerial(serial);
    return response;
}

QJsonObject TcpServer::handleGetPower(const QJsonObject &params)
{
    QString serial = params["serial"].toString();
    if (serial.isEmpty()) {
        return makeError("Missing 'serial' parameter");
    }

    QVariantMap p = m_corneaWidget->getPowerBySerial(serial);
    const QString requestId = params.value(QStringLiteral("requestId")).toString();
    if (p.contains("temperature_error")) {
        QJsonObject response = makeError(p.value("temperature_error").toString());
        response["errorCode"] = p.value("temperatureHealth").toString() == QStringLiteral("Invalid")
            ? QStringLiteral("TEMPERATURE_INVALID")
            : QStringLiteral("TEMPERATURE_CHECK_PENDING");
        response["serial"] = serial;
        response["requestId"] = requestId;
        response["deviceState"] = m_corneaWidget->deviceStateBySerial(serial);
        response["temperatureHealth"] = p.value("temperatureHealth", "Unknown").toString();
        response["temperature"] = p.value("temperature", -999.0).toDouble();
        response["temperatureAgeMs"] = p.value("temperatureAgeMs", -1).toLongLong();
        return response;
    }
    const QString powerError = p.value("power_error").toString().trimmed();
    if (!powerError.isEmpty()) {
        QJsonObject response = makeError(QString("POWER_READ_FAILED: %1").arg(powerError));
        response["serial"] = serial;
        response["requestId"] = requestId;
        response["deviceState"] = m_corneaWidget->deviceStateBySerial(serial);
        return response;
    }

    bool vsysConverted = false;
    bool vddioConverted = false;
    const double vsys = p.value("vsys_power_mw").toDouble(&vsysConverted);
    const double vddio = p.value("vddio_power_mw").toDouble(&vddioConverted);
    if (!p.contains("vsys_power_mw") || !vsysConverted
        || !std::isfinite(vsys) || vsys == -999.0) {
        return makeError("POWER_READ_FAILED: invalid or missing vsys_power_mw");
    }
    if (!p.contains("vddio_power_mw") || !vddioConverted
        || !std::isfinite(vddio) || vddio == -999.0) {
        return makeError("POWER_READ_FAILED: invalid or missing vddio_power_mw");
    }

    QJsonObject data;
    data["vsys_power_mw"] = vsys;
    data["vddio_power_mw"] = vddio;
    const QVariantMap status = m_corneaWidget->temperatureStatusBySerial(serial);
    data["temperatureHealth"] = status.value("temperatureHealth", "Unknown").toString();
    data["temperature"] = status.value("temperature", -999.0).toDouble();
    data["temperatureAgeMs"] = status.value("temperatureAgeMs", -1).toLongLong();
    QJsonObject response = makeSuccess(data);
    response["requestId"] = requestId;
    response["serial"] = serial;
    response["deviceState"] = m_corneaWidget->deviceStateBySerial(serial);
    return response;
}

QJsonObject TcpServer::handleGetVersions(const QJsonObject &params)
{
    const QString serial = params.value(QStringLiteral("serial")).toString().trimmed();
    QVariantMap packageVersions;
    if (!serial.isEmpty()) {
        packageVersions = m_corneaWidget->getPackageVersionsBySerial(serial);
    }

    const QString arDisplayLabVersion =
        packageVersions.value(QStringLiteral("ar_display_lab_lib")).toString().trimmed();
    const QVariant rj1VersionValue = packageVersions.contains(QStringLiteral("rj1lib_external"))
        ? packageVersions.value(QStringLiteral("rj1lib_external"))
        : packageVersions.value(QStringLiteral("rj1lib"));
    const QString rj1ExternalVersion = rj1VersionValue.toString().trimmed();

    QJsonObject data;
    data[QStringLiteral("software_version")] = QCoreApplication::applicationVersion();
    data[QStringLiteral("ar_display_lab_lib")] = arDisplayLabVersion;
    data[QStringLiteral("rj1lib_external")] = rj1ExternalVersion;

    if (serial.isEmpty()) {
        QJsonObject response = makeError(QStringLiteral("Missing 'serial' parameter"));
        response[QStringLiteral("data")] = data;
        return response;
    }

    return makeSuccess(data);
}
QJsonObject TcpServer::handleGetStatus(const QJsonObject &params)
{
    const QString requestId = params.value(QStringLiteral("requestId")).toString();

    QJsonArray devices;
    QStringList serials = m_corneaWidget->getDeviceSerials();

    for (const QString &serial : serials) {
        QJsonObject dev;
        dev["serial"] = serial;
        dev["connected"] = m_corneaWidget->isConnectedBySerial(serial);
        dev["panelId"] = m_corneaWidget->getPanelIdBySerial(serial);
        dev["variant"] = m_corneaWidget->getVariantBySerial(serial);
        dev["deviceState"] = m_corneaWidget->deviceStateBySerial(serial);
        dev["sessionState"] = m_corneaWidget->sessionStateBySerial(serial);
        const QVariantMap temperature = m_corneaWidget->temperatureStatusBySerial(serial);
        dev["temperatureHealth"] = temperature.value("temperatureHealth", "Unknown").toString();
        dev["temperature_health"] = temperature.value("temperature_health", "Unknown").toString();
        dev["temperature"] = temperature.value("temperature", -999.0).toDouble();
        dev["temperatureAgeMs"] = temperature.value("temperatureAgeMs", -1).toLongLong();
        dev["lastValidTemperature"] = temperature.value("lastValidTemperature", -999.0).toDouble();
        dev["lastValidAgeMs"] = temperature.value("lastValidAgeMs", -1).toLongLong();
        dev["temperatureGeneration"] = static_cast<qint64>(temperature.value("temperatureGeneration", 0).toULongLong());
        devices.append(dev);
    }

    QJsonObject data;
    data["deviceCount"] = devices.size();
    data["devices"] = devices;
    QJsonObject response = makeSuccess(data);
    response["requestId"] = requestId;
    return response;
}

QJsonObject TcpServer::handleListDevices(const QJsonObject &params)
{
    Q_UNUSED(params);

    QStringList serials = m_corneaWidget->getDeviceSerials();
    QJsonArray arr;
    for (const QString &s : serials) {
        arr.append(s);
    }

    QJsonObject data;
    data["devices"] = arr;
    return makeSuccess(data);
}

QJsonObject TcpServer::handleRefreshDevices(const QJsonObject &params)
{
    Q_UNUSED(params);

    // Don't actually re-enumerate when called over TCP. Operator stations
    // (qiutaiController flows etc.) call refreshDevices between tests, but
    // refreshDevices() destroys all instances and re-pre-inits — that
    // destroys live full-init instances created by my powerOnDirect path
    // (variant: F33L cycles) and leaves pyftdi handles in a state where
    // every subsequent pre-init fails. Operators were left with a station
    // that "powered on once" and then nothing worked. UI button still
    // does the real refresh; TCP cmd just reports current count.
    int count = m_corneaWidget->getDeviceSerials().size();

    QJsonObject data;
    data["deviceCount"] = count;
    return makeSuccess(data);
}

QJsonObject TcpServer::handleListImages(const QJsonObject &params)
{
    Q_UNUSED(params);
    QStringList names = m_corneaWidget->getImageNames();
    QJsonArray arr;
    for (const QString &name : names) {
        arr.append(name);
    }
    QJsonObject data;
    data["images"] = arr;
    data["count"] = arr.size();
    return makeSuccess(data);
}

QJsonObject TcpServer::handleSendImageByName(const QJsonObject &params)
{
    QString serial = params["serial"].toString();
    QString name = params["name"].toString();

    if (serial.isEmpty())
        return makeError("Missing 'serial' parameter");
    if (name.isEmpty())
        return makeError("Missing 'name' parameter");

    QImage image = m_corneaWidget->getImageByName(name);
    if (image.isNull())
        return makeError(QString("Image not found: %1").arg(name));

    ApiResult result = m_corneaWidget->sendImageBySerialEx(serial, image);
    if (result.success)
    {
        QJsonObject response = makeSuccess();
        applyApiResultMetadata(response, result, serial,
                               params.value(QStringLiteral("requestId")).toString());
        return response;
    }
    QJsonObject response = makeError(result.error);
    applyApiResultMetadata(response, result, serial,
                           params.value(QStringLiteral("requestId")).toString());
    return response;
}

QJsonObject TcpServer::makeSuccess(const QVariant &data)
{
    QJsonObject obj;
    obj["success"] = true;

    if (data.isValid()) {
        if (data.type() == QVariant::Map) {
            obj["data"] = QJsonObject::fromVariantMap(data.toMap());
        } else if (data.canConvert<QJsonObject>()) {
            obj["data"] = data.toJsonObject();
        }
    }

    return obj;
}

QJsonObject TcpServer::makeError(const QString &message)
{
    QJsonObject obj;
    obj["success"] = false;
    obj["error"] = message;
    if (message.contains(QStringLiteral("COMMAND_TIMEOUT"))) {
        obj["errorCode"] = QStringLiteral("COMMAND_TIMEOUT");
    } else if (message.contains(QStringLiteral("RECOVERY_IN_PROGRESS"))) {
        obj["errorCode"] = QStringLiteral("RECOVERY_IN_PROGRESS");
    } else if (message.contains(QStringLiteral("RECOVERY_FAILED"))) {
        obj["errorCode"] = QStringLiteral("RECOVERY_FAILED");
    } else if (message.contains(QStringLiteral("TEMPERATURE_CHECK_PENDING"))) {
        obj["errorCode"] = QStringLiteral("TEMPERATURE_CHECK_PENDING");
    } else if (message.contains(QStringLiteral("TEMPERATURE_INVALID"))) {
        obj["errorCode"] = QStringLiteral("TEMPERATURE_INVALID");
    } else if (message.contains(QStringLiteral("USB_BUSY_TIMEOUT"))) {
        obj["errorCode"] = QStringLiteral("USB_BUSY_TIMEOUT");
    } else if (message.contains(QStringLiteral("USB_TRANSPORT_LOST"))) {
        obj["errorCode"] = QStringLiteral("USB_TRANSPORT_LOST");
    } else if (message.contains(QStringLiteral("SERIAL_NOT_FOUND"))) {
        obj["errorCode"] = QStringLiteral("SERIAL_NOT_FOUND");
    } else if (message.contains(QStringLiteral("SERIAL_MISMATCH"))) {
        obj["errorCode"] = QStringLiteral("SERIAL_MISMATCH");
    } else if (message.contains(QStringLiteral("BRIGHTNESS_SET_FAILED"))) {
        obj["errorCode"] = QStringLiteral("BRIGHTNESS_SET_FAILED");
    } else if (message.contains(QStringLiteral("IMAGE_TRANSFER_FAILED"))) {
        obj["errorCode"] = QStringLiteral("IMAGE_TRANSFER_FAILED");
    } else if (message.contains(QStringLiteral("INVALID_TEMPERATURE"))) {
        obj["errorCode"] = QStringLiteral("INVALID_TEMPERATURE");
    } else if (message.contains(QStringLiteral("POWER_READ_FAILED"))) {
        obj["errorCode"] = QStringLiteral("POWER_READ_FAILED");
    }
    return obj;
}

void TcpServer::sendResponse(QTcpSocket *client, const QJsonObject &response)
{
    if (!client || client->state() == QAbstractSocket::UnconnectedState) {
        qWarning() << "[TCP] Cannot send response: client disconnected";
        return;
    }

    QJsonDocument doc(response);
    QByteArray data = doc.toJson(QJsonDocument::Compact) + "\n";

    // Log sent response. Filter removed 2026-05-16 for libusb stress diagnosis.
    qInfo() << "[TCP] TX >>" << data.trimmed();

    client->write(data);
    client->flush();

    emit responseSent(QString::fromUtf8(data.trimmed()));
}
