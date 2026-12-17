#include "corneacontroller.h"
#include "pythonbridge.h"

#include <QDebug>
#include <QThread>
#include <QtConcurrent>
#include <cmath>
#include <limits>
#include <mutex>

CorneaController::CorneaController(PythonBridge *sharedBridge, QObject *parent)
    : QObject(parent)
    , m_bridge(sharedBridge)
    , m_tempPollTimer(new QTimer(this))
    , m_poweredOn(false)
    , m_currentBrightness(0.03)
    , m_currentXFlip(false)
    , m_currentYFlip(false)
    , m_instanceId(-1)
    , m_deviceIndex(-1)
{
    m_cacheClock.start();
    QObject::connect(m_tempPollTimer, &QTimer::timeout,
                     this, &CorneaController::onTemperaturePollTimeout);
    // PythonBridge invalidates a worker generation before stopping it.  This
    // queued notification is the controller's source of truth for a
    // transport fault; a cached boolean must never keep reporting On after
    // the USB session has become unknown.
    QObject::connect(m_bridge, &PythonBridge::sessionStateChanged,
                     this, [this](const QString &serial, const QString &state,
                                  quint64 generation, const QString &error) {
        if (serial.isEmpty() || serial != m_deviceSerial
            || state == QStringLiteral("Ready")
            || generation != m_bridge->workerGeneration(m_instanceId)) {
            return;
        }
        m_powerState = PowerState::Unknown;
        m_poweredOn = false;
        emit deviceStateChanged(QStringLiteral("unknown"));
        emit powerStateChanged(false); // compatibility: false means not On
        if (!error.isEmpty()) emit errorOccurred(error);
    }, Qt::QueuedConnection);
}

QString CorneaController::deviceState() const
{
    switch (m_powerState) {
    case PowerState::On: return QStringLiteral("on");
    case PowerState::Off: return QStringLiteral("off");
    case PowerState::Unknown: return QStringLiteral("unknown");
    }
    return QStringLiteral("unknown");
}

void CorneaController::markPowerStateUnknown(const QString &reason)
{
    m_poweredOn = false;
    m_powerState = PowerState::Unknown;
    if (!reason.trimmed().isEmpty()) {
        setLastError(reason);
    }
    emit deviceStateChanged(QStringLiteral("unknown"));
    // Keep the legacy signal truthful: false means the rails are not known
    // to be on, while deviceStateChanged carries the distinction from Off.
    emit powerStateChanged(false);
}

CorneaController::~CorneaController()
{
    stopTemperaturePolling();
    disconnect();
}

QString CorneaController::lastError() const
{
    QMutexLocker lock(&m_lastErrorMutex);
    return m_lastError;
}

void CorneaController::setLastError(const QString &error)
{
    QMutexLocker lock(&m_lastErrorMutex);
    m_lastError = error;
}

CorneaController::TemperatureHealth CorneaController::temperatureHealth() const
{
    QMutexLocker lock(&m_temperatureMutex);
    return m_temperatureHealth;
}

QString CorneaController::temperatureHealthName() const
{
    switch (temperatureHealth()) {
    case TemperatureHealth::Valid:   return QStringLiteral("Valid");
    case TemperatureHealth::Suspect: return QStringLiteral("Suspect");
    case TemperatureHealth::Invalid: return QStringLiteral("Invalid");
    case TemperatureHealth::Unknown: return QStringLiteral("Unknown");
    }
    return QStringLiteral("Unknown");
}

double CorneaController::observedTemperature() const
{
    QMutexLocker lock(&m_temperatureMutex);
    return m_observedTemperature;
}

double CorneaController::lastValidTemperature() const
{
    QMutexLocker lock(&m_temperatureMutex);
    return m_lastValidTemperature;
}

qint64 CorneaController::observedTemperatureAgeMs() const
{
    QMutexLocker lock(&m_temperatureMutex);
    return m_observedTemperatureAtMs < 0
        ? -1 : qMax<qint64>(0, m_cacheClock.elapsed() - m_observedTemperatureAtMs);
}

qint64 CorneaController::lastValidTemperatureAgeMs() const
{
    QMutexLocker lock(&m_temperatureMutex);
    return m_lastValidTemperatureAtMs < 0
        ? -1 : qMax<qint64>(0, m_cacheClock.elapsed() - m_lastValidTemperatureAtMs);
}

int CorneaController::temperatureInvalidCount() const
{
    QMutexLocker lock(&m_temperatureMutex);
    return m_temperatureInvalidCount;
}

quint64 CorneaController::temperatureGeneration() const
{
    QMutexLocker lock(&m_temperatureMutex);
    return m_temperatureGeneration;
}

quint64 CorneaController::automaticOffGeneration() const
{
    return temperatureAutoOffGeneration();
}

quint64 CorneaController::temperatureAutoOffGeneration() const
{
    QMutexLocker lock(&m_temperatureMutex);
    return m_temperatureAutoOffGeneration;
}

QVariantMap CorneaController::temperatureStatus() const
{
    QMutexLocker lock(&m_temperatureMutex);
    const qint64 now = m_cacheClock.elapsed();
    QString health;
    switch (m_temperatureHealth) {
    case TemperatureHealth::Valid:   health = QStringLiteral("Valid"); break;
    case TemperatureHealth::Suspect: health = QStringLiteral("Suspect"); break;
    case TemperatureHealth::Invalid: health = QStringLiteral("Invalid"); break;
    case TemperatureHealth::Unknown: health = QStringLiteral("Unknown"); break;
    }
    QVariantMap status;
    status[QStringLiteral("serial")] = m_deviceSerial;
    status[QStringLiteral("temperatureHealth")] = health;
    status[QStringLiteral("temperature_health")] = health;
    status[QStringLiteral("temperature")] = m_observedTemperature;
    status[QStringLiteral("temperatureAgeMs")] = m_observedTemperatureAtMs < 0
        ? -1 : qMax<qint64>(0, now - m_observedTemperatureAtMs);
    status[QStringLiteral("lastValidTemperature")] = m_lastValidTemperature;
    status[QStringLiteral("lastValidAgeMs")] = m_lastValidTemperatureAtMs < 0
        ? -1 : qMax<qint64>(0, now - m_lastValidTemperatureAtMs);
    status[QStringLiteral("temperatureInvalidCount")] = m_temperatureInvalidCount;
    status[QStringLiteral("temperatureGeneration")] = QVariant::fromValue(m_temperatureGeneration);
    status[QStringLiteral("automaticOffGeneration")] =
        QVariant::fromValue(m_temperatureAutoOffGeneration);
    return status;
}

void CorneaController::setTemperatureNearZeroThreshold(double thresholdC)
{
    QMutexLocker lock(&m_temperatureMutex);
    m_temperatureNearZeroThresholdC = qMax(0.0, thresholdC);
}

void CorneaController::setTemperatureConfirmationDelayMs(int delayMs)
{
    QMutexLocker lock(&m_temperatureMutex);
    m_temperatureConfirmationDelayMs = qMax(1, delayMs);
}

void CorneaController::setTemperatureFreshnessMs(int freshnessMs)
{
    QMutexLocker lock(&m_temperatureMutex);
    m_temperatureFreshnessMs = qMax<qint64>(1, freshnessMs);
}

bool CorneaController::isInvalidTemperature(double temperature) const
{
    QMutexLocker lock(&m_temperatureMutex);
    return !std::isfinite(temperature)
        || temperature <= -30.0
        || std::abs(temperature) < m_temperatureNearZeroThresholdC;
}

QString CorneaController::temperatureFailure(const QString &errorCode,
                                              const QString &operation,
                                              const QString &requestId) const
{
    const QVariantMap status = temperatureStatus();
    QString detail = QStringLiteral("%1: %2 serial=%3 temperature=%4 health=%5 "
                                    "generation=%6 invalid_count=%7")
        .arg(errorCode, operation, m_deviceSerial)
        .arg(status.value(QStringLiteral("temperature")).toDouble(), 0, 'g', 12)
        .arg(status.value(QStringLiteral("temperatureHealth")).toString())
        .arg(status.value(QStringLiteral("temperatureGeneration")).toULongLong())
        .arg(status.value(QStringLiteral("temperatureInvalidCount")).toInt());
    if (!requestId.trimmed().isEmpty()) {
        detail += QStringLiteral(" requestId=") + requestId;
    }
    return detail;
}

void CorneaController::resetTemperatureState(bool active, quint64 generation)
{
    {
        QMutexLocker lock(&m_temperatureMutex);
        m_temperatureActive = active;
        m_temperatureGeneration = generation;
        m_temperatureHealth = TemperatureHealth::Unknown;
        m_observedTemperature = -999.0;
        m_observedTemperatureAtMs = -1;
        m_lastValidTemperature = -999.0;
        m_lastValidTemperatureAtMs = -1;
        m_temperatureInvalidCount = 0;
        m_temperatureAutoOffGeneration = 0;
        m_temperatureConfirmationActive = false;
        m_temperatureAutoOffClaimed = false;
        m_temperatureWait.wakeAll();
    }
    {
        QMutexLocker lock(&m_tempCacheMutex);
        m_cachedRj1Temp = -999.0;
        m_lastValidRj1Temp = -999.0;
        m_hasRj1TemperatureObservation = false;
        m_lastRj1ReadMs = 0;
    }
}

void CorneaController::setTemperatureInactiveAfterPowerOff()
{
    QMutexLocker lock(&m_temperatureMutex);
    m_temperatureActive = false;
    m_temperatureConfirmationActive = false;
    m_temperatureWait.wakeAll();
}

void CorneaController::observeTemperature(double temperature,
                                          bool confirmationSample)
{
    const quint64 workerGeneration = m_bridge->workerGeneration(m_instanceId);
    const qint64 now = m_cacheClock.elapsed();
    const bool invalid = isInvalidTemperature(temperature);
    bool changed = false;
    bool startConfirmation = false;
    bool startAutomaticOff = false;
    bool retainedValidSample = false;
    TemperatureHealth health = TemperatureHealth::Unknown;
    quint64 generation = 0;
    QString serial;
    int invalidCount = 0;

    {
        QMutexLocker lock(&m_temperatureMutex);
        serial = m_deviceSerial;
        generation = m_temperatureGeneration;
        if (!m_temperatureActive || m_powerState != PowerState::On
            || m_instanceId < 0) {
            const QString message = QString(
                "[Temperature] serial=%1 generation=%2 raw=%3 "
                "diagnostic-only before active ready session")
                .arg(serial).arg(generation).arg(temperature, 0, 'g', 12);
            lock.unlock();
            emit logMessage(message);
            return;
        }
        if (generation == 0 || workerGeneration != generation) {
            const QString message = QString(
                "[Temperature] serial=%1 stale sample generation=%2 current=%3 "
                "raw=%4 discarded")
                .arg(serial).arg(workerGeneration).arg(generation)
                .arg(temperature, 0, 'g', 12);
            lock.unlock();
            emit logMessage(message);
            return;
        }

        m_observedTemperature = temperature;
        m_observedTemperatureAtMs = now;
        health = m_temperatureHealth;
        if (!invalid) {
            m_lastValidTemperature = temperature;
            m_lastValidTemperatureAtMs = now;
            if (health != TemperatureHealth::Invalid) {
                changed = health != TemperatureHealth::Valid;
                health = TemperatureHealth::Valid;
                m_temperatureHealth = health;
                m_temperatureInvalidCount = 0;
                m_temperatureConfirmationActive = false;
            } else if (confirmationSample) {
                // An isolated valid sample never clears a latched fault.
                retainedValidSample = true;
            }
            m_temperatureWait.wakeAll();
        } else if (health != TemperatureHealth::Invalid) {
            if (confirmationSample) {
                m_temperatureHealth = TemperatureHealth::Invalid;
                m_temperatureInvalidCount = qMax(2, m_temperatureInvalidCount + 1);
                m_temperatureConfirmationActive = false;
                changed = true;
                if (!m_temperatureAutoOffClaimed
                    || m_temperatureAutoOffGeneration != generation) {
                    m_temperatureAutoOffClaimed = true;
                    m_temperatureAutoOffGeneration = generation;
                    startAutomaticOff = true;
                }
            } else if (!m_temperatureConfirmationActive) {
                m_temperatureHealth = TemperatureHealth::Suspect;
                m_temperatureInvalidCount = 1;
                m_temperatureConfirmationActive = true;
                changed = true;
                startConfirmation = true;
            }
            health = m_temperatureHealth;
            m_temperatureWait.wakeAll();
        }
        health = m_temperatureHealth;
        invalidCount = m_temperatureInvalidCount;
    }

    if (retainedValidSample) {
        emit logMessage(QString("[Temperature] serial=%1 generation=%2 "
                                "raw=%3 valid sample retained while Invalid latch")
                            .arg(serial).arg(generation)
                            .arg(temperature, 0, 'g', 12));
    }
    emit logMessage(QString("[Temperature] serial=%1 generation=%2 raw=%3 "
                            "health=%4 invalid_count=%5 confirmation=%6")
                        .arg(serial).arg(generation)
                        .arg(temperature, 0, 'g', 12)
                        .arg(temperatureHealthName()).arg(invalidCount)
                        .arg(confirmationSample ? QStringLiteral("true")
                                                 : QStringLiteral("false")));
    if (changed) {
        emit temperatureHealthChanged(temperatureHealthName(), temperature, generation);
    }
    if (startConfirmation) {
        startTemperatureConfirmation(generation);
    }
    if (startAutomaticOff) {
        emit logMessage(QString("[Temperature] serial=%1 generation=%2 confirmed Invalid; "
                                "automatic Power Off claimed")
                            .arg(serial).arg(generation));
        QtConcurrent::run([this, generation]() {
            automaticTemperaturePowerOff(generation);
        });
    }
}

void CorneaController::startTemperatureConfirmation(quint64 generation)
{
    int delayMs = 0;
    int instanceId = -1;
    {
        QMutexLocker lock(&m_temperatureMutex);
        if (!m_temperatureActive || m_temperatureGeneration != generation
            || !m_temperatureConfirmationActive) return;
        delayMs = m_temperatureConfirmationDelayMs;
        instanceId = m_instanceId;
    }
    QtConcurrent::run([this, generation, delayMs, instanceId]() {
        QThread::msleep(static_cast<unsigned long>(delayMs));
        {
            QMutexLocker lock(&m_temperatureMutex);
            if (!m_temperatureActive || m_temperatureGeneration != generation
                || m_instanceId != instanceId || !m_temperatureConfirmationActive) {
                return;
            }
        }
        const double temperature = m_bridge->getLeaTemperature(instanceId);
        const qint64 now = m_cacheClock.elapsed();
        {
            QMutexLocker lock(&m_tempCacheMutex);
            m_cachedRj1Temp = temperature;
            m_hasRj1TemperatureObservation = true;
            m_lastRj1ReadMs = now;
            if (std::isfinite(temperature) && temperature > -30.0) {
                m_lastValidRj1Temp = temperature;
            }
        }
        observeTemperature(temperature, true);
    });
}

bool CorneaController::readFreshTemperature(double *temperature, int commandDeadlineMs)
{
    if (!temperature || !isConnected()) return false;
    const double value = commandDeadlineMs > 0
        ? m_bridge->getLeaTemperatureWithDeadline(m_instanceId, commandDeadlineMs)
        : m_bridge->getLeaTemperature(m_instanceId);
    const qint64 now = m_cacheClock.elapsed();
    {
        QMutexLocker lock(&m_tempCacheMutex);
        m_cachedRj1Temp = value;
        m_hasRj1TemperatureObservation = true;
        m_lastRj1ReadMs = now;
        if (std::isfinite(value) && value > -30.0) {
            m_lastValidRj1Temp = value;
        }
    }
    *temperature = value;
    observeTemperature(value);
    return true;
}

bool CorneaController::ensureTemperatureSafe(const QString &operation,
                                              int commandDeadlineMs,
                                              const QString &requestId)
{
    if (!isConnected() || !isPoweredOn()) return true;
    const int configuredDeadline = commandDeadlineMs > 0
        ? commandDeadlineMs : m_bridge->powerDeadlineMs();
    QElapsedTimer deadline;
    deadline.start();
    const auto rejectTemperatureCommand =
        [this, &operation, &requestId](const QString &errorCode,
                                       const QString &detail,
                                       bool held) -> bool {
        const QVariantMap status = temperatureStatus();
        emit logMessage(QString("[Temperature] serial=%1 generation=%2 %3 operation=%4 "
                                "error=%5 requestId=%6")
                            .arg(m_deviceSerial)
                            .arg(status.value(QStringLiteral("temperatureGeneration"))
                                     .toULongLong())
                            .arg(held ? QStringLiteral("held/rejected")
                                      : QStringLiteral("rejected"))
                            .arg(operation, errorCode, requestId));
        setLastError(detail);
        emit errorOccurred(detail);
        return false;
    };

    for (;;) {
        bool needFreshRead = false;
        int waitMs = 0;
        {
            QMutexLocker lock(&m_temperatureMutex);
            const qint64 now = m_cacheClock.elapsed();
            const qint64 age = m_lastValidTemperatureAtMs < 0
                ? std::numeric_limits<qint64>::max()
                : now - m_lastValidTemperatureAtMs;
            if (!m_temperatureActive) return true;
            if (m_temperatureHealth == TemperatureHealth::Invalid) {
                lock.unlock();
                const QString detail = temperatureFailure(
                    QStringLiteral("TEMPERATURE_INVALID"), operation, requestId);
                return rejectTemperatureCommand(QStringLiteral("TEMPERATURE_INVALID"),
                                                detail, false);
            }
            if (m_temperatureHealth == TemperatureHealth::Valid
                && age <= m_temperatureFreshnessMs) {
                return true;
            }
            if (m_temperatureHealth == TemperatureHealth::Suspect
                && m_temperatureConfirmationActive) {
                waitMs = qMax(0, configuredDeadline - int(deadline.elapsed()));
                if (waitMs > 0) {
                    m_temperatureWait.wait(&m_temperatureMutex, waitMs);
                    continue;
                }
                lock.unlock();
                const QString detail = temperatureFailure(
                    QStringLiteral("TEMPERATURE_CHECK_PENDING"), operation, requestId);
                return rejectTemperatureCommand(
                    QStringLiteral("TEMPERATURE_CHECK_PENDING"), detail, true);
            }
            needFreshRead = true;
        }
        if (!needFreshRead) continue;
        const int remainingMs = configuredDeadline - int(deadline.elapsed());
        if (remainingMs <= 0) {
            const QString detail = temperatureFailure(
                QStringLiteral("TEMPERATURE_CHECK_PENDING"), operation, requestId);
            return rejectTemperatureCommand(
                QStringLiteral("TEMPERATURE_CHECK_PENDING"), detail, true);
        }
        double temperature = -999.0;
        if (!readFreshTemperature(&temperature, remainingMs)) {
            const QString detail = temperatureFailure(
                QStringLiteral("TEMPERATURE_CHECK_PENDING"), operation, requestId);
            return rejectTemperatureCommand(
                QStringLiteral("TEMPERATURE_CHECK_PENDING"), detail, true);
        }
    }
}

void CorneaController::automaticTemperaturePowerOff(quint64 generation)
{
    {
        QMutexLocker lock(&m_temperatureMutex);
        if (m_temperatureGeneration != generation
            || m_temperatureHealth != TemperatureHealth::Invalid) return;
    }
    const bool success = powerOff();
    const QString detail = lastError();
    emit logMessage(QString("[Temperature] serial=%1 generation=%2 automatic Power Off "
                            "hardware_result=%3 deviceState=%4 error=%5")
                        .arg(m_deviceSerial).arg(generation)
                        .arg(success ? QStringLiteral("verified_off")
                                     : QStringLiteral("failed"))
                        .arg(deviceState()).arg(detail));
}

bool CorneaController::failWithError(const QString &error)
{
    const QString detail = error.trimmed().isEmpty()
        ? QStringLiteral("Controller operation failed")
        : error;
    setLastError(detail);
    emit errorOccurred(detail);
    return false;
}

bool CorneaController::connect(int deviceIndex, const QString &hardwareVariant,
                               const QString &expectedSerial)
{
    if (m_instanceId >= 0) {
        disconnect();
    }

    QString commandError;
    int instanceId = m_bridge->createDeviceInstance(
        deviceIndex, hardwareVariant, expectedSerial, &commandError);
    if (instanceId >= 0) {
        m_instanceId = instanceId;
        m_deviceIndex = deviceIndex;
        m_deviceSerial = m_bridge->getDeviceSerial(instanceId);
        if (m_deviceSerial.isEmpty()) {
            m_deviceSerial = expectedSerial;
        }
        m_currentBrightness = m_bridge->getBrightness(instanceId);
        m_poweredOn = true;
        m_powerState = PowerState::On;
        resetTemperatureState(true, m_bridge->workerGeneration(instanceId));
        setLastError(QString());

        emit connected();
        // Do NOT emit powerStateChanged(true) here. onControllerConnected
        // already pushes a setBrightness() on the 'connected' signal; emitting
        // powerStateChanged(true) too queues a SECOND back-to-back
        // setBrightness on the per-device worker, which races with rax_lib's
        // post-connect settling and leaves the Bx panel stuck displaying
        // black. powerStateChanged is reserved for pure power transitions
        // (powerOn / powerOff on an already-existing instance).
        emit logMessage(QString("Connected to device: %1").arg(getDeviceLabel()));

        // Pre-warm temperature cache: one synchronous HW read so the first
        // TCP getTemperature after powerOn returns a real value instead of
        // the -999 sentinel that would otherwise persist until the 5 s
        // background timer fires. Failure is non-fatal — cache stays -999,
        // same as previously. Cost: ~50–200 ms on the powerOn path.
        getRj1Temperature();
        if (!ensureTemperatureSafe(QStringLiteral("PowerOn"),
                                    m_bridge->powerDeadlineMs())) {
            return false;
        }
        return true;
    }

    return failWithError(commandError.isEmpty()
        ? QString("Failed to connect device %1").arg(deviceIndex)
        : commandError);
}

bool CorneaController::preInit(int deviceIndex, const QString &hardwareVariant,
                               const QString &expectedSerial)
{
    if (m_instanceId >= 0) {
        return true; // Already initialized
    }

    int instanceId = m_bridge->preInitDeviceInstance(deviceIndex, hardwareVariant, expectedSerial);
    if (instanceId >= 0) {
        m_instanceId = instanceId;
        m_deviceIndex = deviceIndex;
        m_deviceSerial = m_bridge->getDeviceSerial(instanceId);
        if (m_deviceSerial.isEmpty()) {
            m_deviceSerial = expectedSerial;
        }
        m_poweredOn = false; // FTDI ready but not powered on
        m_powerState = PowerState::Off;
        resetTemperatureState(false, m_bridge->workerGeneration(instanceId));
        setLastError(QString());

        emit logMessage(QString("Pre-init OK: %1 (FTDI ready)").arg(getDeviceLabel()));
        return true;
    }

    return false;
}

void CorneaController::disconnect()
{
    if (m_instanceId >= 0) {
        stopTemperaturePolling();
        resetTemperatureState(false, 0);
        m_bridge->destroyDeviceInstance(m_instanceId);

        QString label = getDeviceLabel();
        m_instanceId = -1;
        m_deviceIndex = -1;
        m_deviceSerial.clear();
        m_poweredOn = false;
        m_powerState = PowerState::Off;
        setLastError(QString());

        emit disconnected();
        emit logMessage(QString("Disconnected from device: %1").arg(label));
    }
}

bool CorneaController::isConnected() const
{
    bool hasInstanceId = m_instanceId >= 0;
    bool bridgeConnected = hasInstanceId && m_bridge->isDeviceConnected(m_instanceId);
    if (!bridgeConnected && hasInstanceId && m_powerState == PowerState::On) {
        // A worker can exit between two polls, before its queued state signal
        // reaches this controller.  Make the synchronous accessor truthful as
        // well as the signal-driven UI path.
        auto self = const_cast<CorneaController*>(this);
        self->m_powerState = PowerState::Unknown;
        self->m_poweredOn = false;
    }
    if (!bridgeConnected && hasInstanceId) {
        qDebug() << "CorneaController::isConnected: instanceId=" << m_instanceId
                 << "hasInstanceId=" << hasInstanceId
                 << "bridgeConnected=" << bridgeConnected;
    }
    return bridgeConnected;
}

bool CorneaController::isInitOk() const
{
    return m_instanceId >= 0 && m_bridge->isDeviceInitOk(m_instanceId);
}

QString CorneaController::getDeviceLabel() const
{
    if (m_deviceIndex < 0) {
        return QString("Not connected");
    }
    return QString("Index %1: %2").arg(m_deviceIndex).arg(m_deviceSerial);
}

bool CorneaController::attachArgo(int deviceIndex, const QString &variant, const QString &serial)
{
    QString error;
    const int instanceId = m_bridge->createDeviceInstance(deviceIndex, variant, serial, &error, true);
    if (instanceId < 0) return failWithError(error);

    m_instanceId = instanceId;
    m_deviceIndex = deviceIndex;
    m_deviceSerial = serial;
    m_argoVariant = variant;
    return true;
}

bool CorneaController::powerOnArgo(int deviceIndex, const QString &variant, const QString &serial)
{
    if (!m_argoPowerMutex.tryLock()) {
        return failWithError(QStringLiteral("RECOVERY_IN_PROGRESS: Argo power operation in progress"));
    }
    const std::unique_lock<QMutex> lock(m_argoPowerMutex, std::adopt_lock);
    if (isConnected() && isPoweredOn()) {
        if (variant != m_argoVariant) {
            return failWithError(QStringLiteral("HARDWARE_VARIANT_MISMATCH: power off before changing variant"));
        }
        return ensureTemperatureSafe(QStringLiteral("PowerOn"), m_bridge->powerDeadlineMs());
    }
    if (m_argoPowerPending || m_instanceId >= 0) {
        return failWithError(QStringLiteral("DUT_REMOVAL_UNCONFIRMED: verify powerOff before powering on again"));
    }
    m_argoPowerPending = true;
    if (!attachArgo(deviceIndex, variant, serial)) {
        m_argoPowerPending = false;
        return false;
    }

    // A new driver handle has not yet initialized a DUT. Keep it available
    // for explicit powerOff even if power sequencing or UCID reading fails.
    m_powerState = PowerState::Off;
    if (!powerOn()) {
        if (m_powerState == PowerState::Off) markPowerStateUnknown(lastError());
        return false;
    }
    emit connected();
    return true;
}

bool CorneaController::argoPowerOff(int deviceIndex, const QString &variant, const QString &serial)
{
    if (!m_argoPowerMutex.tryLock()) {
        return failWithError(QStringLiteral("RECOVERY_IN_PROGRESS: Argo power operation in progress"));
    }
    const std::unique_lock<QMutex> lock(m_argoPowerMutex, std::adopt_lock);
    m_argoPowerPending = true;
    if (!isConnected() || m_bridge->sessionStateForSerial(serial) != PythonBridge::SessionState::Ready) {
        const QString attachedVariant = m_argoVariant.isEmpty() ? variant : m_argoVariant;
        disconnect();
        if (!attachArgo(deviceIndex, attachedVariant, serial)) {
            const QString error = lastError();
            markPowerStateUnknown(error);
            return false;
        }
    }
    if (!powerOff()) return false;

    disconnect();
    m_argoPowerPending = false;
    return true;
}

bool CorneaController::powerOn()
{
    if (!isConnected()) {
        return failWithError(QStringLiteral("Power on failed: device not connected"));
    }

    const bool verifiedPowerCycle = m_powerState == PowerState::Off;
    const TemperatureHealth health = temperatureHealth();
    if (!verifiedPowerCycle && health == TemperatureHealth::Invalid) {
        const QString detail = temperatureFailure(
            QStringLiteral("TEMPERATURE_INVALID"), QStringLiteral("PowerOn"));
        return failWithError(detail);
    }
    if (!verifiedPowerCycle
        && !ensureTemperatureSafe(QStringLiteral("PowerOn"),
                                  m_bridge->powerDeadlineMs())) {
        return false;
    }

    QString commandError;
    if (m_bridge->systemPowerOn(m_instanceId, &commandError)) {
        m_poweredOn = true;
        m_powerState = PowerState::On;
        resetTemperatureState(true, m_bridge->workerGeneration(m_instanceId));
        setLastError(QString());
        if (!m_argoPowerPending) emit powerStateChanged(true);
        emit deviceStateChanged(QStringLiteral("on"));
        emit logMessage("Power ON");
        // Pre-warm temperature cache on the reuse path too — see connect().
        getRj1Temperature();
        if (!ensureTemperatureSafe(QStringLiteral("PowerOn"),
                                    m_bridge->powerDeadlineMs())) {
            return false;
        }
        return true;
    }

    if (commandError.contains(QStringLiteral("COMMAND_TIMEOUT"))
        || commandError.contains(QStringLiteral("USB_TRANSPORT_LOST"))
        || commandError.contains(QStringLiteral("RECOVERY_"))) {
        m_poweredOn = false;
        m_powerState = PowerState::Unknown;
        setTemperatureInactiveAfterPowerOff();
        emit deviceStateChanged(QStringLiteral("unknown"));
    }
    return failWithError(commandError.isEmpty()
        ? QStringLiteral("Power on failed")
        : commandError);
}

bool CorneaController::powerOff()
{
    if (!isConnected()) {
        markPowerStateUnknown(QStringLiteral("Power off failed: device disconnected"));
        return failWithError(QStringLiteral("Power off failed: device not connected"));
    }

    if (m_bridge->systemPowerOff(m_instanceId)) {
        m_poweredOn = false;
        m_powerState = PowerState::Off;
        setTemperatureInactiveAfterPowerOff();
        setLastError(QString());
        emit powerStateChanged(false);
        emit deviceStateChanged(QStringLiteral("off"));
        emit logMessage("Power OFF");
        return true;
    }

    const QString bridgeError = m_bridge->getLastError(m_instanceId);
    // Any failed or indeterminate hardware power-down must be Unknown.  A
    // NACK may not carry a transport/recovery code, but it still cannot prove
    // that the rails reached Off; never let disconnect cleanup turn it into a
    // successful Off result.
    m_poweredOn = false;
    m_powerState = PowerState::Unknown;
    setTemperatureInactiveAfterPowerOff();
    emit deviceStateChanged(QStringLiteral("unknown"));
    emit powerStateChanged(false);
    return failWithError(bridgeError.isEmpty()
        ? QStringLiteral("Power off failed")
        : bridgeError);
}

bool CorneaController::setVsysEnabled(bool enabled)
{
    if (!isConnected()) {
        emit errorOccurred("Not connected to device");
        return false;
    }

    return m_bridge->enableVsys(m_instanceId, enabled);
}

bool CorneaController::requirePoweredOn(const QString &operation)
{
    if (!isConnected()) {
        QString err = QString("%1 failed: device not connected").arg(operation);
        qWarning() << err;
        return failWithError(err);
    }
    if (!isPoweredOn()) {
        QString err = QString("%1 failed: device is powered off (possibly overheated)").arg(operation);
        qWarning() << err;
        return failWithError(err);
    }
    return true;
}

bool CorneaController::setBrightness(double level)
{
    if (!requirePoweredOn("setBrightness")) return false;
    if (!ensureTemperatureSafe(QStringLiteral("setBrightness"))) return false;

    level = qBound(0.0, level, 1.0);
    QString commandError;
    if (m_bridge->setBrightness(m_instanceId, level, &commandError)) {
        setLastError(QString());
        m_currentBrightness = level;
        emit brightnessChanged(level);
        return true;
    }

    setLastError(commandError);
    emit errorOccurred(commandError);
    return false;
}

bool CorneaController::setBrightness(double level, int commandDeadlineMs)
{
    if (commandDeadlineMs <= 0) return setBrightness(level);
    if (!requirePoweredOn("setBrightness")) return false;
    if (!ensureTemperatureSafe(QStringLiteral("setBrightness"),
                               commandDeadlineMs)) return false;

    // Clamp to valid range
    level = qBound(0.0, level, 1.0);

    QString commandError;
    const bool brightnessOk = commandDeadlineMs > 0
        ? m_bridge->setBrightnessWithDeadline(m_instanceId, level,
                                              &commandError, commandDeadlineMs)
        : m_bridge->setBrightness(m_instanceId, level, &commandError);
    if (brightnessOk) {
        setLastError(QString());
        m_currentBrightness = level;
        emit brightnessChanged(level);
        return true;
    }

    setLastError(commandError);
    emit errorOccurred(commandError);
    return false;
}

double CorneaController::getBrightness()
{
    if (!isConnected()) {
        return m_currentBrightness;
    }

    double brightness = m_bridge->getBrightness(m_instanceId);
    if (brightness >= 0) {
        m_currentBrightness = brightness;
    }
    return m_currentBrightness;
}

bool CorneaController::setXFlip(bool flip)
{
    if (!requirePoweredOn("setXFlip")) return false;

    if (m_bridge->setXFlip(m_instanceId, flip)) {
        m_currentXFlip = flip;
        emit xFlipChanged(flip);
        return true;
    }
    return false;
}

bool CorneaController::setYFlip(bool flip)
{
    if (!requirePoweredOn("setYFlip")) return false;

    if (m_bridge->setYFlip(m_instanceId, flip)) {
        m_currentYFlip = flip;
        emit yFlipChanged(flip);
        return true;
    }
    return false;
}

bool CorneaController::getXFlip()
{
    if (!isConnected()) {
        return m_currentXFlip;
    }

    m_currentXFlip = m_bridge->getXFlip(m_instanceId);
    return m_currentXFlip;
}

bool CorneaController::getYFlip()
{
    if (!isConnected()) {
        return m_currentYFlip;
    }

    m_currentYFlip = m_bridge->getYFlip(m_instanceId);
    return m_currentYFlip;
}

bool CorneaController::sendImage(const QImage &image)
{
    if (!requirePoweredOn("sendImage")) return false;
    if (!ensureTemperatureSafe(QStringLiteral("sendImage"),
                               m_bridge->powerDeadlineMs())) return false;

    QString commandError;
    bool success = m_bridge->writeFrame(m_instanceId, image, &commandError);
    if (!success) {
        setLastError(commandError);
        emit errorOccurred(commandError);
    } else {
        setLastError(QString());
    }
    emit imageSent(success);
    return success;
}

bool CorneaController::sendImageFile(const QString &filePath)
{
    if (!requirePoweredOn("sendImageFile")) return false;
    if (!ensureTemperatureSafe(QStringLiteral("sendImage"),
                               m_bridge->powerDeadlineMs())) return false;

    bool success = m_bridge->writeFrameFromPath(m_instanceId, filePath);
    emit imageSent(success);
    return success;
}

QString CorneaController::getPanelId()
{
    if (!requirePoweredOn("getPanelId")) return QString();

    return m_bridge->getPanelId(m_instanceId);
}

QVariantMap CorneaController::getChipInfoDecoded()
{
    if (!isConnected()) {
        return QVariantMap();
    }

    return m_bridge->getChipInfoDecoded(m_instanceId);
}

double CorneaController::getRj1Temperature()
{
    if (!isConnected()) {
        return -999.0;
    }

    // Dedupe reads within RJ1_CACHE_TTL_MS. Rapid TCP traffic (brightness
    // protection checks, UI refresh, sendImage flow) hits the same value
    // instead of queueing multiple I2C round-trips. Each controller has its
    // own cache — Panel A's cache does not affect Panel B.
    const qint64 now = m_cacheClock.elapsed();
    {
        QMutexLocker lock(&m_tempCacheMutex);
        if (m_hasRj1TemperatureObservation
            && (now - m_lastRj1ReadMs) < RJ1_CACHE_TTL_MS) {
            return m_cachedRj1Temp;
        }
    }

    double temp = m_bridge->getLeaTemperature(m_instanceId);
    {
        QMutexLocker lock(&m_tempCacheMutex);
        m_cachedRj1Temp = temp;
        m_hasRj1TemperatureObservation = true;
        m_lastRj1ReadMs = now;
        if (std::isfinite(temp) && temp > -30.0) {
            m_lastValidRj1Temp = temp;
        }
    }
    observeTemperature(temp);
    return temp;
}

double CorneaController::getCachedRj1Temperature() const
{
    // Pure cache read — never touches HW. Background timer
    // (DeviceControlPanel::onTemperatureMonitorTimeout) is the sole writer
    // via getRj1Temperature() above. TCP `getTemperature` calls land here so
    // they never queue I2C transactions behind sendImage/setBrightness.
    QMutexLocker lock(&m_tempCacheMutex);
    return m_cachedRj1Temp;
}

double CorneaController::getDa9272Temperature()
{
    // DA9272 temperature probe is not used by the station — it often NACKs on
    // our hardware, wasting ~1 s per poll in retry loops and blocking the
    // single Python dispatch thread (which starves sendImage/brightness/etc.).
    // Skip the actual I2C read; UI shows "-" when value <= -900 and overheat
    // protection uses qMax(rj1, da9272) so RJ1 alone still governs shutdown.
    return -999.0;
}

QVariantMap CorneaController::getPowerMeasurements()
{
    if (!isConnected()) {
        QVariantMap v;
        v["vsys_power_mw"] = -999.0;
        v["vddio_power_mw"] = -999.0;
        return v;
    }
    if (!ensureTemperatureSafe(QStringLiteral("getPower"),
                               m_bridge->powerDeadlineMs())) {
        QVariantMap v;
        v["vsys_power_mw"] = -999.0;
        v["vddio_power_mw"] = -999.0;
        v["power_error"] = lastError();
        const QVariantMap temperature = temperatureStatus();
        v["temperature_error"] = lastError();
        v["temperatureHealth"] = temperature.value("temperatureHealth");
        v["temperature"] = temperature.value("temperature");
        v["temperatureAgeMs"] = temperature.value("temperatureAgeMs");
        return v;
    }
    return m_bridge->getPowerMeasurements(m_instanceId);
}

void CorneaController::startTemperaturePolling(int intervalMs)
{
    m_tempPollTimer->start(intervalMs);
}

void CorneaController::stopTemperaturePolling()
{
    m_tempPollTimer->stop();
}

void CorneaController::onTemperaturePollTimeout()
{
    if (!isConnected()) {
        return;
    }

    double rj1 = getRj1Temperature();
    double da9272 = getDa9272Temperature();

    emit temperatureUpdated(rj1, da9272);
}

int CorneaController::readRegister(int address)
{
    if (!isConnected()) {
        emit errorOccurred("Not connected to device");
        return -1;
    }

    return m_bridge->readRj1Register(m_instanceId, address);
}

bool CorneaController::writeRegister(int address, int value)
{
    if (!isConnected()) {
        emit errorOccurred("Not connected to device");
        return false;
    }

    return m_bridge->writeRj1Register(m_instanceId, address, value);
}

QVariantMap CorneaController::getDacValues()
{
    if (!isConnected()) {
        return QVariantMap();
    }

    return m_bridge->getRj1Dacs(m_instanceId);
}

bool CorneaController::setDacValues(const QVariantMap &values)
{
    if (!isConnected()) {
        emit errorOccurred("Not connected to device");
        return false;
    }

    return m_bridge->setRj1Dacs(m_instanceId, values);
}

bool CorneaController::setDemuraEnabled(bool enabled)
{
    if (!isConnected()) {
        emit errorOccurred("Not connected to device");
        return false;
    }

    return m_bridge->setDemuraEnable(m_instanceId, enabled);
}

bool CorneaController::setRlutEnabled(bool enabled)
{
    if (!isConnected()) {
        emit errorOccurred("Not connected to device");
        return false;
    }

    return m_bridge->setRlutEnable(m_instanceId, enabled);
}

QVariantMap CorneaController::getDemuraRlutState()
{
    if (!isConnected()) {
        return QVariantMap();
    }

    return m_bridge->getDemuraRlutState(m_instanceId);
}

QVariantMap CorneaController::getPackageVersions()
{
    if (!isConnected()) {
        return QVariantMap();
    }

    return m_bridge->getPackageVersions(m_instanceId);
}

QString CorneaController::getLastError() const
{
    return m_bridge->getLastError();
}
