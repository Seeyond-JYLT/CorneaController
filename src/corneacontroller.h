#ifndef CORNEACONTROLLER_H
#define CORNEACONTROLLER_H

#include <QObject>
#include <QString>
#include <QImage>
#include <QTimer>
#include <QMutex>
#include <QElapsedTimer>
#include <QWaitCondition>
#include <QVariantMap>
#include <atomic>
#include <memory>

class PythonBridge;

class CorneaController : public QObject
{
    Q_OBJECT

public:
    enum class TemperatureHealth {
        Unknown,
        Valid,
        Suspect,
        Invalid,
    };

    static constexpr double TEMPERATURE_NEAR_ZERO_THRESHOLD_C = 0.1;
    static constexpr int TEMPERATURE_CONFIRMATION_DELAY_MS = 300;
    static constexpr qint64 TEMPERATURE_FRESHNESS_MS = 1000;

    enum class PowerState {
        Off,
        On,
        Unknown,
    };

    // Constructor takes shared PythonBridge pointer (not owned)
    explicit CorneaController(PythonBridge *sharedBridge, QObject *parent = nullptr);
    ~CorneaController();

    // Connection
    bool connect(int deviceIndex, const QString &hardwareVariant = "standard",
                 const QString &expectedSerial = QString());
    bool preInit(int deviceIndex, const QString &hardwareVariant = "standard",
                 const QString &expectedSerial = QString()); // FTDI only, no panel needed
    void disconnect();
    bool isConnected() const;
    bool isInitOk() const;

    // Device identification
    int getDeviceIndex() const { return m_deviceIndex; }
    QString getDeviceSerial() const { return m_deviceSerial; }
    QString getDeviceLabel() const;  // e.g., "Index 0: SERIAL"

    // Power control
    bool powerOn();
    bool powerOff();
    bool powerOnArgo(int deviceIndex, const QString &variant, const QString &serial);
    bool argoPowerOff(int deviceIndex, const QString &variant, const QString &serial);
    bool argoPowerPending() const { return m_argoPowerPending.load(); }
    bool setVsysEnabled(bool enabled);
    bool isPoweredOn() const { return m_powerState == PowerState::On; }
    PowerState powerState() const { return m_powerState; }
    QString deviceState() const;
    void markPowerStateUnknown(const QString &reason = QString());
    QString lastError() const;

    // Temperature health is owned by this serial-bound controller.  The
    // worker generation is captured with every sample so late readings from
    // a replaced worker cannot revive an old session.
    TemperatureHealth temperatureHealth() const;
    QString temperatureHealthName() const;
    double observedTemperature() const;
    double lastValidTemperature() const;
    qint64 observedTemperatureAgeMs() const;
    qint64 lastValidTemperatureAgeMs() const;
    int temperatureInvalidCount() const;
    quint64 temperatureGeneration() const;
    quint64 automaticOffGeneration() const;
    quint64 temperatureAutoOffGeneration() const;
    QVariantMap temperatureStatus() const;
    bool ensureTemperatureSafe(const QString &operation,
                               int commandDeadlineMs = -1,
                               const QString &requestId = QString());
    void setTemperatureNearZeroThreshold(double thresholdC);
    void setTemperatureConfirmationDelayMs(int delayMs);
    void setTemperatureFreshnessMs(int freshnessMs);

    // Brightness
    bool setBrightness(double level);
    bool setBrightness(double level, int commandDeadlineMs);
    double getBrightness();

    // Flip (CalMetadata.x_flip / y_flip)
    bool setXFlip(bool flip);
    bool setYFlip(bool flip);
    bool getXFlip();
    bool getYFlip();

    // Image
    bool sendImage(const QImage &image);
    bool sendImageFile(const QString &filePath);

    // Panel information
    QString getPanelId();
    QVariantMap getChipInfoDecoded();

    // Temperature
    double getRj1Temperature();     // RJ1-RAX internal temp sensor — may hit HW
    double getDa9272Temperature();

    // Cache-only temperature read for hot TCP paths (getTemperature command).
    // Returns the last value written by the background polling timer; NEVER
    // touches FTDI/SPI. Restores the original design where TCP callers do not
    // contend with sendImage/setBrightness for the SPI bus. Returns -999.0 if
    // the cache has never been populated (timer hasn't fired since powerOn).
    double getCachedRj1Temperature() const;

    // Power (for Harriet Panel Tester report)
    // On success returns both *_power_mw values; failures include
    // power_error and use -999.0 sentinels.
    QVariantMap getPowerMeasurements();
    void startTemperaturePolling(int intervalMs = 5000);
    void stopTemperaturePolling();

    // Register access
    int readRegister(int address);
    bool writeRegister(int address, int value);

    // DAC
    QVariantMap getDacValues();
    bool setDacValues(const QVariantMap &values);

    // Demura/RLUT
    bool setDemuraEnabled(bool enabled);
    bool setRlutEnabled(bool enabled);
    QVariantMap getDemuraRlutState();

    // Package info
    QVariantMap getPackageVersions();

    // Error handling
    QString getLastError() const;

signals:
    void connected();
    void disconnected();
    void powerStateChanged(bool poweredOn);
    void deviceStateChanged(const QString &state);
    void brightnessChanged(double level);
    void xFlipChanged(bool flip);
    void yFlipChanged(bool flip);
    void imageSent(bool success);
    void temperatureUpdated(double rj1, double da9272);
    void temperatureHealthChanged(const QString &health, double observed,
                                  quint64 generation);
    void errorOccurred(const QString &error);
    void logMessage(const QString &message);

private slots:
    void onTemperaturePollTimeout();

    // Check if device is ready for commands (connected + powered on)
    bool requirePoweredOn(const QString &operation);

private:
    bool failWithError(const QString &error);
    void setLastError(const QString &error);
    bool isInvalidTemperature(double temperature) const;
    void observeTemperature(double temperature, bool confirmationSample = false);
    void startTemperatureConfirmation(quint64 generation);
    bool readFreshTemperature(double *temperature, int commandDeadlineMs = -1);
    QString temperatureFailure(const QString &errorCode,
                               const QString &operation,
                               const QString &requestId = QString()) const;
    void resetTemperatureState(bool active, quint64 generation = 0);
    void setTemperatureInactiveAfterPowerOff();
    void automaticTemperaturePowerOff(quint64 generation);

    PythonBridge *m_bridge;  // Shared, not owned
    QTimer *m_tempPollTimer;
    bool m_poweredOn;
    PowerState m_powerState = PowerState::Unknown;
    double m_currentBrightness;
    bool m_currentXFlip;
    bool m_currentYFlip;

    // Instance management
    bool attachArgo(int deviceIndex, const QString &variant, const QString &serial);
    QMutex m_argoPowerMutex;
    QString m_argoVariant;
    std::atomic<bool> m_argoPowerPending{false};
    int m_instanceId = -1;      // Instance ID in PythonBridge (-1 = not connected)
    int m_deviceIndex = -1;     // Device index
    QString m_deviceSerial;     // Device serial number

    mutable QMutex m_lastErrorMutex;
    QString m_lastError;

    // Per-controller RJ1 temperature cache: deduplicates reads within a short
    // window so rapid TCP traffic (setBrightness + sendImage bursts) don't each
    // trigger a real I2C transaction. Overheat protection still reacts within
    // CACHE_TTL_MS, well under the ~3 s burn margin.
    static constexpr qint64 RJ1_CACHE_TTL_MS = 1000;
    mutable QMutex m_tempCacheMutex;
    qint64 m_lastRj1ReadMs = 0;   // monotonic (QElapsedTimer) elapsed since class init
    double m_cachedRj1Temp = -999.0;
    double m_lastValidRj1Temp = -999.0;
    bool m_hasRj1TemperatureObservation = false;
    QElapsedTimer m_cacheClock;   // started in ctor; provides monotonic ms

    mutable QMutex m_temperatureMutex;
    QWaitCondition m_temperatureWait;
    TemperatureHealth m_temperatureHealth = TemperatureHealth::Unknown;
    double m_observedTemperature = -999.0;
    qint64 m_observedTemperatureAtMs = -1;
    double m_lastValidTemperature = -999.0;
    qint64 m_lastValidTemperatureAtMs = -1;
    int m_temperatureInvalidCount = 0;
    quint64 m_temperatureGeneration = 0;
    quint64 m_temperatureAutoOffGeneration = 0;
    bool m_temperatureActive = false;
    bool m_temperatureConfirmationActive = false;
    bool m_temperatureAutoOffClaimed = false;
    double m_temperatureNearZeroThresholdC = TEMPERATURE_NEAR_ZERO_THRESHOLD_C;
    int m_temperatureConfirmationDelayMs = TEMPERATURE_CONFIRMATION_DELAY_MS;
    qint64 m_temperatureFreshnessMs = TEMPERATURE_FRESHNESS_MS;
};

#endif // CORNEACONTROLLER_H
