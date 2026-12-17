#ifndef CORNEAWIDGET_H
#define CORNEAWIDGET_H

#include <QWidget>
#include <QTimer>
#include <QList>
#include <memory>

#include "corneaconfig.h"

// API result with error details
struct ApiResult {
    bool success = false;
    QString error;

    // Optional protocol metadata. Existing callers may continue using the
    // two-field aggregate and ApiResult::ok()/fail() helpers unchanged.
    QString errorCode;
    QString requestId;
    int timeoutMs = 0;
    QString deviceState;
    QString serial;
    QString temperatureHealth;
    double temperature = -999.0;
    qint64 temperatureAgeMs = -1;

    static ApiResult ok(const QString &requestId = QString()) {
        ApiResult result;
        result.success = true;
        result.requestId = requestId;
        return result;
    }
    static ApiResult fail(const QString &err,
                          const QString &errorCode = QString(),
                          const QString &requestId = QString(),
                          int timeoutMs = 0,
                          const QString &deviceState = QString()) {
        ApiResult result;
        result.error = err;
        result.errorCode = errorCode;
        result.requestId = requestId;
        result.timeoutMs = timeoutMs;
        result.deviceState = deviceState;
        return result;
    }
};

QT_BEGIN_NAMESPACE
namespace Ui { class CorneaWidget; }
QT_END_NAMESPACE

class PythonBridge;
class CorneaController;
class DeviceControlPanel;
class ImageLoader;
class TcpServer;
struct DeviceInfo;

class CorneaWidget : public QWidget
{
    Q_OBJECT

public:
    static const int MAX_DEVICES = 12;

    explicit CorneaWidget(QWidget *parent = nullptr);
    ~CorneaWidget();

    // === Configuration ===
    bool loadConfig(const QString &configPath);
    bool saveConfig();
    CorneaConfig* config() { return &m_config; }

    // === Public API (by index 0-11) ===
    bool powerOn(int index);
    bool powerOff(int index);
    bool sendImage(int index, const QString &imagePath);
    bool sendImage(int index, const QImage &image);
    bool setBrightness(int index, double level);

    // === Status Query ===
    bool isConnected(int index) const;
    bool isConfigured(int index) const;
    QString getSerial(int index) const;
    int getConnectedCount() const;

    // Get the first/only connected device's serial (for single-device mode)
    QString getConnectedSerial() const;

    // Get Panel ID and temperature (follows single-device pattern)
    QString getPanelId(int index) const;
    double getRj1Temperature(int index) const;

    // Application-level cleanup hook. Called from main.cpp's aboutToQuit
    // connect so embedded Python is finalized and USB interfaces released
    // BEFORE the QApplication event loop returns. Safe to call multiple
    // times — second call is a no-op.
    void shutdown();

    // === Public API (by serial) ===
    bool powerOnBySerial(const QString &serial);
    bool powerOnBySerial(const QString &serial, const QString &variant);
    bool powerOffBySerial(const QString &serial);
    bool sendImageBySerial(const QString &serial, const QString &imagePath);
    bool sendImageBySerial(const QString &serial, const QImage &image);
    bool setBrightnessBySerial(const QString &serial, double level);
    bool setFlipBySerial(const QString &serial, bool xFlip, bool yFlip);

    // === Public API with detailed error (for TCP) ===
    ApiResult powerOnBySerialEx(const QString &serial,
                                const QString &variant = QString(),
                                const QString &requestId = QString());
    ApiResult powerOffBySerialEx(const QString &serial,
                                 const QString &requestId = QString());
    ApiResult sendImageBySerialEx(const QString &serial, const QString &imagePath);
    ApiResult sendImageBySerialEx(const QString &serial, const QImage &image);
    ApiResult setBrightnessBySerialEx(const QString &serial, double level,
                                      bool waitProtection = false,
                                      int commandDeadlineMs = -1);

    // === Status Query (by serial) ===
    bool isConnectedBySerial(const QString &serial) const;
    QString getPanelIdBySerial(const QString &serial) const;
    double getTemperatureBySerial(const QString &serial) const;
    QString lastErrorForSerial(const QString &serial) const;
    QString getVariantBySerial(const QString &serial) const;
    QString deviceStateBySerial(const QString &serial) const;
    QString temperatureHealthBySerial(const QString &serial) const;
    QVariantMap temperatureStatusBySerial(const QString &serial) const;
    QString sessionStateBySerial(const QString &serial) const;
    int powerDeadlineMs() const;
    void markPowerStateUnknownBySerial(const QString &serial,
                                       const QString &reason);
    // On success returns both *_power_mw values; failures include
    // power_error and use -999.0 sentinels.
    QVariantMap getPowerBySerial(const QString &serial) const;
    QVariantMap getPackageVersionsBySerial(const QString &serial) const;

    // === Image Access (for TCP API) ===
    QStringList getImageNames() const;
    QImage getImageByName(const QString &name) const;

    // === Device List ===
    QStringList getDeviceSerials() const;
    void refreshDevices();


    // === TCP Server ===
    bool startTcpServer(quint16 port = 5566);
    void stopTcpServer();
    bool isTcpServerRunning() const;

signals:
    void deviceConnected(int index, const QString &serial);
    void deviceDisconnected(int index, const QString &serial);
    void logMessage(const QString &message);

protected:
    void resizeEvent(QResizeEvent *event) override;

private slots:
    // Refresh devices
    void onRefreshDevicesClicked();

    // Image list selection
    void onImageListSelectionChanged();

    // Image loader signals
    void onImageLoaded(const QString &name);
    void onImageSelected(const QString &name);

    // Panel signals
    void onPanelLogMessage(const QString &panelLabel, const QString &message);
    void onPanelConnectionChanged(int panelId, bool connected);
    void onPanelVariantChanged(const QString &serial, const QString &variant);

    // Python output polling
    void onPythonOutputPollTimeout();

    // Bridge signals
    void onBridgeLogMessage(const QString &message);
    void onBridgeError(const QString &error);

private:
    void setupConnections();
    void updateImagePreview();
    void appendLog(const QString &message);
    void appendLog(const QString &panelLabel, const QString &message);
    void refreshDeviceList();
    void applyDeviceList(const QList<DeviceInfo> &devices);
    void loadTestChartImages();
    bool initializePythonBridge();

    // Find panel by serial or index
    DeviceControlPanel* getPanelByIndex(int index) const;
    DeviceControlPanel* getPanelBySerial(const QString &serial) const;
    int findPanelIndexBySerial(const QString &serial) const;

    // Thread-safe: get controller without touching UI (for TCP async commands)
    CorneaController* getControllerBySerial(const QString &serial) const;

    Ui::CorneaWidget *ui;

    // Configuration
    CorneaConfig m_config;
    bool m_initialized = false;

    // Shared components
    std::unique_ptr<PythonBridge> m_pythonBridge;
    std::unique_ptr<ImageLoader> m_imageLoader;
    QTimer *m_pythonOutputTimer;

    // Device panels (dynamically created)
    QList<DeviceControlPanel*> m_devicePanels;

    // Map: config index -> panel (for API access)
    QMap<int, DeviceControlPanel*> m_indexToPanelMap;

    // TCP Server
    std::unique_ptr<TcpServer> m_tcpServer;
    std::shared_ptr<std::atomic<bool>> m_asyncGuard =
        std::make_shared<std::atomic<bool>>(true);
};

#endif // CORNEAWIDGET_H
