#include "corneawidget.h"
#include "ui_corneawidget.h"
#include "pythonbridge.h"
#include "devicecontrolpanel.h"
#include "imageloader.h"
#include "tcpserver.h"
#include "corneacontroller.h"

#include <QMessageBox>
#include <QDateTime>
#include <QHBoxLayout>
#include <QLabel>
#include <QDebug>
#include <QDir>
#include <QCoreApplication>
#include <QResizeEvent>
#include <QThread>
#include <QProgressDialog>
#include <QApplication>
#include <QPointer>
#include <QThreadPool>
#include <QtConcurrent>

CorneaWidget::CorneaWidget(QWidget *parent)
    : QWidget(parent)
    , ui(new Ui::CorneaWidget)
    , m_pythonBridge(std::make_unique<PythonBridge>(this))
    , m_imageLoader(std::make_unique<ImageLoader>(this))
    , m_pythonOutputTimer(new QTimer(this))
{
    ui->setupUi(this);
    ui->txtLog->document()->setMaximumBlockCount(5000);
    setupConnections();
}

CorneaWidget::~CorneaWidget()
{
    m_asyncGuard->store(false);
    m_pythonOutputTimer->stop();

    // Stop TCP server before deleting UI — TcpServer::stop() emits logMessage
    // which writes to ui->txtLog, so the server must be stopped while UI is alive
    if (m_tcpServer) {
        m_tcpServer->disconnect(this);
        m_tcpServer.reset();
    }
    QThreadPool::globalInstance()->waitForDone();

    // Destroy device panels before members (PythonBridge) are destroyed.
    // Panels are QWidget children, normally destroyed in QWidget::~QWidget()
    // which runs AFTER member destruction — but panels access PythonBridge
    // in their destructor, so we must delete them while PythonBridge is alive.
    qDeleteAll(m_devicePanels);
    m_devicePanels.clear();
    m_indexToPanelMap.clear();

    // Force-shutdown the embedded Python interpreter now, while we still
    // have a controlled scope. Without this, ~PythonBridge runs at member-
    // destruction time and Py_Finalize() blocks waiting for the per-panel
    // 5 s temperature poll threads — they live forever in the lib, so the
    // process never actually exits and FT4232 USB interfaces stay claimed.
    // shutdown() is idempotent and safe to call before ~PythonBridge.
    if (m_pythonBridge) {
        m_pythonBridge->shutdown();
    }

    delete ui;
}

void CorneaWidget::shutdown()
{
    // External hook for application-level cleanup (main.cpp's aboutToQuit).
    // Idempotent — if called twice, the second is a no-op. We mirror the
    // destructor's tear-down order so a Ctrl-Q or window-X both exit cleanly:
    // stop the poll/TCP first (no more inbound work), tear down panels (so
    // Python instance references go away), then ask Python to finalize.
    m_asyncGuard->store(false);
    m_pythonOutputTimer->stop();
    if (m_tcpServer) {
        m_tcpServer->disconnect(this);
        m_tcpServer.reset();
    }
    QThreadPool::globalInstance()->waitForDone();
    qDeleteAll(m_devicePanels);
    m_devicePanels.clear();
    m_indexToPanelMap.clear();
    if (m_pythonBridge) {
        m_pythonBridge->shutdown();
    }
}

bool CorneaWidget::loadConfig(const QString &configPath)
{
    if (!m_config.load(configPath)) {
        appendLog(QString("Failed to load config: %1").arg(configPath));
        return false;
    }

    appendLog(QString("Config loaded: %1").arg(configPath));

    // Initialize Python bridge with config
    if (!initializePythonBridge()) {
        return false;
    }

    // Refresh device list
    refreshDeviceList();

    // Pre-create FTDI connections for all detected devices at startup.
    // Uses init_rj1=False so no panel/光機 is needed — only driver board.
    // This ensures pyftdi SPI/I2C controllers are created once for all devices.
    // Subsequent powerOn uses system_power_on() on existing instances.
    //
    // Each preInit blocks the GUI thread for 5–15 s (FTDI USB enum + lib
    // bring-up); with 6 devices that's up to 90 s of frozen UI on first
    // launch. A QProgressDialog covers the wait so operators don't assume
    // the app has hung. The dialog uses processEvents() between panels so
    // it actually repaints; the per-preInit blocking call still freezes
    // the GUI briefly, but at least the "X/N" + current serial label keeps
    // moving and the operator sees progress.
    // Subprocess mode skips pre-init entirely. Each panel's python.exe
    // child does its own cornea_rax720 ctor on the first createDeviceInstance
    // (triggered by the user clicking PowerOn or by TCP powerOn). Running
    // pre-init in the embedded interpreter would claim the FT4232 USB
    // interface here and force the subprocess into libusb's "could not
    // claim interface" failure mode — same root cause as the 2026-05-27
    // 07:41 cascade we just diagnosed.
    QList<DeviceControlPanel*> toPreInit;
    if (!m_pythonBridge || !m_pythonBridge->useSubprocess()) {
        for (DeviceControlPanel *panel : m_devicePanels) {
            CorneaController *ctrl = panel->controller();
            if (ctrl && !ctrl->isConnected()) toPreInit.append(panel);
        }
    } else {
        appendLog("Subprocess mode: skipping embedded pre-init "
                  "(each panel will init in its own python.exe on powerOn).");
    }
    QProgressDialog progress(QString(), QString(), 0, toPreInit.size(), this);
    progress.setWindowTitle(QStringLiteral("Cornea Controller"));
    // Chinese strings via fromUtf8: this project's .pro has no /utf-8
    // compiler flag, so MSVC reinterprets narrow string literals as the
    // system code page (GBK on zh-CN Windows). The source file is UTF-8;
    // fromUtf8 ensures the bytes are decoded correctly regardless of the
    // compiler's source-encoding assumption.
    progress.setLabelText(QString::fromUtf8("初始化驅動板 (FTDI 連線)..."));
    progress.setMinimumDuration(0);   // show immediately even if total time is short
    progress.setWindowModality(Qt::ApplicationModal);
    progress.setCancelButton(nullptr);
    progress.setValue(0);
    QApplication::processEvents();

    int done = 0;
    for (DeviceControlPanel *panel : toPreInit) {
        CorneaController *ctrl = panel->controller();
        QString variant = panel->currentVariant();
        progress.setLabelText(
            QString::fromUtf8("初始化 %1 / %2: %3 (variant=%4)")
                .arg(done + 1).arg(toPreInit.size())
                .arg(panel->deviceSerial(), variant));
        QApplication::processEvents();

        appendLog(QString("Pre-init: %1 (variant=%2, FTDI only)...")
                  .arg(panel->deviceSerial(), variant));
        if (ctrl->preInit(panel->deviceIndex(), variant, panel->deviceSerial())) {
            appendLog(QString("Pre-init: %1 OK").arg(panel->deviceSerial()));
        } else {
            appendLog(QString("Pre-init: %1 FAILED (will retry on powerOn)")
                      .arg(panel->deviceSerial()));
        }
        ++done;
        progress.setValue(done);
        QApplication::processEvents();
    }
    progress.close();

    // Save config to persist any newly discovered devices
    saveConfig();

    // Load test chart images
    loadTestChartImages();

    // Start TCP server if enabled in config
    const TcpConfig &tcpConfig = m_config.tcp();
    if (tcpConfig.enabled) {
        if (startTcpServer(tcpConfig.port)) {
            appendLog(QString("TCP server started on port %1").arg(tcpConfig.port));
        } else {
            appendLog(QString("Failed to start TCP server on port %1").arg(tcpConfig.port));
        }
    }

    return true;
}

bool CorneaWidget::saveConfig()
{
    if (m_config.save()) {
        appendLog("Config saved");
        return true;
    }
    appendLog("Failed to save config");
    return false;
}

bool CorneaWidget::initializePythonBridge()
{
    if (m_initialized) {
        return true;
    }

    appendLog("Application started");
    appendLog("Initializing Python bridge...");

    PythonConfig py = m_config.python();
    // Resolve paths at runtime so the saved station configuration stays portable.
    const QDir configDirectory = QFileInfo(m_config.configPath()).absoluteDir();
    const auto resolvePath = [&configDirectory](const QString &path) {
        return path.isEmpty() || QDir::isAbsolutePath(path)
            ? path : QDir::cleanPath(configDirectory.absoluteFilePath(path));
    };
    py.venvPath = resolvePath(py.venvPath);
    py.pythonHome = resolvePath(py.pythonHome);
    py.calPath = resolvePath(py.calPath);
    py.defectMapOutputRoot = resolvePath(py.defectMapOutputRoot);
    py.workerScriptPath = resolvePath(py.workerScriptPath);
    py.subprocessPythonExe = resolvePath(py.subprocessPythonExe);
    for (QString &path : py.dllPaths) path = resolvePath(path);

    if (py.venvPath.isEmpty()) {
        appendLog("Error: venv_path not configured");
        return false;
    }

    // Initialize with config values
    m_pythonBridge->setSpiClkFreq(py.spiClkFreq);
    appendLog(QString("SPI clock freq: %1 MHz (from config)").arg(py.spiClkFreq / 1e6, 0, 'f', 1));
    m_pythonBridge->setLogApl(py.logApl);
    appendLog(QString("write_rj1_frame log_apl: %1 (from config)").arg(py.logApl ? "true" : "false"));
    m_pythonBridge->setSerializeUsb(py.serializeUsb);
    appendLog(QString("USB serialization: %1")
                  .arg(py.serializeUsb ? "ENABLED" : "DISABLED"));
    m_pythonBridge->setDefectMapOutputRoot(py.defectMapOutputRoot);
    // Phase 2 subprocess mode. When enabled, each panel runs in its own
    // python.exe via panel_worker.py — sidesteps the GIL cascade. Worker
    // script defaults to <appdir>/python/panel_worker.py beside the exe;
    // python.exe defaults to <venv>/Scripts/python.exe. Operators can
    // override both via the python.use_subprocess / python.worker_script
    // config keys.
    if (py.useSubprocess) {
        m_pythonBridge->setUseSubprocess(true);

        // Worker script: config key "worker_script" overrides, otherwise look
        // beside the exe at ./python/panel_worker.py.
        QString workerScript = py.workerScriptPath;
        if (workerScript.isEmpty()) {
            workerScript = QCoreApplication::applicationDirPath() + "/python/panel_worker.py";
        }
        m_pythonBridge->setWorkerScript(workerScript);
        if (!QFileInfo::exists(workerScript)) {
            appendLog(QString("WARNING: panel_worker.py not found at: %1").arg(workerScript));
        }

        // Python exe: config key "python_exe" > venv_path/Scripts/python.exe > fallback.
        QString pyExe = py.subprocessPythonExe;
        if (pyExe.isEmpty()) {
            pyExe = py.venvPath + "/Scripts/python.exe";
        }
        if (!QFileInfo::exists(pyExe)) {
            appendLog(QString("WARNING: subprocess python.exe not found at: %1 — subprocess mode disabled").arg(pyExe));
            m_pythonBridge->setUseSubprocess(false);
        } else {
            m_pythonBridge->setSubprocessPythonExe(pyExe);
            appendLog(QString("Subprocess mode ENABLED: python.exe=%1, worker=%2").arg(pyExe, workerScript));
        }
    }
    if (!m_pythonBridge->initialize(py.venvPath, py.pythonHome, py.dllPaths, py.calPath, py.allowDefaultHdf5)) {
        appendLog("Warning: Failed to initialize Python bridge. Check config paths.");
        QMessageBox::warning(this, "Initialization Warning",
            "Failed to initialize Python bridge.\n"
            "Please check the config file paths.\n\n"
            "Ensure venv_path, python_home, and dll_paths are correct.");
        return false;
    }

    appendLog("Python bridge initialized successfully");

    // Start polling Python output every 100ms
    m_pythonOutputTimer->start(100);
    m_initialized = true;

    return true;
}

// === Public API ===

bool CorneaWidget::powerOn(int index)
{
    // If only one device connected, use it directly (ignore index)
    if (m_devicePanels.size() == 1) {
        appendLog("powerOn: using the only connected device");
        return m_devicePanels[0]->powerOnDirect();
    }

    // Multiple devices: use config index to find by serial
    if (index < 0 || index >= MAX_DEVICES) {
        appendLog(QString("powerOn: invalid index %1").arg(index));
        return false;
    }

    DeviceConfig devConfig = m_config.getDevice(index);
    if (!devConfig.isValid()) {
        appendLog(QString("powerOn: index %1 not configured").arg(index));
        return false;
    }

    // Find the panel with this serial
    DeviceControlPanel *panel = getPanelBySerial(devConfig.serial);
    if (!panel) {
        appendLog(QString("powerOn: device %1 not found").arg(devConfig.serial));
        return false;
    }

    // Power on via panel
    return panel->powerOnDirect();
}

bool CorneaWidget::powerOff(int index)
{
    // If only one device connected, use it directly (ignore index)
    if (m_devicePanels.size() == 1) {
        appendLog("powerOff: using the only connected device");
        return m_devicePanels[0]->powerOffDirect();
    }

    // Multiple devices: use config index to find by serial
    if (index < 0 || index >= MAX_DEVICES) {
        appendLog(QString("powerOff: invalid index %1").arg(index));
        return false;
    }

    DeviceConfig devConfig = m_config.getDevice(index);
    if (!devConfig.isValid()) {
        appendLog(QString("powerOff: index %1 not configured").arg(index));
        return false;
    }

    DeviceControlPanel *panel = getPanelBySerial(devConfig.serial);
    if (!panel) {
        appendLog(QString("powerOff: device %1 not found").arg(devConfig.serial));
        return false;
    }

    // Power off via panel
    return panel->powerOffDirect();
}

bool CorneaWidget::sendImage(int index, const QString &imagePath)
{
    QImage image(imagePath);
    if (image.isNull()) {
        appendLog(QString("sendImage: failed to load image %1").arg(imagePath));
        return false;
    }
    return sendImage(index, image);
}

bool CorneaWidget::sendImage(int index, const QImage &image)
{
    DeviceControlPanel *panel = nullptr;

    appendLog(QString("sendImage: called with index=%1, image=%2x%3, panels=%4")
              .arg(index).arg(image.width()).arg(image.height()).arg(m_devicePanels.size()));

    // If only one device connected, use it directly (ignore index)
    if (m_devicePanels.size() == 1) {
        panel = m_devicePanels[0];
    } else {
        // Multiple devices: use config index to find by serial
        if (index < 0 || index >= MAX_DEVICES) {
            appendLog(QString("sendImage: invalid index %1").arg(index));
            return false;
        }

        DeviceConfig devConfig = m_config.getDevice(index);
        if (!devConfig.isValid()) {
            appendLog(QString("sendImage: index %1 not configured").arg(index));
            return false;
        }

        panel = getPanelBySerial(devConfig.serial);
        if (!panel) {
            appendLog(QString("sendImage: device %1 not found").arg(devConfig.serial));
            return false;
        }
    }

    if (!panel->isConnected()) {
        appendLog(QString("sendImage: device not connected (panel=%1)")
                  .arg(panel->panelLabel()));
        return false;
    }

    return panel->sendImageDirect(image);
}

bool CorneaWidget::setBrightness(int index, double level)
{
    DeviceControlPanel *panel = nullptr;

    appendLog(QString("setBrightness: called with index=%1, level=%2, panels=%3")
              .arg(index).arg(level).arg(m_devicePanels.size()));

    // If only one device connected, use it directly (ignore index)
    if (m_devicePanels.size() == 1) {
        panel = m_devicePanels[0];
    } else {
        // Multiple devices: use config index to find by serial
        if (index < 0 || index >= MAX_DEVICES) {
            appendLog(QString("setBrightness: invalid index %1").arg(index));
            return false;
        }

        DeviceConfig devConfig = m_config.getDevice(index);
        if (!devConfig.isValid()) {
            appendLog(QString("setBrightness: index %1 not configured").arg(index));
            return false;
        }

        panel = getPanelBySerial(devConfig.serial);
        if (!panel) {
            appendLog(QString("setBrightness: device %1 not found").arg(devConfig.serial));
            return false;
        }
    }

    if (!panel->isConnected()) {
        appendLog(QString("setBrightness: device not connected (panel=%1)")
                  .arg(panel->panelLabel()));
        return false;
    }

    return panel->setBrightnessDirect(level);
}

bool CorneaWidget::isConnected(int index) const
{
    if (index < 0 || index >= MAX_DEVICES) {
        return false;
    }

    DeviceConfig devConfig = m_config.getDevice(index);
    if (!devConfig.isValid()) {
        return false;
    }

    DeviceControlPanel *panel = getPanelBySerial(devConfig.serial);
    return panel && panel->isConnected();
}

bool CorneaWidget::isConfigured(int index) const
{
    if (index < 0 || index >= MAX_DEVICES) {
        return false;
    }
    return m_config.getDevice(index).isValid();
}

QString CorneaWidget::getSerial(int index) const
{
    if (index < 0 || index >= MAX_DEVICES) {
        return QString();
    }
    return m_config.getDevice(index).serial;
}

int CorneaWidget::getConnectedCount() const
{
    int count = 0;
    for (auto *panel : m_devicePanels) {
        if (panel->isConnected()) {
            count++;
        }
    }
    return count;
}

QString CorneaWidget::getConnectedSerial() const
{
    // Return the first/only connected device's serial
    if (m_devicePanels.size() == 1) {
        return m_devicePanels[0]->deviceSerial();
    }

    // Multiple devices: return first connected one
    for (auto *panel : m_devicePanels) {
        if (panel->isConnected()) {
            return panel->deviceSerial();
        }
    }
    return QString();
}

QString CorneaWidget::getPanelId(int index) const
{
    DeviceControlPanel *panel = nullptr;

    // If only one device, use it directly
    if (m_devicePanels.size() == 1) {
        panel = m_devicePanels[0];
    } else {
        // Multiple devices: use config index to find by serial
        if (index < 0 || index >= MAX_DEVICES) {
            return QString();
        }
        DeviceConfig devConfig = m_config.getDevice(index);
        if (!devConfig.isValid()) {
            return QString();
        }
        panel = getPanelBySerial(devConfig.serial);
    }

    if (!panel || !panel->isConnected()) {
        return QString();
    }
    return panel->getPanelId();
}

double CorneaWidget::getRj1Temperature(int index) const
{
    DeviceControlPanel *panel = nullptr;

    // If only one device, use it directly
    if (m_devicePanels.size() == 1) {
        panel = m_devicePanels[0];
    } else {
        // Multiple devices: use config index to find by serial
        if (index < 0 || index >= MAX_DEVICES) {
            return -999.0;
        }
        DeviceConfig devConfig = m_config.getDevice(index);
        if (!devConfig.isValid()) {
            return -999.0;
        }
        panel = getPanelBySerial(devConfig.serial);
    }

    if (!panel || !panel->isConnected()) {
        return -999.0;
    }
    return panel->getRj1Temperature();
}

// === Public API (by serial) ===

// ---------------------------------------------------------------------------
// Thread-safe helper: get controller directly, bypassing panel UI.
// All *BySerial() methods below use this for TCP async safety.
// ---------------------------------------------------------------------------
CorneaController* CorneaWidget::getControllerBySerial(const QString &serial) const
{
    DeviceControlPanel *panel = getPanelBySerial(serial);
    return panel ? panel->controller() : nullptr;
}

static QString classifyWidgetApiError(const QString &detail)
{
    const QString upper = detail.toUpper();
    for (const QString &code : {
             QStringLiteral("COMMAND_TIMEOUT"),
             QStringLiteral("RECOVERY_IN_PROGRESS"),
             QStringLiteral("RECOVERY_FAILED"),
             QStringLiteral("TEMPERATURE_CHECK_PENDING"),
             QStringLiteral("TEMPERATURE_INVALID"),
             QStringLiteral("USB_TRANSPORT_LOST"),
             QStringLiteral("USB_BUSY_TIMEOUT"),
             QStringLiteral("SERIAL_NOT_FOUND"),
             QStringLiteral("SERIAL_MISMATCH"),
             QStringLiteral("BRIGHTNESS_SET_FAILED"),
             QStringLiteral("IMAGE_TRANSFER_FAILED"),
             QStringLiteral("DUT_REMOVAL_UNCONFIRMED"),
             QStringLiteral("DUT_FAULT_LATCHED"),
             QStringLiteral("HARDWARE_VARIANT_MISMATCH"),
             QStringLiteral("UCID"),
             QStringLiteral("CALIBRATION") }) {
        if (upper.contains(code)) return code;
    }
    return QString();
}

static ApiResult widgetApiFailure(const QString &detail,
                                  const QString &requestId,
                                  CorneaController *controller = nullptr,
                                  int timeoutMs = 0)
{
    const QString error = detail.trimmed().isEmpty()
        ? QStringLiteral("Device command failed") : detail;
    ApiResult result = ApiResult::fail(error, classifyWidgetApiError(error), requestId,
                                       timeoutMs,
                                       controller ? controller->deviceState()
                                                  : QStringLiteral("unknown"));
    if (controller) {
        const QVariantMap status = controller->temperatureStatus();
        result.serial = controller->getDeviceSerial();
        result.temperatureHealth = status.value(QStringLiteral("temperatureHealth"))
                                       .toString();
        result.temperature = status.value(QStringLiteral("temperature"), -999.0)
                                .toDouble();
        result.temperatureAgeMs = status.value(QStringLiteral("temperatureAgeMs"), -1)
                                      .toLongLong();
    }
    return result;
}

ApiResult CorneaWidget::powerOnBySerialEx(const QString &serial,
                                           const QString &variant,
                                           const QString &requestId)
{
    DeviceControlPanel *panel = getPanelBySerial(serial);
    if (!panel) {
        return widgetApiFailure(QString("Device not found: %1").arg(serial),
                                requestId, nullptr);
    }
    CorneaController *ctrl = panel->controller();
    if (panel->isArgo()) {
        const QString selectedVariant = variant.trimmed();
        if (selectedVariant.isEmpty()) {
            return widgetApiFailure(QStringLiteral("Argo powerOn requires a DUT variant"),
                                    requestId, ctrl);
        }
        if (!ctrl->powerOnArgo(panel->deviceIndex(), selectedVariant, serial)) {
            return widgetApiFailure(ctrl->lastError(), requestId, ctrl,
                                    m_pythonBridge->powerDeadlineMs());
        }
        panel->setCurrentVariant(selectedVariant);
        QMetaObject::invokeMethod(panel, [panel, selectedVariant]() {
            panel->setVariant(selectedVariant);
        }, Qt::QueuedConnection);
        ApiResult result = ApiResult::ok(requestId);
        result.deviceState = ctrl->deviceState();
        result.serial = serial;
        result.temperatureHealth = ctrl->temperatureHealthName();
        result.temperature = ctrl->observedTemperature();
        result.temperatureAgeMs = ctrl->observedTemperatureAgeMs();
        return result;
    }
    const PythonBridge::SessionState session =
        m_pythonBridge->sessionStateForSerial(serial);
    if (ctrl->isConnected() && session != PythonBridge::SessionState::Ready) {
        const QString code = session == PythonBridge::SessionState::Recovering
            ? QStringLiteral("RECOVERY_IN_PROGRESS")
            : QStringLiteral("RECOVERY_FAILED");
        return ApiResult::fail(
            code == QStringLiteral("RECOVERY_IN_PROGRESS")
                ? QStringLiteral("RECOVERY_IN_PROGRESS: serial is recovering")
                : QStringLiteral("RECOVERY_FAILED: serial unavailable"),
            code, requestId, m_pythonBridge->powerDeadlineMs(),
            ctrl->deviceState());
    }
    if (ctrl->isConnected() && ctrl->isPoweredOn()) {
        if (!ctrl->ensureTemperatureSafe(QStringLiteral("PowerOn"),
                                          m_pythonBridge->powerDeadlineMs(),
                                          requestId)) {
            return widgetApiFailure(ctrl->lastError(), requestId, ctrl,
                                    m_pythonBridge->powerDeadlineMs());
        }
        ApiResult result = ApiResult::ok(requestId);
        result.deviceState = ctrl->deviceState();
        result.serial = serial;
        result.temperatureHealth = ctrl->temperatureHealthName();
        result.temperature = ctrl->observedTemperature();
        result.temperatureAgeMs = ctrl->observedTemperatureAgeMs();
        return result;
    }

    const QString selectedVariant = variant.trimmed().isEmpty()
        ? panel->currentVariant() : variant.trimmed();
    const bool variantChanged = !variant.trimmed().isEmpty()
        && panel->currentVariant() != selectedVariant;
    if (!variant.trimmed().isEmpty()) {
        panel->setCurrentVariant(selectedVariant);
        QMetaObject::invokeMethod(panel, [panel, selectedVariant]() {
            panel->setVariant(selectedVariant);
        }, Qt::QueuedConnection);
    }

    bool ok = false;
    if (ctrl->isConnected() && ctrl->isInitOk() && !variantChanged) {
        // A recovered worker is Ready but the controller deliberately stays
        // Unknown until this current-generation transition is verified.
        ok = ctrl->powerOn();
    } else {
        if (ctrl->isConnected()) ctrl->disconnect();
        ok = ctrl->connect(panel->deviceIndex(), selectedVariant, serial);
    }
    if (!ok) {
        const QString detail = ctrl->lastError();
        return widgetApiFailure(detail.isEmpty()
                                    ? QString("Failed to power on device: %1").arg(serial)
                                    : detail,
                                requestId, ctrl,
                                m_pythonBridge->powerDeadlineMs());
    }
    ApiResult result = ApiResult::ok(requestId);
    result.deviceState = ctrl->deviceState();
    result.serial = serial;
    result.temperatureHealth = ctrl->temperatureHealthName();
    result.temperature = ctrl->observedTemperature();
    result.temperatureAgeMs = ctrl->observedTemperatureAgeMs();
    return result;
}

ApiResult CorneaWidget::powerOffBySerialEx(const QString &serial,
                                            const QString &requestId)
{
    DeviceControlPanel *panel = getPanelBySerial(serial);
    CorneaController *ctrl = panel ? panel->controller() : nullptr;
    if (panel && panel->isArgo()) {
        if (!ctrl->argoPowerOff(panel->deviceIndex(), panel->currentVariant(), serial)) {
            return widgetApiFailure(ctrl->lastError(), requestId, ctrl,
                                    m_pythonBridge->powerDeadlineMs());
        }
        ApiResult result = ApiResult::ok(requestId);
        result.deviceState = ctrl->deviceState();
        result.serial = serial;
        return result;
    }
    if (!ctrl) {
        return widgetApiFailure(QString("Device not found: %1").arg(serial),
                                requestId, nullptr);
    }
    if (!ctrl->isConnected()) {
        return widgetApiFailure(QString("Device not connected: %1").arg(serial),
                                requestId, ctrl);
    }
    const PythonBridge::SessionState session =
        m_pythonBridge->sessionStateForSerial(serial);
    if (session != PythonBridge::SessionState::Ready) {
        const QString code = session == PythonBridge::SessionState::Recovering
            ? QStringLiteral("RECOVERY_IN_PROGRESS")
            : QStringLiteral("RECOVERY_FAILED");
        return ApiResult::fail(
            code == QStringLiteral("RECOVERY_IN_PROGRESS")
                ? QStringLiteral("RECOVERY_IN_PROGRESS: serial is recovering")
                : QStringLiteral("RECOVERY_FAILED: serial unavailable"),
            code, requestId, m_pythonBridge->powerDeadlineMs(),
            ctrl->deviceState());
    }
    if (!ctrl->powerOff()) {
        const QString detail = ctrl->lastError();
        return widgetApiFailure(detail.isEmpty()
                                    ? QString("Failed to power off device: %1").arg(serial)
                                    : detail,
                                requestId, ctrl,
                                m_pythonBridge->powerDeadlineMs());
    }
    // Keep the existing production lifecycle (fresh serial-bound instance
    // for the next DUT), but only after a verified current-generation power
    // transition has completed.
    ctrl->disconnect();
    ApiResult result = ApiResult::ok(requestId);
    result.deviceState = ctrl->deviceState();
    result.serial = serial;
    result.temperatureHealth = ctrl->temperatureHealthName();
    result.temperature = ctrl->observedTemperature();
    result.temperatureAgeMs = ctrl->observedTemperatureAgeMs();
    return result;
}

bool CorneaWidget::powerOnBySerial(const QString &serial)
{
    DeviceControlPanel *panel = getPanelBySerial(serial);
    if (!panel) return false;

    CorneaController *ctrl = panel->controller();

    if (panel->isArgo()) return powerOnBySerialEx(serial, panel->currentVariant(), {}).success;

    // Already connected and powered on: this idempotent request still passes
    // the temperature admission guard before reporting success.
    if (ctrl->isConnected() && ctrl->isPoweredOn()) {
        return ctrl->ensureTemperatureSafe(QStringLiteral("PowerOn"),
                                           m_pythonBridge->powerDeadlineMs());
    }

    if (ctrl->isConnected()) {
        appendLog(QString("[PowerOn] %1 - destroying previous instance, fresh connect").arg(serial));
        ctrl->disconnect();
    }
    return ctrl->connect(panel->deviceIndex(), panel->currentVariant(), serial);
}

bool CorneaWidget::powerOnBySerial(const QString &serial, const QString &variant)
{
    DeviceControlPanel *panel = getPanelBySerial(serial);
    if (!panel) return false;

    if (panel->isArgo()) return powerOnBySerialEx(serial, variant, {}).success;

    // Compare before updating the cache. If a previous instance is still
    // connected with a different variant, rebuild it before the next power-on.
    const QString previousVariant = panel->currentVariant();
    const bool variantChanged = (previousVariant != variant);

    // Thread-safe: update cached variant, schedule UI update on main thread
    panel->setCurrentVariant(variant);
    QMetaObject::invokeMethod(panel, [panel, variant]() {
        panel->setVariant(variant);
    }, Qt::QueuedConnection);

    CorneaController *ctrl = panel->controller();

    if (ctrl->isConnected() && ctrl->isPoweredOn()) {
        return ctrl->ensureTemperatureSafe(QStringLiteral("PowerOn"),
                                           m_pythonBridge->powerDeadlineMs());
    }

    // Normal production power-off disconnects the instance between DUTs.
    // This branch only handles an already-connected controller state.
    if (ctrl->isConnected() && variantChanged) {
        appendLog(QString("[PowerOn] %1 - variant changed (%2 -> %3), destroying previous instance, fresh connect")
                  .arg(serial, previousVariant, variant));
        ctrl->disconnect();
    } else if (ctrl->isConnected()) {
        appendLog(QString("[PowerOn] %1 - connected instance already present (variant=%2)").arg(serial, variant));
        return ctrl->powerOn();
    }
    return ctrl->connect(panel->deviceIndex(), variant, serial);
}

bool CorneaWidget::powerOffBySerial(const QString &serial)
{
    DeviceControlPanel *panel = getPanelBySerial(serial);
    if (panel && panel->isArgo()) return powerOffBySerialEx(serial, {}).success;
    CorneaController *ctrl = getControllerBySerial(serial);
    if (!ctrl || !ctrl->isConnected()) return true;

    // Verify the hardware transition before destroying the serial-bound
    // instance. Disconnect cleanup is not evidence that rails reached Off.
    CorneaController *controller = ctrl;
    if (!controller->powerOff()) return false;

    // Production changes panel/LEA frequently. Destroy the verified-off
    // instance and let the next power-on bind a fresh one by serial.
    ctrl->disconnect();
    return !ctrl->isConnected();
}

bool CorneaWidget::sendImageBySerial(const QString &serial, const QString &imagePath)
{
    QImage image(imagePath);
    if (image.isNull()) return false;
    return sendImageBySerial(serial, image);
}

bool CorneaWidget::sendImageBySerial(const QString &serial, const QImage &image)
{
    CorneaController *ctrl = getControllerBySerial(serial);
    if (!ctrl || !ctrl->isConnected()) return false;
    return ctrl->sendImage(image);
}

bool CorneaWidget::setBrightnessBySerial(const QString &serial, double level)
{
    DeviceControlPanel *panel = getPanelBySerial(serial);
    if (!panel) return false;

    CorneaController *ctrl = panel->controller();
    if (!ctrl || !ctrl->isConnected()) return false;
    if (ctrl->setBrightness(level)) return true;

    const QString firstError = ctrl->lastError();
    if (firstError.contains(QStringLiteral("USB_BUSY_TIMEOUT"))
        || firstError.contains(QStringLiteral("BRIGHTNESS_SET_FAILED"))) {
        appendLog(QString("[setBrightness] %1 failed; not reconnecting a healthy worker: %2")
                      .arg(serial, firstError));
        return false;
    }

    appendLog(QString("[setBrightness] %1 failed at level=%2; reconnecting once before retry")
                  .arg(serial).arg(level));
    ctrl->disconnect();
    if (!ctrl->connect(panel->deviceIndex(), panel->currentVariant(), serial)) {
        appendLog(QString("[setBrightness] %1 reconnect failed after brightness error").arg(serial));
        return false;
    }

    const bool retryOk = ctrl->setBrightness(level);
    appendLog(QString("[setBrightness] %1 retry %2")
                  .arg(serial, retryOk ? QStringLiteral("OK") : QStringLiteral("FAILED")));
    return retryOk;
}

bool CorneaWidget::setFlipBySerial(const QString &serial, bool xFlip, bool yFlip)
{
    CorneaController *ctrl = getControllerBySerial(serial);
    if (!ctrl || !ctrl->isConnected()) return false;
    return ctrl->setXFlip(xFlip) && ctrl->setYFlip(yFlip);
}

ApiResult CorneaWidget::sendImageBySerialEx(const QString &serial, const QString &imagePath)
{
    QImage image(imagePath);
    if (image.isNull()) {
        return widgetApiFailure(QString("Failed to load image: %1").arg(imagePath), QString());
    }
    return sendImageBySerialEx(serial, image);
}

ApiResult CorneaWidget::sendImageBySerialEx(const QString &serial, const QImage &image)
{
    DeviceControlPanel *panel = getPanelBySerial(serial);
    if (!panel) return widgetApiFailure(QString("Device not found: %1").arg(serial), QString());

    CorneaController *ctrl = panel->controller();
    const PythonBridge::SessionState session =
        m_pythonBridge->sessionStateForSerial(serial);
    if (session != PythonBridge::SessionState::Ready) {
        const QString code = session == PythonBridge::SessionState::Recovering
            ? QStringLiteral("RECOVERY_IN_PROGRESS")
            : QStringLiteral("RECOVERY_FAILED");
        return ApiResult::fail(
            code == QStringLiteral("RECOVERY_IN_PROGRESS")
                ? QStringLiteral("RECOVERY_IN_PROGRESS: serial is recovering")
                : QStringLiteral("RECOVERY_FAILED: serial unavailable"),
            code, QString(), m_pythonBridge->powerDeadlineMs(),
            ctrl->deviceState());
    }
    if (!ctrl->isConnected()) return widgetApiFailure(QString("Device not connected: %1").arg(serial), QString(), ctrl);

    // APL check (thread-safe: static method + cached brightness)
    double patternApl = DeviceControlPanel::calculatePatternApl(image);
    double brightness = panel->currentBrightness();
    double totalApl = patternApl * brightness;

    // 0.06 boundary tolerance — see DeviceControlPanel sendImageDirect for rationale.
    const double APL_LIMIT = 0.06;
    const double APL_LIMIT_EPSILON = 1e-4;
    if (totalApl > APL_LIMIT + APL_LIMIT_EPSILON) {
        return widgetApiFailure(QString("APL_EXCEEDED: Total APL %1 > limit %2 (pattern=%3, brightness=%4)")
                                   .arg(totalApl, 0, 'f', 4).arg(APL_LIMIT, 0, 'f', 2)
                                   .arg(patternApl, 0, 'f', 4).arg(brightness, 0, 'f', 2), QString(), ctrl);
    }

    if (ctrl->sendImage(image)) {
        ApiResult result = ApiResult::ok();
        result.deviceState = ctrl->deviceState();
        result.serial = serial;
        result.temperatureHealth = ctrl->temperatureHealthName();
        result.temperature = ctrl->observedTemperature();
        result.temperatureAgeMs = ctrl->observedTemperatureAgeMs();
        return result;
    }
    const QString detail = ctrl->lastError();
    return widgetApiFailure(
        detail.isEmpty() ? QStringLiteral("Failed to send image to device") : detail,
        QString(), ctrl);
}

ApiResult CorneaWidget::setBrightnessBySerialEx(const QString &serial, double level,
                                                bool waitProtection,
                                                int commandDeadlineMs)
{
    DeviceControlPanel *panel = getPanelBySerial(serial);
    if (!panel) return widgetApiFailure(QString("Device not found: %1").arg(serial), QString());

    CorneaController *ctrl = panel->controller();
    const PythonBridge::SessionState session =
        m_pythonBridge->sessionStateForSerial(serial);
    if (session != PythonBridge::SessionState::Ready) {
        const QString code = session == PythonBridge::SessionState::Recovering
            ? QStringLiteral("RECOVERY_IN_PROGRESS")
            : QStringLiteral("RECOVERY_FAILED");
        return ApiResult::fail(
            code == QStringLiteral("RECOVERY_IN_PROGRESS")
                ? QStringLiteral("RECOVERY_IN_PROGRESS: serial is recovering")
                : QStringLiteral("RECOVERY_FAILED: serial unavailable"),
            code, QString(), m_pythonBridge->powerDeadlineMs(),
            ctrl->deviceState());
    }
    if (!ctrl->isConnected()) return widgetApiFailure(QString("Device not connected: %1").arg(serial), QString(), ctrl);

    if (!ctrl->setBrightness(level, commandDeadlineMs)) {
        const QString detail = ctrl->lastError();
        return widgetApiFailure(
            detail.isEmpty() ? QStringLiteral("Failed to set brightness") : detail,
            QString(), ctrl);
    }

    if (waitProtection) {
        // Single-sample trigger at TEMPERATURE_LIMIT (65 °C). Tiered logic was
        // tried in v1.1.8/9 to filter SPI glitches but the 2026-04-29 customer
        // event showed panel heats 24 °C/s at GL255 + brightness 0.06; the
        // confirmation delay let temperature climb 9.5 °C past 65 before
        // triggering. Reverted to v1.1.7 behavior: any sample over 65 ⇒ off.
        for (int i = 0; i < 5; ++i) {
            QThread::msleep(1000);
            if (!ctrl->isConnected()) return ApiResult::fail("Device disconnected during protection check");

            double rj1 = ctrl->getRj1Temperature();
            double da9272 = ctrl->getDa9272Temperature();
            double maxTemp = qMax(rj1, da9272);

            if (maxTemp > DeviceControlPanel::TEMPERATURE_LIMIT) {
                ctrl->powerOff();
                return ApiResult::fail(QString("OVERHEAT (>%1°C): RJ1=%2°C, DA9272=%3°C")
                    .arg(DeviceControlPanel::TEMPERATURE_LIMIT, 0, 'f', 1)
                    .arg(rj1, 0, 'f', 1).arg(da9272, 0, 'f', 1));
            }
        }
    }
    ApiResult result = ApiResult::ok();
    result.serial = serial;
    result.deviceState = ctrl->deviceState();
    result.temperatureHealth = ctrl->temperatureHealthName();
    result.temperature = ctrl->observedTemperature();
    result.temperatureAgeMs = ctrl->observedTemperatureAgeMs();
    return result;
}

bool CorneaWidget::isConnectedBySerial(const QString &serial) const
{
    CorneaController *ctrl = getControllerBySerial(serial);
    return ctrl && ctrl->isConnected();
}

QString CorneaWidget::getPanelIdBySerial(const QString &serial) const
{
    CorneaController *ctrl = getControllerBySerial(serial);
    if (!ctrl || !ctrl->isConnected()) return QString();
    return ctrl->getPanelId();
}

double CorneaWidget::getTemperatureBySerial(const QString &serial) const
{
    CorneaController *ctrl = getControllerBySerial(serial);
    if (!ctrl || !ctrl->isConnected()) return -999.0;
    // v1.1.20: cache-only read. Background timer is the sole HW reader.
    // Restores original design — TCP callers do not contend with
    // sendImage/setBrightness on the SPI bus, fixing the 0.8% getTemperature
    // success rate observed in 2026-05-21 stress test.
    return ctrl->getCachedRj1Temperature();
}

QString CorneaWidget::lastErrorForSerial(const QString &serial) const
{
    CorneaController *ctrl = getControllerBySerial(serial);
    return ctrl ? ctrl->lastError() : QString();
}

QVariantMap CorneaWidget::getPowerBySerial(const QString &serial) const
{
    CorneaController *ctrl = getControllerBySerial(serial);
    if (!ctrl || !ctrl->isConnected()) {
        QVariantMap v;
        v["vsys_power_mw"] = -999.0;
        v["vddio_power_mw"] = -999.0;
        v["power_error"] = "device not found or not connected";
        return v;
    }
    return ctrl->getPowerMeasurements();
}

QVariantMap CorneaWidget::getPackageVersionsBySerial(const QString &serial) const
{
    CorneaController *ctrl = getControllerBySerial(serial);
    if (!ctrl || !ctrl->isConnected()) return QVariantMap();
    return ctrl->getPackageVersions();
}
QString CorneaWidget::getVariantBySerial(const QString &serial) const
{
    DeviceControlPanel *panel = getPanelBySerial(serial);
    if (!panel) return QString();
    return panel->currentVariant();
}

QString CorneaWidget::deviceStateBySerial(const QString &serial) const
{
    CorneaController *ctrl = getControllerBySerial(serial);
    return ctrl ? ctrl->deviceState() : QStringLiteral("unknown");
}

QString CorneaWidget::temperatureHealthBySerial(const QString &serial) const
{
    CorneaController *ctrl = getControllerBySerial(serial);
    return ctrl ? ctrl->temperatureHealthName() : QStringLiteral("Unknown");
}

QVariantMap CorneaWidget::temperatureStatusBySerial(const QString &serial) const
{
    CorneaController *ctrl = getControllerBySerial(serial);
    return ctrl ? ctrl->temperatureStatus() : QVariantMap();
}

QString CorneaWidget::sessionStateBySerial(const QString &serial) const
{
    return m_pythonBridge
        ? PythonBridge::sessionStateName(
              m_pythonBridge->sessionStateForSerial(serial))
        : QStringLiteral("Unavailable");
}

int CorneaWidget::powerDeadlineMs() const
{
    return m_pythonBridge ? m_pythonBridge->powerDeadlineMs() : 14000;
}

void CorneaWidget::markPowerStateUnknownBySerial(const QString &serial,
                                                  const QString &reason)
{
    CorneaController *ctrl = getControllerBySerial(serial);
    if (ctrl) ctrl->markPowerStateUnknown(reason);
}

QStringList CorneaWidget::getImageNames() const
{
    return m_imageLoader ? m_imageLoader->getImageNames() : QStringList();
}

QImage CorneaWidget::getImageByName(const QString &name) const
{
    return m_imageLoader ? m_imageLoader->getImage(name) : QImage();
}

QStringList CorneaWidget::getDeviceSerials() const
{
    QStringList serials;
    for (auto *panel : m_devicePanels) {
        serials.append(panel->deviceSerial());
    }
    return serials;
}

void CorneaWidget::refreshDevices()
{
    onRefreshDevicesClicked();
}

// === TCP Server ===

bool CorneaWidget::startTcpServer(quint16 port)
{
    if (!m_tcpServer) {
        m_tcpServer = std::make_unique<TcpServer>(this, this);
        connect(m_tcpServer.get(), &TcpServer::logMessage,
                this, QOverload<const QString &>::of(&CorneaWidget::appendLog));
    }
    m_tcpServer->setSerializeUsb(m_config.python().serializeUsb);
    return m_tcpServer->start(port);
}

void CorneaWidget::stopTcpServer()
{
    if (m_tcpServer) {
        m_tcpServer->stop();
    }
}

bool CorneaWidget::isTcpServerRunning() const
{
    return m_tcpServer && m_tcpServer->isRunning();
}

// === Private helpers ===

DeviceControlPanel* CorneaWidget::getPanelByIndex(int index) const
{
    if (index >= 0 && index < m_devicePanels.size()) {
        return m_devicePanels[index];
    }
    return nullptr;
}

DeviceControlPanel* CorneaWidget::getPanelBySerial(const QString &serial) const
{
    for (auto *panel : m_devicePanels) {
        if (panel->deviceSerial() == serial) {
            return panel;
        }
    }
    return nullptr;
}

int CorneaWidget::findPanelIndexBySerial(const QString &serial) const
{
    for (int i = 0; i < m_devicePanels.size(); i++) {
        if (m_devicePanels[i]->deviceSerial() == serial) {
            return i;
        }
    }
    return -1;
}

void CorneaWidget::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
    updateImagePreview();
}

void CorneaWidget::setupConnections()
{
    // Refresh devices button
    connect(ui->btnRefreshDevices, &QPushButton::clicked, this, &CorneaWidget::onRefreshDevicesClicked);

    // Image list selection
    connect(ui->listImages, &QListWidget::currentRowChanged,
            this, &CorneaWidget::onImageListSelectionChanged);

    // Image loader signals
    connect(m_imageLoader.get(), &ImageLoader::imageLoaded,
            this, &CorneaWidget::onImageLoaded);
    connect(m_imageLoader.get(), &ImageLoader::imageSelected,
            this, &CorneaWidget::onImageSelected);

    // Python output timer
    connect(m_pythonOutputTimer, &QTimer::timeout,
            this, &CorneaWidget::onPythonOutputPollTimeout);

    // Bridge signals
    connect(m_pythonBridge.get(), &PythonBridge::logMessage,
            this, &CorneaWidget::onBridgeLogMessage);
    connect(m_pythonBridge.get(), &PythonBridge::errorOccurred,
            this, &CorneaWidget::onBridgeError);
}

void CorneaWidget::onRefreshDevicesClicked()
{
    appendLog("Refreshing device list...");
    ui->btnRefreshDevices->setEnabled(false);

    auto guard = m_asyncGuard;
    PythonBridge *bridge = m_pythonBridge.get();
    QPointer<CorneaWidget> self(this);
    QtConcurrent::run([self, guard, bridge]() {
        if (!guard->load() || !self) return;
        const QList<DeviceInfo> devices = bridge->getAvailableDevicesInfo();
        if (!guard->load() || !self) return;

        QMetaObject::invokeMethod(self, [self, guard, devices]() {
            if (!guard->load() || !self) return;
            self->applyDeviceList(devices);
            self->ui->btnRefreshDevices->setEnabled(true);
        }, Qt::QueuedConnection);
    });
}

void CorneaWidget::refreshDeviceList()
{
    if (!m_initialized) {
        return;
    }

    applyDeviceList(m_pythonBridge->getAvailableDevicesInfo());
}

void CorneaWidget::applyDeviceList(const QList<DeviceInfo> &devices)
{

    // Fast path: if the USB enumeration returned the same serials in the same
    // order as our current panel set, every panel tab is already correct.
    // Skip the destroy/rebuild dance — that's the slow part (each idle panel's
    // powerOffDirect() takes ~1-2 s, 6 idle panels stack to ~9 s for an
    // otherwise no-op refresh).
    //
    // Customer-reported (Panel tester, 2026-04-29 ~ 05-04): qiutaiController's
    // auto-refreshDevices on TCP reconnect was taking ~9 s and the operator's
    // first sendImage right after the refresh was misapplying brightness
    // (the powerOff sweep destroyed pending state). With this fast path, the
    // no-change refresh returns in <100 ms and downstream operations are
    // never disrupted.
    bool sameDevices = (devices.size() == m_devicePanels.size());
    if (sameDevices) {
        for (int i = 0; i < devices.size(); ++i) {
            if (!m_devicePanels[i] ||
                m_devicePanels[i]->deviceSerial() != devices[i].serial) {
                sameDevices = false;
                break;
            }
        }
    }
    if (sameDevices) {
        // Update lightweight info on each panel (display name, etc.) without
        // tearing down. setDeviceInfo() is safe to call on a connected panel.
        for (int i = 0; i < devices.size(); ++i) {
            m_devicePanels[i]->setDeviceInfo(devices[i]);
        }
        ui->lblDeviceCount->setText(QString("Devices: %1").arg(devices.size()));
        appendLog(QString("Refresh: %1 device(s) unchanged, skipping tab rebuild")
                      .arg(devices.size()));
        return;
    }

    appendLog(QString("Found %1 device(s)").arg(devices.size()));
    for (const DeviceInfo &info : devices) {
        appendLog(QString("  - %1").arg(info.displayName));
    }

    // Update device count label
    ui->lblDeviceCount->setText(QString("Devices: %1").arg(devices.size()));

    // Build a map of active (powered on) panels by serial — these must survive refresh
    QMap<QString, DeviceControlPanel*> activePanels;
    for (DeviceControlPanel *panel : m_devicePanels) {
        if (panel && ((panel->isConnected() && panel->isPoweredOn())
                      || (panel->isArgo() && panel->controller()->argoPowerPending()))) {
            QString serial = panel->deviceSerial();
            activePanels[serial] = panel;
            appendLog(QString("Keeping %1 alive during refresh (powered on)").arg(panel->panelLabel()));
        }
    }

    // Remove all non-DeviceControlPanel tabs (e.g. "No Devices" placeholder)
    for (int i = ui->tabDevices->count() - 1; i >= 0; --i) {
        QWidget *w = ui->tabDevices->widget(i);
        if (!qobject_cast<DeviceControlPanel*>(w)) {
            ui->tabDevices->removeTab(i);
            delete w;
        }
    }

    // Disconnect idle panels, remove tabs (but don't delete active ones)
    for (DeviceControlPanel *panel : m_devicePanels) {
        if (panel && !activePanels.values().contains(panel)) {
            if (panel->isConnected()) {
                panel->powerOffDirect();
                appendLog(QString("Disconnecting idle %1 before refresh...").arg(panel->panelLabel()));
            }
            int tabIdx = ui->tabDevices->indexOf(panel);
            if (tabIdx >= 0) ui->tabDevices->removeTab(tabIdx);
            delete panel;
        } else {
            // Remove active panel's tab (will be re-added in correct order below)
            int tabIdx = ui->tabDevices->indexOf(panel);
            if (tabIdx >= 0) ui->tabDevices->removeTab(tabIdx);
        }
    }
    m_devicePanels.clear();

    // Rebuild tabs: reuse active panels, create new ones for the rest
    for (int i = 0; i < devices.size(); ++i) {
        const DeviceInfo &info = devices[i];

        // Auto-add new device to config if not exists
        int configIndex = m_config.findDeviceBySerial(info.serial);
        if (configIndex < 0) {
            configIndex = m_config.addNewDevice(info.serial);
            if (configIndex >= 0) {
                appendLog(QString("Auto-added new device to config: %1 at index %2").arg(info.serial).arg(configIndex));
            }
        }

        DeviceConfig devConfig = m_config.getDevice(configIndex);

        DeviceControlPanel *panel = nullptr;
        if (activePanels.contains(info.serial)) {
            // Reuse existing active panel
            panel = activePanels.take(info.serial);
            panel->setDeviceInfo(info);  // Update info but keep connection alive
        } else {
            // Create new panel
            panel = new DeviceControlPanel(i, m_pythonBridge.get(), this);
            panel->setImageLoader(m_imageLoader.get());
            panel->setDeviceInfo(info);

            if (devConfig.isValid()) {
                panel->setVariant(devConfig.variant);
                panel->setInitialBrightness(devConfig.brightness);
            }

            connect(panel, &DeviceControlPanel::logMessage,
                    this, &CorneaWidget::onPanelLogMessage);
            connect(panel, &DeviceControlPanel::connectionChanged,
                    this, &CorneaWidget::onPanelConnectionChanged);
            connect(panel, &DeviceControlPanel::variantChanged,
                    this, &CorneaWidget::onPanelVariantChanged);
        }

        QString tabLabel = info.serial.isEmpty() ? QString("Device %1").arg(i) : info.serial;
        ui->tabDevices->addTab(panel, tabLabel);
        m_devicePanels.append(panel);
    }

    // Clean up any active panels whose serial no longer exists in device list
    for (DeviceControlPanel *orphan : activePanels.values()) {
        if (orphan->isArgo()) {
            ui->tabDevices->addTab(orphan, orphan->deviceSerial());
            m_devicePanels.append(orphan);
            continue;
        }
        appendLog(QString("Active panel no longer detected, disconnecting: %1").arg(orphan->panelLabel()));
        orphan->powerOffDirect();
        delete orphan;
    }

    // If no devices found, show a placeholder tab
    if (m_devicePanels.isEmpty()) {
        QLabel *placeholder = new QLabel("No devices detected.\nClick 'Refresh Devices' after connecting a device.");
        placeholder->setAlignment(Qt::AlignCenter);
        placeholder->setStyleSheet("color: #666; font-size: 12pt;");
        ui->tabDevices->addTab(placeholder, "No Devices");
    }
}

void CorneaWidget::loadTestChartImages()
{
    // Only load images from TestChart folder
    // Check for TestChart folder in application directory
    QString appDir = QCoreApplication::applicationDirPath();
    QDir testChartDir(appDir + "/TestChart");

    if (testChartDir.exists()) {
        QStringList filters;
        for (const QString &format : ImageLoader::getSupportedFormats()) {
            filters.append(QString("*.%1").arg(format));
        }

        QStringList imageFiles = testChartDir.entryList(filters, QDir::Files, QDir::Name);

        if (!imageFiles.isEmpty()) {
            appendLog(QString("Loading %1 image(s) from TestChart folder...").arg(imageFiles.size()));

            QStringList fullPaths;
            for (const QString &file : imageFiles) {
                fullPaths.append(testChartDir.absoluteFilePath(file));
            }
            m_imageLoader->loadImages(fullPaths);
        }
    }

    // Select first image
    if (ui->listImages->count() > 0) {
        ui->listImages->setCurrentRow(0);
    }
}

void CorneaWidget::onImageListSelectionChanged()
{
    QListWidgetItem *item = ui->listImages->currentItem();
    if (item) {
        m_imageLoader->selectImage(item->text());
    }
}

void CorneaWidget::onImageLoaded(const QString &name)
{
    ui->listImages->addItem(name);
    appendLog(QString("Loaded image: %1").arg(name));
}

void CorneaWidget::onImageSelected(const QString &name)
{
    updateImagePreview();
}

void CorneaWidget::updateImagePreview()
{
    QSize labelSize = ui->lblImagePreview->size();
    int squareSize = qMin(labelSize.width(), labelSize.height());
    QSize previewSize(squareSize, squareSize);

    QPixmap pixmap = m_imageLoader->getCurrentPixmap(previewSize);
    if (pixmap.isNull()) {
        ui->lblImagePreview->setText("No Image");
        ui->lblImageInfo->setText("Select image from list");
    } else {
        ui->lblImagePreview->setPixmap(pixmap);
        QSize size = m_imageLoader->getCurrentImageSize();
        ui->lblImageInfo->setText(QString("%1 (%2 x %3)")
                                  .arg(m_imageLoader->getCurrentImageName())
                                  .arg(size.width())
                                  .arg(size.height()));
    }
}

void CorneaWidget::onPanelLogMessage(const QString &panelLabel, const QString &message)
{
    appendLog(panelLabel, message);
}

void CorneaWidget::onPanelConnectionChanged(int panelId, bool connected)
{
    // Get serial from panel
    if (panelId >= 0 && panelId < m_devicePanels.size()) {
        QString serial = m_devicePanels[panelId]->deviceSerial();

        // Find config index for this serial
        int configIndex = m_config.findDeviceBySerial(serial);

        if (connected) {
            emit deviceConnected(configIndex, serial);
        } else {
            emit deviceDisconnected(configIndex, serial);
        }
    }
}

void CorneaWidget::onPanelVariantChanged(const QString &serial, const QString &variant)
{
    int configIndex = m_config.findDeviceBySerial(serial);
    if (configIndex >= 0) {
        DeviceConfig devConfig = m_config.getDevice(configIndex);
        devConfig.variant = variant;
        m_config.setDevice(configIndex, devConfig);
        saveConfig();
        appendLog(QString("Variant changed for %1: %2 (saved)").arg(serial, variant));
    }
}

void CorneaWidget::onPythonOutputPollTimeout()
{
    m_pythonBridge->flushPythonOutput();
}

void CorneaWidget::onBridgeLogMessage(const QString &message)
{
    static QStringList noisePatterns = {
        "AllK required", "HotK Handles", "LstK Handles", "LstInfoK",
        "UsbK Handles", "DevK Handles", "OvlK Handles", "OvlPoolK",
        "StmK Handles", "IsochK Handles", "KLST_DEVINFO", "HandleSize",
        "PoolSize", "contiguous memory", "bytes each", "Dynamically allocated",
        "pmic_mux_sel_level", "got an unexpected keyword argument",
        "Detected panel version", "Using TMP108", "retina_temp_readout"
    };

    for (const QString &pattern : noisePatterns) {
        if (message.contains(pattern)) {
            return;
        }
    }

    ui->txtLog->append(message);
    emit logMessage(message);
    qDebug().noquote() << message;
}

void CorneaWidget::onBridgeError(const QString &error)
{
    appendLog(QString("ERROR: %1").arg(error));
}

void CorneaWidget::appendLog(const QString &message)
{
    // TCP-driven paths (powerOnBySerial etc.) call us from QtConcurrent worker
    // threads. ui->txtLog is a QPlainTextEdit whose internal QTextLayout uses
    // QVector — not thread-safe. Touching it off-GUI corrupts QVector heap
    // metadata; in Debug Qt asserts at qvector.h:454 ("index out of range"),
    // in Release the heap manager later trips STATUS_HEAP_CORRUPTION
    // (0xC0000374) somewhere unrelated. Hop to the owning thread first.
    if (QThread::currentThread() != this->thread()) {
        QMetaObject::invokeMethod(this, [this, message]() {
            appendLog(message);
        }, Qt::QueuedConnection);
        return;
    }
    QDateTime now = QDateTime::currentDateTime();
    QString timestamp = now.toString("yyyy-MM-dd hh:mm:ss");
    int msec = now.time().msec();
    QString logLine = QString("%1,%2 [INFO ] : %3").arg(timestamp).arg(msec, 3, 10, QChar('0')).arg(message);
    ui->txtLog->append(logLine);
    emit logMessage(logLine);
    qDebug().noquote() << logLine;
}

void CorneaWidget::appendLog(const QString &panelLabel, const QString &message)
{
    // Same off-thread protection as the single-arg overload — TCP paths call
    // appendLog(panelLabel, ...) from worker threads, which crashes Qt's
    // internal QVector if it touches ui->txtLog directly.
    if (QThread::currentThread() != this->thread()) {
        QMetaObject::invokeMethod(this, [this, panelLabel, message]() {
            appendLog(panelLabel, message);
        }, Qt::QueuedConnection);
        return;
    }
    QDateTime now = QDateTime::currentDateTime();
    QString timestamp = now.toString("yyyy-MM-dd hh:mm:ss");
    int msec = now.time().msec();
    QString logLine = QString("%1,%2 [INFO ] : [%3] %4").arg(timestamp).arg(msec, 3, 10, QChar('0')).arg(panelLabel, message);
    ui->txtLog->append(logLine);
    emit logMessage(logLine);
    qDebug().noquote() << logLine;
}
