//
//  IntelBluetoothFirmware.cpp
//  IntelBluetoothFirmware
//
//  Created by zxystd on 2019/11/17.
//  Copyright © 2019 zxystd. All rights reserved.
//

#include "BtIntel.h"

#include "IntelBluetoothFirmware.hpp"
#include <libkern/libkern.h>
#include <libkern/OSKextLib.h>
#include <libkern/version.h>
#include <libkern/OSTypes.h>
#include <IOKit/usb/StandardUSB.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include "Hci.h"
#include "linux.h"
#include "Log.h"

#include "IntelBluetoothOpsGen1.hpp"
#include "IntelBluetoothOpsGen2.hpp"
#include "IntelBluetoothOpsGen3.hpp"

#define super IOService
OSDefineMetaClassAndStructors(IntelBluetoothFirmware, IOService)

//com.apple.iokit.IOBluetoothHostControllerUSBTransport

enum { kMyOffPowerState = 0, kMyOnPowerState = 1 };

#define kIOPMPowerOff 0

static IOPMPowerState myTwoStates[2] =
{
    {1, kIOPMPowerOff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
    {1, kIOPMPowerOn, kIOPMPowerOn, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0}
};

static IOReturn powerInterestHandler(void *target, void *refCon, UInt32 messageType,
                                     IOService *provider, void *messageArgument, vm_size_t argSize);

static uint64_t wallClockNs(void)
{
    clock_sec_t secs = 0;
    clock_nsec_t nsecs = 0;
    clock_get_calendar_nanotime(&secs, &nsecs);
    return (uint64_t)secs * 1000000000ULL + (uint64_t)nsecs;
}

bool IntelBluetoothFirmware::init(OSDictionary *dictionary)
{
    XYLog("Driver init()\n");
    m_pBTIntel = NULL;
    m_pDevice = NULL;
    m_pmNotifier = NULL;
    m_wakeCall = NULL;
    m_wakeLock = NULL;
    m_sleepStartNs = 0;
    m_sleepStartValid = false;
    m_wakePending = false;
    m_stopping = false;
    m_wakeFixMode = 1;
    m_wakeFixMinSleepNs = 1800ULL * 1000000000ULL;
    return super::init(dictionary);
}

void IntelBluetoothFirmware::free() {
    XYLog("Driver free()\n");
    if (m_wakeCall) {
        thread_call_cancel(m_wakeCall);
        thread_call_free(m_wakeCall);
        m_wakeCall = NULL;
    }
    if (m_wakeLock) {
        IOLockFree(m_wakeLock);
        m_wakeLock = NULL;
    }
    super::free();
}

bool IntelBluetoothFirmware::start(IOService *provider)
{
    XYLog("Driver Start()\n");
    char fwName[64];
    m_pDevice = OSDynamicCast(IOUSBHostDevice, provider);
    if (m_pDevice == NULL) {
        XYLog("Driver Start fail, not usb device\n");
        return false;
    }
    PMinit();
    registerPowerDriver(this, myTwoStates, 2);
    provider->joinPMtree(this);
    makeUsable();
    
    if (!super::start(provider)) {
        return false;
    }
    
    if (!m_pDevice->open(this)) {
        XYLog("start fail, can not open device\n");
        cleanUp();
        stop(this);
        return false;
    }
    if (currentType == kTypeGen1) {
        m_pBTIntel = new IntelBluetoothOpsGen1();
    } else {
        m_pBTIntel = new IntelBluetoothOpsGen3();
    }
    if (!m_pBTIntel->initWithDevice(this, m_pDevice)) {
        XYLog("start fail, can not init device\n");
        cleanUp();
        stop(this);
        return false;
    }
    XYLog("BT init succeed\n");
    if (!m_pBTIntel->setup()) {
        cleanUp();
        stop(this);
        return false;
    }
    m_pBTIntel->getFirmwareName(fwName, sizeof(fwName));
    publishReg(true, fwName);
    cleanUp();
    registerWakeRecovery();
    return true;
}

void IntelBluetoothFirmware::publishReg(bool isSucceed, const char *fwName)
{
    if (!m_pDevice) {
        return;
    }
    m_pDevice->setProperty("FirmwareLoaded", isSucceed);
    if (isSucceed)
        setProperty("fw_name", OSString::withCString(fwName));
    // Monterey+
    if (version_major >= 21)
        m_pDevice->setName("Bluetooth USB Host Controller");
}

void IntelBluetoothFirmware::cleanUp()
{
    XYLog("Clean up...\n");
    OSSafeReleaseNULL(m_pBTIntel);
    if (m_pDevice) {
        if (m_pDevice->isOpen(this)) {
            m_pDevice->close(this);
        }
        m_pDevice = NULL;
    }
}

IOReturn IntelBluetoothFirmware::setPowerState(unsigned long powerStateOrdinal, IOService *whatDevice)
{
//    XYLog("setPowerState powerStateOrdinal=%lu\n", powerStateOrdinal);
    return IOPMAckImplied;
}

#pragma mark - Standby/hibernate wake recovery
//
// On Standby (hibernation) the platform removes power from the Bluetooth controller, so
// its RAM-based Intel firmware is gone when the system resumes from the sleep image.
// Apple's IOBluetoothHostControllerUSBTransport and bluetoothd keep their stale objects
// and never notice, and this driver only uploaded firmware once in start().
//
// Recovery: register for system power messages, and on wake re-enumerate the USB device
// (IOUSBHostDevice::reset) so that the whole stack replays the cold-boot path:
// probe -> start -> firmware upload -> transport attaches -> bluetoothd re-initialises.
//

bool IntelBluetoothFirmware::registerWakeRecovery()
{
    m_wakeLock = IOLockAlloc();
    if (!m_wakeLock) {
        XYLog("wake recovery: failed to allocate lock\n");
        return false;
    }
    m_stopping = false;
    m_wakePending = false;
    m_sleepStartValid = false;
    
    uint32_t mode = 1;                  // 0 = off, 1 = gated by sleep duration, 2 = every wake
    PE_parse_boot_argn("ibtwakefix", &mode, sizeof(mode));
    m_wakeFixMode = mode;
    
    uint32_t minSleepSec = 1800;        // only recover after sleeps long enough to reach Standby
    PE_parse_boot_argn("ibtwakefixsleep", &minSleepSec, sizeof(minSleepSec));
    m_wakeFixMinSleepNs = (uint64_t)minSleepSec * 1000000000ULL;
    
    if (m_wakeFixMode == 0) {
        XYLog("wake recovery: disabled (ibtwakefix=0)\n");
        return true;
    }
    
    m_wakeCall = thread_call_allocate(wakeRecoveryThread, this);
    if (!m_wakeCall) {
        XYLog("wake recovery: failed to allocate thread call\n");
        return false;
    }
    
    IOPMrootDomain *root = getPMRootDomain();
    if (!root) {
        XYLog("wake recovery: no PM root domain\n");
        return false;
    }
    
    const OSSymbol *interest = OSSymbol::withCString(kIOGeneralInterest);
    if (!interest) {
        XYLog("wake recovery: failed to allocate interest symbol\n");
        return false;
    }
    m_pmNotifier = root->registerInterest(interest, powerInterestHandler, this, NULL);
    interest->release();
    if (!m_pmNotifier) {
        XYLog("wake recovery: registerInterest failed\n");
        return false;
    }
    XYLog("wake recovery: registered (mode=%u, minSleep=%us)\n", m_wakeFixMode, minSleepSec);
    return true;
}

void IntelBluetoothFirmware::unregisterWakeRecovery()
{
    if (m_wakeLock) {
        IOLockLock(m_wakeLock);
        m_stopping = true;
        IOLockUnlock(m_wakeLock);
    } else {
        m_stopping = true;
    }
    
    if (m_pmNotifier) {
        m_pmNotifier->disable();
        m_pmNotifier->remove();
        m_pmNotifier = NULL;
    }
    
    if (m_wakeCall) {
        bool cancelled = thread_call_cancel(m_wakeCall);
        XYLog("wake recovery: cancelled pending call = %d\n", cancelled);
        if (cancelled) {
            // The pending schedule held an extra reference on us
            if (m_wakeLock) {
                IOLockLock(m_wakeLock);
                m_wakePending = false;
                IOLockUnlock(m_wakeLock);
            }
            thread_call_free(m_wakeCall);
            m_wakeCall = NULL;
            release();
        }
    }
}

static IOReturn powerInterestHandler(void *target, void *refCon, UInt32 messageType,
                                     IOService *provider, void *messageArgument, vm_size_t argSize)
{
    IntelBluetoothFirmware *self = reinterpret_cast<IntelBluetoothFirmware *>(target);
    if (!self) {
        return kIOReturnSuccess;
    }
    return self->handlePowerInterest(messageType, provider, messageArgument);
}

IOReturn IntelBluetoothFirmware::handlePowerInterest(UInt32 messageType, IOService *provider, void *messageArgument)
{
    switch (messageType) {
        case kIOMessageCanSystemSleep:
            // Approve immediately so sleep is not delayed
            if (provider) {
                provider->allowPowerChange((unsigned long)(uintptr_t)messageArgument);
            }
            return kIOReturnSuccess;
            
        case kIOMessageSystemWillSleep:
            m_sleepStartNs = wallClockNs();
            m_sleepStartValid = true;
            XYLog("system will sleep, wake recovery armed\n");
            if (provider) {
                provider->allowPowerChange((unsigned long)(uintptr_t)messageArgument);
            }
            return kIOReturnSuccess;
            
        case kIOMessageSystemWillPowerOn:
            XYLog("system will power on\n");
            return kIOReturnSuccess;
            
        case kIOMessageSystemHasPoweredOn: {
            uint64_t now = wallClockNs();
            uint64_t sleptNs = 0;
            bool haveSleep = m_sleepStartValid && now > m_sleepStartNs;
            if (haveSleep) {
                sleptNs = now - m_sleepStartNs;
            }
            m_sleepStartValid = false;
            
            bool should = false;
            if (m_wakeFixMode == 0) {
                should = false;
            } else if (m_wakeFixMode >= 2) {
                should = true;
            } else {
                // Mode 1: gate on sleep duration. If the sleep message was never seen,
                // assume the controller may have lost power and recover anyway.
                should = !haveSleep || sleptNs >= m_wakeFixMinSleepNs;
            }
            
            XYLog("system has powered on (slept %llu s, mode %u) -> wake recovery %s\n",
                  (unsigned long long)(sleptNs / 1000000000ULL), m_wakeFixMode,
                  should ? "scheduled" : "skipped");
            if (should) {
                scheduleWakeRecovery(2000);
            }
            return kIOReturnSuccess;
        }
            
        default:
            break;
    }
    return kIOReturnSuccess;
}

void IntelBluetoothFirmware::scheduleWakeRecovery(uint64_t delayMs)
{
    if (!m_wakeCall || !m_wakeLock) {
        XYLog("wake recovery: not registered, ignoring\n");
        return;
    }
    
    IOLockLock(m_wakeLock);
    if (m_wakePending || m_stopping) {
        IOLockUnlock(m_wakeLock);
        XYLog("wake recovery: already pending or stopping\n");
        return;
    }
    m_wakePending = true;
    IOLockUnlock(m_wakeLock);
    
    retain();   // balanced in wakeRecoveryThread()
    AbsoluteTime deadline;
    clock_interval_to_deadline((uint32_t)delayMs, kMillisecondScale, reinterpret_cast<uint64_t *>(&deadline));
    if (thread_call_enter_delayed(m_wakeCall, deadline)) {
        // thread_call_enter_delayed returns TRUE when a call was already pending and
        // was rescheduled in place. That earlier schedule still owns its reference;
        // drop the extra one we just took (the callback runs once).
        XYLog("wake recovery: rescheduled pending thread call, dropping extra reference\n");
        release();
    }
}

void IntelBluetoothFirmware::wakeRecoveryThread(thread_call_param_t param0, thread_call_param_t param1)
{
    IntelBluetoothFirmware *self = reinterpret_cast<IntelBluetoothFirmware *>(param0);
    if (!self) {
        return;
    }
    
    bool stopping = true;
    if (self->m_wakeLock) {
        IOLockLock(self->m_wakeLock);
        stopping = self->m_stopping;
        self->m_wakePending = false;
        IOLockUnlock(self->m_wakeLock);
    }
    if (!stopping) {
        self->performWakeRecovery();
    } else {
        XYLog("wake recovery: driver stopping, skipping recovery\n");
    }
    self->release();
}

void IntelBluetoothFirmware::performWakeRecovery()
{
    IOUSBHostDevice *dev = OSDynamicCast(IOUSBHostDevice, getProvider());
    if (!dev) {
        XYLog("wake recovery: provider is not a USB device, abort\n");
        return;
    }
    dev->retain();
    
    XYLog("wake recovery: waiting for the USB stack to settle\n");
    IOSleep(1000);
    
    IOReturn ret = kIOReturnError;
    for (uint32_t i = 0; i < 3; i++) {
        ret = dev->reset();
        XYLog("wake recovery: reset() try %u returned 0x%x\n", i + 1, ret);
        if (ret == kIOReturnSuccess) {
            break;
        }
        IOSleep(1500);
    }
    
    if (ret == kIOReturnSuccess) {
        // The old device object (and this driver instance) is being terminated and the
        // device will be re-enumerated. A fresh instance probes and re-uploads firmware.
        XYLog("wake recovery: device re-enumeration triggered, handing over\n");
        dev->release();
        return;
    }
    
    XYLog("wake recovery: reset() failed, falling back to in-place reinit\n");
    reinitInPlace(dev);
    dev->release();
}

bool IntelBluetoothFirmware::reinitInPlace(IOUSBHostDevice *dev)
{
    char fwName[64];
    bool ok = false;
    
    XYLog("in-place reinit: begin\n");
    
    // Interface sessions (Apple's transport) may coexist with one device session,
    // so try to open directly first.
    bool opened = dev->open(this);
    if (!opened) {
        // Strip the configuration to make interface drivers and bluetoothd clients let go
        dev->setConfiguration(0);
        IOSleep(500);
        for (int i = 0; i < 5 && !opened; i++) {
            opened = dev->open(this);
            if (!opened) {
                IOSleep(300);
            }
        }
    }
    if (!opened) {
        XYLog("in-place reinit: cannot open device exclusively\n");
        dev->setConfiguration(1);
        return false;
    }
    
    // Evict any leftover interface clients before re-downloading firmware
    dev->setConfiguration(0);
    IOSleep(300);
    
    memset(fwName, 0, sizeof(fwName));
    BtIntel *ops = (currentType == kTypeGen1) ? (BtIntel *)new IntelBluetoothOpsGen1()
                                              : (BtIntel *)new IntelBluetoothOpsGen3();
    if (ops) {
        if (ops->initWithDevice(this, dev)) {
            ok = ops->setup();
            if (ok) {
                ops->getFirmwareName(fwName, sizeof(fwName));
            }
        } else {
            XYLog("in-place reinit: initWithDevice failed\n");
        }
        ops->release();
    } else {
        XYLog("in-place reinit: out of memory\n");
    }
    
    dev->close(this);
    IOSleep(300);
    
    // Re-create the interfaces so Apple's transport and bluetoothd can attach again
    uint8_t configValue = 1;
    const StandardUSB::ConfigurationDescriptor *configDescriptor = dev->getConfigurationDescriptor(0);
    if (configDescriptor) {
        configValue = configDescriptor->bConfigurationValue;
    }
    IOReturn ret = dev->setConfiguration(configValue);
    XYLog("in-place reinit: setup %s, restore configuration %u returned 0x%x\n",
          ok ? "ok" : "failed", configValue, ret);
    
    m_pDevice = dev;
    publishReg(ok, ok ? fwName : "unknown");
    m_pDevice = NULL;
    
    return ok;
}

void IntelBluetoothFirmware::stop(IOService *provider)
{
    XYLog("Driver Stop()\n");
    unregisterWakeRecovery();
    PMstop();
    super::stop(provider);
}

IOService * IntelBluetoothFirmware::probe(IOService *provider, SInt32 *score)
{
    XYLog("Driver Probe()\n");
    if (!super::probe(provider, score)) {
        XYLog("super probe failed\n");
        return NULL;
    }
    m_pDevice = OSDynamicCast(IOUSBHostDevice, provider);
    if (!m_pDevice) {
        XYLog("is not usb device\n");
        return NULL;
    }
    UInt16 vendorID = USBToHost16(m_pDevice->getDeviceDescriptor()->idVendor);
    UInt16 productID = USBToHost16(m_pDevice->getDeviceDescriptor()->idProduct);
    XYLog("name=%s, class=%s, vendorID=0x%04X, productID=0x%04X\n", m_pDevice->getName(), provider->metaClass->getClassName(), vendorID, productID);
    if (productID == 0x07dc || productID == 0x0a2a || productID == 0x0aa7) {
        currentType = kTypeGen1;
    } else if (productID == 0x0032 || productID == 0x0033 || productID == 0x0035
               || productID == 0x0036 || productID == 0x0038) {
        currentType = kTypeGen3;
    } else {
        currentType = kTypeGen2;
    }
    m_pDevice = NULL;
    return this;
}
