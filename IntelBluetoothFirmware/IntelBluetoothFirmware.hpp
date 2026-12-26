/** @file
  Copyright (c) 2020 zxystd. All rights reserved.
  SPDX-License-Identifier: GPL-3.0-only
**/

//
//  IntelBluetoothFirmware.hpp
//  IntelBluetoothFirmware
//
//  Created by zxystd on 2019/11/17.
//  Copyright © 2019 zxystd. All rights reserved.
//

#ifndef IntelBluetoothFirmware_H
#define IntelBluetoothFirmware_H

#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOLocks.h>
#include <IOKit/usb/USB.h>
#include <libkern/OSKextLib.h>
#include <IOKit/usb/IOUSBHostDevice.h>
#include <IOKit/usb/IOUSBHostInterface.h>
#include <IOKit/IONotifier.h>
#include <kern/thread_call.h>

#include "BtIntel.h"

enum BTType {
    kTypeGen1,
    kTypeGen2,
    kTypeGen3,
} ;

class IntelBluetoothFirmware : public IOService
{
    OSDeclareDefaultStructors (IntelBluetoothFirmware)
    
public:
    
    bool init(OSDictionary *dictionary = NULL) override;
    
    void free() override;
    
    bool start(IOService *provider) override;
    
    void stop(IOService *provider) override;
    
    IOService * probe(IOService *provider, SInt32 *score) override;
    
    IOReturn setPowerState(unsigned long powerStateOrdinal, IOService *whatDevice) override;
    
    // Called from the PM root domain interest notification (kIOGeneralInterest)
    IOReturn handlePowerInterest(UInt32 messageType, IOService *provider, void *messageArgument);
    
    void cleanUp();
    
    void publishReg(bool isSucceed, const char *fwName);
    
private:
    
    // Standby/hibernate wake recovery: the controller loses its RAM firmware when the
    // platform powers off (Standby), so re-plug the USB device on wake to re-upload it.
    bool registerWakeRecovery();
    
    void unregisterWakeRecovery();
    
    void scheduleWakeRecovery(uint64_t delayMs);
    
    static void wakeRecoveryThread(thread_call_param_t param0, thread_call_param_t param1);
    
    void performWakeRecovery();
    
    bool reinitInPlace(IOUSBHostDevice *dev);
    
    BTType currentType;
    BtIntel *m_pBTIntel;
    IOUSBHostDevice* m_pDevice;
    
    IONotifier *m_pmNotifier;
    thread_call_t m_wakeCall;
    IOLock *m_wakeLock;
    uint64_t m_sleepStartNs;
    bool m_sleepStartValid;
    bool m_wakePending;
    bool m_stopping;
    uint32_t m_wakeFixMode;         // 0: off, 1: gated by sleep duration, 2: every wake
    uint64_t m_wakeFixMinSleepNs;   // minimum sleep duration that triggers recovery (mode 1)
};

#endif
