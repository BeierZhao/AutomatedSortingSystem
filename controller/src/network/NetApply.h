// Applies a network setting as soon as the serial HMI stores it
// (settings::onApply):
//
//   GWHOST, GWPORT, STPATH, ALPATH, SRPATH  the SCADA client switches to the
//                                           new receiver 0.3 s after the
//                                           last change
//   SSID, PASS                              Wi-Fi reconnects 1.5 s after
//                                           the last change, so the panel's
//                                           SSID + PASS pair is applied once
//
// Static IP and the HTTP port are compile-time (NetConfig.h) and need a
// rebuild.
#pragma once

#include "ScadaClient.h"

namespace netapply {

// Call after scada.begin() and wifiBegin().
void begin(ScadaClient &scada);

}  // namespace netapply
