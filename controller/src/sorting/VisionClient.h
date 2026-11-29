// Client of 3.1 read part label on the Vision phone: POST {} to
// http://<host>:<port><path>, answer
//   {"reading_result": "...", "origin": "...", "destination": "...", "part_id": "..."}
// Host, port, path and timeout come from the engineering parameters at
// every call. Blocks for up to the timeout, so call it from the sequence
// task only.
#pragma once

#include <Arduino.h>

struct PartLabel {
    String readingResult;  // "success", "info lost", "none", "fault"
    String origin;
    String destination;
    String partId;
};

namespace vision {

// True and `out` filled when the phone answered with a well-formed body.
// False (and `error` set) on a connection error, a timeout, an HTTP error
// or a malformed body: the sequence treats that as a vision fault.
bool readPartLabel(PartLabel &out, String &error);

}  // namespace vision
