#ifndef NATIVE_TEST_FREERTOS_STUB_H
#define NATIVE_TEST_FREERTOS_STUB_H

// Host stand-in for the FreeRTOS header src/hal/TwaiListenOnlyRx.cpp includes. TickType_t
// and pdMS_TO_TICKS come from the TWAI driver stub. Only on the native include path.
#include "driver/twai.h"

#endif // NATIVE_TEST_FREERTOS_STUB_H
