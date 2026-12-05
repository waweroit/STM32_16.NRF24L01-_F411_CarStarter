#include "SecureSessionStorage.h"
#include "CarStorage.h"
bool SecureSessionStorage_NextBootCounter(uint32_t *bootCounter)
{
    if (!bootCounter || !CarStorage_Ready()) return false;
    bool persistent = CarStorage_IsPersistent();
    CarStoredData data = *CarStorage_Get();
    if (data.bootCounter >= 0xFFFFFFu) return false;
    ++data.bootCounter;
    if (!CarStorage_Save(&data)) return false;
    if (persistent && !CarStorage_IsPersistent()) {
        /* A cold start with a failed journal starts from the RAM defaults. */
        CarStorage_Init(NULL);
        data = *CarStorage_Get();
        data.bootCounter = 1u;
        if (!CarStorage_Save(&data)) return false;
    }
    *bootCounter = data.bootCounter;
    return true;
}
