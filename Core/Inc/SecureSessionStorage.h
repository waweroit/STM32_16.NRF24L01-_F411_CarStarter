#ifndef SECURE_SESSION_STORAGE_H
#define SECURE_SESSION_STORAGE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Returns the next 24-bit boot counter. A RAM-only cold start returns 1.
 */
bool SecureSessionStorage_NextBootCounter(uint32_t *bootCounter);

#ifdef __cplusplus
}
#endif

#endif /* SECURE_SESSION_STORAGE_H */
