/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * MinimalAppleACMRegistry.c — Pure C command auditor & context table skeleton
 * for MinimalAppleACM (zero XNU dependencies).
 */
#include "MinimalAppleACMRegistry.h"

#include <string.h>

void minimal_acm_registry_init(MinimalACMRegistry *reg) {
    if (!reg) return;
    memset(reg, 0, sizeof(*reg));
    reg->loggingLevel = 0;
    reg->doubleClickCount = 0;
    reg->nextHandleId = 1;
}

static uint32_t record_audit(MinimalACMRegistry *reg,
                             uint8_t command,
                             uint32_t version,
                             uint32_t inSize,
                             uint32_t outSize,
                             uint32_t ioFlags,
                             const uint8_t *inBytes,
                             bool *isNewEntry) {
    if (isNewEntry) *isNewEntry = false;
    reg->auditTotalCount++;

    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_AUDIT_ENTRIES; ++i) {
        if (reg->audit[i].used &&
            reg->audit[i].command == command &&
            reg->audit[i].version == version &&
            reg->audit[i].lastInSize == inSize &&
            reg->audit[i].lastOutSize == outSize) {
            reg->audit[i].lastFlags = ioFlags;
            reg->audit[i].hitCount++;
            return reg->audit[i].hitCount;
        }
    }

    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_AUDIT_ENTRIES; ++i) {
        if (!reg->audit[i].used) {
            reg->audit[i].used = true;
            reg->audit[i].command = command;
            reg->audit[i].version = version;
            reg->audit[i].lastInSize = inSize;
            reg->audit[i].lastOutSize = outSize;
            reg->audit[i].lastFlags = ioFlags;
            reg->audit[i].hitCount = 1;
            uint8_t cap = inSize < MINIMAL_ACM_AUDIT_HEX_BYTES
                              ? (uint8_t)inSize
                              : (uint8_t)MINIMAL_ACM_AUDIT_HEX_BYTES;
            if (inBytes && cap > 0) {
                memcpy(reg->audit[i].firstHex, inBytes, cap);
                reg->audit[i].firstHexLen = cap;
            } else {
                reg->audit[i].firstHexLen = 0;
            }
            reg->auditUniqueCount++;
            if (isNewEntry) *isNewEntry = true;
            return 1;
        }
    }

    return reg->auditTotalCount;
}

static MinimalACMContextSlot *find_context_by_bytes(MinimalACMRegistry *reg,
                                                   const uint8_t handle[MINIMAL_ACM_HANDLE_SIZE]) {
    if (!reg || !handle) return NULL;
    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_CONTEXTS; ++i) {
        if (reg->contexts[i].inUse &&
            memcmp(reg->contexts[i].handleBytes, handle, MINIMAL_ACM_HANDLE_SIZE) == 0) {
            return &reg->contexts[i];
        }
    }
    return NULL;
}

static uint32_t read_le32(const uint8_t p[4]) {
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static int32_t context_set_data(MinimalACMContextSlot *ctx,
                                uint32_t dataType,
                                const uint8_t *bytes,
                                uint32_t len) {
    if (!ctx || len > MINIMAL_ACM_MAX_CTX_DATA_LEN) {
        return kMinimalACMStatusInvalidParam;
    }
    MinimalACMContextDataSlot *existing = NULL;
    MinimalACMContextDataSlot *freeSlot = NULL;
    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_CTX_DATA; ++i) {
        if (ctx->data[i].inUse && ctx->data[i].dataType == dataType) {
            existing = &ctx->data[i];
            break;
        }
        if (!ctx->data[i].inUse && !freeSlot) {
            freeSlot = &ctx->data[i];
        }
    }
    /* len == 0 clears and securely wipes the data slot (e.g. setCredential:nil). */
    if (len == 0u) {
        if (existing) {
            memset(existing, 0, sizeof(*existing));
        }
        return kMinimalACMStatusSuccess;
    }
    MinimalACMContextDataSlot *target = existing ? existing : freeSlot;
    if (!target) {
        return kMinimalACMStatusNoMemory;
    }
    memset(target->bytes, 0, sizeof(target->bytes));
    target->inUse = true;
    target->dataType = dataType;
    target->len = len;
    if (bytes) {
        memcpy(target->bytes, bytes, len);
    }
    return kMinimalACMStatusSuccess;
}

static void write_le16(uint8_t p[2], uint16_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
}

static void write_le32(uint8_t p[4], uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static int32_t env_set_var(MinimalACMRegistry *reg,
                           uint32_t varId,
                           const uint8_t *bytes,
                           size_t len) {
    if (!reg || len > MINIMAL_ACM_MAX_ENV_LEN) {
        return kMinimalACMStatusInvalidParam;
    }
    MinimalACMEnvSlot *target = NULL;
    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_ENV_VARS; ++i) {
        if (reg->envVars[i].inUse && reg->envVars[i].varId == varId) {
            target = &reg->envVars[i];
            break;
        }
        if (!reg->envVars[i].inUse && !target) {
            target = &reg->envVars[i];
        }
    }
    if (!target) {
        return kMinimalACMStatusNoMemory;
    }
    target->inUse = true;
    target->varId = varId;
    target->len = (uint32_t)len;
    if (len > 0u && bytes) {
        memcpy(target->bytes, bytes, len);
    }
    return kMinimalACMStatusSuccess;
}

static int32_t env_get_var(const MinimalACMRegistry *reg,
                           uint32_t varId,
                           uint8_t *outBuf,
                           size_t outCap,
                           size_t *inOutSize) {
    if (!reg || !outBuf || !inOutSize || outCap == 0u) {
        return kMinimalACMStatusInvalidParam;
    }

    if (varId == MINIMAL_ACM_ENV_VAR_POOL_INFO) {
        if (outCap < MINIMAL_ACM_POOL_INFO_OUTSIZE) {
            *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;
        }
        /*
         * Matches 26C5035r DataProvider_var69 (0xfffffe000903f928):
         *   [0..1]  = 256 (0x0100) max total contexts
         *   [2..3]  = 192 (0x00c0) max disposable contexts
         *   [4..5]  = active total contexts
         *   [6..7]  = active disposable contexts
         *   [8..9]  = active persistent contexts (0)
         *   [10..25] = age bucket counts (0)
         */
        uint8_t resp[MINIMAL_ACM_POOL_INFO_OUTSIZE];
        memset(resp, 0, sizeof(resp));
        uint16_t active = (uint16_t)minimal_acm_context_active_count(reg);
        write_le16(resp + 0, (uint16_t)MINIMAL_ACM_MAX_CONTEXTS);
        write_le16(resp + 2, (uint16_t)((MINIMAL_ACM_MAX_CONTEXTS * 3u) / 4u));
        write_le16(resp + 4, active);
        write_le16(resp + 6, active);
        memcpy(outBuf, resp, sizeof(resp));
        *inOutSize = sizeof(resp);
        return kMinimalACMStatusSuccess;
    }

    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_ENV_VARS; ++i) {
        if (reg->envVars[i].inUse && reg->envVars[i].varId == varId) {
            size_t copyLen = reg->envVars[i].len < outCap ? reg->envVars[i].len : outCap;
            if (copyLen > 0u) {
                memcpy(outBuf, reg->envVars[i].bytes, copyLen);
            }
            *inOutSize = copyLen;
            return kMinimalACMStatusSuccess;
        }
    }

    *inOutSize = 0u;
    return kMinimalACMStatusNotFound;
}

static int32_t context_get_data(MinimalACMContextSlot *ctx,
                                uint32_t dataType,
                                uint32_t propertyId,
                                bool getSizeOnly,
                                uint8_t *outBuf,
                                size_t outCap,
                                size_t *inOutSize) {
    if (!ctx || !outBuf || !inOutSize || outCap == 0u) {
        return kMinimalACMStatusInvalidParam;
    }

    /*
     * Fail-closed for data property queries (ACMContextGetDataProperty):
     * returning unparsed seed bytes here causes coreauthd to crash when
     * decoding typed properties.
     */
    if (propertyId != 0u) {
        *inOutSize = 0u;
        return kMinimalACMStatusNotFound;
    }

    MinimalACMContextDataSlot *slot = NULL;
    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_CTX_DATA; ++i) {
        if (ctx->data[i].inUse && ctx->data[i].dataType == dataType) {
            slot = &ctx->data[i];
            break;
        }
    }
    if (!slot) {
        /*
         * Per 26C5035r DataType table (0xfffffe000cb1a998), only types 13 and 14
         * have dynamic generator callbacks (flags=0x0a, e.g. credentialEncodingSeed).
         * All other unset data types must return NotFound.
         */
        if (dataType != 13u && dataType != 14u) {
            *inOutSize = 0u;
            return kMinimalACMStatusNotFound;
        }
        uint8_t seed[32];
        uint64_t mix = (ctx->handleId * 0x9e3779b97f4a7c15ULL) ^ ((uint64_t)dataType << 16) ^ 0x554b4501ULL;
        for (size_t i = 0; i < sizeof(seed); ++i) {
            mix ^= mix >> 12;
            mix ^= mix << 25;
            mix ^= mix >> 27;
            uint8_t b = (uint8_t)((mix * 0x2545f4914f6cdd1dULL) >> 56);
            seed[i] = (b == 0u) ? (uint8_t)(i + 1u) : b;
        }
        int32_t rc = context_set_data(ctx, dataType, seed, (uint32_t)sizeof(seed));
        if (rc != kMinimalACMStatusSuccess) {
            return rc;
        }
        for (uint32_t i = 0; i < MINIMAL_ACM_MAX_CTX_DATA; ++i) {
            if (ctx->data[i].inUse && ctx->data[i].dataType == dataType) {
                slot = &ctx->data[i];
                break;
            }
        }
        if (!slot) return kMinimalACMStatusNoMemory;
    }

    if (getSizeOnly) {
        if (outCap < 4u) {
            *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;
        }
        write_le32(outBuf, slot->len);
        *inOutSize = 4u;
        return kMinimalACMStatusSuccess;
    }

    size_t copyLen = slot->len < outCap ? slot->len : outCap;
    if (copyLen > 0u) {
        memcpy(outBuf, slot->bytes, copyLen);
    }
    *inOutSize = copyLen;
    return kMinimalACMStatusSuccess;
}

int32_t minimal_acm_registry_perform_command(MinimalACMRegistry *reg,
                                             uint32_t mode,
                                             const void *inBuf,
                                             size_t inSize,
                                             void *outBuf,
                                             size_t *inOutSize,
                                             uint32_t ioFlags,
                                             MinimalACMCommandHeader *outHdr,
                                             bool *shouldLog,
                                             uint32_t *hitCount,
                                             bool *isNewEntry) {
    if (shouldLog) *shouldLog = false;
    if (hitCount) *hitCount = 0;
    if (isNewEntry) *isNewEntry = false;
    if (outHdr) memset(outHdr, 0, sizeof(*outHdr));

    if (!reg || !inBuf || inSize < MINIMAL_ACM_MIN_COMMAND_SIZE ||
        inSize > MINIMAL_ACM_MAX_COMMAND_SIZE) {
        return kMinimalACMStatusInvalidParam;
    }

    const size_t outCap = (outBuf && inOutSize) ? *inOutSize : 0;

    MinimalACMCommandHeader hdr;
    memcpy(&hdr, inBuf, sizeof(hdr));
    if (outHdr) *outHdr = hdr;

    reg->totalPerformCommands++;
    const uint32_t hits = record_audit(reg, hdr.command, hdr.version,
                                       (uint32_t)inSize, (uint32_t)outCap,
                                       ioFlags, (const uint8_t *)inBuf,
                                       isNewEntry);
    if (hitCount) *hitCount = hits;
    if (shouldLog) {
        *shouldLog = (hits <= 8u) || ((hits % 64u) == 0u);
    }

    /*
     * Mode 3 (minimal context lifecycle):
     *   - 0x16 (22): feature probe -> 1 zero byte
     *   - 0x24 (36) / 0x34 (52): ACMContextCreate -> 21 bytes (16B handle + 1B flag + 4B info)
     *   - 0x01 (1):  ACMContextCreateLegacy -> 17 bytes (16B handle + 1B flag)
     *   - 0x02 (2):  ACMContextDelete -> free 16B handle, 0 bytes out
     * Everything else remains Fail-Closed (kMinimalACMStatusNotSupported) while
     * still being audited in MinimalACMAudit.
     */
    if (mode >= 3u) {
        switch (hdr.command) {
        case kMinimalACMCmdFeatureProbe:
            if (outBuf && inOutSize && outCap >= 1u) {
                ((uint8_t *)outBuf)[0] = 0u;
                *inOutSize = 1u;
                return kMinimalACMStatusSuccess;
            }
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdContextCreate:
        case kMinimalACMCmdContextCreateFlags:
            if (outBuf && inOutSize && outCap >= MINIMAL_ACM_CREATE_OUTSIZE) {
                uint8_t resp[MINIMAL_ACM_CREATE_OUTSIZE];
                memset(resp, 0, sizeof(resp));
                if (!minimal_acm_context_create_bytes(reg, 0u, hdr.command, resp)) {
                    *inOutSize = 0u;
                    return kMinimalACMStatusNoMemory;
                }
                resp[16] = 0u; /* context flags byte */
                resp[17] = 1u; /* non-zero generation/info */
                memcpy(outBuf, resp, sizeof(resp));
                *inOutSize = sizeof(resp);
                return kMinimalACMStatusSuccess;
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdContextCreateLegacy:
            if (outBuf && inOutSize && outCap >= MINIMAL_ACM_CREATE_LEGACY_OUTSIZE) {
                uint8_t resp[MINIMAL_ACM_CREATE_LEGACY_OUTSIZE];
                memset(resp, 0, sizeof(resp));
                if (!minimal_acm_context_create_bytes(reg, 0u, hdr.command, resp)) {
                    *inOutSize = 0u;
                    return kMinimalACMStatusNoMemory;
                }
                resp[16] = 0u;
                memcpy(outBuf, resp, sizeof(resp));
                *inOutSize = sizeof(resp);
                return kMinimalACMStatusSuccess;
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdContextDelete:
            if (inSize >= MINIMAL_ACM_MIN_COMMAND_SIZE + MINIMAL_ACM_HANDLE_SIZE) {
                const uint8_t *handle =
                    ((const uint8_t *)inBuf) + MINIMAL_ACM_MIN_COMMAND_SIZE;
                (void)minimal_acm_context_delete_bytes(reg, handle);
                if (inOutSize) *inOutSize = 0u;
                return kMinimalACMStatusSuccess;
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdContextActivate:
            if (inSize >= MINIMAL_ACM_MIN_COMMAND_SIZE + MINIMAL_ACM_HANDLE_SIZE) {
                const uint8_t *handle =
                    ((const uint8_t *)inBuf) + MINIMAL_ACM_MIN_COMMAND_SIZE;
                if (inOutSize) *inOutSize = 0u;
                return minimal_acm_context_exists_bytes(reg, handle)
                           ? kMinimalACMStatusSuccess
                           : kMinimalACMStatusNotFound;
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdVerifyPolicy:
            if (inSize >= MINIMAL_ACM_MIN_COMMAND_SIZE + MINIMAL_ACM_HANDLE_SIZE &&
                outBuf && inOutSize && outCap >= MINIMAL_ACM_VERIFY_POLICY_OUTSIZE) {
                const uint8_t *handle =
                    ((const uint8_t *)inBuf) + MINIMAL_ACM_MIN_COMMAND_SIZE;
                if (!minimal_acm_context_exists_bytes(reg, handle)) {
                    *inOutSize = 0u;
                    return kMinimalACMStatusNotFound;
                }
                /*
                 * Fail-closed policy evaluation:
                 *   out[0..3]   = 0 (satisfied = false -> prompt user for credential)
                 *   out[4..7]   = 1 (leaf credential requirement type)
                 *   out[8..11]  = 0 (state = unsatisfied)
                 *   out[12..15] = 0 (priority)
                 *   out[16..19] = 0 (payload length = 0)
                 */
                uint8_t resp[MINIMAL_ACM_VERIFY_POLICY_OUTSIZE];
                memset(resp, 0, sizeof(resp));
                resp[4] = 1u;
                memcpy(outBuf, resp, sizeof(resp));
                *inOutSize = sizeof(resp);
                return kMinimalACMStatusSuccess;
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdContainsCredType:
            if (inSize >= MINIMAL_ACM_CRED_QUERY_INSIZE &&
                outBuf && inOutSize && outCap >= MINIMAL_ACM_CRED_QUERY_OUTSIZE) {
                const uint8_t *p = (const uint8_t *)inBuf;
                MinimalACMContextSlot *ctx =
                    find_context_by_bytes(reg, p + MINIMAL_ACM_MIN_COMMAND_SIZE);
                if (!ctx) {
                    *inOutSize = 0u;
                    return kMinimalACMStatusNotFound;
                }
                uint32_t credType = read_le32(p + 24);
                uint32_t present = (credType < 32u && ((ctx->credTypesMask & (1u << credType)) != 0u)) ? 1u : 0u;
                write_le32((uint8_t *)outBuf, present);
                *inOutSize = MINIMAL_ACM_CRED_QUERY_OUTSIZE;
                return kMinimalACMStatusSuccess;
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdRemoveCredByType:
            if (inSize >= MINIMAL_ACM_CRED_QUERY_INSIZE) {
                const uint8_t *p = (const uint8_t *)inBuf;
                MinimalACMContextSlot *ctx =
                    find_context_by_bytes(reg, p + MINIMAL_ACM_MIN_COMMAND_SIZE);
                if (!ctx) {
                    if (inOutSize) *inOutSize = 0u;
                    return kMinimalACMStatusNotFound;
                }
                uint32_t credType = read_le32(p + 24);
                if (credType < 32u) {
                    ctx->credTypesMask &= ~(1u << credType);
                }
                if (inOutSize) *inOutSize = 0u;
                return kMinimalACMStatusSuccess;
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdContextSetData:
            if (inSize >= MINIMAL_ACM_SET_DATA_HDR_SIZE) {
                const uint8_t *p = (const uint8_t *)inBuf;
                MinimalACMContextSlot *ctx =
                    find_context_by_bytes(reg, p + MINIMAL_ACM_MIN_COMMAND_SIZE);
                if (!ctx) {
                    if (inOutSize) *inOutSize = 0u;
                    return kMinimalACMStatusNotFound;
                }
                uint32_t dataType = read_le32(p + 24);
                uint32_t dataLen = read_le32(p + 28);
                if (MINIMAL_ACM_SET_DATA_HDR_SIZE + (size_t)dataLen > inSize) {
                    if (inOutSize) *inOutSize = 0u;
                    return kMinimalACMStatusInvalidParam;
                }
                if (inOutSize) *inOutSize = 0u;
                return context_set_data(ctx, dataType,
                                        p + MINIMAL_ACM_SET_DATA_HDR_SIZE,
                                        dataLen);
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdContextCreateExtForm:
            if (inSize >= MINIMAL_ACM_MIN_COMMAND_SIZE + MINIMAL_ACM_HANDLE_SIZE &&
                outBuf && inOutSize && outCap >= MINIMAL_ACM_CREATE_EXT_OUTSIZE) {
                const uint8_t *handle =
                    ((const uint8_t *)inBuf) + MINIMAL_ACM_MIN_COMMAND_SIZE;
                if (!minimal_acm_context_exists_bytes(reg, handle)) {
                    *inOutSize = 0u;
                    return kMinimalACMStatusNotFound;
                }
                /*
                 * 26C5035r _LibCall_ACMContextCreateWithExternalForm:
                 *   out[0..3] = 1 (valid context)
                 *   out[4]    = 0 (flags)
                 *   out[5..8] = 1 (generation/info)
                 */
                uint8_t resp[MINIMAL_ACM_CREATE_EXT_OUTSIZE];
                memset(resp, 0, sizeof(resp));
                write_le32(resp + 0, 1u);
                resp[4] = 0u;
                write_le32(resp + 5, 1u);
                memcpy(outBuf, resp, sizeof(resp));
                *inOutSize = sizeof(resp);
                return kMinimalACMStatusSuccess;
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdContextCreateExtLeg:
            if (inSize >= MINIMAL_ACM_MIN_COMMAND_SIZE + MINIMAL_ACM_HANDLE_SIZE &&
                outBuf && inOutSize && outCap >= MINIMAL_ACM_CREATE_EXT_LEG_OUT) {
                const uint8_t *handle =
                    ((const uint8_t *)inBuf) + MINIMAL_ACM_MIN_COMMAND_SIZE;
                if (!minimal_acm_context_exists_bytes(reg, handle)) {
                    *inOutSize = 0u;
                    return kMinimalACMStatusNotFound;
                }
                uint8_t resp[MINIMAL_ACM_CREATE_EXT_LEG_OUT];
                memset(resp, 0, sizeof(resp));
                write_le32(resp + 0, 1u);
                resp[4] = 0u;
                memcpy(outBuf, resp, sizeof(resp));
                *inOutSize = sizeof(resp);
                return kMinimalACMStatusSuccess;
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdContextGetData:
            if (inSize >= MINIMAL_ACM_GET_DATA_MIN_SIZE && outBuf && inOutSize && outCap > 0u) {
                const uint8_t *p = (const uint8_t *)inBuf;
                MinimalACMContextSlot *ctx =
                    find_context_by_bytes(reg, p + MINIMAL_ACM_MIN_COMMAND_SIZE);
                if (!ctx) {
                    *inOutSize = 0u;
                    return kMinimalACMStatusNotFound;
                }
                uint32_t rawType = read_le32(p + 24);
                uint32_t dataType = rawType & 0xffffu;
                uint32_t propertyId = (rawType >> 16) & 0xffffu;
                bool getSizeOnly = (p[28] != 0u);
                return context_get_data(ctx, dataType, propertyId, getSizeOnly,
                                        (uint8_t *)outBuf, outCap, inOutSize);
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdGetEnvVar:
            if (inSize >= MINIMAL_ACM_ENV_HDR_SIZE && outBuf && inOutSize && outCap > 0u) {
                const uint8_t *p = (const uint8_t *)inBuf;
                uint32_t varId = read_le32(p + MINIMAL_ACM_MIN_COMMAND_SIZE);
                return env_get_var(reg, varId, (uint8_t *)outBuf, outCap, inOutSize);
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        case kMinimalACMCmdSetEnvVar:
            if (inSize >= MINIMAL_ACM_ENV_HDR_SIZE) {
                const uint8_t *p = (const uint8_t *)inBuf;
                uint32_t varId = read_le32(p + MINIMAL_ACM_MIN_COMMAND_SIZE);
                size_t valLen = inSize - MINIMAL_ACM_ENV_HDR_SIZE;
                if (inOutSize) *inOutSize = 0u;
                return env_set_var(reg, varId, p + MINIMAL_ACM_ENV_HDR_SIZE, valLen);
            }
            if (inOutSize) *inOutSize = 0u;
            return kMinimalACMStatusInvalidParam;

        default:
            break;
        }
    }

    if (inOutSize) *inOutSize = 0u;
    return kMinimalACMStatusNotSupported;
}

static size_t append_str(char *buf, size_t cap, size_t pos, const char *s) {
    while (*s && pos + 1 < cap) {
        buf[pos++] = *s++;
    }
    return pos;
}

static size_t append_u32_dec(char *buf, size_t cap, size_t pos, uint32_t v) {
    char tmp[12];
    size_t n = 0;
    do {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v != 0 && n < sizeof(tmp));
    while (n > 0 && pos + 1 < cap) {
        buf[pos++] = tmp[--n];
    }
    return pos;
}

static size_t append_hex_u32(char *buf, size_t cap, size_t pos, uint32_t v, unsigned digits) {
    static const char kHex[] = "0123456789abcdef";
    for (unsigned i = 0; i < digits && pos + 1 < cap; ++i) {
        unsigned shift = (digits - 1u - i) * 4u;
        buf[pos++] = kHex[(v >> shift) & 0xfu];
    }
    return pos;
}

size_t minimal_acm_registry_format_audit(const MinimalACMRegistry *reg,
                                         char *buf,
                                         size_t bufSize) {
    if (!buf || bufSize == 0) return 0;
    buf[0] = '\0';
    if (!reg) return 0;

    static const char kHex[] = "0123456789abcdef";
    size_t pos = 0;
    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_AUDIT_ENTRIES; ++i) {
        const MinimalACMAuditEntry *e = &reg->audit[i];
        if (!e->used) continue;
        if (pos > 0) pos = append_str(buf, bufSize, pos, " | ");
        pos = append_str(buf, bufSize, pos, "cmd=0x");
        pos = append_hex_u32(buf, bufSize, pos, e->command, 2);
        pos = append_str(buf, bufSize, pos, " ver=0x");
        pos = append_hex_u32(buf, bufSize, pos, e->version, 8);
        pos = append_str(buf, bufSize, pos, " in=");
        pos = append_u32_dec(buf, bufSize, pos, e->lastInSize);
        pos = append_str(buf, bufSize, pos, " out=");
        pos = append_u32_dec(buf, bufSize, pos, e->lastOutSize);
        pos = append_str(buf, bufSize, pos, " flg=");
        pos = append_u32_dec(buf, bufSize, pos, e->lastFlags);
        pos = append_str(buf, bufSize, pos, " hits=");
        pos = append_u32_dec(buf, bufSize, pos, e->hitCount);
        pos = append_str(buf, bufSize, pos, " hex=[");
        for (uint8_t j = 0; j < e->firstHexLen && pos + 3 < bufSize; ++j) {
            if (j > 0) buf[pos++] = ' ';
            buf[pos++] = kHex[e->firstHex[j] >> 4];
            buf[pos++] = kHex[e->firstHex[j] & 0xfu];
        }
        pos = append_str(buf, bufSize, pos, "]");
        if (pos + 24 >= bufSize) break;
    }
    buf[pos] = '\0';
    return pos;
}

uint64_t minimal_acm_registry_query_double_click(MinimalACMRegistry *reg) {
    if (!reg) return 0;
    reg->totalDoubleClicks++;
    return reg->doubleClickCount;
}

uint64_t minimal_acm_registry_get_logging_level(MinimalACMRegistry *reg) {
    if (!reg) return 0;
    reg->totalLogLevelQueries++;
    return reg->loggingLevel;
}

static void encode_handle_bytes(uint64_t id, uint8_t out[MINIMAL_ACM_HANDLE_SIZE]) {
    static const uint8_t kMagic[8] = { 'U', 'N', 'X', 'A', 'C', 'M', 0x01u, 0x00u };
    memcpy(out, kMagic, 8u);
    for (unsigned i = 0; i < 8u; ++i) {
        out[8u + i] = (uint8_t)((id >> (i * 8u)) & 0xffu);
    }
}

bool minimal_acm_context_create_bytes(MinimalACMRegistry *reg,
                                      uint32_t ownerPid,
                                      uint32_t flags,
                                      uint8_t outHandle[MINIMAL_ACM_HANDLE_SIZE]) {
    if (!reg || !outHandle) return false;
    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_CONTEXTS; ++i) {
        if (!reg->contexts[i].inUse) {
            uint64_t id = reg->nextHandleId++;
            if (id == 0) id = reg->nextHandleId++;
            memset(&reg->contexts[i], 0, sizeof(reg->contexts[i]));
            reg->contexts[i].inUse = true;
            reg->contexts[i].handleId = id;
            encode_handle_bytes(id, reg->contexts[i].handleBytes);
            reg->contexts[i].ownerPid = ownerPid;
            reg->contexts[i].flags = flags;
            memcpy(outHandle, reg->contexts[i].handleBytes, MINIMAL_ACM_HANDLE_SIZE);
            return true;
        }
    }
    return false;
}

uint64_t minimal_acm_context_create(MinimalACMRegistry *reg,
                                    uint32_t ownerPid,
                                    uint32_t flags) {
    uint8_t bytes[MINIMAL_ACM_HANDLE_SIZE];
    if (!minimal_acm_context_create_bytes(reg, ownerPid, flags, bytes)) {
        return 0;
    }
    return reg->nextHandleId - 1u;
}

bool minimal_acm_context_exists(const MinimalACMRegistry *reg, uint64_t handleId) {
    if (!reg || handleId == 0) return false;
    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_CONTEXTS; ++i) {
        if (reg->contexts[i].inUse && reg->contexts[i].handleId == handleId) {
            return true;
        }
    }
    return false;
}

bool minimal_acm_context_exists_bytes(const MinimalACMRegistry *reg,
                                      const uint8_t handle[MINIMAL_ACM_HANDLE_SIZE]) {
    if (!reg || !handle) return false;
    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_CONTEXTS; ++i) {
        if (reg->contexts[i].inUse &&
            memcmp(reg->contexts[i].handleBytes, handle, MINIMAL_ACM_HANDLE_SIZE) == 0) {
            return true;
        }
    }
    return false;
}

bool minimal_acm_context_delete(MinimalACMRegistry *reg, uint64_t handleId) {
    if (!reg || handleId == 0) return false;
    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_CONTEXTS; ++i) {
        if (reg->contexts[i].inUse && reg->contexts[i].handleId == handleId) {
            memset(&reg->contexts[i], 0, sizeof(reg->contexts[i]));
            return true;
        }
    }
    return false;
}

bool minimal_acm_context_delete_bytes(MinimalACMRegistry *reg,
                                      const uint8_t handle[MINIMAL_ACM_HANDLE_SIZE]) {
    if (!reg || !handle) return false;
    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_CONTEXTS; ++i) {
        if (reg->contexts[i].inUse &&
            memcmp(reg->contexts[i].handleBytes, handle, MINIMAL_ACM_HANDLE_SIZE) == 0) {
            memset(&reg->contexts[i], 0, sizeof(reg->contexts[i]));
            return true;
        }
    }
    return false;
}

uint32_t minimal_acm_context_active_count(const MinimalACMRegistry *reg) {
    if (!reg) return 0;
    uint32_t n = 0;
    for (uint32_t i = 0; i < MINIMAL_ACM_MAX_CONTEXTS; ++i) {
        if (reg->contexts[i].inUse) ++n;
    }
    return n;
}
