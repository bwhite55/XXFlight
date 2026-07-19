#ifndef __CRSF_H__
#define __CRSF_H__

#include "crsf_protocol.h"

typedef struct {
    uint8_t sync;
    uint8_t length;
    uint8_t type;
    uint8_t payload[CRSF_PAYLOAD_SIZE_MAX];
    // uint8_t crc; // CRC is calculated on type and payload, so it is not stored in the struct
} crsfFrame_t;
/*CRSF帧联合体*/
typedef union {
    crsfFrame_t frame;
    uint8_t bytes[CRSF_FRAME_SIZE_MAX];
} crsfFrameUnion_t;

#endif