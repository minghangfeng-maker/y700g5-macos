/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* wuji audio (wuji-f 0x4): the audio DSP's packet router (GPR) and graph manager (APM/PRM) packets, as UniXNU-sheng's ShengGpr.h and
 * ShengAudioReach.h (package/ShengGpr.h, ShengAudioReach.h; same opcodes, module ids, instance ids and layouts) with the speaker's I2S
 * interface as a parameter: sheng plays through the secondary MI2S (SD1), wuji through the primary MI2S (DT canoe_snd
 * qcom,pri-mi2s-gpios, msm-mi2s-master; the speakers on SD1 = data 1, GPIO 124, as the board's ACDB has it) and the sample width is a
 * choice (16 or 32 bits). Names carry a wuji_
 * prefix so that a build holding sheng's own files links. Pure encoding: no I/O, no waits. */
#ifndef WUJI_AUDIO_REACH_H
#define WUJI_AUDIO_REACH_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define WGPR_HEADER_BYTES 24u
#define WGPR_DOMAIN_ADSP 2u
#define WGPR_DOMAIN_APPS 3u
#define WGPR_MAX_PACKET 512u
#define WGPR_OP_BASIC_RESULT 0x02001005u        /* payload {opcode, status} */
#define WGPR_OP_APM_GET_SPF_STATE 0x01001021u
#define WGPR_OP_APM_SPF_STATE 0x02001007u       /* payload {status}: 1 ready */

#define WAR_APM_IID 1u
#define WAR_PRM_IID 2u
#define WAR_OP_GRAPH_OPEN 0x01001000u
#define WAR_OP_GRAPH_PREPARE 0x01001001u
#define WAR_OP_GRAPH_START 0x01001002u
#define WAR_OP_GRAPH_STOP 0x01001003u
#define WAR_OP_GRAPH_CLOSE 0x01001004u
#define WAR_OP_SET_CFG 0x01001006u
#define WAR_OP_MEM_MAP 0x0100100Cu
#define WAR_OP_MEM_UNMAP 0x0100100Du
#define WAR_OP_MEM_MAP_DONE 0x02001001u
#define WAR_OP_WRITE 0x0400100Au                /* DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2 (pandora spk14: V1 is refused) */
#define WAR_OP_WRITE_DONE 0x05001004u
#define WAR_OP_READ 0x0400100Bu                 /* DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2 */
#define WAR_OP_READ_DONE 0x05001005u
#define WAR_OP_PRM_REQUEST 0x0100100Fu
#define WAR_OP_PRM_RELEASE 0x01001010u
#define WAR_OP_PRM_REQUEST_DONE 0x02001002u
#define WAR_OP_PRM_RELEASE_DONE 0x02001003u

#define WAR_SG_PLAY 0x4001u
#define WAR_SG_SPEAKER 0x4005u
#define WAR_SG_CAPTURE 0x4003u
#define WAR_SG_MIC 0x4007u
#define WAR_SG_DP_STREAM 0x400Bu
#define WAR_SG_DP_DEVICE 0x4010u
#define WAR_IID_DP_SHMEM 0x60A0u                 /* where the stream's buffers come from */

/* LPASS clock ids of the PRM (AudioReach lpass_clk_id / Linux q6prm.h) and hardware votes. */
#define WAR_CLK_PRI_MI2S_IBIT 0x100u
#define WAR_CLK_TX_CORE_MCLK 0x30cu              /* wuji DT tx_core_clk, va_core_clk, rx_core_tx_clk (qcom,codec-lpass-clk-id) */
#define WAR_CLK_VA_CORE_MCLK 0x307u
#define WAR_CLK_RX_TX_CORE_MCLK 0x312u
#define WAR_CLK_ATTR_COUPLE_NO 1u                /* DT canoe_snd qcom,mi2s-clk-attribute <1 ...> */
#define WAR_HW_MACRO 1u
#define WAR_HW_DCODEC 2u

/* I2S hardware endpoint (PARAM_ID_I2S_INTF_CFG): LPAIF type 0, interface 0 primary / 1 secondary, data line SD0 = 1 .. SD3 = 4. */
#define WAR_I2S_PRIMARY 0u
#define WAR_I2S_SECONDARY 1u
#define WAR_I2S_SD0 1u
#define WAR_I2S_SD1 2u
#define WAR_WS_INTERNAL 1u
/* Codec DMA endpoint (PARAM_ID_CODEC_DMA_INTF_CFG): LPAIF type and interface index. */
#define WAR_LPAIF_RXTX 1u
#define WAR_CODEC_TX3 4u

typedef struct {
    uint32_t rate;           /* Hz */
    uint16_t bits;           /* 16 or 32 */
    uint16_t channels;       /* 1 or 2 */
} WarFormat;

typedef struct {
    uint32_t intf, sd_line, ws_src;
} WarI2s;

uint32_t wuji_gpr_spf_query(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t wuji_ar_open_speaker_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t wuji_ar_config_speaker_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const WarFormat *f, const WarI2s *i2s);
uint32_t wuji_ar_open_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
/* in: the stream's format (shared memory, decoder); out: what the converter hands the device (the I2S sample width). */
uint32_t wuji_ar_config_playback_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const WarFormat *in, const WarFormat *dev);
uint32_t wuji_ar_config_playback_shmem(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const WarFormat *f);
/* The microphone (sheng's capture graphs): the codec DMA source on an LPAIF interface, and converter, encoder, shared memory read end. */
uint32_t wuji_ar_open_mic_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t wuji_ar_config_mic_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const WarFormat *f, uint32_t lpaif, uint32_t intf,
                                   uint32_t channel_mask);
uint32_t wuji_ar_open_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t wuji_ar_config_capture_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const WarFormat *f);
uint32_t wuji_ar_graph_command(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t opcode, uint32_t sg);
uint32_t wuji_ar_map(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t bytes);
uint32_t wuji_ar_write(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t handle, uint32_t bytes);
/* One empty buffer for the capture graph; the answer is WAR_OP_READ_DONE. */
uint32_t wuji_ar_read(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t handle, uint32_t bytes);
/* DisplayPort: the hardware port and the stream in front of it, as the speaker's two. */
uint32_t wuji_ar_open_dp_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t wuji_ar_config_dp_device(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const WarFormat *f);
uint32_t wuji_ar_open_dp_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token);
uint32_t wuji_ar_config_dp_stream(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const WarFormat *in, const WarFormat *dev);
uint32_t wuji_ar_config_dp_shmem(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, const WarFormat *f);
uint32_t wuji_ar_dp_write(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint64_t address, uint32_t handle, uint32_t bytes);
uint32_t wuji_ar_prm_clock(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t clock_id, uint32_t hz, uint32_t attribute);
uint32_t wuji_ar_prm_vote(uint8_t *out, uint32_t capacity, uint32_t port, uint32_t token, uint32_t block, int enable);

typedef struct {
    uint32_t opcode, token, src_port, dst_port;
    uint32_t result_opcode, status;  /* basic result: the command and its status (0 success); framework state: 1 ready; PRM: status */
    uint32_t handle;                 /* WAR_OP_MEM_MAP_DONE */
    uint64_t address;                /* write / read done: the buffer */
    uint32_t data_bytes;             /* read done: bytes filled, from the start of the buffer */
} WarAnswer;
enum {WarUnknown = 0, WarBasicResult = 1, WarMapped = 2, WarWriteDone = 3, WarReadDone = 4, WarFrameworkState = 5, WarPrmDone = 6, WarBad = -1};
int wuji_ar_parse(const uint8_t *in, uint32_t length, WarAnswer *a);

#ifdef __cplusplus
}
#endif
#endif
