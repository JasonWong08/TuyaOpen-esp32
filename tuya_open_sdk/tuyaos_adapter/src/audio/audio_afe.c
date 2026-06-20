/**
 * @file audio_afe.c
 * @version 0.1
 * @copyright Copyright (c) 2021-2026 Tuya Inc. All Rights Reserved.
 */

#include "tuya_cloud_types.h"
#include "tuya_ringbuf.h"

#include "tkl_memory.h"
#include "tkl_system.h"
#include "tkl_thread.h"
#include "tkl_mutex.h"

#include "esp_err.h"
#include "esp_log.h"
#include <esp_afe_sr_models.h>
#include <esp_mn_iface.h>
#include <esp_mn_models.h>
#include <esp_mn_speech_commands.h>
#include <freertos/FreeRTOS.h>
#include "freertos/queue.h"

#include "audio_afe.h"

/***********************************************************
************************macro define************************
***********************************************************/
#define TAG                       "audio_afe"
#define FEED_RB_SIZE              (8 * 1024)
#define CUSTOM_WAKE_WORD          "ni hao kua dou"
#define CUSTOM_WAKE_DISPLAY       "你好 Quaddle"
#define CUSTOM_WAKE_THRESHOLD     (0.10f)
#define CUSTOM_WAKE_DURATION_MS   3000
/***********************************************************
***********************typedef define***********************
***********************************************************/
typedef struct {
    bool                is_init;
    bool                is_start;
    TKL_THREAD_HANDLE   thread;
    TUYA_RINGBUFF_T     rb;
    TKL_MUTEX_HANDLE    rb_mutex;
    uint32_t            uint_size;

    esp_afe_sr_iface_t *afe_iface;
    esp_afe_sr_data_t  *afe_data;
    esp_mn_iface_t     *multinet;
    model_iface_data_t *multinet_data;
    int16_t            *multinet_buf;
    uint32_t            multinet_chunk;
    uint32_t            multinet_fill;
    volatile bool       multinet_enabled;
    bool                multinet_was_enabled;
}AUDIO_AFE_PROCE_T;

/***********************************************************
***********************variable define**********************
***********************************************************/
static AUDIO_AFE_PROCE_T sg_afe_proce;
static AUDIO_AFE_WAKEUP_CB sg_afe_wakeup_cb = NULL;
static AUDIO_AFE_VAD_CB sg_afe_vad_cb = NULL;
static AUDIO_AFE_OUTPUT_CB sg_afe_output_cb = NULL;

static void __multinet_detect(const int16_t *samples, uint32_t sample_count)
{
    if (!sg_afe_proce.multinet || !sg_afe_proce.multinet_data || !sg_afe_proce.multinet_buf) {
        return;
    }
    if (!sg_afe_proce.multinet_enabled) {
        if (sg_afe_proce.multinet_was_enabled) {
            sg_afe_proce.multinet->clean(sg_afe_proce.multinet_data);
            sg_afe_proce.multinet_was_enabled = false;
        }
        sg_afe_proce.multinet_fill = 0;
        return;
    }

    sg_afe_proce.multinet_was_enabled = true;
    while (sample_count > 0 && sg_afe_proce.multinet_enabled) {
        uint32_t need = sg_afe_proce.multinet_chunk - sg_afe_proce.multinet_fill;
        uint32_t copy = sample_count < need ? sample_count : need;
        memcpy(sg_afe_proce.multinet_buf + sg_afe_proce.multinet_fill, samples, copy * sizeof(int16_t));
        sg_afe_proce.multinet_fill += copy;
        samples += copy;
        sample_count -= copy;

        if (sg_afe_proce.multinet_fill == sg_afe_proce.multinet_chunk) {
            esp_mn_state_t state = sg_afe_proce.multinet->detect(sg_afe_proce.multinet_data,
                                                                 sg_afe_proce.multinet_buf);
            sg_afe_proce.multinet_fill = 0;
            if (state == ESP_MN_STATE_DETECTED) {
                esp_mn_results_t *result = sg_afe_proce.multinet->get_results(sg_afe_proce.multinet_data);
                if (result && result->num > 0 && result->command_id[0] == 1) {
                    ESP_LOGI(TAG, "custom wake word detected: %s (%s), probability:%.3f", CUSTOM_WAKE_DISPLAY,
                             CUSTOM_WAKE_WORD, result->prob[0]);
                    sg_afe_proce.multinet_enabled = false;
                    sg_afe_proce.multinet->clean(sg_afe_proce.multinet_data);
                    sg_afe_proce.multinet_was_enabled = false;
                    if (sg_afe_wakeup_cb) {
                        sg_afe_wakeup_cb();
                    }
                    break;
                }
                sg_afe_proce.multinet->clean(sg_afe_proce.multinet_data);
            } else if (state == ESP_MN_STATE_TIMEOUT) {
                sg_afe_proce.multinet->clean(sg_afe_proce.multinet_data);
            }
        }
    }
}

/***********************************************************
***********************function define**********************
***********************************************************/
static void __afe_feed_task(void *arg)
{
    uint8_t *feed_data = tkl_system_malloc(sg_afe_proce.uint_size);
    assert(feed_data);

    for (;;) {
        tkl_mutex_lock(sg_afe_proce.rb_mutex);
        uint32_t used_size = tuya_ring_buff_used_size_get(sg_afe_proce.rb);
        tkl_mutex_unlock(sg_afe_proce.rb_mutex);
        if (used_size < sg_afe_proce.uint_size) {
            // wait for data
            // ESP_LOGI(TAG, "Waiting for data...");
            tkl_system_sleep(10);
            continue;
        }

        memset(feed_data, 0, sg_afe_proce.uint_size);
        // Read data from ring buffer
        tkl_mutex_lock(sg_afe_proce.rb_mutex);
        tuya_ring_buff_read(sg_afe_proce.rb, feed_data, sg_afe_proce.uint_size);
        tkl_mutex_unlock(sg_afe_proce.rb_mutex);

        sg_afe_proce.afe_iface->feed(sg_afe_proce.afe_data,\
                                     (const int16_t *)feed_data);

        /* Yield to Wi-Fi and cloud transport tasks without throttling the
         * 10 ms audio stream as heavily as the original fixed delay. */
        tkl_system_sleep(1);
    }
}

static void __afe_detect_task(void *arg)
{
    for (;;) {
        afe_fetch_result_t* res = sg_afe_proce.afe_iface->fetch_with_delay(sg_afe_proce.afe_data,\
                                                                            portMAX_DELAY);
        if (!res || res->ret_value == ESP_FAIL) {
            ESP_LOGE(TAG, "fetch error!");
            continue;
        }

        if(false == sg_afe_proce.is_start) {
            continue;
        }

        if (res->data && res->data_size > 0) {
            __multinet_detect(res->data, (uint32_t)res->data_size / sizeof(int16_t));
        }

        // ESP_LOGI(TAG, "vad state: %d", res->vad_state);
        if(sg_afe_vad_cb) {
            sg_afe_vad_cb(res->vad_state);
        }

        if (sg_afe_output_cb && res->data && res->data_size > 0) {
            sg_afe_output_cb((uint8_t *)res->data, res->data_size);
        }
    }
}

static OPERATE_RET __esp_afe_init(void)
{
    OPERATE_RET rt = OPRT_OK;

    ESP_LOGI(TAG, "FREE-AUDIO-v5: NS=off, MultiNet custom wake='%s', feed_yield=1ms", CUSTOM_WAKE_WORD);

    srmodel_list_t *models = esp_srmodel_init("model");
    if (NULL == models) {
        ESP_LOGE(TAG, "Failed to initialize SR models");
        return OPRT_COM_ERROR;
    }

    for (int i=0; i<models->num; i++) {
        if (strstr(models->model_name[i], ESP_MN_PREFIX) != NULL) {
            ESP_LOGI(TAG, "multinet model in flash: %s", models->model_name[i]);
        }
    }

    afe_config_t* afe_config = afe_config_init("M", models, AFE_TYPE_SR, AFE_MODE_HIGH_PERF);
    afe_config->wakenet_init = false;
    afe_config->aec_init = false;
    afe_config->ns_init = false;
    afe_config->vad_init = true;
    afe_config->vad_mode = VAD_MODE_0;
    afe_config->vad_min_speech_ms = 128*4;
    afe_config->vad_min_noise_ms = 500;
    afe_config->vad_delay_ms = 128*2;
    afe_config->afe_perferred_core = 1;
    afe_config->afe_perferred_priority = 1;
    afe_config->agc_init = false;
    afe_config->memory_alloc_mode = AFE_MEMORY_ALLOC_MORE_PSRAM;

    sg_afe_proce.afe_iface = (esp_afe_sr_iface_t *)esp_afe_handle_from_config(afe_config);
    if (NULL == sg_afe_proce.afe_iface) {
        ESP_LOGE(TAG, "Failed to get afe handle");
        rt = OPRT_COM_ERROR;
        goto __EXIT;
    }

    sg_afe_proce.afe_data = (esp_afe_sr_data_t *)sg_afe_proce.afe_iface->create_from_config(afe_config);
    if (NULL ==  sg_afe_proce.afe_data) {
        ESP_LOGE(TAG, "Failed to create afe data");
        rt = OPRT_COM_ERROR;
        goto __EXIT;
    }

    char *mn_name = esp_srmodel_filter(models, ESP_MN_PREFIX, ESP_MN_CHINESE);
    if (!mn_name) {
        ESP_LOGE(TAG, "MultiNet Chinese model not found");
        rt = OPRT_COM_ERROR;
        goto __EXIT;
    }
    sg_afe_proce.multinet = esp_mn_handle_from_name(mn_name);
    sg_afe_proce.multinet_data = sg_afe_proce.multinet->create(mn_name, CUSTOM_WAKE_DURATION_MS);
    if (!sg_afe_proce.multinet_data) {
        ESP_LOGE(TAG, "Failed to create MultiNet model: %s", mn_name);
        rt = OPRT_COM_ERROR;
        goto __EXIT;
    }
    sg_afe_proce.multinet->set_det_threshold(sg_afe_proce.multinet_data, CUSTOM_WAKE_THRESHOLD);
    esp_mn_commands_clear();
    if (esp_mn_commands_add(1, CUSTOM_WAKE_WORD) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add custom wake word: %s", CUSTOM_WAKE_WORD);
        rt = OPRT_COM_ERROR;
        goto __EXIT;
    }
    (void)esp_mn_commands_update();
    sg_afe_proce.multinet->print_active_speech_commands(sg_afe_proce.multinet_data);
    sg_afe_proce.multinet_chunk = sg_afe_proce.multinet->get_samp_chunksize(sg_afe_proce.multinet_data);
    sg_afe_proce.multinet_buf = tkl_system_malloc(sg_afe_proce.multinet_chunk * sizeof(int16_t));
    if (!sg_afe_proce.multinet_buf) {
        rt = OPRT_MALLOC_FAILED;
        goto __EXIT;
    }
    ESP_LOGI(TAG, "Custom wake ready: '%s' (%s), threshold:%.2f, chunk:%lu", CUSTOM_WAKE_DISPLAY,
             CUSTOM_WAKE_WORD, CUSTOM_WAKE_THRESHOLD, (unsigned long)sg_afe_proce.multinet_chunk);

    // get required data size
    int chunksize = sg_afe_proce.afe_iface->get_feed_chunksize(sg_afe_proce.afe_data);
    int feed_channel = 1;
    sg_afe_proce.uint_size = chunksize * sizeof(int16_t) * feed_channel;
    ESP_LOGI(TAG, "AFE input M, AEC disabled, process unit size: %lu", (unsigned long)sg_afe_proce.uint_size);

__EXIT:
    if (NULL != afe_config) {
        afe_config_free(afe_config);
        afe_config = NULL;
    }

    return rt;
}

OPERATE_RET audio_afe_processor_init(void)
{
    OPERATE_RET rt = OPRT_OK;

    rt = __esp_afe_init();
    if(rt != OPRT_OK) {
        ESP_LOGE(TAG, "init failed %d", rt);
        return rt;
    }

    rt = tkl_mutex_create_init(&sg_afe_proce.rb_mutex);
    if (OPRT_OK != rt) {
        ESP_LOGE(TAG, "Failed to create rb mutex");
        return rt;
    }

    // Initialize ring buffer
    rt = tuya_ring_buff_create(FEED_RB_SIZE, OVERFLOW_STOP_TYPE, &sg_afe_proce.rb);
    if (OPRT_OK != rt) {
        ESP_LOGE(TAG, "Failed to create ring buffer");
        return rt;
    }
    xTaskCreatePinnedToCore(&__afe_feed_task, "afe_feed", 8 * 1024, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(&__afe_detect_task, "afe_detect", 4 * 1024, NULL, 4, NULL, 1);

    ESP_LOGI(TAG, "AFE initialized successfully");

    sg_afe_proce.is_init = true;

    return OPRT_OK;
}
void auio_afe_processor_feed(uint8_t *data, int len)
{
    if(NULL == data || 0 == len) {
        ESP_LOGE(TAG, "param is err");
        return;
    }

    if(false == sg_afe_proce.is_init || false == sg_afe_proce.is_start) {
        return;
    }

    tkl_mutex_lock(sg_afe_proce.rb_mutex);
    uint32_t free_size = tuya_ring_buff_free_size_get(sg_afe_proce.rb);
    if (free_size < (uint32_t)len) {
        tuya_ring_buff_discard(sg_afe_proce.rb, len);
    }
    tuya_ring_buff_write(sg_afe_proce.rb, data, len);
    tkl_mutex_unlock(sg_afe_proce.rb_mutex);
}

void auio_afe_processor_start(void)
{
    if(true == sg_afe_proce.is_start) {
        return;
    }

    sg_afe_proce.is_start = true;

    tkl_mutex_lock(sg_afe_proce.rb_mutex);
    tuya_ring_buff_reset(sg_afe_proce.rb);
    sg_afe_proce.afe_iface->reset_buffer(sg_afe_proce.afe_data);
    tkl_mutex_unlock(sg_afe_proce.rb_mutex);
}

void auio_afe_processor_end(void)
{
    if(false == sg_afe_proce.is_start) {
        return;
    }
    
    sg_afe_proce.is_start = false;

    tkl_mutex_lock(sg_afe_proce.rb_mutex);
    tuya_ring_buff_reset(sg_afe_proce.rb);
    sg_afe_proce.afe_iface->reset_buffer(sg_afe_proce.afe_data);
    tkl_mutex_unlock(sg_afe_proce.rb_mutex);
}

void auio_afe_register_wakeup_cb(AUDIO_AFE_WAKEUP_CB cb)
{
    sg_afe_wakeup_cb = cb;
}

void auio_afe_register_vad_cb(AUDIO_AFE_VAD_CB cb)
{
    sg_afe_vad_cb = cb;
}

void audio_afe_register_output_cb(AUDIO_AFE_OUTPUT_CB cb)
{
    sg_afe_output_cb = cb;
}

OPERATE_RET audio_afe_wakenet_set(bool enable)
{
    if (!sg_afe_proce.is_init || !sg_afe_proce.multinet || !sg_afe_proce.multinet_data) {
        return OPRT_RESOURCE_NOT_READY;
    }
    sg_afe_proce.multinet_enabled = enable;
    if (enable) {
        sg_afe_proce.afe_iface->reset_buffer(sg_afe_proce.afe_data);
    }
    ESP_LOGI(TAG, "Custom wake '%s' %s", CUSTOM_WAKE_WORD, enable ? "enabled" : "disabled");
    return OPRT_OK;
}
