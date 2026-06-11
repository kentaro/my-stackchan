#include <fcntl.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>
#include "esp_check.h"
#include "esp_video_device.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "bsp/m5stack_core_s3.h"
#include "human_face_detect.hpp"

#include "tracker.h"
#include "body.h"
#include "uac_mic.h"

static const char *TAG = "tracker";

#define CAM_W 320
#define CAM_H 240
#define CAM_BUFS 2
#define DETECT_INTERVAL_MS 250

static int s_fd = -1;
static void *s_bufs[CAM_BUFS];
static volatile int s_running;
static volatile TickType_t s_face_tick;
static volatile float s_last_dx;

extern "C" int tracker_get_state(void)
{
    if (!s_running) {
        return 0;
    }
    return (xTaskGetTickCount() - s_face_tick < pdMS_TO_TICKS(1000)) ? 2 : 1;
}

extern "C" float tracker_get_dx(void)
{
    return s_last_dx;
}

static esp_err_t camera_open(void)
{
    const bsp_camera_cfg_t cam_cfg = {0};
    ESP_RETURN_ON_ERROR(bsp_camera_start(&cam_cfg), TAG, "bsp camera start failed");

    s_fd = open(BSP_CAMERA_DEVICE, O_RDWR);
    ESP_RETURN_ON_FALSE(s_fd >= 0, ESP_FAIL, TAG, "open %s failed", BSP_CAMERA_DEVICE);

    struct v4l2_format fmt = {};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = CAM_W;
    fmt.fmt.pix.height = CAM_H;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB565;
    ESP_RETURN_ON_FALSE(ioctl(s_fd, VIDIOC_S_FMT, &fmt) == 0, ESP_FAIL, TAG, "S_FMT failed");

    struct v4l2_requestbuffers req = {};
    req.count = CAM_BUFS;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    ESP_RETURN_ON_FALSE(ioctl(s_fd, VIDIOC_REQBUFS, &req) == 0, ESP_FAIL, TAG, "REQBUFS failed");

    for (int i = 0; i < CAM_BUFS; i++) {
        struct v4l2_buffer buf = {};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        ESP_RETURN_ON_FALSE(ioctl(s_fd, VIDIOC_QUERYBUF, &buf) == 0, ESP_FAIL, TAG, "QUERYBUF failed");
        s_bufs[i] = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, s_fd, buf.m.offset);
        ESP_RETURN_ON_FALSE(s_bufs[i] != MAP_FAILED, ESP_FAIL, TAG, "mmap failed");
        ESP_RETURN_ON_FALSE(ioctl(s_fd, VIDIOC_QBUF, &buf) == 0, ESP_FAIL, TAG, "QBUF failed");
    }

    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ESP_RETURN_ON_FALSE(ioctl(s_fd, VIDIOC_STREAMON, &type) == 0, ESP_FAIL, TAG, "STREAMON failed");
    ESP_LOGI(TAG, "camera streaming %dx%d RGB565", CAM_W, CAM_H);
    return ESP_OK;
}

static void tracker_task(void *arg)
{
    HumanFaceDetect *detect = new HumanFaceDetect();
    assert(detect);

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(DETECT_INTERVAL_MS));
        if (uac_mic_is_muted() || !body_get_motion_enabled()) {
            continue;
        }

        struct v4l2_buffer buf = {};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        if (ioctl(s_fd, VIDIOC_DQBUF, &buf) != 0) {
            continue;
        }

        dl::image::img_t img = {
            .data = s_bufs[buf.index],
            .width = CAM_W,
            .height = CAM_H,
            .pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565BE,
        };
        auto &results = detect->run(img);

        if (!results.empty()) {
            /* いちばん大きい(=近い)顔を選ぶ */
            const dl::detect::result_t *best = nullptr;
            int best_area = 0;
            for (const auto &r : results) {
                int area = (r.box[2] - r.box[0]) * (r.box[3] - r.box[1]);
                if (area > best_area) {
                    best_area = area;
                    best = &r;
                }
            }
            float cx = (best->box[0] + best->box[2]) / 2.0f;
            float cy = (best->box[1] + best->box[3]) / 2.0f;
            float dx = (cx - CAM_W / 2.0f) / (CAM_W / 2.0f);   /* -1..1 */
            float dy = (cy - CAM_H / 2.0f) / (CAM_H / 2.0f);
            body_face_hint(dx, dy);
            s_face_tick = xTaskGetTickCount();
            s_last_dx = dx;
            ESP_LOGD(TAG, "face at (%.0f, %.0f) dx=%.2f dy=%.2f", cx, cy, dx, dy);
        }

        ioctl(s_fd, VIDIOC_QBUF, &buf);
    }
}

extern "C" esp_err_t tracker_start(void)
{
    ESP_RETURN_ON_ERROR(camera_open(), TAG, "camera open failed");

    BaseType_t ok = xTaskCreatePinnedToCore(tracker_task, "tracker", 8192, NULL, 3, NULL, 1);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_FAIL, TAG, "tracker task failed");

    s_running = 1;
    ESP_LOGI(TAG, "tracker running");
    return ESP_OK;
}
