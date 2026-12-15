#include <stdatomic.h>
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "nvs_flash.h"
#include "link.h"
#include "pair_private.h"

enum { CHANNEL=6, LIDAR_TX=17, LIDAR_RX=18, MCU_TX=15, MCU_RX=16 };
_Static_assert(RADIO_BYTES==427 && RADIO_BYTES<=ESP_NOW_MAX_DATA_LEN_V2,"ESP-NOW v2 required");
typedef struct { uint8_t b[RADIO_BYTES]; } Scan;
static const uint8_t *peer_addr;
static atomic_bool sending;
static QueueHandle_t control_q;
#if !ROLE_A
static QueueHandle_t scan_q;
#endif

static void sent(const esp_now_send_info_t *info, esp_now_send_status_t status) {
    (void)info;
    (void)status; // A link-layer result is never a controller acknowledgement.
    atomic_store(&sending,false);
}

static bool submit(const uint8_t *v, size_t len) {
    if (atomic_exchange(&sending,true)) return false;
    if (esp_now_send(peer_addr,v,len)==ESP_OK) return true;
    atomic_store(&sending,false);
    return false;
}

static void receive(const esp_now_recv_info_t *info,const uint8_t *v,int len) {
    if (!info || !info->src_addr || !info->des_addr || !v ||
        memcmp(info->src_addr,peer_addr,6) ||
        memcmp(info->des_addr,ROLE_A ? addr_a : addr_b,6)) return;
    if (len==CONTROL_BYTES && valid(v)) {
        TimedControl c={.when=esp_timer_get_time()};
        memcpy(c.frame.b,v,CONTROL_BYTES);
#if ROLE_A
        if (v[2]==CMD) xQueueOverwrite(control_q,&c);
#else
        if (v[2]!=CMD) xQueueSend(control_q,&c,0);
#endif
    }
#if !ROLE_A
    else if (len==RADIO_BYTES) xQueueSend(scan_q,v,0);
#endif
}

static void radio_init(void) {
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg=WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    uint8_t actual[6];
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA,actual));
    ESP_ERROR_CHECK(memcmp(actual,ROLE_A ? addr_a : addr_b,6) ? ESP_ERR_INVALID_STATE : ESP_OK);
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(CHANNEL,WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_set_pmk(pmk));
    peer_addr=ROLE_A ? addr_b : addr_a;
    esp_now_peer_info_t p={.channel=CHANNEL,.ifidx=WIFI_IF_STA,.encrypt=true};
    memcpy(p.peer_addr,peer_addr,6);
    memcpy(p.lmk,lmk,sizeof p.lmk);
    ESP_ERROR_CHECK(esp_now_add_peer(&p));
    ESP_ERROR_CHECK(esp_now_register_send_cb(sent));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(receive));
}

static void serial_init(uart_port_t port,int rate,int tx,int rx) {
    uart_config_t cfg={.baud_rate=rate,.data_bits=UART_DATA_8_BITS,
        .parity=UART_PARITY_DISABLE,.stop_bits=UART_STOP_BITS_1,
        .flow_ctrl=UART_HW_FLOWCTRL_DISABLE,.source_clk=UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_param_config(port,&cfg));
    if (tx>=0) ESP_ERROR_CHECK(uart_set_pin(port,tx,rx,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(port,8192,4096,0,NULL,0));
}

#if ROLE_A
static void run(void) {
    serial_init(UART_NUM_1,230400,LIDAR_TX,LIDAR_RX);
    serial_init(UART_NUM_2,115200,MCU_TX,MCU_RX);
    const uint8_t start[]={0x54,0xa0,4,0,0,0,0,0x5e};
    uint8_t buf[256],frame[FRAME];
    size_t used=0,mcu_used=0,count=0;
    uint32_t seq=0;
    bool seen=false,have_scan=false,have_ack=false,have_reply=false;
    Scan building,pending;
    Control ack={{'L','C'}},mcu,reply;
    Lease lease={0};
    int64_t restart=0,scan_at=0,ack_at=0,reply_at=0;
    seal(&ack,CMD);
    uart_write_bytes(UART_NUM_2,ack.b,CONTROL_BYTES);
    for (;;) {
        TimedControl in;
        int64_t now=esp_timer_get_time();
        if (lease.active && now>=lease.expires) {
            lease.active=false;
            ack.b[7]=ack.b[8]=0;
            seal(&ack,CMD);
            uart_write_bytes(UART_NUM_2,ack.b,CONTROL_BYTES);
            seal(&ack,TIMEOUT);
            have_ack=true;
            ack_at=now;
        }
        if (xQueueReceive(control_q,&in,0)==pdTRUE && admit(&lease,&in,esp_timer_get_time())) {
            ack=in.frame;
            have_ack=uart_write_bytes(UART_NUM_2,ack.b,CONTROL_BYTES)==CONTROL_BYTES;
            seal(&ack,FORWARDED);
            ack_at=esp_timer_get_time();
        }
        int len=uart_read_bytes(UART_NUM_2,buf,sizeof(buf),0);
        for (int j=0;j<len;j++) {
            if (feed(mcu.b,&mcu_used,buf[j],false) && mcu.b[2]==STM_REPLY) {
                reply=mcu;
                reply_at=esp_timer_get_time();
                have_reply=true;
            }
        }
        if (!seen && now>=restart) {
            uart_write_bytes(UART_NUM_1,start,sizeof start);
            restart=now+2000000;
        }
        len=uart_read_bytes(UART_NUM_1,buf,sizeof(buf),0);
        for (int j=0;j<len;j++) {
            if (!feed(frame,&used,buf[j],true)) continue;
            seen=true;
            memcpy(building.b+4+FRAME*count,frame,FRAME);
            if (++count==BATCH) {
                memcpy(building.b,&seq,4);
                seq++;
                count=0;
                pending=building;  // One replaceable slot bounds the backlog.
                scan_at=esp_timer_get_time();
                have_scan=true;
            }
        }
        now=esp_timer_get_time();
        if (now-ack_at>100000) have_ack=false;
        if (now-reply_at>100000) have_reply=false;
        if (now-scan_at>60000) have_scan=false;
        if (have_ack) {
            if (submit(ack.b,CONTROL_BYTES)) have_ack=false;
        } else if (have_reply) {
            if (submit(reply.b,CONTROL_BYTES)) have_reply=false;
        } else if (have_scan && submit(pending.b,RADIO_BYTES)) have_scan=false;
        vTaskDelay(1);
    }
}
#else
static void run(void) {
    serial_init(UART_NUM_0,460800,-1,-1);
    Control parser,pending;
    uint8_t buf[192];
    size_t used=0;
    bool queued=false;
    int64_t deadline=0;
    for (;;) {
        int len=uart_read_bytes(UART_NUM_0,buf,sizeof buf,0);
        for (int j=0;j<len;j++) {
            if (feed(parser.b,&used,buf[j],false) && parser.b[2]==CMD) {
                pending=parser;
                deadline=esp_timer_get_time()+90000;
                queued=true;
            }
        }
        if (queued && (esp_timer_get_time()>=deadline || submit(pending.b,CONTROL_BYTES)))
            queued=false;
        TimedControl reply;
        if (xQueueReceive(control_q,&reply,0)==pdTRUE)
            uart_write_bytes(UART_NUM_0,reply.frame.b,CONTROL_BYTES);
        Scan scan;
        if (xQueueReceive(scan_q,&scan,0)==pdTRUE)
            uart_write_bytes(UART_NUM_0,scan.b+4,RADIO_BYTES-4);
        vTaskDelay(1);
    }
}
#endif

void app_main(void) {
    esp_log_level_set("*",ESP_LOG_NONE);
    control_q=xQueueCreate(ROLE_A ? 1 : 12,sizeof(TimedControl));
    ESP_ERROR_CHECK(control_q ? ESP_OK : ESP_ERR_NO_MEM);
#if !ROLE_A
    scan_q=xQueueCreate(16,sizeof(Scan));
    ESP_ERROR_CHECK(scan_q ? ESP_OK : ESP_ERR_NO_MEM);
#endif
    radio_init();
    run();
}
