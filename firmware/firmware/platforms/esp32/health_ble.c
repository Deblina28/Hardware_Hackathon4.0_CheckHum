/* NimBLE service owns callbacks; app owns CTRL execution and portable encoding. */
#include "health_ble.h"
#include "health_packets.h"
#include <stdio.h>
#include <string.h>
#include <stdatomic.h>
#include "esp_mac.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_att.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
static const ble_uuid128_t service_uuid=BLE_UUID128_INIT(0xb1,0xa5,0xe0,0x11,0x7c,0x2f,0x3d,0x9a,0x5e,0x4b,0x1f,0x8c,1,0,0x48,0x6d);
static const ble_uuid128_t status_uuid=BLE_UUID128_INIT(0xb1,0xa5,0xe0,0x11,0x7c,0x2f,0x3d,0x9a,0x5e,0x4b,0x1f,0x8c,2,0,0x48,0x6d);
static const ble_uuid128_t live_uuid=BLE_UUID128_INIT(0xb1,0xa5,0xe0,0x11,0x7c,0x2f,0x3d,0x9a,0x5e,0x4b,0x1f,0x8c,3,0,0x48,0x6d);
static const ble_uuid128_t ctrl_uuid=BLE_UUID128_INIT(0xb1,0xa5,0xe0,0x11,0x7c,0x2f,0x3d,0x9a,0x5e,0x4b,0x1f,0x8c,4,0,0x48,0x6d);
static uint16_t handles[2];
static atomic_uint connection;
static uint8_t address_type;
static bool subscribed[2],pending[2];
static uint8_t values[2][HEALTH_STATUS_BYTES];
static const uint16_t lengths[2]={HEALTH_STATUS_BYTES,HEALTH_LIVE_BYTES};
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static QueueHandle_t commands;
static atomic_bool advertising;
static char name[24];
static int gap_event(struct ble_gap_event *event,void *arg);
static int access_value(uint16_t conn,uint16_t attr,struct ble_gatt_access_ctxt *ctx,void *arg)
{
    (void)conn;(void)arg;
    if(ctx->op==BLE_GATT_ACCESS_OP_WRITE_CHR){
        uint16_t length=OS_MBUF_PKTLEN(ctx->om);uint8_t command[2]={0};
        if(length<1U||length>2U||os_mbuf_copydata(ctx->om,0,length,command)!=0){return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;}
        if(command[0]!=1U&&command[0]!=4U){return 0;}
        return xQueueSend(commands,command,0)==pdTRUE?0:BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    unsigned index=attr==handles[0]?0U:1U;uint8_t copy[HEALTH_STATUS_BYTES];
    portENTER_CRITICAL(&lock);memcpy(copy,values[index],lengths[index]);portEXIT_CRITICAL(&lock);
    return os_mbuf_append(ctx->om,copy,lengths[index])==0?0:BLE_ATT_ERR_INSUFFICIENT_RES;
}
static const struct ble_gatt_chr_def characteristics[]={
    {.uuid=&status_uuid.u,.access_cb=access_value,.flags=BLE_GATT_CHR_F_READ|BLE_GATT_CHR_F_NOTIFY,.val_handle=&handles[0]},
    {.uuid=&live_uuid.u,.access_cb=access_value,.flags=BLE_GATT_CHR_F_READ|BLE_GATT_CHR_F_NOTIFY,.val_handle=&handles[1]},
    {.uuid=&ctrl_uuid.u,.access_cb=access_value,.flags=BLE_GATT_CHR_F_WRITE|BLE_GATT_CHR_F_WRITE_NO_RSP},{0}
};
static const struct ble_gatt_svc_def services[]={
    {.type=BLE_GATT_SVC_TYPE_PRIMARY,.uuid=&service_uuid.u,.characteristics=characteristics},{0}
};
static void advertise(void)
{
    struct ble_hs_adv_fields fields={0};fields.flags=BLE_HS_ADV_F_DISC_GEN|BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128=(ble_uuid128_t *)&service_uuid;fields.num_uuids128=1;fields.uuids128_is_complete=1;
    if(ble_gap_adv_set_fields(&fields)!=0){return;}
    struct ble_hs_adv_fields response={0};response.name=(uint8_t *)name;response.name_len=(uint8_t)strlen(name);response.name_is_complete=1;
    if(ble_gap_adv_rsp_set_fields(&response)!=0){return;}
    struct ble_gap_adv_params params={0};params.conn_mode=BLE_GAP_CONN_MODE_UND;params.disc_mode=BLE_GAP_DISC_MODE_GEN;
    if(ble_gap_adv_start(address_type,NULL,BLE_HS_FOREVER,&params,gap_event,NULL)==0){atomic_store(&advertising,true);}
}
static int gap_event(struct ble_gap_event *event,void *arg)
{
    (void)arg;
    switch(event->type){
    case BLE_GAP_EVENT_CONNECT:
        atomic_store(&advertising,false);
        if(event->connect.status==0){atomic_store(&connection,event->connect.conn_handle);int result=ble_gattc_exchange_mtu(event->connect.conn_handle,NULL,NULL);if(result!=0){/* Reads remain available at default MTU. */}}
        else{advertise();}break;
    case BLE_GAP_EVENT_DISCONNECT:
        portENTER_CRITICAL(&lock);subscribed[0]=false;subscribed[1]=false;pending[0]=false;pending[1]=false;portEXIT_CRITICAL(&lock);advertise();break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        for(unsigned i=0;i<2U;++i){if(event->subscribe.attr_handle==handles[i]){portENTER_CRITICAL(&lock);subscribed[i]=event->subscribe.cur_notify!=0;portEXIT_CRITICAL(&lock);}}break;
    case BLE_GAP_EVENT_ADV_COMPLETE:atomic_store(&advertising,false);advertise();break;
    default:break;
    }return 0;
}
static void sync_host(void){if(ble_hs_id_infer_auto(0,&address_type)==0){advertise();}}
static void reset_host(int reason){(void)reason;atomic_store(&advertising,false);portENTER_CRITICAL(&lock);subscribed[0]=false;subscribed[1]=false;portEXIT_CRITICAL(&lock);}
static void host_task(void *arg){(void)arg;nimble_port_run();nimble_port_freertos_deinit();}
/* Only this low-priority worker waits on host notification locks. */
static void notify_task(void *arg)
{
    (void)arg;for(;;){for(unsigned i=0;i<2U;++i){uint8_t copy[HEALTH_STATUS_BYTES];bool send;
        portENTER_CRITICAL(&lock);send=pending[i]&&subscribed[i];pending[i]=false;memcpy(copy,values[i],lengths[i]);portEXIT_CRITICAL(&lock);
        if(send&&ble_att_mtu((uint16_t)atomic_load(&connection))>=lengths[i]+3U){struct os_mbuf *mbuf=ble_hs_mbuf_from_flat(copy,lengths[i]);if(mbuf!=NULL){int result=ble_gatts_notify_custom((uint16_t)atomic_load(&connection),handles[i],mbuf);if(result!=0){/* Coalescing drops failed notifications; readable value remains current. */}}}
    }vTaskDelay(1);}
}
bool health_ble_start(void)
{
    uint8_t mac[6];if(esp_efuse_mac_get_default(mac)!=ESP_OK){return false;}
    (void)snprintf(name,sizeof(name),"MachineHealth-%04X",(unsigned)mac[0]|((unsigned)mac[1]<<8));
    if(nvs_flash_init()!=ESP_OK){return false;}commands=xQueueCreate(8,1);if(commands==NULL){return false;}
    if(nimble_port_init()!=ESP_OK){return false;}ble_hs_cfg.sync_cb=sync_host;ble_hs_cfg.reset_cb=reset_host;
    ble_svc_gap_init();ble_svc_gatt_init();
    if(ble_gatts_count_cfg(services)!=0||ble_gatts_add_svcs(services)!=0||ble_svc_gap_device_name_set(name)!=0||ble_att_set_preferred_mtu(247)!=0){return false;}
    if(xTaskCreate(notify_task,"health_ble_tx",3072,NULL,2,NULL)!=pdPASS){return false;}
    nimble_port_freertos_init(host_task);return true;
}
bool health_ble_advertising(void){return atomic_load(&advertising);}
const char *health_ble_name(void){return name;}
void health_ble_publish(bool status,const uint8_t *bytes)
{
    if(bytes==NULL){return;}unsigned i=status?0U:1U;portENTER_CRITICAL(&lock);memcpy(values[i],bytes,lengths[i]);pending[i]=true;portEXIT_CRITICAL(&lock);
}
uint8_t health_ble_command(void){uint8_t command=0;if(commands!=NULL&&xQueueReceive(commands,&command,0)==pdTRUE){return command;}return 0;}
