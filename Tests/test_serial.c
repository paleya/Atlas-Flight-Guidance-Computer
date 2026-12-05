/* Run the production UART/USB transport through overruns, lost completion,
 * interrupted RX, busy endpoints and 32-bit clock wrap without hardware. */
#include "runtime.h"
#include "serial.h"
#include "usart.h"
#include "usb_device.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x) do { if (!(x)) { fprintf(stderr,"serial line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
UART_HandleTypeDef huart1, huart3, huart4;
static TestTimer timer;
TIM_HandleTypeDef htim2={&timer};
USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef cdc;
static uint32_t tick;
static unsigned critical, tx_aborts[3], rx_aborts[3], usb_polls;
static bool reset_on_exit;
static uint8_t *receiving[3];
static int rx_result=HAL_OK, tx_result=HAL_OK;
static uint8_t sent[3][LINE_CAPACITY];
static unsigned index_of(UART_HandleTypeDef *u) {
    CHECK(u==&huart1 || u==&huart3 || u==&huart4);
    return u==&huart1 ? 0 : u==&huart3 ? 1 : 2;
}
uint32_t HAL_GetTick(void) { return tick; }
void taskENTER_CRITICAL(void) { critical++; }
void taskEXIT_CRITICAL(void) {
    CHECK(critical); critical--;
    if (!critical && reset_on_exit) { reset_on_exit=false; serial_usb_reset(); }
}
void MX_UART4_Init(void) {}
void USB_Device_PollVBUS(void) { usb_polls++; }
int HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n) {
    CHECK(n==1); receiving[index_of(u)]=p; return rx_result;
}
int HAL_UART_AbortReceive(UART_HandleTypeDef *u) { rx_aborts[index_of(u)]++; return HAL_OK; }
int HAL_UART_AbortTransmit(UART_HandleTypeDef *u) {
    CHECK(critical); tx_aborts[index_of(u)]++; u->gState=HAL_UART_STATE_READY; return HAL_OK;
}
int HAL_UART_Transmit_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n) {
    CHECK(critical && u->gState==HAL_UART_STATE_READY && n<=LINE_CAPACITY);
    if (tx_result!=HAL_OK) return tx_result;
    memcpy(sent[index_of(u)],p,n); u->gState=HAL_UART_STATE_BUSY_TX; return HAL_OK;
}
uint8_t CDC_Transmit_FS(uint8_t *p,uint16_t n) {
    CHECK(critical && hUsbDeviceFS.pClassData==&cdc && !cdc.TxState && p && n);
    cdc.TxState=1; return USBD_OK;
}
static void incoming(UART_HandleTypeDef *u,uint8_t value) {
    uint8_t *destination=receiving[index_of(u)]; CHECK(destination);
    *destination=value; HAL_UART_RxCpltCallback(u);
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *u);
int main(void) {
    huart1.gState=huart3.gState=huart4.gState=HAL_UART_STATE_READY;
    serial_begin();
    uint8_t byte=0; uint32_t us=0;
    timer.CNT=UINT32_MAX-3;
    incoming(&huart1,42); timer.CNT=100;
    CHECK(serial_gnss_pop(&byte,&us) && byte==42 && us==UINT32_MAX-3);
    CHECK(!serial_gnss_pop(&byte,&us));
    for (unsigned n=0;n<1100;n++) incoming(&huart3,(uint8_t)n);
    CHECK(serial_drops(PORT_RADIO)==77);
    for (unsigned n=0;n<1023;n++) CHECK(serial_pop(PORT_RADIO,&byte) && byte==(uint8_t)n);
    CHECK(!serial_pop(PORT_RADIO,&byte));
    incoming(&huart3,99); CHECK(serial_pop(PORT_RADIO,&byte) && byte==99);
    rx_result=HAL_BUSY; HAL_UART_ErrorCallback(&huart3); serial_rearm();
    CHECK(rx_aborts[1]==1 && serial_drops(PORT_RADIO)==78);
    rx_result=HAL_OK; serial_rearm(); serial_rearm(); CHECK(rx_aborts[1]==2);
    incoming(&huart3,100); CHECK(serial_pop(PORT_RADIO,&byte) && byte==100);

    const uint8_t message[]={1,2,3}; tick=UINT32_MAX-200;
    CHECK(serial_write(PORT_RADIO,message,sizeof message));
    CHECK(!serial_write(PORT_RADIO,message,sizeof message));
    tick+=499; serial_rearm(); CHECK(!tx_aborts[1] && !serial_writable(PORT_RADIO));
    tick++; serial_rearm();
    CHECK(tx_aborts[1]==1 && serial_tx_failures(PORT_RADIO)==1 && serial_writable(PORT_RADIO));
    CHECK(serial_write(PORT_RADIO,message,sizeof message));
    huart3.gState=HAL_UART_STATE_READY; tick+=1000; serial_rearm();
    CHECK(tx_aborts[1]==1 && !memcmp(sent[1],message,sizeof message));
    tx_result=HAL_ERROR; CHECK(!serial_write(PORT_GNSS,message,sizeof message));
    tick+=1000; serial_rearm(); CHECK(!tx_aborts[0]); tx_result=HAL_OK;
    CHECK(serial_write(PORT_CAMERA,message,sizeof message));
    tick+=500; serial_rearm(); CHECK(tx_aborts[2]==1 && serial_writable(PORT_CAMERA));
    CHECK(serial_writable(PORT_GNSS));
    CHECK(!serial_gnss_tx_completed(NULL) && !serial_gnss_tx_completed(&us));
    CHECK(serial_write(PORT_GNSS,message,sizeof message));
    CHECK(!serial_gnss_tx_completed(&us));
    HAL_UART_TxCpltCallback(&huart3);
    CHECK(!serial_gnss_tx_completed(&us));
    huart1.gState=HAL_UART_STATE_READY; timer.CNT=0;
    HAL_UART_TxCpltCallback(&huart1); timer.CNT=10;
    CHECK(serial_gnss_tx_completed(&us) && us==0);
    CHECK(serial_write(PORT_GNSS,message,sizeof message) && !serial_gnss_tx_completed(&us));
    tick+=500; serial_rearm();
    CHECK(tx_aborts[0]==1 && !serial_gnss_tx_completed(&us));
    HAL_UART_TxCpltCallback(&huart1);
    CHECK(!serial_gnss_tx_completed(&us));

    CHECK(!serial_writable(PORT_USB) && !serial_write(PORT_USB,message,sizeof message));
    hUsbDeviceFS.dev_state=USBD_STATE_CONFIGURED;
    CHECK(!serial_writable(PORT_USB));
    hUsbDeviceFS.pClassData=&cdc;
    CHECK(serial_write(PORT_USB,message,sizeof message) && !serial_writable(PORT_USB));
    hUsbDeviceFS.pClassData=NULL; CHECK(!serial_write(PORT_USB,message,sizeof message));
    cdc.TxState=0; hUsbDeviceFS.pClassData=&cdc;
    CHECK(serial_write(PORT_USB,message,sizeof message));
    serial_usb_rx(message,sizeof message);
    for (unsigned n=0;n<sizeof message;n++) CHECK(serial_pop(PORT_USB,&byte) && byte==message[n]);
    CHECK(!serial_pop(PORT_USB,&byte));
    tick=123; serial_usb_rx(message,sizeof message); tick=10000;
    CHECK(serial_pop_timed(PORT_USB,&byte,&us) && byte==1 && us==123);
    uint32_t drops=serial_drops(PORT_USB); serial_usb_reset();
    CHECK(!serial_pop(PORT_USB,&byte) && serial_drops(PORT_USB)==drops+1);
    serial_usb_rx(message,sizeof message); reset_on_exit=true;
    CHECK(serial_pop(PORT_USB,&byte) && byte==1);
    CHECK(!reset_on_exit && !serial_pop(PORT_USB,&byte));
    tick=UINT32_MAX; incoming(&huart3,101); tick=500;
    CHECK(serial_pop_timed(PORT_RADIO,&byte,&us) && byte==101 && us==UINT32_MAX);
    CHECK(!serial_write(PORT_COUNT,message,sizeof message) && !serial_writable((Port)-1));
    CHECK(!serial_pop(PORT_COUNT,&byte) && !serial_gnss_pop(NULL,&us));
    CHECK(!serial_write(PORT_RADIO,NULL,1) && !serial_write(PORT_RADIO,message,LINE_CAPACITY+1));
    UART_HandleTypeDef unknown={0}; HAL_UART_ErrorCallback(&unknown); HAL_UART_RxCpltCallback(&unknown);
    CHECK(!critical && usb_polls);
    puts("UART loss, retry, TX deadline/wrap and USB reset/backpressure passed.");
    return 0;
}
