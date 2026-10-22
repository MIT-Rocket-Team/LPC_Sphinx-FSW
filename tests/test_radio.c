#include "rfm95w_drv.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint8_t regs[2][128], fifo[2][256], pointer[2], address;
static int selected=-1, phase, fail;
static unsigned rx_tx, tx_rx;
static uint32_t now;
static SPI_HandleTypeDef spi={0};
static GPIO_TypeDef gpio={0};
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) {
    (void)port;
    if (pin==1 || pin==4) {
        if (state==GPIO_PIN_RESET) { assert(selected==-1); selected=pin==1?0:1; phase=0; }
        else selected=-1;
    }
}
void HAL_Delay(uint32_t ms) { now+=ms; }
uint32_t HAL_GetTick(void) { return now; }
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *s, uint8_t *data, uint16_t n, uint32_t timeout) {
    (void)s; assert(timeout<=10); assert(selected>=0);
    if (fail) { fail=0; return HAL_ERROR; }
    if (!phase) { assert(n==1); address=data[0]; phase=1; return HAL_OK; }
    assert(address&0x80);
    uint8_t reg=address&0x7f;
    for (unsigned i=0;i<n;++i) {
        if (reg==0) fifo[selected][pointer[selected]++]=data[i];
        else {
            if (reg==1) {
                if (selected==0 && data[i]==0x85) ++tx_rx;
                if (selected==1 && data[i]==0x83) ++rx_tx;
            }
            if (reg==0x12) regs[selected][reg]&=(uint8_t)~data[i];
            else regs[selected][reg]=data[i];
            if (reg==0x0d) pointer[selected]=data[i];
            ++reg;
        }
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *s, uint8_t *dummy, uint8_t *data, uint16_t n, uint32_t timeout) {
    (void)s; (void)timeout; assert(selected>=0); assert(!(address&0x80));
    if (fail) { fail=0; return HAL_ERROR; }
    uint8_t reg=address;
    for (unsigned i=0;i<n;++i) {
        assert(dummy[i]==0);
        data[i]=reg==0?fifo[selected][pointer[selected]++]:regs[selected][reg++];
    }
    return HAL_OK;
}
static void incoming(uint8_t link, uint8_t size, bool crc) {
    uint8_t header[]={0x53,0x58,1,link,0xab,0xcd,(uint8_t)(size-8),0};
    memcpy(fifo[1],header,8); fifo[1][8]=42;
    regs[1][0x10]=0; regs[1][0x13]=size;
    regs[1][0x12]=0x40; regs[1][0x1c]=crc?0x40:0;
}
int main(void) {
    RadioConfig config={
        .tx={&spi,&gpio,1,&gpio,2}, .rx={&spi,&gpio,4,&gpio,8},
        .uplink_hz=903000000, .downlink_hz=927000000, .tx_power_dbm=13};
    regs[0][0x42]=regs[1][0x42]=0x12;
    assert(RadioInit(NULL)==RADIO_INVALID);
    RadioConfig bad=config; bad.rx.cs_pin=1;
    assert(RadioInit(&bad)==RADIO_INVALID);
    bad=config; bad.downlink_hz=bad.uplink_hz;
    assert(RadioInit(&bad)==RADIO_INVALID);
    assert(RadioInit(&config)==RADIO_OK);
    assert(RadioInit(&config)==RADIO_BUSY);
    assert(regs[0][1]==0x81 && regs[1][1]==0x85);
    assert(regs[0][0x1d]==0x72 && regs[1][0x1e]==0x74);
    uint32_t tx_hz=RADIO_BOARD_GROUND?config.uplink_hz:config.downlink_hz;
    uint32_t frf=(uint32_t)(((uint64_t)tx_hz<<19)/32000000);
    assert(regs[0][6]==(uint8_t)(frf>>16) && regs[0][7]==(uint8_t)(frf>>8));
    uint8_t data[247]={42}, output[247]; size_t length; uint16_t sequence;
    assert(RadioWrite(data,248)==RADIO_INVALID);
    assert(RadioWrite(data,247)==RADIO_OK);
    assert(regs[0][0x22]==255 && fifo[0][3]==(RADIO_BOARD_GROUND?1:2));
    assert(fifo[0][8]==42 && regs[1][1]==0x85);
    assert(RadioWrite(data,1)==RADIO_BUSY);
    assert(RadioPoll()==RADIO_BUSY);
    /* Read while TX is pending, including frames with/without CRC. */
    incoming(RADIO_BOARD_GROUND?2:1,9,true);
    assert(RadioRead(output,sizeof output,&length,&sequence)==RADIO_OK);
    assert(length==1 && output[0]==42 && sequence==0xabcd);
    assert(RadioRead(output,sizeof output,&length,&sequence)==RADIO_EMPTY);
    incoming(RADIO_BOARD_GROUND?2:1,9,false);
    assert(RadioRead(output,sizeof output,&length,NULL)==RADIO_CRC);
    incoming(RADIO_BOARD_GROUND?2:1,9,true); regs[1][0x12]|=0x20;
    assert(RadioRead(output,sizeof output,&length,NULL)==RADIO_CRC);
    incoming(RADIO_BOARD_GROUND?1:2,9,true);
    assert(RadioRead(output,sizeof output,&length,NULL)==RADIO_FRAME);
    incoming(RADIO_BOARD_GROUND?2:1,9,true);
    assert(RadioRead(output,0,&length,NULL)==RADIO_CAPACITY && length==1);
    incoming(RADIO_BOARD_GROUND?2:1,8,true);
    assert(RadioRead(output,sizeof output,&length,NULL)==RADIO_FRAME);
    regs[0][0x12]=8;
    assert(RadioPoll()==RADIO_OK && regs[0][1]==0x81);
    assert(RadioPoll()==RADIO_EMPTY);
    now=UINT32_MAX-500;
    assert(RadioWrite(data,1)==RADIO_OK);
    now+=1000;
    assert(RadioPoll()==RADIO_TIMEOUT && regs[0][1]==0x81);
    assert(RadioWrite(data,1)==RADIO_OK);
    fail=1;
    assert(RadioPoll()==RADIO_IO && !RadioReady() && selected==-1);
    assert(RadioWrite(data,1)==RADIO_NOT_READY);
    bad=config; bad.tx=config.rx; bad.rx=config.tx;
    assert(RadioInit(&bad)==RADIO_INVALID);
    assert(RadioInit(&config)==RADIO_OK);
    assert(rx_tx==0 && tx_rx==0);
    puts(RADIO_BOARD_GROUND?"ground radio tests passed":"rocket radio tests passed");
}
