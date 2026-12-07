#include "arm.h"
#include "main.h"
#include <math.h>

void Drive_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    GPIO_InitTypeDef pins={.Pin=GPIO_PIN_2|GPIO_PIN_3,.Mode=GPIO_MODE_AF_PP,
        .Pull=GPIO_PULLUP,.Speed=GPIO_SPEED_FREQ_HIGH,.Alternate=GPIO_AF7_USART2};
    HAL_GPIO_Init(GPIOA,&pins);
    USART2->BRR=(HAL_RCC_GetPCLK1Freq()+57600)/115200;
    USART2->CR1=USART_CR1_TE|USART_CR1_RE|USART_CR1_UE;
}

static bool exchange(const uint8_t *tx,int length,uint8_t *rx,int size)
{
    uint32_t start=HAL_GetTick();
    (void)USART2->SR;
    (void)USART2->DR;
    for(int i=0;i<length;i++){
        while(!(USART2->SR & USART_SR_TXE)) if(HAL_GetTick()-start>30) return false;
        USART2->DR=tx[i];
    }
    for(int i=0;i<size;i++){
        while(!(USART2->SR & USART_SR_RXNE)) if(HAL_GetTick()-start>45) return false;
        if(USART2->SR & (USART_SR_ORE|USART_SR_FE|USART_SR_NE)) return false;
        rx[i]=USART2->DR;
    }
    return rx[0]==tx[0] && rx[1]==tx[1] && rx[size-1]==0x6b;
}

static bool query(int axis,int cmd,uint8_t *rx,int size)
{
    uint8_t tx[]={axis+1,cmd,0x6b};
    return exchange(tx,sizeof tx,rx,size);
}

bool Drive_Read(int axis,Feedback *f)
{
    uint8_t rx[8];
    if(!query(axis,0x3b,rx,4)) return false;
    f->ready=rx[2];
    if(!query(axis,0x3a,rx,4)) return false;
    f->status=rx[2];
    if(!query(axis,0x36,rx,8) || rx[2]>1) return false;
    uint32_t magnitude=((uint32_t)rx[3]<<24)|((uint32_t)rx[4]<<16)|(rx[5]<<8)|rx[6];
    f->motor=(rx[2]?-0.1f:0.1f)*magnitude;
    return true;
}

static bool action(const uint8_t *tx,int length)
{
    uint8_t rx[4];
    return exchange(tx,length,rx,sizeof rx) && rx[2]==2;
}

bool Drive_Enable(int axis)
{
    uint8_t tx[]={axis+1,0xf3,0xab,1,0,0x6b};
    return action(tx,sizeof tx);
}

bool Drive_Move(int axis,float motor,float ratio,int scale)
{
    double magnitude=fabs((double)motor)*scale;
    if(magnitude>4294967295.0) return false;
    uint32_t ticks=(uint32_t)(magnitude+0.5);
    unsigned accel=lroundf(10*ratio/6),speed=lroundf(2*ratio*10/6);
    uint8_t tx[]={axis+1,0xfd,motor<0,accel>>8,accel,accel>>8,accel,
        speed>>8,speed,ticks>>24,ticks>>16,ticks>>8,ticks,1,0,0x6b};
    return action(tx,sizeof tx);
}

void Drive_StopAll(void)
{
    for(int i=0;i<6;i++){
        uint8_t tx[]={i+1,0xfe,0x98,0,0x6b};
        (void)action(tx,sizeof tx);
    }
}
