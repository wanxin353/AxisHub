#include "arm.h"
#include "lvgl.h"
#include "main.h"
#include "board_touch.h"
#include "lcd.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

static const float ratio[]={10,100,50,50,25,10};
static Feedback feedback[6];
static float zero[6],angle[6],target[6];
static int axis,poll_axis,moving=-1;
static bool linked,calibrated,held,enabled[6];
static uint32_t poll_at,move_at;
static const char *message="Simulation";
static bool redraw=true;
static uint32_t fps_since;

static void update_fps(void)
{
    uint32_t now=HAL_GetTick(),elapsed=now-fps_since;
    if(elapsed<1000) return;
    unsigned tenths=(View_TakeFrameCount()*10000u+elapsed/2)/elapsed;
    fps_since=now;
    char label[18];
    snprintf(label,sizeof label,"%u.%u FPS",tenths/10,tenths%10);
    int x=lcd_width-80,y=lcd_height-110;
    LCD_Fill_onecolor(x,y,lcd_width-1,y+15,BLACK);
    LCD_DisplayString_color(x,y,16,label,CYAN,BLACK);
}
static float yaw=0.863f,pitch=0.409f;
static bool dragging;
static int repeat_step;
static uint32_t repeat_at;
enum { HOLD_DELAY_MS=400, REPEAT_INTERVAL_MS=80 };
static int previous_x,previous_y;

static void button(int x,int y,int w,int h,const char *label,uint16_t color)
{
    LCD_Fill_onecolor(x+1,y+1,x+w-2,y+h-2,color);
    LCD_DisplayString_color(x+4,y+(h-16)/2,16,label,WHITE,color);
}
static void draw(void)
{
    int w=lcd_width,h=lcd_height;
    View_Draw(angle,axis,w,h-112,yaw,pitch);
    static int previous_axis=-1, previous_link=-1;
    static char previous_info[48];
    static const char *previous_message;
    char info[48];
    snprintf(info,sizeof info,"%s J%d  Pos %ld  Goal %ld",linked?"UART":"SIM",axis+1,
        lroundf(angle[axis]),lroundf(target[axis]));
    if(strcmp(info,previous_info)!=0){
        LCD_DisplayString_color(4,h-110,16,"                             ",WHITE,BLACK);
        LCD_DisplayString_color(4,h-110,16,info,WHITE,BLACK);
        strcpy(previous_info,info);
    }
    if(message!=previous_message){
        LCD_DisplayString_color(4,h-92,16,"                                      ",WHITE,BLACK);
        LCD_DisplayString_color(4,h-92,16,message,YELLOW,BLACK);
        previous_message=message;
    }
    redraw=false;
    if(previous_axis==axis && previous_link==(int)linked) return;
    previous_axis=axis;
    previous_link=linked;
    for(int i=0;i<6;i++){
        char joint[]={'J',(char)('1'+i),0};
        button(i*w/6,h-72,w/6,24,joint,i==axis?BLUE:GRAY);
    }
    button(0,h-48,w/3,24,"-1 deg",BLUE);
    button(w/3,h-48,w/3,24,"+1 deg",BLUE);
    button(2*w/3,h-48,w/3,24,"STOP",RED);
    button(0,h-24,w/3,24,linked?"Unlink":"Connect",GRAY);
    button(w/3,h-24,w/3,24,"Set zero",GRAY);
    button(2*w/3,h-24,w/3,24,"Enable J",GRAY);

    redraw=false;
}
static void disconnect(const char *reason)
{
    if(linked) Drive_StopAll();
    linked=false;
    calibrated=false;
    moving=-1;
    for(int i=0;i<6;i++) enabled[i]=false;
    message=reason;
    redraw=true;
}
static bool sample(int i)
{
    if(!Drive_Read(i,&feedback[i])) return false;
    if((feedback[i].ready&15)!=3 || (feedback[i].status&12)) return false;
    if(calibrated){
        angle[i]=(feedback[i].motor-zero[i])/ratio[i];
        if(fabsf(angle[i])>30.5f) return false;
    }
    return !enabled[i] || (feedback[i].status&1);
}
static void connect_bus(void)
{
    for(int i=0;i<6;i++){
        if(!sample(i)){message="Check UART / axis ready";return;}
    }
    linked=true;
    for(int i=0;i<6;i++) angle[i]=target[i]=0;
    message="Align arm, then Set zero";
}
static void jog(int step)
{
    if(linked && (!calibrated || !enabled[axis])){message="Set zero and enable J";return;}
    if(moving>=0){message="Waiting for position";return;}
    if(linked && !sample(axis)){disconnect("Feedback fault - stopped");return;}
    float next=angle[axis]+step;
    if(fabsf(next)>(linked?30.001f:90.001f)){message="Joint limit";return;}
    if(linked){
        if(!Drive_Move(axis,zero[axis]+next*ratio[axis],ratio[axis],
                (feedback[axis].ready&128)?100:10)){
            disconnect("Move ACK fault - stopped");return;
        }
        moving=axis;
        move_at=HAL_GetTick();
    } else angle[axis]=next;
    target[axis]=next;
    message=linked?"Moving":"Simulation";
}
static void tap(int x,int y)
{
    int row=y-(lcd_height-72);
    if(row<0) return;
    redraw=true;
    if(row<24){axis=x*6/lcd_width;return;}
    int col=x*3/lcd_width;
    if(row<48){
        if(col==2) disconnect("Stopped - reconnect");
        else {
            int step=col==0?-1:1;
            if(!linked){
                repeat_step=step;
                repeat_at=HAL_GetTick()+HOLD_DELAY_MS;
            }
            jog(step);
        }
    }else if(col==0){
        if(linked) disconnect("Disconnected");
        else connect_bus();
    }else if(!linked){message="Simulation: use +/-";}
    else if(col==1){
        if(calibrated){message="Reconnect to reset zero";return;}
        for(int i=0;i<6;i++){
            if(!sample(i)){disconnect("Zero read failed");return;}
            zero[i]=feedback[i].motor;
        }
        calibrated=true;
        message="Zero set - enable joint";
    }else if(!calibrated){message="Align arm, set zero first";}
    else if(moving<0){
        if(!Drive_Enable(axis)){disconnect("Enable ACK fault");return;}
        enabled[axis]=true;
        if(!sample(axis)){disconnect("Enable feedback fault");return;}
        message="Joint enabled";
    }
}
void Arm_Init(void)
{
    View_Init();
    fps_since=HAL_GetTick();
    Drive_Init();
    LCD_Clear(BLACK);
}
void Arm_Run(void)
{
    uint16_t x,y;
    bool pressed=lcd_id==0x9341?Touch_ReadScreen(&x,&y):Touch_ReadRaw(&x,&y);
    static uint32_t last_down;
    if(pressed && x<lcd_width && y<lcd_height){
        last_down=HAL_GetTick();
        if(!held){
            dragging=y<lcd_height-112;
            previous_x=x;
            previous_y=y;
            if(!dragging) tap(x,y);
        }else if(repeat_step){
            int column=x*3/lcd_width;
            if(y<lcd_height-48 || y>=lcd_height-24 || column!=(repeat_step>0)){
                repeat_step=0;
            }else if((int32_t)(last_down-repeat_at)>=0){
                float before=angle[axis];
                jog(repeat_step);
                repeat_at=last_down+REPEAT_INTERVAL_MS;
                if(angle[axis]==before) repeat_step=0;
                redraw=true;
            }
        }else if(dragging){
            int dx=(int)x-previous_x,dy=(int)y-previous_y;
            if(abs(dx)>=2 || abs(dy)>=2){
                yaw=remainderf(yaw+dx*6.2831853f/lcd_width,6.2831853f);
                pitch=fmaxf(-1.5707963f,fminf(1.5707963f,pitch+dy*3.1415927f/(lcd_height-112)));
                previous_x=x;
                previous_y=y;
                redraw=true;
            }
        }
        held=true;
    }else{
        repeat_step=0;
        if(HAL_GetTick()-last_down>80){
            held=false;
            dragging=false;
        }
    }
    if(linked && HAL_GetTick()-poll_at>=50){
        poll_at=HAL_GetTick();
        int i=poll_axis;
        poll_axis=(poll_axis+1)%6;
        float before=angle[i];
        if(!sample(i)) disconnect("Feedback fault - stopped");
        else if(moving==i){
            if((feedback[i].status&2) && fabsf(angle[i]-target[i])<0.2f){
                moving=-1;message="Position reached";redraw=true;
            }else if(HAL_GetTick()-move_at>5000) disconnect("Motion timeout - stopped");
        }
        if(fabsf(angle[i]-before)>0.01f) redraw=true;
    }
    if(redraw) draw();
    lv_timer_handler();
    update_fps();
    HAL_Delay(5);
}
