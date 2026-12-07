#include "arm.h"
#include "lvgl.h"
#include <string.h>
#include "lcd.h"
#include <math.h>
#include <stdlib.h>

typedef struct {float x,y,z;} Vec;
typedef float Matrix[3][3];
#include "model.inc"

static Vec transform(const Matrix m,Vec t,Vec p)
{
    return (Vec){t.x+m[0][0]*p.x+m[0][1]*p.y+m[0][2]*p.z,
        t.y+m[1][0]*p.x+m[1][1]*p.y+m[1][2]*p.z,
        t.z+m[2][0]*p.x+m[2][1]*p.y+m[2][2]*p.z};
}
static Vec screen[sizeof vertices / sizeof vertices[0]];
static float pose[6], camera_yaw, camera_pitch;
static int selected;
enum { STRIP=8, MAX_WIDTH=800 };
static bool dirty, frame_in_progress;
static unsigned completed_frames;

unsigned View_TakeFrameCount(void)
{
    unsigned count=completed_frames;
    completed_frames=0;
    return count;
}
static lv_obj_t *viewport;

void View_Draw(const float angles[6],int joint,int width,int height,float yaw,float pitch)
{
    (void)width;
    (void)height;
    memcpy(pose,angles,sizeof pose);
    selected=joint;
    camera_yaw=yaw;
    camera_pitch=pitch;
    dirty=true;
    lv_obj_invalidate(viewport);
}

static void project(const float angles[6],int width,int height,float yaw,float pitch)
{
    const float sy=sinf(yaw), cy=cosf(yaw), sp=sinf(pitch), cp=cosf(pitch);
    Matrix m={{1,0,0},{0,1,0},{0,0,1}};
    Vec t={0};
    float left=1e6f,right=-1e6f,top=1e6f,bottom=-1e6f;
    for(int l=0;l<7;l++){
        if(l){
            int j=l-1;
            t=transform(m,t,offsets[j]);
            Matrix rest={0};
            for(int r=0;r<3;r++) for(int c=0;c<3;c++)
                for(int k=0;k<3;k++) rest[r][c]+=m[r][k]*bases[j][k][c];
            float a=angles[j]*0.01745329252f,s=sinf(a),c=cosf(a);
            for(int r=0;r<3;r++){
                m[r][0]=rest[r][0]*c+rest[r][1]*s;
                m[r][1]=rest[r][1]*c-rest[r][0]*s;
                m[r][2]=rest[r][2];
            }
        }
        for(int i=vstart[l];i<vstart[l+1];i++){
            Vec p=transform(m,t,vertices[i]);
            float radial=sy*p.x-cy*p.y;
            float u=cy*p.x+sy*p.y;
            float v=sp*radial-cp*p.z;
            screen[i]=(Vec){u,v,cp*radial+sp*p.z};
            left=fminf(left,u);right=fmaxf(right,u);
            top=fminf(top,v);bottom=fmaxf(bottom,v);
        }
    }
    float scale=fminf((width-10)/(right-left),(height-8)/(bottom-top));
    for(unsigned i=0;i<sizeof screen/sizeof screen[0];i++){
        screen[i].x=width*.5f+(screen[i].x-(left+right)*.5f)*scale;
        screen[i].y=height*.5f+(screen[i].y-(top+bottom)*.5f)*scale;
        screen[i].z*=scale;
    }
}

enum { FACE_COUNT=sizeof triangles/sizeof triangles[0], WORDS=(FACE_COUNT+31)/32,
       BAND_COUNT=(480-112+STRIP-1)/STRIP };
static uint32_t bands[BAND_COUNT][WORDS] __attribute__((section(".render_cache")));
static uint16_t face_color[FACE_COUNT] __attribute__((section(".render_cache")));

static void prepare_faces(int height)
{
    memset(bands,0,((height+STRIP-1)/STRIP)*sizeof bands[0]);
    for(int l=0;l<7;l++) for(int f=fstart[l];f<fstart[l+1];f++){
        const uint16_t *ids=triangles[f];
        Vec a=screen[ids[0]],b=screen[ids[1]],c=screen[ids[2]];
        float bx=b.x-a.x,by=b.y-a.y,bz=b.z-a.z;
        float cx=c.x-a.x,cy=c.y-a.y,cz=c.z-a.z;
        float nx=by*cz-bz*cy,ny=bz*cx-bx*cz,nz=bx*cy-by*cx;
        if(fabsf(nz)<0.001f) continue;
        int first=(int)fminf(a.y,fminf(b.y,c.y))/STRIP;
        int last=(int)fmaxf(a.y,fmaxf(b.y,c.y))/STRIP;
        for(int band=first;band<=last;band++) bands[band][f/32]|=1u<<(f%32);
            float lighting=.30f+.70f*fabsf(-.36f*nx-.66f*ny+.66f*nz)/sqrtf(nx*nx+ny*ny+nz*nz);
            int red=l==selected+1?246:(l%2?145:191);
            int green=l==selected+1?167:(l%2?175:206);
            int blue=l==selected+1?64:(l%2?198:218);
            face_color[f]=((int)(red*lighting)>>3)<<11 | ((int)(green*lighting)>>2)<<5 | ((int)(blue*lighting)>>3);
    }
}

static void render(lv_event_t *event)
{
    if(dirty){
        project(pose,lcd_width,lcd_height-112,camera_yaw,camera_pitch);
        prepare_faces(lcd_height-112);
        dirty=false;
        frame_in_progress=true;
    }
    lv_draw_ctx_t *ctx=lv_event_get_draw_ctx(event);
    const lv_area_t *area=ctx->clip_area;
    const int width=lv_area_get_width(ctx->buf_area);

    static float depth[STRIP*MAX_WIDTH];
    lv_color_t *buf=ctx->buf;
    for(int y0=area->y1;y0<=area->y2;y0+=STRIP){
        int rows=area->y2-y0+1;
        if(rows>STRIP) rows=STRIP;
        lv_color_t *pixels=buf+(y0-ctx->buf_area->y1)*width;
        for(int y=0;y<rows;y++) for(int x=area->x1;x<=area->x2;x++){
            int pos=y*width+x-ctx->buf_area->x1;
            depth[pos]=-1e9f;
            pixels[pos].full=0x10e4;
        }
        for(int word=0;word<WORDS;word++){
            uint32_t candidates=bands[y0/STRIP][word] | bands[(y0+rows-1)/STRIP][word];
            while(candidates){
                int f=word*32+__builtin_ctz(candidates);
                candidates &= candidates-1;
                const uint16_t *ids=triangles[f];
                Vec a=screen[ids[0]],b=screen[ids[1]],c=screen[ids[2]];
                float bx=b.x-a.x,by=b.y-a.y,bz=b.z-a.z;
                float cx=c.x-a.x,cy=c.y-a.y,cz=c.z-a.z;
                float inv=1.f/(bx*cy-by*cx);
                uint16_t color=face_color[f];
            int xmin=(int)fminf(a.x,fminf(b.x,c.x)),xmax=(int)fmaxf(a.x,fmaxf(b.x,c.x));
            if(xmin<area->x1) xmin=area->x1;
            if(xmax>area->x2) xmax=area->x2;
            int ymin=(int)fmaxf(y0,fminf(a.y,fminf(b.y,c.y)));
            int ymax=(int)fminf(y0+rows-1,fmaxf(a.y,fmaxf(b.y,c.y)));
            for(int y=ymin;y<=ymax;y++){
                float dx=xmin+.5f-a.x,dy=y+.5f-a.y;
                float u=(dx*cy-dy*cx)*inv,v=(bx*dy-by*dx)*inv;
                for(int x=xmin;x<=xmax;x++,u+=cy*inv,v-=by*inv){
                    if(u<0 || v<0 || u+v>1) continue;
                    float z=a.z+u*bz+v*cz;
                    int pos=(y-y0)*width+x-ctx->buf_area->x1;
                    if(z>depth[pos]){depth[pos]=z;pixels[pos].full=color;}
                }
            }
            }
        }

    }
}

static void flush(lv_disp_drv_t *drv,const lv_area_t *area,lv_color_t *pixels)
{
    LCD_Draw_Picture(area->x1,area->y1,area->x2,area->y2,&pixels->full);
    if(frame_in_progress && lv_disp_flush_is_last(drv)){
        ++completed_frames;
        frame_in_progress=false;
    }
    lv_disp_flush_ready(drv);
}

void View_Init(void)
{
    static lv_disp_draw_buf_t draw_buf;
    static lv_color_t pixels[MAX_WIDTH*STRIP];
    static lv_disp_drv_t driver;
    lv_init();
    lv_disp_draw_buf_init(&draw_buf,pixels,NULL,lcd_width*STRIP);
    lv_disp_drv_init(&driver);
    driver.hor_res=lcd_width;
    driver.ver_res=lcd_height-112;
    driver.draw_buf=&draw_buf;
    driver.flush_cb=flush;
    lv_disp_drv_register(&driver);
    viewport=lv_scr_act();
    lv_obj_add_event_cb(viewport,render,LV_EVENT_DRAW_MAIN,NULL);
}

