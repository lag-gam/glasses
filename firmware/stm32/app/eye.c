#include "eye.h"
#include "config.h"
#include <math.h>
#include <string.h>
void eye_init(eye_t *e)
{
    memset(e,0,sizeof(*e));
}
int eye_set_levels(eye_t *e,int ch,float open_level,float closed_level)
{
    eye_ch_t *c=&e->ch[ch];
    if(fabsf(open_level-closed_level)<(float)EYE_MIN_SPAN_COUNTS)return 0;
    c->open_level=open_level;
    c->closed_level=closed_level;
    c->span=closed_level-open_level;
    c->closed=0;
    c->pending=0;
    c->in=0;
    c->lrn=3;
    return 1;
}
void eye_reset_episode(eye_t *e)
{
    e->in_episode=0;
    e->fired=0;
    e->seq=0;
}
static float second(const float *r,int n)
{
    float a=0,b=0;
    for(int i=0;i<n;i++){
        if(r[i]>a){b=a;a=r[i];}
        else if(r[i]>b)b=r[i];
    }
    return n>1?b:a;
}
static void pulse_done(eye_ch_t *c,uint32_t dur)
{
    if(c->lrn==3||dur<EYE_LEARN_MIN_MS||dur>EYE_LEARN_MAX_MS||c->pk<1.5f*c->thr)return;
    c->rg[c->ri]=c->pk;
    c->ri=(uint8_t)((c->ri+1)%EYE_RING);
    if(c->rn<EYE_RING)c->rn++;
    c->span=(float)c->in*second(c->rg,c->rn);
    if(c->rn>=2)c->lrn=2;
}
static void update_channel(eye_ch_t *c,uint16_t raw,uint32_t now)
{
    float v=(float)raw;
    if(!c->lrn){c->lrn=1;c->open_level=c->pv=v;c->nz=EYE_NOISE_INIT;}
    float d=v-c->open_level,m=fabsf(d);
    c->thr=EYE_DELTA_K*c->nz;
    if(c->thr<EYE_DELTA_MIN)c->thr=EYE_DELTA_MIN;
    if(!c->in){
        int sg=d>0?1:-1;
        c->nz+=(fabsf(v-c->pv)-c->nz)/256.0f;
        if(c->skip&&(int32_t)(now-c->skip_ms)>0)c->skip=0;
        if(m>c->thr&&c->skip==sg){
            c->skip=0;
            c->fol_ms=now+EYE_FOLLOW_MS;
        }
        if((int32_t)(c->fol_ms-now)>0){
            c->open_level=v;
            c->pending=0;
        }else{
            c->open_level+=d/(float)(1u<<EYE_BASELINE_SHIFT);
            if(m>c->thr&&(int32_t)(now-c->ref_ms)>=0){
                if(++c->pending>=EYE_DEBOUNCE_SAMPLES){
                    c->in=(int8_t)sg;
                    c->x0=now;
                    c->pk=m;
                    c->pending=0;
                }
            }else c->pending=0;
        }
    }else{
        float a=d*(float)c->in;
        int end=0;
        if(a>c->pk)c->pk=a;
        int cl=c->lrn>=2&&c->pk>=EYE_CLOSE_FRAC*fabsf(c->span);
        if(a<EYE_END_FRAC*c->pk){
            if(++c->pending>=EYE_DEBOUNCE_SAMPLES){
                pulse_done(c,now-c->x0);
                end=1;
            }
        }else c->pending=0;
        if(!end&&now-c->x0>(uint32_t)(c->lrn<2?EYE_REBASE_MS:cl?EYE_STUCK_MS:EYE_RISE_MS)){
            c->open_level=v;
            end=1;
            if(cl){
                c->skip=(int8_t)-c->in;
                c->skip_ms=now+EYE_SKIP_MS;
            }
        }
        if(end){
            c->in=0;
            c->pending=0;
            c->ref_ms=now+EYE_REFRACT_MS;
        }
    }
    c->pv=v;
    int cl=c->in&&c->lrn>=2&&c->pk>=EYE_CLOSE_FRAC*fabsf(c->span);
    if(cl!=c->closed){
        c->closed=(uint8_t)cl;
        c->changed_ms=now;
    }
    c->closed_level=c->open_level+c->span;
    c->frac=c->span!=0.0f?(v-c->open_level)/c->span:0.0f;
}
static eye_event_t winks(eye_t *e,uint32_t now)
{
    int l=e->ch[EYE_L].closed,r=e->ch[EYE_R].closed;
    if(!e->in_episode){
        if(!l&&!r)return EYE_EV_NONE;
        e->in_episode=1;
        e->fired=e->both_seen=e->synced=e->mask=0;
        e->ep_start_ms=now;
    }
    e->mask|=(uint8_t)(l|(r<<1));
    if(l&&r&&!e->both_seen){
        e->both_seen=1;
        e->both_start_ms=now;
        e->synced=now-e->ep_start_ms<=BLINK_SYNC_MS;
    }
    uint32_t dur=now-e->ep_start_ms;
    if(!l&&!r){
        e->in_episode=0;
        if(e->fired||!e->both_seen||!e->synced||dur>BLINK_MAX_MS)return EYE_EV_NONE;
        if(e->seq<4)e->seq++;
        e->seq_ms=now;
        return EYE_EV_BLINK;
    }
    if(e->fired)return EYE_EV_NONE;
    if(e->both_seen){
        if(!e->synced||!l||!r||now-e->both_start_ms<DRAG_HOLD_MS)return EYE_EV_NONE;
        e->fired=1;
        e->seq=0;
        return EYE_EV_BOTH_HOLD;
    }
    if(e->mask==3u)return EYE_EV_NONE;
    if(dur>WINK_MAX_MS){e->fired=1;return EYE_EV_NONE;}
    if(dur<WINK_MIN_MS)return EYE_EV_NONE;
    e->fired=1;
    e->seq=0;
    return l?EYE_EV_WINK_LEFT:EYE_EV_WINK_RIGHT;
}
static eye_event_t timed(eye_t *e,uint32_t now)
{
    int c=e->ch[EYE_L].closed||e->ch[EYE_R].closed;
    if(!e->in_episode){
        if(!c)return EYE_EV_NONE;
        e->in_episode=1;
        e->fired=0;
        e->ep_start_ms=now;
        return EYE_EV_NONE;
    }
    uint32_t dur=now-e->ep_start_ms;
    if(!c){
        e->in_episode=0;
        if(e->fired==0){
            if(e->seq<4)e->seq++;
            e->seq_ms=now;
            return EYE_EV_BLINK;
        }
        e->seq=0;
        return e->fired==1?EYE_EV_WINK_LEFT:e->fired==2?EYE_EV_WINK_RIGHT:EYE_EV_NONE;
    }
    if(e->fired==0&&dur>=LCLICK_MS){e->fired=1;return EYE_EV_ARM_LEFT;}
    if(e->fired==1&&dur>=RCLICK_MS){e->fired=2;return EYE_EV_ARM_RIGHT;}
    if(e->fired==2&&dur>=TDRAG_MS){e->fired=3;return EYE_EV_BOTH_HOLD;}
    if(e->fired==3&&dur>=SLEEP_HOLD_MS){e->fired=4;return EYE_EV_BOTH_LONG;}
    return EYE_EV_NONE;
}
eye_event_t eye_process(eye_t *e,uint16_t left,uint16_t right,uint32_t now)
{
    update_channel(&e->ch[EYE_L],left,now);
    update_channel(&e->ch[EYE_R],right,now);
    if(!e->in_episode&&!e->ch[EYE_L].closed&&!e->ch[EYE_R].closed&&e->seq&&now-e->seq_ms>MULTI_BLINK_GAP_MS){
        uint8_t n=e->seq;
        e->seq=0;
        if(n==2)return EYE_EV_BLINK2;
        if(n==3)return EYE_EV_BLINK3;
    }
    return e->tm?timed(e,now):winks(e,now);
}
