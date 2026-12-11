#include <stdio.h>
#include "eye.h"
#include "config.h"
int main(int c,char **v)
{
    static const char *n[]={"","LEFT_CLICK","RIGHT_CLICK","DRAG_HOLD","blink","BLINK2","BLINK3","LONG","arm-left","arm-right"};
    eye_t e;
    char b[128];
    unsigned l,r,k=0;
    int pl=0,pr=0;
    FILE *f=fopen(v[1],"r");
    if(!f)return 1;
    eye_init(&e);
    while(fgets(b,sizeof b,f)){
        if(sscanf(b,"E,%u,%u",&l,&r)!=2)continue;
        k++;
        eye_event_t ev=eye_process(&e,(uint16_t)l,(uint16_t)r,k*5);
        if(c>2&&(e.ch[0].closed!=pl||e.ch[1].closed!=pr))printf("%7.2f   L=%d R=%d  spanL=%.0f spanR=%.0f thrL=%.0f thrR=%.0f\n",k/200.0,e.ch[0].closed,e.ch[1].closed,e.ch[0].closed_level-e.ch[0].open_level,e.ch[1].closed_level-e.ch[1].open_level,e.ch[0].thr,e.ch[1].thr);
        pl=e.ch[0].closed;pr=e.ch[1].closed;
        if(ev)printf("%7.2f %s\n",k/200.0,n[ev]);
    }
    printf("end spanL=%.0f spanR=%.0f lrn=%d/%d\n",e.ch[0].closed_level-e.ch[0].open_level,e.ch[1].closed_level-e.ch[1].open_level,e.ch[0].lrn,e.ch[1].lrn);
    return 0;
}
