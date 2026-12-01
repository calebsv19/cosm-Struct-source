#include "lab.h"
#include <math.h>
SSLabPresetList ss_lab_preset_list(int height,unsigned count,double scroll){
 SSLabPresetList l={.top=140,.row=56};l.height=fmax(56,fmin(height-250,480));l.content=count*l.row;l.maximum=fmax(0,l.content-l.height);l.scroll=fmin(l.maximum,fmax(0,scroll));l.thumb_height=l.maximum?fmax(24,l.height*l.height/l.content):l.height;l.thumb_top=l.top+(l.maximum?l.scroll/l.maximum*(l.height-l.thumb_height):0);return l;
}
int ss_lab_preset_hit(SSLabPresetList l,int y,unsigned count){if(y<l.top||y>=l.top+l.height)return -1;int row=(int)floor((y-l.top+l.scroll)/l.row);return row>=0&&(unsigned)row<count?row:-1;}
double ss_lab_preset_thumb(SSLabPresetList l,int y){return l.maximum?fmin(l.maximum,fmax(0,(y-l.top-l.thumb_height/2)/(l.height-l.thumb_height)*l.maximum)):0;}
