#include "ordinary_ui.h"
#include <stdio.h>
#include <string.h>
static char *store(SSGeometryFrame *s,const char *text){if(s->count>=s->capacity){s->valid=false;return NULL;}char *p=s->labels[s->count++];snprintf(p,SS_TEXT_BYTES,"%s",text);return p;}
bool ss_ui_label(KitRenderContext *ctx,KitRenderFrame *f,SSGeometryFrame *s,KitRenderRect rect,const char *text,bool secondary){
 KitUiContext ui;if(kit_ui_context_init(&ui,ctx).code!=CORE_OK)return false;
 CoreFontTextSizeTier tiers[]={CORE_FONT_TEXT_SIZE_BASIC,CORE_FONT_TEXT_SIZE_CAPTION};KitUiTextFitResult fit;char fitted[SS_TEXT_BYTES];
 CoreResult measured=kit_ui_fit_text_to_rect(&ui,text,CORE_FONT_ROLE_UI_REGULAR,tiers,2,rect.width,rect.height,fitted,sizeof(fitted),&fit);if(measured.code!=CORE_OK){fprintf(stderr,"Structural UI label: %s (%g x %g): %s\n",text,rect.width,rect.height,measured.message);return false;}
 char *saved=store(s,fitted);if(!saved)return false;
 return kit_ui_draw_label_custom(&ui,f,rect,saved,secondary?CORE_THEME_COLOR_TEXT_MUTED:CORE_THEME_COLOR_TEXT_PRIMARY,CORE_FONT_ROLE_UI_REGULAR,fit.text_tier).code==CORE_OK;
}
bool ss_ui_button(KitRenderContext *ctx,KitRenderFrame *f,SSGeometryFrame *s,const SSOrdinaryUi *u,unsigned id,const char *label,bool selected){
 for(unsigned i=0;i<u->count;i++)if(u->controls[i].id==id){
  const KitUiInteractionControl *c=&u->controls[i];KitUiContext ui;if(kit_ui_context_init(&ui,ctx).code!=CORE_OK)return false;
  KitUiButtonSpec spec;kit_ui_button_spec_init(&spec," ");spec.state=kit_ui_interaction_button_state(&u->interaction,c,selected);
  if(id==SS_UI_RUN)spec.variant=KIT_UI_BUTTON_VARIANT_PRIMARY;
  KitUiButtonAppearance a;KitUiButtonLayout l;kit_ui_button_appearance_preset(KIT_UI_BUTTON_APPEARANCE_COMPACT_ROUNDED,&a);kit_ui_button_layout_from_appearance(&a,&l);
  if(kit_ui_draw_button_spec_appearance(&ui,f,c->bounds,&spec,&l,&a).code!=CORE_OK)return false;
  KitRenderRect text=c->bounds;text.x+=14;text.width-=28;
  return !label[0]||ss_ui_label(ctx,f,s,text,label,spec.state.disabled);
 }
 return true;
}

static bool panel(KitRenderFrame *f,KitRenderRect bounds,KitRenderColor color){
 KitRenderRectCommand c={bounds,8,color,kit_render_identity_transform()};return kit_render_push_rect(f,&c).code==CORE_OK;
}
bool ss_ui_experiment_chrome(KitRenderFrame *f,int w,int h){
 return panel(f,(KitRenderRect){w-390,120,365,h-160},(KitRenderColor){32,42,56,255})&&
 panel(f,ss_ui_readouts(w,h),(KitRenderColor){27,35,47,255})&&
 panel(f,(KitRenderRect){25,h-68,w-435,56},(KitRenderColor){25,32,43,255});
}
bool ss_ui_experiment_text(KitRenderContext *ctx,KitRenderFrame *f,SSGeometryFrame *s,int w,int h,double x,double y,const char *text,bool browser){
 float width=w-(float)x-30,height=26;
 if(!browser){
  if(x>=w-345){width=w-45-(float)x;height=24;}
  else if(y==22)width=w-220-(float)x;
  else if(y>=h-294){width=w-425-(float)x;height=26;}
 }
 if(!browser&&x<100&&y==h-57){
  /* Keep complete normal status sentences visible in a two-line footer. */
  size_t n=strlen(text),split=n/2;while(split<n&&text[split]!=' ')split++;
  if(split<n&&split<SS_TEXT_BYTES){char first[SS_TEXT_BYTES];memcpy(first,text,split);first[split]=0;
   return ss_ui_label(ctx,f,s,(KitRenderRect){x,h-66,width,24},first,false)&&ss_ui_label(ctx,f,s,(KitRenderRect){x,h-40,width,24},text+split+1,true);
  }
 }
 return ss_ui_label(ctx,f,s,(KitRenderRect){x,y,width,height},text,false);
}
