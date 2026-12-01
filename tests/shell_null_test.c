#include "../src/ui/shell.h"
#include <assert.h>
#include <stdio.h>
int main(void){KitRenderContext ctx;assert(kit_render_context_init(&ctx,KIT_RENDER_BACKEND_NULL,CORE_THEME_PRESET_DARK_DEFAULT,CORE_FONT_PRESET_DAW_DEFAULT).code==CORE_OK);SSInspection s={0};assert(ss_shell_draw(&ctx,&s,1120,680));assert(ss_shell_draw(&ctx,&s,900,560));kit_render_context_shutdown(&ctx);puts("null shell: empty state and minimum layout command submission pass");return 0;}
