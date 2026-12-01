#import <Cocoa/Cocoa.h>
#include "../beam_lab/lab.h"
#include "../softening_beam/lab.h"
#include "lab.h"
#include "../plastic_frame/lab.h"
void ss_scene_dialog(SSLab *lab,bool save){
 if(save){if(lab->softening_beam_mode&&lab->softening_beam){NSSavePanel *p=NSSavePanel.savePanel;p.nameFieldStringValue=@"softening-beam-setup.json";p.title=@"Save setup copy (reopening starts virgin history)";if([p runModal]==NSModalResponseOK)ss_sb_save(lab->softening_beam,p.URL.path.UTF8String);return;}if(lab->plastic_frame_mode&&lab->plastic_frame){NSSavePanel *p=NSSavePanel.savePanel;p.nameFieldStringValue=@"plastic-frame-setup.json";p.title=@"Save frame setup copy (reopening starts virgin history)";if([p runModal]==NSModalResponseOK)ss_pf_save(lab->plastic_frame,p.URL.path.UTF8String);return;}if(!lab->scene_mode&&lab->material_document){NSSavePanel *p=NSSavePanel.savePanel;p.nameFieldStringValue=@"material-beam-setup.json";p.title=@"Save setup copy (reopening starts virgin history)";if([p runModal]==NSModalResponseOK)ss_lab_material_save(lab,p.URL.path.UTF8String);return;}if(!lab->scene_mode||!lab->scene)return;NSSavePanel *p=NSSavePanel.savePanel;p.nameFieldStringValue=lab->scene->requested_scene.surface?@"cabinet-base-copy.json":@"bridge-experiment-copy.json";p.title=@"Save experiment copy (choose a new filename)";if([p runModal]==NSModalResponseOK)ss_scene_lab_save(lab->scene,p.URL.path.UTF8String);}
 else{NSOpenPanel *p=NSOpenPanel.openPanel;p.canChooseDirectories=NO;p.allowsMultipleSelection=NO;p.title=@"Open structural experiment JSON";if([p runModal]==NSModalResponseOK)ss_lab_scene_open(lab,p.URL.path.UTF8String);}
}
