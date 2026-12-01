#import <Cocoa/Cocoa.h>
#include "reader_bridge.h"
#include <SDL2/SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>
#include <string.h>
static bool load(SSInspection *s,NSArray *args){
 @autoreleasepool {
  const char *runtime_tmp=getenv("TMPDIR");
  NSString *temporaryRoot=runtime_tmp&&*runtime_tmp?@(runtime_tmp):NSTemporaryDirectory();
  NSString *temp=[temporaryRoot stringByAppendingPathComponent:[[NSUUID UUID] UUIDString]];
  int output_fd=open(temp.fileSystemRepresentation,O_CREAT|O_EXCL|O_WRONLY|O_CLOEXEC,0600);
  if(output_fd<0){snprintf(s->error,sizeof(s->error),"Reader capture file unavailable");return false;}
  NSFileHandle *file=[[NSFileHandle alloc] initWithFileDescriptor:output_fd closeOnDealloc:YES];NSTask *task=[[NSTask alloc] init];
  task.executableURL=[NSURL fileURLWithPath:@"/usr/bin/env"];task.arguments=args;task.standardOutput=file;task.standardError=[NSFileHandle fileHandleWithNullDevice];
  NSError *error=nil;BOOL launched=[task launchAndReturnError:&error];NSDate *deadline=[NSDate dateWithTimeIntervalSinceNow:15];
  while(launched && task.running && deadline.timeIntervalSinceNow>0)[NSThread sleepForTimeInterval:.01];
  if(launched && task.running){[task terminate];[task waitUntilExit];}
  [file closeFile];NSDictionary *attributes=[[NSFileManager defaultManager] attributesOfItemAtPath:temp error:nil];BOOL sizeOK=[attributes fileSize]<=32u*1024u*1024u;
  NSData *data=sizeOK?[NSData dataWithContentsOfFile:temp]:nil;BOOL ok=launched && task.terminationStatus==0 && data && ss_inspection_replace(s,data.bytes,data.length);
  [[NSFileManager defaultManager] removeItemAtPath:temp error:nil];
  if(!ok)snprintf(s->error,sizeof(s->error),"Reader refused saved case; previous snapshot retained");
  return ok;
 }
}
bool ss_reader_load(SSInspection *s,const char *reader,const char *workspace,const char *request,const char *case_id){return load(s,@[@"python3",@"-B",@(reader),@"--workspace",@(workspace),@"--request-id",@(request),@"--case-id",@(case_id),@"--inspection-bundle"]);}
bool ss_reader_model(SSInspection *s,const char *reader,const char *workspace,const char *path,const char *binary){return load(s,@[@"python3",@"-B",@(reader),@"--workspace",@(workspace),@"--model-path",@(path),@"--native",@(binary)]);}
void ss_discard_modal_input(void) {
 // Cocoa's nested loop can leave dialog input in the SDL queue.
 SDL_FlushEvents(SDL_KEYDOWN, SDL_TEXTINPUT);
 SDL_FlushEvents(SDL_MOUSEMOTION, SDL_MOUSEWHEEL);
}
const char *ss_pick_document(const char *title) {
 @autoreleasepool {
  NSOpenPanel *panel = [NSOpenPanel openPanel];
  panel.title = @(title);
  panel.canChooseDirectories = NO;
  panel.allowsMultipleSelection = NO;
  NSModalResponse response = [panel runModal];

  ss_discard_modal_input();
  if (response != NSModalResponseOK) return NULL;

  static char path[4096];
  const char *selected = panel.URL.path.UTF8String;
  if (!selected || strlen(selected) >= sizeof(path)) return NULL;
  snprintf(path, sizeof(path), "%s", selected);
  return path;
 }
}
const char *ss_pick_workspace_manifest(void) {
 return ss_pick_document("Open a structural model, study request, or frozen run manifest.json");
}
