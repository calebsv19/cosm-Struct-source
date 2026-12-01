"""Confined reads, exclusive fsynced file publication and request ownership."""
import os
import stat
import sys
import tempfile
from pathlib import Path
from .contracts import Refusal,require,decode,encode,MAX_INPUT,MAX_RESULT

class Workspace:
 def __init__(self,root):
  self.root=Path(root).resolve(strict=True);require(self.root.is_dir(),'Workspace must exist')
 def path(self,value):
  require(isinstance(value,str) and value and '\\' not in value and not value.startswith('/'),'Use a workspace-relative path')
  parts=value.split('/');require(all(p not in ('','.','..') for p in parts),'Unsafe relative path')
  path=self.root
  for part in parts:
   path=path/part;require(not path.is_symlink(),'Symlink is not an admitted artifact path')
  return path
 def read(self,value,limit=MAX_INPUT):
  path=self.path(value)
  try:
   fd=os.open(path,os.O_RDONLY|os.O_NOFOLLOW|os.O_NONBLOCK)
   with os.fdopen(fd,'rb') as f:
    require(stat.S_ISREG(os.fstat(f.fileno()).st_mode),'Artifact must be a regular file');data=f.read(limit+1)
   require(0<len(data)<=limit,'Artifact exceeds byte bound','capacity');return data
  except FileNotFoundError as e:raise Refusal('not_found','Artifact does not exist') from e
 def directory(self,value):
  path=self.path(value);path.mkdir(parents=True,exist_ok=True);return path
 def publish(self,value,data):
  require(isinstance(data,bytes) and len(data)<=MAX_RESULT,'Publication exceeds byte bound','capacity')
  path=self.path(value);require(path.parent.is_dir(),'Publication parent does not exist')
  fd,tmp=tempfile.mkstemp(prefix='.publish-',dir=path.parent)
  try:
   with os.fdopen(fd,'wb') as f:f.write(data);f.flush();os.fsync(f.fileno())
   try:os.link(tmp,path,follow_symlinks=False)
   except FileExistsError as e:raise Refusal('conflict','Artifact already exists') from e
  except BaseException:
   os.unlink(tmp)
   raise
  try:
   os.unlink(tmp)
  except OSError as error:
   raise Refusal('published_unconfirmed',
                 f'Artifact published at {value}; staging cleanup failed before directory sync',value) from error
  try:
   self.sync(path.parent)
  except OSError as error:
   raise Refusal('published_unconfirmed',
                 f'Artifact published at {value}; directory sync failed, read back before retrying',value) from error
 def ensure(self,value,data):
  try:self.publish(value,data)
  except Refusal as e:
   if e.status!='conflict':raise
   require(self.read(value,MAX_RESULT)==data,'Existing artifact differs from request','conflict')
   try:self.sync(self.path(value).parent)
   except OSError as error:
    raise Refusal('published_unconfirmed',f'Existing artifact at {value}; directory sync failed',value) from error
 def finish_lock(self,lock,seal):
  # A cleanup failure must not mask the original publication outcome.
  pending=sys.exc_info()[1]
  try:
   os.unlink(lock)
   self.sync(lock.parent)
  except OSError as error:
   if pending is not None:
    if hasattr(pending,'add_note'):pending.add_note(f'Inspect worker lock {lock}: {error}')
   elif self.path(seal).is_file():
    raise Refusal('published_unconfirmed',f'Seal visible at {seal}; inspect worker lock cleanup',seal) from error
   else:raise
 @staticmethod
 def sync(path):
  fd=os.open(path,os.O_RDONLY|os.O_DIRECTORY)
  try:os.fsync(fd)
  finally:os.close(fd)
