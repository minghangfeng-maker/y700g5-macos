"""Host fault injection through production BootSwitch, NativeUfs and PRD paths."""
from pathlib import Path
import subprocess
import tempfile

ufs = Path(__file__).resolve().parents[1]
boot = (ufs.parent / 'BaldurMacos27Services/power/BaldurBootSwitch.c').read_text()
native = (ufs / 'NativeUfs.cpp').read_text()
commands = (ufs / 'RootCommands.h').read_text()


def function(source, signature):
    start = source.index(signature)
    return source[start:source.index('\n}', start)+2] + '\n'


source = r'''
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <cstdlib>
#include <sys/types.h>
#include "BaldurEspWindow.h"
using IOReturn=int;
enum { kIOReturnSuccess, kIOReturnBadArgument, kIOReturnNotPermitted,
       kIOReturnTimeout, kIOReturnIOError, kDataMax=131072, kXferMax=1048576,
       kMaxPrds=64, kPrdMax=262144 };
struct UfsPrd { uint64_t addr,bytes; };
struct UfsSlot { unsigned bit; uint8_t *data; };
struct { bool ready=true, poisoned=false; } gHost;
struct { uint64_t lba; } gRootDiagnostic;
unsigned gOutstanding=2, gDirectCommands, gStagedCommands;
bool gZeroCopy=true, gEspOpen=true, gEspRoOpen=true;
uint64_t gEspFirst=100,gEspBlocks=65536,gEspRoFirst=100,gEspRoBlocks=65536;
uint8_t stage[kDataMax];
int calls, failAt, failure, moves, frees, syncs, locked;
bool fallback;
uintptr_t owned;
uintptr_t hostDmaAddress(const void *p){return uintptr_t(p);}
UfsSlot hostSlotTake(bool *p){*p=true;return {1,stage};}
void hostSlotGive(UfsSlot,bool){}
bool hostRetryable(int,unsigned,unsigned){return false;}
int hostScsiDir(UfsSlot slot,int,uint8_t *cdb,int,int dir,unsigned bytes,int,
                unsigned*,UfsPrd*,unsigned n,const void *buf){
  assert(gHost.ready && !(gOutstanding & slot.bit));
  assert(dir==2 || (cdb[0]==0x2a && cdb[1]==8));
  assert(bool(n)==bool(buf));
  if(buf && bytes==kXferMax) assert(n==4);
  gOutstanding |= slot.bit;
  if(++calls==failAt && failure){
    owned=uintptr_t(buf); gHost.ready=false; gHost.poisoned=true;
    return failure;
  }
  gOutstanding &= ~slot.bit;
  return calls==failAt ? kIOReturnIOError : 0;
}
'''
for name in ('static unsigned hostBuildPrds', 'static IOReturn hostRead4k',
             'static IOReturn hostWrite4kLun0Esp'):
    source += function(commands, name)
source += function(native, 'static constexpr int kBootDmaPending')
source += function(native, 'static int bootWindowRead')
for name in ('read', 'write'):
    source += function(native, 'extern "C" int baldur_ufs_esp_'+name)
source += r'''
#define __unused
#define minor(d) (d)
#define FWRITE 2
#define DKIOCSYNCHRONIZECACHE 1
#define LCK_GRP_DECLARE(name,...) int name
#define LCK_MTX_DECLARE(name,...) int name
#define lck_mtx_lock(x) assert(++locked==1)
#define lck_mtx_unlock(x) assert(--locked==0)
#define kauth_cred_getuid(x) 0
#define PAGE_SHIFT 14
#define kmem_alloc_contig(map,out,size,...) allocate(out,size)
#define KERN_SUCCESS 0
#define kmem_free(map,p,size) release(p)
using vm_size_t=size_t;
using vm_offset_t=uintptr_t;
using ppnum_t=unsigned;
int allocate(uintptr_t *out,size_t size){
  assert(!locked);
  if(fallback) return 1;
  *out=uintptr_t(aligned_alloc(16384,size)); assert(*out); return 0;
}
void release(uintptr_t p){
  assert(!locked && !(owned>=p && owned<p+kXferMax)); ++frees; free((void*)p);
}
struct uio { off_t off,resid; };
#define uio_offset(u) ((u)->off)
#define uio_resid(u) ((u)->resid)
int uiomove(char*,int n,uio *u){
  assert(locked && !(gOutstanding&1)); moves++; u->off+=n; u->resid-=n; return 0;
}
int baldur_ufs_esp_init(int,uint64_t*f,uint64_t*b){*f=100;*b=65536;return 0;}
void baldur_ufs_esp_close(){gEspOpen=gEspRoOpen=false;}
int baldur_ufs_esp_sync(){syncs++;return 0;}
#define baldur_ufs_boota_init baldur_ufs_esp_init
#define baldur_ufs_boota_close baldur_ufs_esp_close
#define baldur_ufs_boota_sync baldur_ufs_esp_sync
#define baldur_ufs_boota_write baldur_ufs_esp_write
int baldur_ufs_bootb_init(uint64_t*f,uint64_t*b){return baldur_ufs_esp_init(0,f,b);}
int baldur_ufs_boota_read(uint64_t l,unsigned n,void*p){return bootWindowRead(4,l,n,p);}
#define baldur_ufs_bootb_read baldur_ufs_boota_read
'''
source += boot[boot.index('#define BOOTA_SECTOR_BYTES'):boot.index('static const struct cdevsw')]
source += r'''
int main(int argc,char **argv){
  assert(argc==6);
  g_esp_node=stage;
  int dev=atoi(argv[1]),write=atoi(argv[2]);
  fallback=atoi(argv[3])==1; gZeroCopy=atoi(argv[3])!=2; failAt=atoi(argv[4]); failure=atoi(argv[5]);
  assert(!boot_open(BOOTA_MINOR,FWRITE,0,nullptr));
  assert(!boot_open(BOOTB_MINOR,0,0,nullptr));
  assert(!boot_open(ESP_MINOR,FWRITE,0,nullptr));
  auto original=g_esp_buf_va;
  uio u{0,2*kXferMax};
  int rc=write ? boot_write(dev,&u,0) : boot_read(dev,&u,0);
  assert(rc==(failAt?EIO:0));
  assert(calls==(failAt?failAt:(fallback?19:(gZeroCopy?2:16))));
  if(failure){
    assert(moves==(gZeroCopy || dev!=ESP_MINOR ? failAt-1 : 0)+write);
    for(int m=0;m<3;m++){
      uio retry{0,4096};
      assert(boot_read(m,&retry,0)==EIO);
      if(m!=BOOTB_MINOR) assert(boot_write(m,&retry,0)==EIO);
      assert(boot_ioctl(m,1,nullptr,0,nullptr)==EIO);
      assert(boot_close(m,0,0,nullptr)==EIO);
      assert(boot_open(m,0,0,nullptr)==EIO);
    }
    bool retained=dev==ESP_MINOR && !fallback && gZeroCopy;
    assert(g_esp_buf_va==(retained?original:0) && frees==(!fallback && !retained));
    assert(!syncs && !locked);
    if(retained) free((void*)original); // simulated power off
  }else{
    assert(!boot_close(ESP_MINOR,0,0,nullptr));
    assert(!g_esp_buf_va && frees==!fallback && !locked);
    assert(syncs==(write && (!failAt || (gZeroCopy && failAt==2))));
  }
}
'''
with tempfile.TemporaryDirectory() as tmp:
    cpp = Path(tmp) / 'dma.cpp'
    exe = Path(tmp) / 'dma'
    cpp.write_text(source)
    subprocess.run(['g++', '-std=c++17', '-no-pie', '-fsanitize=address,undefined',
                    '-fno-sanitize-recover=all', '-I', ufs, cpp, '-o', exe], check=True)
    count = 0
    for dev, write in [(2, 0), (2, 1), (0, 0), (1, 0)]:
        for fallback in (0, 1, 2):
            for at, failure in [(1, 3), (1, 4), (2, 3), (2, 4)] + (
                    [(0, 0), (1, 0), (2, 0)] if dev == 2 else []):
                subprocess.run([exe, *map(str, (dev, write, fallback, at, failure))],
                               check=True, stdout=subprocess.DEVNULL)
                count += 1
    print(f'PASS {count} boot DMA lifecycle cases')
