// SPDX-License-Identifier: BSD-2-Clause-Patent
// Per-caller IOSurface resolution via BaldurIosurfaceResolve() (19 verified PAC-signed KPIs;
// zero direct assembly kext symbol imports). Enforces strict IOSurfaceRoot::lookupSurface(id, task)
// per-caller task isolation so a user client can only access surfaces owned by its own task.
#pragma once
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
#include "BaldurIosurfaceResolver.h"
#include "BaldurVideoVTContract.h"

namespace baldurvideo {
namespace vtsurface {

constexpr uint32_t kLockWrite = 0;
constexpr uint32_t kLockReadOnly = 1; // kIOSurfaceLockReadOnly

// Held from resolve() to release(); layout's plane offsets count from `offset` in the surface's own memory.
struct Caller {
  const BaldurIosurfaceApi *api = nullptr;
  OSObject *surface = nullptr;
  IOMemoryDescriptor *memory = nullptr;
  uint64_t offset = 0;
  vtcontract::Surface layout;
  uint32_t lockOptions = 0;
  bool locked = false;
};

inline bool lock(Caller &c, uint32_t options)
{
  if (!c.surface || !c.api || !c.api->videoReady || c.locked) return false;
  if (c.api->deviceLockSurface(c.surface, options) != kIOReturnSuccess) return false;
  c.lockOptions = options;
  c.locked = true;
  return true;
}

inline void unlock(Caller &c)
{
  if (!c.locked || !c.api || !c.api->videoReady || !c.surface) return;
  c.api->deviceUnlockSurface(c.surface, c.lockOptions);
  c.locked = false;
}

inline void release(Caller &c)
{
  unlock(c);
  OSSafeReleaseNULL(c.surface);
  c = Caller();
}

#ifdef KERNEL
// Single strong definition in BaldurVideoVTHost.cpp (avoids duplicate weak inline statics).
extern "C" IOService **baldur_video_surface_root_slot(void);
inline IOService **surfaceRootSlot() { return baldur_video_surface_root_slot(); }
#else
inline IOService **surfaceRootSlot()
{
  static IOService *sRoot = nullptr;
  return &sRoot;
}
#endif

// Cache the boot-time IOSurfaceRoot service to avoid an IORegistry dictionary
// allocation and tree walk on every decode frame.
inline IOService *cachedSurfaceRoot()
{
  IOService **slot = surfaceRootSlot();
  IOService *root = __atomic_load_n(slot, __ATOMIC_ACQUIRE);
  if (root) return root;
  OSDictionary *matching = IOService::nameMatching("IOSurfaceRoot");
  IOService *found = matching ? IOService::copyMatchingService(matching) : nullptr;
  OSSafeReleaseNULL(matching);
  if (!found) return nullptr;
  if (!found->metaCast("IOSurfaceRoot")) {
    found->release();
    return nullptr;
  }
  IOService *expected = nullptr;
  if (!__atomic_compare_exchange_n(slot, &expected, found, false, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE)) {
    found->release();
    return expected;
  }
  return found;
}

inline void releaseSurfaceRoot()
{
  IOService *old = __atomic_exchange_n(surfaceRootSlot(), nullptr, __ATOMIC_ACQ_REL);
  OSSafeReleaseNULL(old);
}

// False with nothing held when IOSurface refuses the task or the allocation lies outside its memory.
inline bool resolve(task_t task, uint32_t id, Caller &c)
{
  c = Caller();
  if (!task || !id) return false;
  const BaldurIosurfaceApi *api = BaldurIosurfaceResolve();
  if (!api || !api->videoReady) return false;
  IOService *root = cachedSurfaceRoot();
  OSObject *surface = root ? api->lookupSurface(root, id, task) : nullptr;
  if (!surface) return false;
  c.api = api;
  c.surface = surface;
  c.memory = api->getMemoryDescriptor(surface);
  c.offset = api->getAllocOffset(surface);
  vtcontract::Surface &v = c.layout;
  v.id = id;
  v.size = api->getAllocSize(surface);
  v.format = api->getPixelFormat(surface);
  v.planes = api->getPlaneCount(surface);
  for (uint32_t p = 0; p < 2 && p < v.planes; ++p) {
    v.plane[p] = {
      api->getPlaneWidth(surface, p),
      api->getPlaneHeight(surface, p),
      api->getPlaneOffset(surface, p),
      api->getPlaneBytesPerRow(surface, p),
      api->getCompressionTypeOfPlane(surface, p),
    };
  }
  if (c.memory && c.offset <= c.memory->getLength() && v.size <= c.memory->getLength() - c.offset) return true;
  release(c);
  return false;
}

} // namespace vtsurface
} // namespace baldurvideo
