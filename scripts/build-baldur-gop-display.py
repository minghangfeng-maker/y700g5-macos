#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build the BALDUR macOS 27 GopFramebuffer display archive (pl21).

The macOS 27 (26C5035r) `IOMobileFramebufferLegacy` is a prelinked kext class, so
this board cannot bind it the way the iPadOS recipe does (fixed collection
addresses plus a slide): XnuPrelink re-lays Apple kext text in this fileset, and
none of the 483 vtable targets in the reviewed fixture sit at their fixture
address in our own `kernel.macho` (verified by scripts/check-gop-display-abi.py).
What is stable is the *shape*: 483 authenticated vtable slots, 272 of them
IOService's, their diversities, the 0x23a0 instance extent and the field offsets.

So the generated subclass owns all 211 legacy slots (25 real overrides, 186 guards),
declares every one of them under a name whose pointer-authentication discriminator
is the original slot's diversity, and at boot adopts the live original vtable entry
for every slot the backend does not own. No original code address, symbol or vtable
is referenced at build time; package/GopDisplayStart.cpp resolves the live metaclass
by name and derives the live vtable from it.

Boot-arg `baldur-gop=1` gates all of it: without it
`native_baldur_gop_display_start` returns before touching the registry, so
baldur-live-log keeps its console and nothing else changes.
"""
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tarfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from baldur_archive_util import (  # noqa: E402
    build_compile_cmd,
    coalesce_weak_for_fixup_chains,
    defer_constructor,
    pack_archive_and_invalidate,
    resolve_context,
    sha256_file,
)

FIXTURE = 'legacy-display-26C5035r.json'
DISPLAY_SOURCE = 'NativeLegacyDisplay.cpp'

# Four macOS-gated family slots (setNotifyTagMaskGated 318, supportedFrameInfo 320,
# factoryPortal 361, executeFactoryConfigurations 362) are rebound by XnuPrelink to a
# single native function, so their live entry carries that function's discriminator.
REBOUND_SLOTS = (318, 320, 361, 362)
# Base-slot methods this backend overrides. They are located in the compiled
# NativeLegacyDisplay vtable (a missing one fails the audit below) and exported
# as BALDUR_GOP_SLOT_<NAME>, because the runtime overlay must install them too:
# with only the 25 legacy methods copied, the live family entries stayed at
# these slots and nothing ever reached NativeLegacyDisplay::start().
IOSERVICE_SLOTS = ('start', 'stop', 'free', 'setPowerState', 'newUserClient', 'registerService')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def revision(path):
    top = Path(subprocess.check_output(
        ['git', '-C', str(path), 'rev-parse', '--show-toplevel'], text=True).strip()).resolve()
    if top != path.resolve():
        raise SystemExit(f'Initialize the pinned component before native build: {path}')
    return subprocess.check_output(['git', '-C', str(path), 'rev-parse', 'HEAD'], text=True).strip()


def helper(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def object_layout(data):
    """Sections and symbols of an arm64e relocatable object."""
    magic, _cpu, _subtype, kind, count = struct.unpack_from('<5I', data)
    if magic != 0xfeedfacf or kind != 1:
        raise SystemExit('not a relocatable 64-bit Mach-O object')
    sections, symbols, offset = [], [], 32
    for _ in range(count):
        command, size = struct.unpack_from('<II', data, offset)
        if command == 0x19:
            segment = data[offset + 8:offset + 24].rstrip(b'\0').decode()
            nsects = struct.unpack_from('<I', data, offset + 64)[0]
            for index in range(nsects):
                section = offset + 72 + index * 80
                name = data[section:section + 16].rstrip(b'\0').decode()
                sva, vsize, fileoff = struct.unpack_from('<QQI', data, section + 32)
                reloff, nreloc = struct.unpack_from('<2I', data, section + 56)
                sections.append({'segment': segment, 'name': name, 'va': sva, 'size': vsize,
                                 'fileoff': fileoff, 'reloff': reloff, 'nreloc': nreloc})
        elif command == 0x2:
            symoff, nsyms, stroff, _ = struct.unpack_from('<4I', data, offset + 8)
            for index in range(nsyms):
                entry = symoff + index * 16
                string, ntype, nsect, _desc, value = struct.unpack_from('<IBBHQ', data, entry)
                name = data[stroff + string:data.index(b'\0', stroff + string)].decode()
                symbols.append({'name': name, 'type': ntype, 'section': nsect, 'value': value})
        offset += size
    return sections, symbols


def object_vtable(data, sections, symbols, vtable_symbol, count):
    """[(target symbol, discriminator)] of the first count entries of the named vtable."""
    va = next(symbol['value'] for symbol in symbols if symbol['name'] == vtable_symbol)
    section = next(s for s in sections if s['va'] <= va < s['va'] + s['size'])
    entries = {}
    for index in range(section['nreloc']):
        offset, bits = struct.unpack_from('<2I', data, section['reloff'] + index * 8)
        if bits >> 28 == 11 and (bits >> 25) & 3 == 3 and (bits >> 27) & 1:
            word = struct.unpack_from('<Q', data, section['fileoff'] + offset)[0]
            entries[section['va'] + offset] = (symbols[bits & 0xffffff]['name'], (word >> 32) & 0xffff)
    return [entries.get(va + 16 + i * 8) for i in range(count)]


def demangled_label(symbol, class_name='NativeLegacyDisplay'):
    """Method label of `_ZN[K]<len><class_name>...` or None for another symbol."""
    marker = f'{len(class_name)}{class_name}'
    for prefix in (f'__ZN{marker}', f'__ZNK{marker}'):
        if symbol.startswith(prefix):
            rest = symbol[len(prefix):]
            break
    else:
        return None
    digits = ''
    for character in rest:
        if not character.isdigit():
            break
        digits += character
    if not digits:
        return None
    length = int(digits)
    return rest[len(digits):len(digits) + length]


def generate_traits(path, abi, owned_slots, ext_owned_slots, ioservice_slots):
    offsets = (('SURFACE_DESCRIPTOR', 0x30, 8), ('SURFACE_WIDTH', 0x58, 8),
               ('SURFACE_HEIGHT', 0x60, 8), ('SURFACE_STRIDE', 0x68, 8),
               ('SURFACE_FORMAT', 0x80, 4), ('SURFACE_PLANES', 0x98, 4))
    lines = [
        '// SPDX-License-Identifier: BSD-2-Clause-Patent',
        f'// Generated from {FIXTURE} by scripts/build-baldur-gop-display.py. Do not edit.',
        '#pragma once',
        f'#define BALDUR_GOP_INSTANCE_SIZE 0x{int(abi["instance_size"], 16):x}u',
        f'#define BALDUR_GOP_BASE_SLOTS {abi["base_slots"]}u',
        f'#define BALDUR_GOP_SLOT_COUNT {len(abi["slots"])}u',
        f'#define BALDUR_GOP_METACLASS_VA 0x{int(abi["bindings"]["__ZN25IOMobileFramebufferLegacy10gMetaClassE"], 16):x}ull',
        f'#define BALDUR_GOP_VTABLE_VA 0x{int(abi["vtable"], 16):x}ull',
    ]
    for name, value, width in offsets:
        lines.append(f'#define BALDUR_GOP_{name} 0x{value:x}u')
        lines.append(f'#define BALDUR_GOP_{name}_WIDTH {width}u')
    for name, slot in sorted(ioservice_slots.items()):
        lines.append(f'#define BALDUR_GOP_SLOT_{name.upper()} {slot}u')
    lines += [
        f'#define BALDUR_GOP_OWNED_COUNT {len(owned_slots)}u',
        f'#define BALDUR_EXT_OWNED_COUNT {len(ext_owned_slots)}u',
        'extern "C" const unsigned baldur_gop_owned_slots[BALDUR_GOP_OWNED_COUNT];',
        'extern "C" const unsigned baldur_ext_owned_slots[BALDUR_EXT_OWNED_COUNT];',
        'extern "C" const unsigned short baldur_gop_slot_diversity[BALDUR_GOP_SLOT_COUNT];',
        '',
    ]
    path.write_text('\n'.join(lines))

    source = [
        '// SPDX-License-Identifier: BSD-2-Clause-Patent',
        f'// Generated from {FIXTURE} by scripts/build-baldur-gop-display.py. Do not edit.',
        '#include "GopDisplayTraits.h"',
        f'extern "C" const unsigned baldur_gop_owned_slots[{len(owned_slots)}] = {{',
        '    ' + ', '.join(str(slot) for slot in owned_slots),
        '};',
        f'extern "C" const unsigned baldur_ext_owned_slots[{len(ext_owned_slots)}] = {{',
        '    ' + ', '.join(str(slot) for slot in ext_owned_slots),
        '};',
        f'extern "C" const unsigned short baldur_gop_slot_diversity[{len(abi["slots"])}] = {{',
    ]
    values = [int(diversity, 16) for _, diversity in abi['slots']]
    for start in range(0, len(values), 16):
        source.append('    ' + ', '.join(f'0x{value:04x}' for value in values[start:start + 16]) + ',')
    source += ['};', '']
    (path.parent / 'GopDisplayTraits.cpp').write_text('\n'.join(source))


EXT_EXTRA_METHODS = {
    'getBlock': (333, 'IOReturn getBlock(void *,uint32_t,uint32_t,const uint64_t *,uint32_t,void *,uint32_t)', 'getBlock_136803'),
    'protectionBits': (367, 'uint64_t protectionBits()', 'opaque367_159458'),
    'finfoSupportIOSharedQueue': (461, 'bool finfoSupportIOSharedQueue()', 'opaque461_202156'),
}
EXT_UNOWNED_METHODS = {'completeCurrentSwap', 'create_default_fb_surface', 'clear_up_swap_queue_gated'}
EXT_IOSERVICE_SLOTS = ('probe', 'start', 'stop', 'free', 'setPowerState', 'newUserClient', 'registerService')


def generate_ext_abi_header(path, abi):
    """Pure-virtual IOMobileFramebufferLegacy ABI header for BaldurExtDisplay (WujiExtDisplay)."""
    display, request, notify = abi['display'], abi['request'], abi['notify']
    first, count = abi['base_slots'], len(abi['slots'])
    methods = dict(abi['methods'])
    prototypes = dict(abi['prototypes'])
    names = {k: v[0] for k, v in abi['names'].items()}
    for mname, (slot, proto, pac_name) in EXT_EXTRA_METHODS.items():
        methods[mname] = slot
        prototypes[mname] = proto
        names[mname] = pac_name
        names.pop(f'opaque{slot}', None)
    by_slot = {slot: name for name, slot in methods.items()}
    # Slot 296 is declared as opaque296 (overridden by extDisplayArea), not a guard leaf.
    ext_leaf_slots = [slot for slot in range(first, count) if slot not in by_slot and slot != 296]
    renames = sorted((methods[base] if base in methods else int(base[len('opaque'):]), base, pac)
                     for base, pac in names.items())
    header = f'''// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-virtual 26C5035r IOMobileFramebufferLegacy ABI for BaldurExtDisplay.cpp.
#pragma once
#include <IOKit/IOService.h>
#include <libkern/libkern.h>
struct OriginalLegacySwapRequest;
struct OriginalLegacyStateRequest {{uint32_t skipRequested,requested,skipPowered,powered;uint8_t changed;uint8_t pad[11];}};
static constexpr unsigned kLegacyVsyncClients={display['vsync_clients']};
static constexpr unsigned kRequestRect0={request['rect0']},kRequestRect1={request['rect1']},kRequestMasks={request['masks']},kRequestOptions={request['options']},kRequestDims={request['dims']},kRequestSurfaces={request['surfaces']};
static constexpr unsigned kLegacyCurrentSwap={display['current']};
static constexpr unsigned kRequestDropReasons={request.get('drop_reasons', 0)},kRequestSwapInfoA={request.get('swap_info_a', 0)},kRequestSwapInfoB={request.get('swap_info_b', 0)},kRequestSwapID=1140;
static constexpr unsigned kLegacySwapInfoTime={display.get('swap_info_time', 0)},kLegacySwapInfoHeld={display.get('swap_info_held', 0)},kLegacyLastSwapID=8632,kLegacyWidth={display['width']},kLegacyHeight={display['height']};
static constexpr unsigned kNotifyAsyncReference={notify.get('async_reference', 0)},kNotifyMask={notify.get('mask', 0)},kNotifyLastTime={notify.get('last_time', 0)};
static constexpr unsigned kLegacyDefaultSurface={display['default_surface']};
#define NATIVE_LEGACY_MACOS 1
#define BALDUR_EXT_LEAVES(LEAF) {' '.join(f'LEAF({slot})' for slot in ext_leaf_slots)}
extern "C" OSObject *native_legacy_default_surface_create(OSObject *,uint32_t,uint32_t);
extern "C" void native_baldur_ext_adopt(void *);
extern "C" IOService *native_legacy_parent_probe(void *,IOService *,SInt32 *);
extern "C" IOReturn native_legacy_parent_display_area(void *,float *);
extern "C" void native_legacy_parent_free(void *);
extern "C" bool native_legacy_parent_start(void *,IOService *);
extern "C" void native_legacy_parent_stop(void *,IOService *);
extern "C" IOReturn native_legacy_parent_set_power_state(void *,unsigned long,IOService *);
extern "C" IOReturn native_legacy_parent_new_user_client(void *,task_t,void *,UInt32,IOUserClient **);
extern "C" bool native_legacy_parent_refresh_attributes(void *,uint64_t *,bool);
extern "C" void native_legacy_parent_complete_current_swap(void *);
extern "C" int native_legacy_parent_apply_state_request(void *,OriginalLegacyStateRequest *,bool);
extern "C" void native_legacy_parent_create_default_surface(void *);
extern "C" void native_legacy_parent_clear_swap_queue(void *);
'''
    for _, base, pac in renames:
        header += f'#define {base} {pac}\n'
    header += f'''class IOMobileFramebufferLegacy : public IOService {{
protected:
 IOMobileFramebufferLegacy(const OSMetaClass *meta) : IOService(meta) {{}}
 ~IOMobileFramebufferLegacy() override = default;
public:
 unsigned char originalPrivate[{int(abi['instance_size'], 16)}-sizeof(IOService)];
 bool installDefaultSurface(uint32_t width,uint32_t height) {{
  auto self=reinterpret_cast<unsigned char *>(this);
  OSObject *root=nullptr,*surface=nullptr;
  memcpy(&surface,self+kLegacyDefaultSurface,sizeof(surface));
  if(surface)return true;
  memcpy(&root,self+{display['surface_root']},sizeof(root));
  if(!root)return false;
  surface=native_legacy_default_surface_create(root,width,height);
  if(!surface)return false;
  memcpy(self+kLegacyDefaultSurface,&surface,sizeof(surface));
  return true;
 }}
 const OriginalLegacySwapRequest *pendingSwapRequest() const {{
  const OriginalLegacySwapRequest *request=nullptr;
  memcpy(&request,reinterpret_cast<const unsigned char *>(this)+{display['head']},sizeof(request));return request;
 }}
 const OriginalLegacySwapRequest *queuedAfter(const OriginalLegacySwapRequest *request) const {{
  const OriginalLegacySwapRequest *next=nullptr;
  if(request)memcpy(&next,reinterpret_cast<const unsigned char *>(request)+{request['next']},sizeof(next));
  return next;
 }}
 bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *request) {{
  auto self=reinterpret_cast<unsigned char *>(this);
  auto bytes=reinterpret_cast<const unsigned char *>(request);
  const void *current=nullptr,*head=nullptr,*tail=nullptr,*next=nullptr,*previous=nullptr;
  memcpy(&current,self+{display['current']},8);memcpy(&head,self+{display['head']},8);memcpy(&tail,self+{display['tail']},8);
  if(!request || current || head!=request)return false;
  memcpy(&next,bytes+{request['next']},8);memcpy(&previous,bytes+{request['prev']},8);
  if(previous!=self+{display['head']})return false;
  if(next) {{
   const void *link=self+{display['head']};
   memcpy(const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(next))+{request['prev']},&link,8);
  }} else if(tail!=bytes+{request['next']})return false;
  memcpy(self+{display['current']},&request,8);
  if(next) {{memcpy(self+{display['head']},&next,8);}}
  else {{const void *empty=nullptr,*emptyTail=self+{display['head']};memcpy(self+{display['head']},&empty,8);memcpy(self+{display['tail']},&emptyTail,8);}}
  return true;
 }}
'''
    for slot in range(first, count):
        if slot in by_slot:
            prototype = prototypes[by_slot[slot]].replace('=0', '').strip()
            header += f' virtual {prototype}=0;\n'
        elif slot == 296:
            header += ' virtual void opaque296()=0;\n'
        else:
            header += f' virtual __attribute__((noreturn)) void opaque{slot}()=0;\n'
    header += f'}};\nstatic_assert(sizeof(IOMobileFramebufferLegacy)=={int(abi["instance_size"], 16)},"Actual original instance extent");\n'
    path.write_text(header)


def generate_abi_header(path, abi):
    display, request, notify = abi['display'], abi['request'], abi['notify']
    by_slot = {slot: name for name, slot in abi['methods'].items()}
    prototypes = abi['prototypes']
    first, count = abi['base_slots'], len(abi['slots'])
    leaf_slots = [slot for slot in range(first, count) if slot not in by_slot]
    if len(by_slot) + len(leaf_slots) != count - first:
        raise SystemExit('Fixture does not classify every legacy slot')
    renames = []
    for base in abi['names']:
        if base in abi['methods']:
            renames.append((abi['methods'][base], base))
        else:
            renames.append((int(base[len('opaque'):]), base))
    renames.sort()
    header = f'''// SPDX-License-Identifier: BSD-2-Clause-Patent
// Opaque ABI storage for the original macOS 27 (26C5035r) IOMobileFramebufferLegacy,
// generated from {FIXTURE}. Every original slot is declared under a name whose
// pointer-authentication discriminator is the original slot's diversity, and every
// slot is pure here: the owned subclass answers all {count - first} legacy slots itself, so no
// original vtable entry or method symbol can be inherited or linked by accident.
#pragma once
#include <IOKit/IOService.h>
#include <libkern/libkern.h>
struct OriginalLegacySwapRequest;
struct OriginalLegacyStateRequest {{uint32_t skipRequested,requested,skipPowered,powered;uint8_t changed;uint8_t pad[11];}};
static constexpr unsigned kLegacyVsyncClients={display['vsync_clients']};
static constexpr unsigned kRequestRect0={request['rect0']},kRequestRect1={request['rect1']},kRequestMasks={request['masks']},kRequestOptions={request['options']},kRequestDims={request['dims']},kRequestSurfaces={request['surfaces']};
static constexpr unsigned kLegacyCurrentSwap={display['current']};
static constexpr unsigned kRequestDropReasons={request.get('drop_reasons', 0)},kRequestSwapInfoA={request.get('swap_info_a', 0)},kRequestSwapInfoB={request.get('swap_info_b', 0)};
static constexpr unsigned kLegacySwapInfoTime={display.get('swap_info_time', 0)},kLegacySwapInfoHeld={display.get('swap_info_held', 0)};
static constexpr unsigned kNotifyAsyncReference={notify.get('async_reference', 0)},kNotifyMask={notify.get('mask', 0)},kNotifyLastTime={notify.get('last_time', 0)};
static constexpr unsigned kLegacyDefaultSurface={display['default_surface']};
#define NATIVE_LEGACY_MACOS 1
#define NATIVE_LEGACY_DYNAMIC_BINDING 1
#define NATIVE_LEGACY_CANCEL_SWAPS 0
#define NATIVE_LEGACY_CLEAR_SWAP_QUEUE 1
#define NATIVE_LEGACY_DEFAULT_SURFACE 0
#define NATIVE_LEGACY_LEAVES(LEAF) {' '.join(f'LEAF({slot})' for slot in leaf_slots)}
extern "C" void native_baldur_gop_adopt(void *);
extern "C" void native_legacy_parent_free(void *);
extern "C" bool native_legacy_parent_start(void *,IOService *);
extern "C" void native_legacy_parent_stop(void *,IOService *);
extern "C" IOReturn native_legacy_parent_set_power_state(void *,unsigned long,IOService *);
extern "C" IOReturn native_legacy_parent_new_user_client(void *,task_t,void *,UInt32,IOUserClient **);
extern "C" bool native_legacy_parent_refresh_attributes(void *,uint64_t *,bool);
extern "C" void native_legacy_parent_complete_current_swap(void *);
extern "C" void native_legacy_parent_display_dimensions(void *,uint32_t *,uint32_t *);
extern "C" int native_legacy_parent_apply_state_request(void *,OriginalLegacyStateRequest *,bool);
extern "C" void native_legacy_parent_create_default_surface(void *);
extern "C" void native_legacy_parent_clear_swap_queue(void *);
extern "C" void native_legacy_power_transition(bool);
'''
    for slot, base in renames:
        header += f'#define {base} {abi["names"][base][0]}\n'
    header += f'''class IOMobileFramebufferLegacy : public IOService {{
protected:
 IOMobileFramebufferLegacy(const OSMetaClass *meta) : IOService(meta) {{}}
 ~IOMobileFramebufferLegacy() override = default;
public:
 unsigned char originalPrivate[{int(abi['instance_size'], 16)}-sizeof(IOService)];
 void installBootDimensions(uint32_t width,uint32_t height) {{
  memcpy(reinterpret_cast<unsigned char *>(this)+{display['width']},&width,4);memcpy(reinterpret_cast<unsigned char *>(this)+{display['height']},&height,4);
 }}
 const OriginalLegacySwapRequest *pendingSwapRequest() const {{
  const OriginalLegacySwapRequest *request=nullptr;
  memcpy(&request,reinterpret_cast<const unsigned char *>(this)+{display['head']},sizeof(request));return request;
 }}
 const OriginalLegacySwapRequest *queuedAfter(const OriginalLegacySwapRequest *request) const {{
  const OriginalLegacySwapRequest *next=nullptr;
  if(request)memcpy(&next,reinterpret_cast<const unsigned char *>(request)+{request['next']},sizeof(next));
  return next;
 }}
 // Tail queue: head {display['head']}, tail pointer {display['tail']}, each request's next {request['next']} and previous link {request['prev']};
 // the head moves to the current-swap slot {display['current']} for the original completion body.
 bool activateOnlyPendingSwap(const OriginalLegacySwapRequest *request) {{
  auto self=reinterpret_cast<unsigned char *>(this);
  auto bytes=reinterpret_cast<const unsigned char *>(request);
  const void *current=nullptr,*head=nullptr,*tail=nullptr,*next=nullptr,*previous=nullptr;
  memcpy(&current,self+{display['current']},8);memcpy(&head,self+{display['head']},8);memcpy(&tail,self+{display['tail']},8);
  if(!request || current || head!=request)return false;
  memcpy(&next,bytes+{request['next']},8);memcpy(&previous,bytes+{request['prev']},8);
  if(previous!=self+{display['head']})return false;
  if(next) {{
   const void *link=self+{display['head']};
   memcpy(const_cast<unsigned char *>(reinterpret_cast<const unsigned char *>(next))+{request['prev']},&link,8);
  }} else if(tail!=bytes+{request['next']})return false;
  memcpy(self+{display['current']},&request,8);
  if(next) {{memcpy(self+{display['head']},&next,8);}}
  else {{const void *empty=nullptr,*emptyTail=self+{display['head']};memcpy(self+{display['head']},&empty,8);memcpy(self+{display['tail']},&emptyTail,8);}}
  return true;
 }}
'''
    for slot in range(first, count):
        if slot in by_slot:
            prototype = prototypes[by_slot[slot]].replace('=0', '').strip()
            header += f' virtual {prototype}=0;\n'
        else:
            header += f' virtual __attribute__((noreturn)) void opaque{slot}()=0;\n'
    header += f'}};\nstatic_assert(sizeof(IOMobileFramebufferLegacy)=={int(abi["instance_size"], 16)},"Actual original instance extent");\n'
    path.write_text(header)


def transform_display(source):
    text = source.read_text()
    request_include = '#include "NativeLegacyRequest.h"\n'
    if text.count(request_include) != 1:
        raise SystemExit('NativeLegacyDisplay.cpp request include changed')
    text = text.replace(request_include,
                        request_include + '#include "GopDisplayLayout.h"\n'
                        '#define BALDUR_DPU_VB_FSM_ONLY 1\n'
                        '#include "BaldurDpu.h"\n'
                        '#undef BALDUR_DPU_VB_FSM_ONLY\n', 1)
    macro = 'OSDefineMetaClassAndStructors(NativeLegacyDisplay,IOMobileFramebufferLegacy)'
    if text.count(macro) != 1:
        raise SystemExit('NativeLegacyDisplay.cpp metaclass macro changed')
    binding = '''// pl21: bind to the live macOS 27 IOMobileFramebufferLegacy metaclass that
// package/GopDisplayStart.cpp resolves by name; no original symbol, address or
// vtable is linked into this object.
NativeLegacyDisplay::MetaClass NativeLegacyDisplay::gMetaClass;
const OSMetaClass * const NativeLegacyDisplay::metaClass = &NativeLegacyDisplay::gMetaClass;
const OSMetaClass * const NativeLegacyDisplay::superClass = &IOService::gMetaClass;
NativeLegacyDisplay::NativeLegacyDisplay(const OSMetaClass *meta) : IOMobileFramebufferLegacy(meta) {}
NativeLegacyDisplay::~NativeLegacyDisplay() {}
const OSMetaClass *NativeLegacyDisplay::getMetaClass() const { return &gMetaClass; }
extern "C" const OSMetaClass *native_baldur_legacy_parent(void);
NativeLegacyDisplay::MetaClass::MetaClass()
    : OSMetaClass("NativeLegacyDisplay", native_baldur_legacy_parent(), sizeof(NativeLegacyDisplay)) {}
OSDefineBasicStructors(NativeLegacyDisplay, IOMobileFramebufferLegacy)
OSDefineOperatorMethods(NativeLegacyDisplay)'''
    text = text.replace(macro, binding, 1)

    allocate = 'IOService *native_legacy_display_allocate(void) {return new NativeLegacyDisplay;}'
    if text.count(allocate) != 1:
        raise SystemExit('NativeLegacyDisplay.cpp allocation entry changed')
    text = text.replace(
        allocate,
        'IOService *native_legacy_display_allocate(void) {NativeLegacyDisplay *display=new NativeLegacyDisplay;'
        'if(display)native_baldur_gop_adopt(display);return display;}', 1)

    # Remove NativeLegacyDisplay::setProperties override added in 9c23b508: it calls
    # IOMobileFramebufferLegacy::setProperties (unresolvable prelinked symbol on BALDUR)
    # and BALDUR handles backlight separately in BaldurBacklight. Leaving setProperties
    # un-overridden adopts the live original IOMobileFramebufferLegacy slot directly.
    set_props = (
        '    IOReturn setProperties(OSObject *properties) override {\n'
        '        if(OSDictionary *dict=OSDynamicCast(OSDictionary,properties)) {\n'
        '            if(OSNumber *lvl=OSDynamicCast(OSNumber,dict->getObject("IOMFBBrightnessLevel"))) {\n'
        '                const int32_t raw=static_cast<int32_t>(lvl->unsigned32BitValue());\n'
        '                setProperty("IOMFBBrightnessLevel",lvl);\n'
        '                if(&qcom_dsi_backlight_set_level)(void)qcom_dsi_backlight_set_level(raw);\n'
        '                else if(&sheng_backlight_set_level)(void)sheng_backlight_set_level(raw);\n'
        '                else if(&qcom_dsi_backlight_set_nits)(void)qcom_dsi_backlight_set_nits(raw);\n'
        '                if(dict->getCount()==1)return kIOReturnSuccess;\n'
        '            }\n'
        '        }\n'
        '        return IOMobileFramebufferLegacy::setProperties(properties);\n'
        '    }\n'
    )
    if text.count(set_props) != 1:
        raise SystemExit('NativeLegacyDisplay.cpp setProperties override anchor changed')
    text = text.replace(set_props, '', 1)

    # Qualified base calls are the only place the source names the original class;
    # route each to the live adopted slot instead of an unresolvable symbol.
    for pattern, replacement in (
            ('IOMobileFramebufferLegacy::free();', 'native_legacy_parent_free(this);'),
            ('IOMobileFramebufferLegacy::stop(provider);', 'native_legacy_parent_stop(this,provider);'),
            ('IOMobileFramebufferLegacy::start(provider)', 'native_legacy_parent_start(this,provider)'),
            ('IOMobileFramebufferLegacy::setPowerState(ordinal,device)',
             'native_legacy_parent_set_power_state(this,ordinal,device)'),
            ('IOMobileFramebufferLegacy::getRefreshAttributes(words,fixed)',
             'native_legacy_parent_refresh_attributes(this,words,fixed)'),
            ('IOMobileFramebufferLegacy::completeCurrentSwap();',
             'native_legacy_parent_complete_current_swap(this);'),
            ('IOMobileFramebufferLegacy::clear_up_swap_queue_gated();',
             'native_legacy_parent_clear_swap_queue(this);'),
            ('IOMobileFramebufferLegacy::newUserClient(task,security,type,client)',
             'native_legacy_parent_new_user_client(this,task,security,type,client)')):
        if pattern not in text:
            raise SystemExit(f'NativeLegacyDisplay.cpp lost the original call: {pattern}')
        text = text.replace(pattern, replacement)

    anchor = '#define LEAF(n)'
    if text.count(anchor) != 1:
        raise SystemExit('NativeLegacyDisplay.cpp leaf anchor changed')
    forwarders = ('    // pl21: base bodies this backend does not implement dispatch through the adopted live vtable.\n'
                  '    void getDisplayDimensions(uint32_t *width,uint32_t *height) override {native_legacy_parent_display_dimensions(this,width,height);}\n'
                  '    void completeCurrentSwap() override {native_legacy_parent_complete_current_swap(this);}\n'
                  '    int applyStateRequest(OriginalLegacyStateRequest *request,bool powered) override {\n'
                  '        const int rc=native_legacy_parent_apply_state_request(this,request,powered);\n'
                  '        if(rc==0 && request && !request->skipPowered){publishVblankPower(1u,!request->powered);native_legacy_power_transition(request->powered!=0);}\n'
                  '        return rc;\n'
                  '    }\n'
                  '    void create_default_fb_surface() override {native_legacy_parent_create_default_surface(this);}\n')
    text = text.replace(anchor, forwarders + anchor, 1)

    # pl43: IOMobileFramebufferLegacy::start() only runs IOService::start(); the
    # platform subclass that normally supplies the panel is the sole caller of
    # startHardware(). Nothing called it here, so bootMapping and primary stayed
    # unset and the offline PM gate rejected every start. Call it explicitly, and
    # make every silent early exit of the backend visible on the CDC log.
    patches = (
        # pl45: pl44 proved the crash is inside this function - the log stops
        # after native_baldur_gop_display_start() announced "start" and shows no
        # byte from startDisplay() itself. Each of the four sub-steps now
        # announces itself, so the next hardware run names the exact step
        # instead of ending at the caller. IOLog is used because this generated
        # translation unit already calls it (IOKit/IOLib.h); it reaches COM5
        # through the same kprintf -> _cnputc -> CDC tap path as the existing
        # GopDisplay lines.
        ('    bool startDisplay(IOService *provider) {\n'
         '        if(!native_legacy_parent_start(this,provider))return false;\n',
         '    bool startDisplay(IOService *provider) {\n'
         '        IOLog("BALDUR GopDisplay: startDisplay 1/4 before base start\\n");\n'
         '        if(!native_legacy_parent_start(this,provider)){IOLog("BALDUR GopDisplay: startDisplay 1/4 base start failed\\n");IOLog("BALDUR GopDisplay: base start failed\\n");return false;}\n'
         '        IOLog("BALDUR GopDisplay: startDisplay 2/4 after base start\\n");\n'
         '        // No caller in this port reached startHardware(): the platform subclass that\n'
         '        // owns the panel does that in Apple\'s stack and is absent here. Without it\n'
         '        // bootMapping and primary stay unset and the gate below rejects the start.\n'
         '        // Guard on bootMapping: now that NativeLegacyDisplay owns the start slot,\n'
         '        // the base start runs our overrides, and a second call here would map the\n'
         '        // same range twice and reset a display the base had already brought up.\n'
         '        IOLog("BALDUR GopDisplay: startDisplay 3/4 before startHardware\\n");\n'
         '        if(!bootMapping && !startHardware()){IOLog("BALDUR GopDisplay: startHardware failed\\n");return false;}\n'
         '        IOLog("BALDUR GopDisplay: startDisplay 4/4 after startHardware\\n");\n'
         '        IOLog("BALDUR GopDisplay: startHardware ok boot=%p primary=%u\\n",(void*)bootMapping,primary?1u:0u);\n'),
        ('        PE_Video video={};IOService *provider=getProvider();\n'
         '        if(!provider || PE_current_console(&video) || !video.v_baseAddr ||\n'
         '           !video.v_width || !video.v_height || video.v_depth!=32 || video.v_rotate ||\n'
         '           video.v_width>16384 || video.v_height>16384 || video.v_rowBytes<video.v_width*4 ||\n'
         '           video.v_rowBytes>UINT64_MAX/video.v_height)return false;\n'
         '        IOMemoryMap *mapping=provider->mapDeviceMemoryWithIndex(0,kIOMapInhibitCache);\n'
         '        if(!mapping)return false;\n',
         '        PE_Video video={};IOService *provider=getProvider();\n'
         '        if(!provider){IOLog("BALDUR GopDisplay: startHardware without provider\\n");return false;}\n'
         '        const int consoleErr=PE_current_console(&video);\n'
         '        if(consoleErr || !video.v_baseAddr || !video.v_width || !video.v_height ||\n'
         '           video.v_depth!=32 || video.v_rotate || video.v_width>16384 || video.v_height>16384 ||\n'
         '           video.v_rowBytes<video.v_width*4 || video.v_rowBytes>UINT64_MAX/video.v_height) {\n'
         '            IOLog("BALDUR GopDisplay: startHardware no usable console err=%d phys=%llx %ux%u depth=%u stride=%u rotate=%u\\n",\n'
         '                consoleErr,(unsigned long long)video.v_baseAddr,(unsigned)video.v_width,(unsigned)video.v_height,\n'
         '                (unsigned)video.v_depth,(unsigned)video.v_rowBytes,(unsigned)video.v_rotate);\n'
         '            return false;\n'
         '        }\n'
         '        IOMemoryMap *mapping=provider->mapDeviceMemoryWithIndex(0,kIOMapWriteCombineCache);\n'
         '        if(!mapping) {\n'
         '            IOLog("BALDUR GopDisplay: startHardware %s has no device memory at index 0\\n",\n'
         '                provider->getMetaClass()?provider->getMetaClass()->getClassName():"?");\n'
         '            return false;\n'
         '        }\n'),
        ('                OSSafeReleaseNULL(bootMapping);bootMapping=mapping;mapping=nullptr;primary=video.v_display==1;\n',
         '                IOLog("BALDUR GopDisplay: framebuffer mapped %ux%u stride=%u phys=%llx primary=%u\\n",\n'
         '                    width,height,(unsigned)video.v_rowBytes,(unsigned long long)mapping->getPhysicalAddress(),video.v_display==1?1u:0u);\n'
         '                OSSafeReleaseNULL(bootMapping);bootMapping=mapping;mapping=nullptr;primary=video.v_display==1;\n'),
        ('        if(enabled!=1 || phase!=4 || !provider || !bootMapping || !primary) {\n'
         '            native_legacy_pm_observed(1,kIOReturnNotReady,0);return failStart();\n',
         '        if(enabled!=1 || phase!=4 || !provider || !bootMapping || !primary) {\n'
         '            IOLog("BALDUR GopDisplay: pm gate enabled=%u phase=%u provider=%p boot=%p primary=%u\\n",\n'
         '                enabled,phase,(void*)provider,(void*)bootMapping,primary?1u:0u);\n'
         '            native_legacy_pm_observed(1,kIOReturnNotReady,0);return failStart();\n'),
        ('        PE_parse_boot_argn("offline-legacy-gop",&enabled,sizeof(enabled));\n'
         '        if(enabled!=1)return false;\n',
         '        PE_parse_boot_argn("offline-legacy-gop",&enabled,sizeof(enabled));\n'
         '        if(enabled!=1){IOLog("BALDUR GopDisplay: startHardware offline-legacy-gop=%u\\n",enabled);return false;}\n'),
        ('        bool valid=mapping->getVirtualAddress() && mapping->getPhysicalAddress()==video.v_baseAddr &&\n'
         '                   mapping->getLength()==video.v_rowBytes*video.v_height;\n',
         '        const IOPhysicalAddress mappedPhys=mapping->getPhysicalAddress();\n'
         '        const IOByteCount mappedBytes=mapping->getLength();\n'
         '        bool valid=mapping->getVirtualAddress() && mappedPhys==video.v_baseAddr &&\n'
         '                   mappedBytes==video.v_rowBytes*video.v_height;\n'
         '        if(!valid)IOLog("BALDUR GopDisplay: mapping does not match console va=%p phys=%llx/%llx bytes=%llu/%llu\\n",\n'
         '            (void*)mapping->getVirtualAddress(),(unsigned long long)mappedPhys,(unsigned long long)video.v_baseAddr,\n'
         '            (unsigned long long)mappedBytes,(unsigned long long)((uint64_t)video.v_rowBytes*video.v_height));\n'),
        ('            valid=width==video.v_width && height==video.v_height;\n',
         '            const uint32_t logW=native_legacy_logical_width((uint32_t)video.v_width,(uint32_t)video.v_height);\n'
         '            const uint32_t logH=native_legacy_logical_height((uint32_t)video.v_width,(uint32_t)video.v_height);\n'
         '            if(width!=logW || height!=logH){installBootDimensions(logW,logH);getDisplayDimensions(&width,&height);}\n'
         '            valid=width==logW && height==logH;\n'
         '            if(!valid)IOLog("BALDUR GopDisplay: dimensions %ux%u do not match logical %ux%u (console %ux%u)\\n",\n'
         '                (unsigned)width,(unsigned)height,(unsigned)logW,(unsigned)logH,(unsigned)video.v_width,(unsigned)video.v_height);\n'),
        # pl52: the six macOS IOMFB client entry points are the only way WindowServer gets
        # a mode onto this display. Each one now records its first call and answer, so a
        # pl53 boot names the exact call that was refused instead of only "no frames".
        ('extern "C" void native_legacy_frame_colors_observed(const uint32_t *colors,const uint64_t *counts,uint64_t other);\n',
         'extern "C" void native_legacy_frame_colors_observed(const uint32_t *colors,const uint64_t *counts,uint64_t other);\n'
         '// 1 setDigitalOutMode, 2 setDisplayDevice, 3 setGammaTable, 4 setColorRemapMode,\n'
         '// 5 getColorRemapMode, 6 swapSetColorMatrix; first call of each is logged once.\n'
         'extern "C" void native_legacy_mode_observed(unsigned,uint32_t,uint32_t,IOReturn);\n'),
        # pl52: IODisplay is OSDefineMetaClassAndAbstractStructors in 26C5035r
        # (__ZNK9IODisplay9MetaClass5allocEv = movz x0,#0; ret), so pl51's
        # allocClassWithName("IODisplay") could only answer null and the worker always
        # logged "not attached". IODisplayConnect is the concrete IOGraphics nub whose
        # metaclass alloc constructs a real instance; it derives from IODisplay, and no
        # Mac can allocate the bare base class either, so CoreDisplay must accept the
        # subclass. Each step is reported so a failure names itself.
        ('        OSObject *object=(loaded==kOSReturnSuccess || loaded==kOSKextReturnStartStopError)?OSMetaClass::allocClassWithName("IODisplay"):nullptr;\n'
         '        IOService *display=OSDynamicCast(IOService,object);\n'
         '        OSData *edid=OSDynamicCast(OSData,self->getProperty("NativeDisplayEDID"));\n'
         '        bool attached=false;\n'
         '        if(display && edid && display->init()) {\n',
         '        OSObject *object=(loaded==kOSReturnSuccess || loaded==kOSKextReturnStartStopError)?OSMetaClass::allocClassWithName("IODisplay"):nullptr;\n'
         '        const bool abstractBase=(object==nullptr);\n'
         '        if(!object && (loaded==kOSReturnSuccess || loaded==kOSKextReturnStartStopError))object=OSMetaClass::allocClassWithName("IODisplayConnect");\n'
         '        IOService *display=OSDynamicCast(IOService,object);\n'
         '        OSData *edid=OSDynamicCast(OSData,self->getProperty("NativeDisplayEDID"));\n'
         '        bool attached=false;bool inited=false;\n'
         '        if(display && edid && (inited=display->init())) {\n'),
        ('        IOLog("NativeLegacyDisplay: display object %s (kext %d)\\n",attached?"attached":"not attached",(int)loaded);\n',
         '        IOLog("NativeLegacyDisplay: display object %s (kext %d object %p display %p class %s abstract %d init %d attach %d edid %d)\\n",\n'
         '            attached?"attached":"not attached",(int)loaded,(void *)object,(void *)display,\n'
         '            display && display->getMetaClass()?display->getMetaClass()->getClassName():"none",\n'
         '            (int)abstractBase,(int)inited,(int)attached,(int)(edid!=nullptr));\n'),
        ('        IOReturn status=native_legacy_parent_set_power_state(this,ordinal,device);\n'
         '        if(status==kIOReturnSuccess) {\n'
         '            IOWorkLoop *loop=getWorkLoop();\n',
         '        IOReturn status=native_legacy_parent_set_power_state(this,ordinal,device);\n'
         '        if(status==kIOReturnSuccess) {\n'
         '            publishVblankPower(1u,ordinal==0);native_legacy_power_transition(ordinal!=0);\n'
         '            IOWorkLoop *loop=getWorkLoop();\n'),
        ('    IOReturn setDigitalOutMode(uint32_t colorID,uint32_t timingID) override {\n'
         '        if(colorID!=kDisplayColorID || timingID!=kDisplayTimingID)return kIOReturnBadArgument;\n'
         '        uint32_t width=0,height=0;getDisplayDimensions(&width,&height);\n'
         '        setProperty("DisplayWidth",width,32);setProperty("DisplayHeight",height,32);setProperty("DPTimingModeId",timingID,32);\n'
         '        return kIOReturnSuccess;\n'
         '    }\n',
         '    IOReturn setDigitalOutMode(uint32_t colorID,uint32_t timingID) override {\n'
         '        if(colorID!=kDisplayColorID || timingID!=kDisplayTimingID){native_legacy_mode_observed(1,colorID,timingID,kIOReturnBadArgument);return kIOReturnBadArgument;}\n'
         '        uint32_t width=0,height=0;getDisplayDimensions(&width,&height);\n'
         '        setProperty("DisplayWidth",width,32);setProperty("DisplayHeight",height,32);setProperty("DPTimingModeId",timingID,32);\n'
         '        native_legacy_mode_observed(1,colorID,timingID,kIOReturnSuccess);\n'
         '        return kIOReturnSuccess;\n'
         '    }\n'),
        ('    IOReturn setDisplayDevice(uint32_t) override {return kIOReturnSuccess;}\n',
         '    IOReturn setDisplayDevice(uint32_t device) override {native_legacy_mode_observed(2,device,0,kIOReturnSuccess);return kIOReturnSuccess;}\n'),
        ('    IOReturn setGammaTable(void *) override {return legacyHwColorEnabled()?kIOReturnSuccess:kIOReturnUnsupported;}\n',
         '    IOReturn setGammaTable(void *) override {IOReturn r=legacyHwColorEnabled()?kIOReturnSuccess:kIOReturnUnsupported;native_legacy_mode_observed(3,0,0,r);return r;}\n'),
        ('    IOReturn setColorRemapMode(uint32_t mode) override {colorRemapMode=mode;return kIOReturnSuccess;}\n',
         '    IOReturn setColorRemapMode(uint32_t mode) override {colorRemapMode=mode;native_legacy_mode_observed(4,mode,0,kIOReturnSuccess);return kIOReturnSuccess;}\n'),
        ('    IOReturn getColorRemapMode(uint32_t *mode) override {if(!mode)return kIOReturnBadArgument;*mode=colorRemapMode;return kIOReturnSuccess;}\n',
         '    IOReturn getColorRemapMode(uint32_t *mode) override {if(!mode){native_legacy_mode_observed(5,0,0,kIOReturnBadArgument);return kIOReturnBadArgument;}*mode=colorRemapMode;native_legacy_mode_observed(5,*mode,0,kIOReturnSuccess);return kIOReturnSuccess;}\n'),
        ('    IOReturn swapSetColorMatrix(void *,uint32_t,uint32_t) override {return legacyHwColorEnabled()?kIOReturnSuccess:kIOReturnUnsupported;}\n',
         '    IOReturn swapSetColorMatrix(void *,uint32_t,uint32_t) override {IOReturn r=legacyHwColorEnabled()?kIOReturnSuccess:kIOReturnUnsupported;native_legacy_mode_observed(6,0,0,r);return r;}\n'),
        ('    bool finfoSupportIOSharedQueue() override {return false;}\n',
         '    bool finfoSupportIOSharedQueue() {return false;}\n'),
    )
    for before, after in patches:
        if text.count(before) != 1:
            raise SystemExit('NativeLegacyDisplay.cpp start patch anchor changed: ' + before.split('\n')[0])
        text = text.replace(before, after, 1)

    layout_patches = (
        ('extern "C" uint64_t native_legacy_surface_stride(OSObject *),native_legacy_surface_allocation(OSObject *);\n',
         'extern "C" uint64_t native_legacy_surface_stride(OSObject *),native_legacy_surface_allocation(OSObject *);\n'
         'extern "C" uint64_t native_legacy_surface_base_offset(OSObject *);\n'
         'extern "C" bool native_legacy_gpu_offer_meta(void *,IOMemoryDescriptor *,uint64_t,uint32_t,uint32_t,uint32_t,uint32_t,uint32_t,uint64_t,uint64_t);\n'
         'extern "C" void baldur_dpu_note_skip_notfull(const uint32_t *,const uint32_t *,uint64_t,uint64_t,uint32_t,uint32_t,uint32_t,uint32_t,bool);\n'
         'extern "C" bool baldur_dpu_vblank_healthy(void) __attribute__((weak_import));\n'
         'extern "C" bool baldur_dpu_vblank_stormed(void) __attribute__((weak_import));\n'
         'extern "C" bool baldur_dpu_hw_cursor_enabled(void) __attribute__((weak_import));\n'
         'extern "C" uint32_t baldur_dpu_ml_max_layers(void) __attribute__((weak_import));\n'
         'extern "C" uint32_t baldur_dpu_quarantined_slot_mask(void) __attribute__((weak_import));\n'
         'extern "C" void baldur_dpu_direct_disable(void) __attribute__((weak_import));\n'),
        ('    bool gopHwVblank;                         // no initializer: zero-allocated by IOKit\n',
         '    bool gopHwVblank;                         // no initializer: zero-allocated by IOKit\n'
         '''    struct baldur_dpu_vb_fallback_state hwVblankFb;
    // PM and validation can run outside the gate. Publish only an epoch and
    // independent off/blank bits. The workloop owns the watchdog state.
    uint32_t vbPower, vbSeen;
    uint64_t vbFloor;
    bool vbWatching, vbBlocked;
    bool armPresentVblank() {
        if(gopHwVblank &&
           !__atomic_load_n(&vbBlocked,__ATOMIC_ACQUIRE) &&
           !(__atomic_load_n(&vbPower,__ATOMIC_ACQUIRE)&3u) &&
           (!&baldur_dpu_vblank_healthy || baldur_dpu_vblank_healthy()))
            return armVblankFor(vblankOwnerId,true);
        return false;
    }
    void publishVblankPower(uint32_t bit,bool off) {
        uint32_t old=__atomic_load_n(&vbPower,__ATOMIC_ACQUIRE);
        while(bool(old&bit)!=off) {
            const uint32_t next=(old^bit)+4u;
            if(__atomic_compare_exchange_n(&vbPower,&old,next,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))break;
        }
    }
    baldur_dpu_vb_action vblankTimerMode(bool expired) {
        const uint32_t power=__atomic_load_n(&vbPower,__ATOMIC_ACQUIRE);
        const bool capable=gopHwVblank && &sheng_dpu_vblank_arm;
        if(!capable || (power&3u) || (&baldur_dpu_vblank_healthy && !baldur_dpu_vblank_healthy())) {
            vbWatching=false;
            return capable?BALDUR_VB_FALLBACK_DISARM:BALDUR_VB_USE_SW_TIMER;
        }
        if(power!=vbSeen) {
            vbSeen=power;
            vbWatching=false;
            baldur_dpu_vb_on_display_resume(&hwVblankFb,&baldur_dpu_vblank_stormed && baldur_dpu_vblank_stormed());
        }
        // A software tick after resume is not a missed hardware deadline.
        const auto act=expired && vbWatching?
            baldur_dpu_vb_on_watchdog(&hwVblankFb,true,true):
            baldur_dpu_vb_on_arm(&hwVblankFb,true,true);
        vbWatching=act==BALDUR_VB_USE_HW_WATCHDOG;
        __atomic_store_n(&vbBlocked,!vbWatching,__ATOMIC_RELEASE);
        vbFloor=mach_absolute_time();
        return act;
    }
'''),
        ('        if(gopHwVblank && displayMmioReady())(void)armVblankFor(vblankOwnerId,true);\n        return true;\n#else',
         '        if(displayMmioReady())(void)armPresentVblank();\n        return true;\n#else'),
        ('                        if(gopHwVblank && displayMmioReady())(void)armVblankFor(vblankOwnerId,true);\n                        return;',
         '                        if(displayMmioReady())(void)armPresentVblank();\n                        return true;'),
        ('        if(gopHwVblank && &sheng_dpu_vblank_arm)sheng_dpu_vblank_arm(true);\n    }\n    // Multi-layer DPU backend flip:',
         '        (void)armPresentVblank();\n        return true;\n    }\n    // Multi-layer DPU backend flip:'),
        ('        if(gopHwVblank && &sheng_dpu_vblank_arm)sheng_dpu_vblank_arm(true);\n        return true;\n    }\n    static bool validUbwcCoverage(',
         '        (void)armPresentVblank();\n        return true;\n    }\n    static bool validUbwcCoverage('),
        ('                if(backendActive && gopHwVblank && displayMmioReady()) {\n'
         '                    if(armVblankFor(vblankOwnerId,true))armedVblankForCounter=true;\n'
         '                }\n'
         '                const uint32_t fc=ops->frameCounter(ops->context);\n'
         '                if(fc){ml->pendingStartCounter=fc;ml->pendingHasCounter=true;}\n'
         '            }\n'
         '            native_dpu::LayerDesc empty[native_dpu::kMaxLayers]={};',
         '                if(backendActive && displayMmioReady()) {\n'
         '                    if(armPresentVblank())armedVblankForCounter=true;\n'
         '                }\n'
         '                const uint32_t fc=ops->frameCounter(ops->context);\n'
         '                if(fc){ml->pendingStartCounter=fc;ml->pendingHasCounter=true;}\n'
         '            }\n'
         '            native_dpu::LayerDesc empty[native_dpu::kMaxLayers]={};'),
        ('                if(backendActive && gopHwVblank && displayMmioReady()) {\n'
         '                    if(armVblankFor(vblankOwnerId,true))armedVblankForCounter=true;\n'
         '                }\n'
         '                const uint32_t fc=ops->frameCounter(ops->context);\n'
         '                if(fc){ml->pendingStartCounter=fc;ml->pendingHasCounter=true;}\n'
         '            }\n'
         '            if(flipLayers(descs,native_dpu::kMaxLayers,plan.background)) {',
         '                if(backendActive && displayMmioReady()) {\n'
         '                    if(armPresentVblank())armedVblankForCounter=true;\n'
         '                }\n'
         '                const uint32_t fc=ops->frameCounter(ops->context);\n'
         '                if(fc){ml->pendingStartCounter=fc;ml->pendingHasCounter=true;}\n'
         '            }\n'
         '            if(flipLayers(descs,native_dpu::kMaxLayers,plan.background)) {'),
        ('                        if(a->blank) {\n'
         '                            __atomic_store_n(&gPanelBlanked,true,__ATOMIC_RELEASE);\n',
         '                        if(a->blank) {\n'
         '                            d->publishVblankPower(2u,true);\n'
         '                            __atomic_store_n(&gPanelBlanked,true,__ATOMIC_RELEASE);\n'),
        ('                        } else {\n'
         '                            const bool wasBlanked=__atomic_load_n(&gPanelBlanked,__ATOMIC_ACQUIRE);\n',
         '                        } else {\n'
         '                            d->publishVblankPower(2u,false);\n'
         '                            const bool wasBlanked=__atomic_load_n(&gPanelBlanked,__ATOMIC_ACQUIRE);\n'),
        ('    void hwVblankTick() {\n'
         '        hwVblankWatchdogMisses=0;\n'
         '        const uint64_t hwTs=(&sheng_dpu_vblank_last_abs)?sheng_dpu_vblank_last_abs():0;\n',
         '    void hwVblankTick() {\n'
         '        const uint32_t power=__atomic_load_n(&vbPower,__ATOMIC_ACQUIRE);\n'
         '        if(!gopHwVblank || hwVblankFb.fell_back || power!=vbSeen || (power&3u) ||\n'
         '           (&baldur_dpu_vblank_healthy && !baldur_dpu_vblank_healthy()))return;\n'
         '        const uint64_t hwTs=(&sheng_dpu_vblank_last_abs)?sheng_dpu_vblank_last_abs():0;\n'
         '        if(hwTs<=vbFloor)return;\n'
         '        vbFloor=hwTs;\n'
         '        hwVblankWatchdogMisses=0;\n'
         '        baldur_dpu_vb_on_irq(&hwVblankFb);\n'),
        ('    void armVsync() {\n'
         '        if(!vsyncTimer || vsyncArmed || !vsyncWanted())return;\n'
         '        vsyncArmed=true;hwVblankWatchdogMisses=0;vsyncNext=mach_absolute_time()+vsyncInterval;\n'
         '        bool physOff=false;\n'
         '        { StandbySpinGuard guard(gBlankIntentLock); physOff=gPhysicalStandbyOff || gStandbyEntryPending || gBlankIntentStandbyOff; }\n'
         '        const bool hwReady=!panelPowerOff && !standbyRequested && !systemSleepingNow() && !physOff && displayMmioReady();\n'
         '        if(gopHwVblank && hwReady && armVblankFor(vblankOwnerId,true)) {\n'
         '            uint64_t wd=0;nanoseconds_to_absolutetime(25000000ull,&wd);\n'
         '            vsyncTimer->wakeAtTime(mach_absolute_time()+wd);\n'
         '        } else {\n'
         '            vsyncTimer->wakeAtTime(vsyncNext);\n'
         '        }\n'
         '        native_legacy_vsync_observed(0,vsyncHz);\n'
         '    }\n',
         '    void armVsync() {\n'
         '        if(!vsyncTimer || vsyncArmed || !vsyncWanted())return;\n'
         '        vsyncArmed=true;hwVblankWatchdogMisses=0;vsyncNext=mach_absolute_time()+vsyncInterval;\n'
         '        bool physOff=false;\n'
         '        { StandbySpinGuard guard(gBlankIntentLock); physOff=gPhysicalStandbyOff || gStandbyEntryPending || gBlankIntentStandbyOff; }\n'
         '        const bool hwReady=!panelPowerOff && !standbyRequested && !systemSleepingNow() && !physOff && displayMmioReady();\n'
         '        const auto act=hwReady?vblankTimerMode(false):BALDUR_VB_USE_SW_TIMER;\n'
         '        if(act==BALDUR_VB_USE_HW_WATCHDOG && armVblankFor(vblankOwnerId,true)) {\n'
         '            uint64_t wd=0;nanoseconds_to_absolutetime(uint64_t(BALDUR_DPU_VB_WATCHDOG_MS)*1000000ull,&wd);\n'
         '            vsyncTimer->wakeAtTime(mach_absolute_time()+wd);\n'
         '        } else {\n'
         '            if(act==BALDUR_VB_FALLBACK_DISARM && gopHwVblank)(void)armVblankFor(vblankOwnerId,false);\n'
         '            vsyncTimer->wakeAtTime(vsyncNext);\n'
         '        }\n'
         '        native_legacy_vsync_observed(0,vsyncHz);\n'
         '    }\n'),
        ('        vsyncArmed=true;\n'
         '        bool physOff=false;\n'
         '        { StandbySpinGuard guard(gBlankIntentLock); physOff=gPhysicalStandbyOff || gStandbyEntryPending || gBlankIntentStandbyOff; }\n'
         '        const bool hwReady=!panelPowerOff && !standbyRequested && !systemSleepingNow() && !physOff && displayMmioReady();\n'
         '        if(gopHwVblank && hwReady && armVblankFor(vblankOwnerId,true)) {\n'
         '            ++hwVblankWatchdogMisses;\n'
         '            if(hwVblankWatchdogMisses>=2u) {\n'
         '                // HW VBlank stopped firing (e.g. faulted/stalled): preserve full refresh cadence instead of 40 Hz watchdog.\n'
         '                vsyncTimer->wakeAtTime(vsyncNext);\n'
         '            } else {\n'
         '                uint64_t wd=0;nanoseconds_to_absolutetime(25000000ull,&wd);\n'
         '                vsyncTimer->wakeAtTime(now+wd);\n'
         '            }\n'
         '        } else {\n'
         '            vsyncTimer->wakeAtTime(vsyncNext);\n'
         '        }\n'
         '        if(timedKickDeferred){timedKickDeferred=false;kickSwapQueue();}\n'
         '    }\n',
         '        vsyncArmed=true;\n'
         '        bool physOff=false;\n'
         '        { StandbySpinGuard guard(gBlankIntentLock); physOff=gPhysicalStandbyOff || gStandbyEntryPending || gBlankIntentStandbyOff; }\n'
         '        const bool hwReady=!panelPowerOff && !standbyRequested && !systemSleepingNow() && !physOff && displayMmioReady();\n'
         '        const auto act=hwReady?vblankTimerMode(true):BALDUR_VB_USE_SW_TIMER;\n'
         '        if(act==BALDUR_VB_USE_HW_WATCHDOG && armVblankFor(vblankOwnerId,true)) {\n'
         '            uint64_t wd=0;nanoseconds_to_absolutetime(uint64_t(BALDUR_DPU_VB_WATCHDOG_MS)*1000000ull,&wd);\n'
         '            vsyncTimer->wakeAtTime(now+wd);\n'
         '        } else {\n'
         '            if(act==BALDUR_VB_FALLBACK_DISARM && gopHwVblank)(void)armVblankFor(vblankOwnerId,false);\n'
         '            vsyncTimer->wakeAtTime(vsyncNext);\n'
         '        }\n'
         '        if(timedKickDeferred){timedKickDeferred=false;kickSwapQueue();}\n'
         '    }\n'),
        ('    void stopVsync() {\n'
         '        removeVblank(__atomic_exchange_n(&vblankOwnerId,0ull,__ATOMIC_ACQ_REL));\n',
         '    void stopVsync() {\n'
         '        hwVblankFb={0u,0u};vbWatching=false;__atomic_store_n(&vbBlocked,false,__ATOMIC_RELEASE);\n'
         '        removeVblank(__atomic_exchange_n(&vblankOwnerId,0ull,__ATOMIC_ACQ_REL));\n'),
        ('        if(nativeFull && !bypassThisFrame && native_legacy_gpu_offer(this,memory,sourceStride,width,height,half?halfOfferFormat():NGP_BGRX8888)) {\n',
         '        if(!nativeFull || bypassThisFrame) { baldur_dpu_note_skip_notfull(srcRect,dstRect,surfW,surfH,width,height,format,planes,bypassThisFrame); }\n'
         '        if(nativeFull && !bypassThisFrame && native_legacy_gpu_offer_meta(this,memory,sourceStride,width,height,half?halfOfferFormat():NGP_BGRX8888,format,planes,sourceBaseOffset,memory->getLength())) {\n'),
        ('        uint64_t sourceStride=native_legacy_surface_stride(surface);\n'
         '        uint64_t allocation=native_legacy_surface_allocation(surface);\n',
         '        uint64_t sourceStride=native_legacy_surface_stride(surface);\n'
         '        uint64_t sourceBaseOffset=native_legacy_surface_base_offset(surface);\n'
         '        uint64_t allocation=native_legacy_surface_allocation(surface);\n'),
        ('        if(!memory || !memory->metaCast("IOMemoryDescriptor") ||\n'
         '           !nativeScanoutFormat(format,planes) ||\n'
         '           !native_legacy_rect_in_bounds(srcRect,surfW,surfH) ||\n'
         '           !native_legacy_rect_in_bounds(dstRect,width,height) ||\n'
         '           !native_legacy_surface_bounds_bpp(srcRect[0]+srcRect[2],srcRect[1]+srcRect[3],bpp,sourceStride,allocation,memory->getLength()) ||\n',
         '        if(!memory || !memory->metaCast("IOMemoryDescriptor") ||\n'
         '           !nativeScanoutFormat(format,planes) ||\n'
         '           !native_legacy_rect_in_bounds(srcRect,surfW,surfH) ||\n'
         '           !native_legacy_rect_in_bounds(dstRect,width,height) ||\n'
         '           !native_legacy_surface_bounds_bpp(srcRect[0]+srcRect[2],srcRect[1]+srcRect[3],bpp,sourceStride,allocation,memory->getLength()) ||\n'
         '           !baldur_gop_plane_span(sourceBaseOffset,sourceStride,height,memory->getLength(),nullptr,nullptr) ||\n'),
        ('            if(PE_current_console(&blank) || blank.v_baseAddr!=bootMapping->getPhysicalAddress() ||\n'
         '               blank.v_width!=bw || blank.v_height!=bh || blank.v_depth!=32 || blank.v_rotate ||\n'
         '               !native_legacy_surface_bounds(bw,bh,blank.v_rowBytes,bootMapping->getLength(),bootMapping->getLength())) {\n',
         '            if(PE_current_console(&blank) || blank.v_baseAddr!=bootMapping->getPhysicalAddress() ||\n'
         '               native_legacy_logical_width((uint32_t)blank.v_width,(uint32_t)blank.v_height)!=bw ||\n'
         '               native_legacy_logical_height((uint32_t)blank.v_width,(uint32_t)blank.v_height)!=bh ||\n'
         '               blank.v_depth!=32 || blank.v_rotate ||\n'
         '               !native_legacy_surface_bounds((uint32_t)blank.v_width,(uint32_t)blank.v_height,blank.v_rowBytes,bootMapping->getLength(),bootMapping->getLength())) {\n'),
        ('            if(!native_legacy_fill_pixels(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
         '                bootMapping->getLength(),blank.v_rowBytes,bw,bh,0xff000000U)) {\n',
         '            if(!native_legacy_fill_pixels(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
         '                bootMapping->getLength(),blank.v_rowBytes,(uint32_t)blank.v_width,(uint32_t)blank.v_height,0xff000000U)) {\n'),
        ('           PE_current_console(&video) || video.v_baseAddr!=bootMapping->getPhysicalAddress() ||\n'
         '           video.v_width!=width || video.v_height!=height || video.v_depth!=32 || video.v_rotate ||\n'
         '           !native_legacy_surface_bounds(width,height,video.v_rowBytes,bootMapping->getLength(),bootMapping->getLength())) {\n',
         '           PE_current_console(&video) || video.v_baseAddr!=bootMapping->getPhysicalAddress() ||\n'
         '           native_legacy_logical_width((uint32_t)video.v_width,(uint32_t)video.v_height)!=width ||\n'
         '           native_legacy_logical_height((uint32_t)video.v_width,(uint32_t)video.v_height)!=height ||\n'
         '           video.v_depth!=32 || video.v_rotate ||\n'
         '           !native_legacy_surface_bounds((uint32_t)video.v_width,(uint32_t)video.v_height,video.v_rowBytes,bootMapping->getLength(),bootMapping->getLength())) {\n'),
        ('                if(descriptor && offset+8<=descriptor->getLength() && descriptor->readBytes(offset,pixel,8)==8) {\n',
         '                if(descriptor && sourceBaseOffset<=descriptor->getLength() && offset+8<=descriptor->getLength()-sourceBaseOffset &&\n'
         '                   descriptor->readBytes(sourceBaseOffset+offset,pixel,8)==8) {\n'),
        ('            if(slot>=0) {\n'
         '                const WakeStatus ws=waitDisplayAwake();\n',
         '            uint32_t planeIova=0;\n'
         '            if(slot>=0 && baldur_gop_plane_iova(directSlots[slot].iova,sourceBaseOffset,memory->getLength(),&planeIova)) {\n'
         '                const WakeStatus ws=waitDisplayAwake();\n'),
        ('                flip(directSlots[slot].iova,uint32_t(sourceStride),&directSlots[slot]);directBoot=false;\n'
         '                native_legacy_direct[0]=native_legacy_direct[0]+1;countFormat(5);\n'
         '                if(phase1) {\n'
         '                    Phase1Write update;\n'
         '                    obsInc(1);obsSet(8,1);obsInc(26);obsValidatedUs=0;\n'
         '                    for(unsigned i=0;i<8;++i)\n'
         '                        if(validated[i]==request){obsValidatedUs=validatedAt[i];break;}\n'
         '                }\n'
         '                stat(9);note(4,slot,request);noteFlipDelay(request);\n'
         '                shadowValid=false;pendingSlot=slot;latchRequest=request;transferred=true;\n'
         '                latchStart=mach_absolute_time();armLatchTimer(true);\n'
         '                if(gopDirectPipeline)tryStageNext();\n'
         '                return;\n',
         '                if(flip(planeIova,uint32_t(sourceStride),&directSlots[slot])) {\n'
         '                    directBoot=false;\n'
         '                    native_legacy_direct[0]=native_legacy_direct[0]+1;countFormat(5);\n'
         '                    if(phase1) {\n'
         '                        Phase1Write update;\n'
         '                        obsInc(1);obsSet(8,1);obsInc(26);obsValidatedUs=0;\n'
         '                        for(unsigned i=0;i<8;++i)\n'
         '                            if(validated[i]==request){obsValidatedUs=validatedAt[i];break;}\n'
         '                    }\n'
         '                    stat(9);note(4,slot,request);noteFlipDelay(request);\n'
         '                    shadowValid=false;pendingSlot=slot;latchRequest=request;transferred=true;\n'
         '                    latchStart=mach_absolute_time();armLatchTimer(true);\n'
         '                    if(gopDirectPipeline)tryStageNext();\n'
         '                    return;\n'
         '                }\n'
         '                untake(request);\n'
         '                directOn=false;backendActive=false;\n'
         '                if(&baldur_dpu_direct_disable)baldur_dpu_direct_disable();\n'),
        ('        IOMemoryMap *source=memory->map(kIOMapAnywhere|kIOMapReadOnly|kIOMapCopybackCache);\n'
         '        if(!source || !source->getVirtualAddress() || source->getLength()<allocation) {\n'
         '            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNoMemory,request,0);return;\n'
         '        }\n'
         '        flush_dcache64((addr64_t)source->getVirtualAddress(),(unsigned)source->getLength(),false);\n',
         '        IOMemoryMap *source=memory->map(kIOMapAnywhere|kIOMapReadOnly|kIOMapCopybackCache);\n'
         '        if(!source || !source->getVirtualAddress() || source->getLength()<allocation) {\n'
         '            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNoMemory,request,0);return;\n'
         '        }\n'
         '        uint64_t sourceOffset=0,sourceBytes=0;\n'
         '        const uintptr_t sourceAddress=(uintptr_t)source->getVirtualAddress();\n'
         '        if(!baldur_gop_plane_span(sourceBaseOffset,sourceStride,height,source->getLength(),&sourceOffset,&sourceBytes) ||\n'
         '           sourceOffset>UINTPTR_MAX-sourceAddress) {\n'
         '            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
         '        }\n'
         '        const void *sourcePixels=(const void *)(sourceAddress+sourceOffset);\n'
         '        flush_dcache64((addr64_t)source->getVirtualAddress(),(unsigned)source->getLength(),false);\n'),
        ('                reinterpret_cast<const void *>(source->getVirtualAddress()),source->getLength(),sourceStride,width,height)) {\n',
         '                sourcePixels,sourceBytes,sourceStride,width,height)) {\n'),
        ('                    bootMapping->getLength(),video.v_rowBytes,reinterpret_cast<const void *>(source->getVirtualAddress()),\n'
         '                    source->getLength(),sourceStride,width,height,shadow,shadowValid);\n',
         '                    bootMapping->getLength(),video.v_rowBytes,sourcePixels,\n'
         '                    sourceBytes,sourceStride,width,height,shadow,shadowValid);\n'),
        ('                bootMapping->getLength(),video.v_rowBytes,reinterpret_cast<const void *>(source->getVirtualAddress()),\n'
         '                source->getLength(),sourceStride,width,height)) {\n',
         '                bootMapping->getLength(),video.v_rowBytes,sourcePixels,\n'
         '                sourceBytes,sourceStride,width,height)) {\n'),
        ('        const uint64_t outLen=args.bootMap->getLength();\n'
         '        const uint64_t rowBytes=uint64_t(args.width)*4;\n'
         '        for(uint32_t y=0;y<args.height && uint64_t(y+1)*args.dstRowBytes<=outLen;++y)\n'
         '            if(args.source->readBytes(uint64_t(y)*args.srcStride,out+uint64_t(y)*args.dstRowBytes,rowBytes)!=rowBytes)break;\n',
         '        const uint64_t outLen=args.bootMap->getLength();\n'
         '        const uint64_t rowBytes=uint64_t(args.width)*4;\n'
         '        for(uint32_t y=0;y<args.height && uint64_t(y+1)*args.dstRowBytes<=outLen;++y)\n'
         '            if(args.source->readBytes(uint64_t(y)*args.srcStride,out+uint64_t(y)*args.dstRowBytes,rowBytes)!=rowBytes)break;\n'),
        ('                       native_legacy_surface_bounds_bpp(srcRect[0]+srcRect[2],srcRect[1]+srcRect[3],bpp,\n'
         '                           native_legacy_surface_stride(surface),\n'
         '                           native_legacy_surface_allocation(surface),memory->getLength())) {\n',
         '                       native_legacy_surface_bounds_bpp(srcRect[0]+srcRect[2],srcRect[1]+srcRect[3],bpp,\n'
         '                           native_legacy_surface_stride(surface),\n'
         '                           native_legacy_surface_allocation(surface),memory->getLength()) &&\n'
         '                       baldur_gop_plane_span(native_legacy_surface_base_offset(surface),\n'
         '                           native_legacy_surface_stride(surface),height,memory->getLength(),nullptr,nullptr)) {\n'),
    )
    for before, after in layout_patches:
        if text.count(before) != 1:
            raise SystemExit('NativeLegacyDisplay.cpp plane-layout patch anchor changed: ' + before.split('\n')[0])
        text = text.replace(before, after, 1)

    sample_patches = (
        ('extern "C" void native_legacy_copy_timing_observed(uint64_t ticks,uint64_t bytes);\n',
         'extern "C" void native_legacy_copy_timing_observed(uint64_t ticks,uint64_t bytes);\n'
         'extern "C" uint64_t native_legacy_gop_sample_begin(uint32_t *,unsigned,const void *,uint64_t,uint64_t,\n'
         '    const volatile void *,uint64_t,uint64_t,uint32_t,uint32_t);\n'
         'extern "C" void native_legacy_gop_sample_end(uint64_t,uint64_t,const uint32_t *,const void *,uint64_t,uint64_t,uint32_t,\n'
         '    const volatile void *,uint64_t,uint32_t,uint32_t);\n'
         'extern "C" bool native_legacy_gop_frame_begin(const void *,uint64_t,uint64_t,\n'
         '    const volatile void *,uint64_t,uint64_t,uint32_t,uint32_t);\n'
         'extern "C" void native_legacy_gop_frame_abort(void);\n'
         'extern "C" void native_legacy_gop_frame_end(uint64_t,uint32_t,const volatile void *,uint64_t,uint32_t,uint32_t);\n'),
        ('        uint64_t copyStart;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyStart));\n'
         '        uint64_t stored=UINT64_MAX;\n',
         '        const volatile void *scanout=reinterpret_cast<const volatile void *>(bootMapping->getVirtualAddress());\n'
         '        uint32_t sampledSource[64];\n'
         '        const uint64_t sampleFrame=native_legacy_gop_sample_begin(sampledSource,64,sourcePixels,sourceBytes,\n'
         '            sourceStride,scanout,bootMapping->getLength(),video.v_rowBytes,width,height);\n'
         '        const uint64_t sampleTime=sampleFrame?nowUs():0;\n'
         '        const bool captureFrame=native_legacy_gop_frame_begin(sourcePixels,sourceBytes,sourceStride,\n'
         '            scanout,bootMapping->getLength(),video.v_rowBytes,width,height);\n'
         '        const uint64_t captureTime=captureFrame?nowUs():0;\n'
         '        uint64_t copyStart;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyStart));\n'
         '        uint64_t stored=UINT64_MAX;\n'),
        ('                sourceBytes,sourceStride,width,height)) {\n'
         '                OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
         '            }\n'
         '            stored=length;\n',
         '                sourceBytes,sourceStride,width,height)) {\n'
         '                if(captureFrame)native_legacy_gop_frame_abort();\n'
         '                OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
         '            }\n'
         '            stored=length;\n'),
        ('native_legacy_copy_timing_observed(copyEnd-copyStart,stored);}\n'
         '        OSSafeReleaseNULL(source);transferred=true;countFormat(8);obsPath(4);\n',
         'native_legacy_copy_timing_observed(copyEnd-copyStart,stored);}\n'
         '        if(sampleFrame)native_legacy_gop_sample_end(sampleFrame,sampleTime,sampledSource,sourcePixels,\n'
         '            sourceStride,sourceOffset,native_legacy_surface_format(surface),scanout,video.v_rowBytes,width,height);\n'
         '        if(captureFrame)native_legacy_gop_frame_end(captureTime,native_legacy_surface_format(surface),\n'
         '            scanout,video.v_rowBytes,width,height);\n'
         '        OSSafeReleaseNULL(source);transferred=true;countFormat(8);obsPath(4);\n'),
    )
    for before, after in sample_patches:
        if text.count(before) != 1:
            raise SystemExit('NativeLegacyDisplay.cpp pixel-observation patch anchor changed: ' + before.split('\n')[0])
        text = text.replace(before, after, 1)

    # pl126: the panel has no gamma hardware and the render server never calls
    # setGammaTable - the hardware log of a working boot shows only mode 5, 2 and
    # 6 ever asked for, so nothing between the compositor and the scanout encodes
    # a linear-light surface. A photograph of the lock screen measured 173 where
    # macOS shows 215, while full white stayed 255: the whole mid range is
    # collapsed, not the contrast. Encode sRGB in the CPU copy instead, and let
    # boot-arg fb-gamma select the variant so one kernel answers the question
    # twice: 0 or absent is the previous behaviour, 1 adds the table, 2 adds the
    # table and DefaultColorSpaceIsSRGB (which also asks the render server to
    # encode, and would double-encode if the table were on as well).
    srgb_rows = (
        (0, 13, 22, 28, 34, 38, 42, 46, 50, 53, 56, 59, 61, 64, 66, 69),
        (71, 73, 75, 77, 79, 81, 83, 85, 86, 88, 90, 92, 93, 95, 96, 98),
        (99, 101, 102, 104, 105, 106, 108, 109, 110, 112, 113, 114, 115, 117, 118, 119),
        (120, 121, 122, 124, 125, 126, 127, 128, 129, 130, 131, 132, 133, 134, 135, 136),
        (137, 138, 139, 140, 141, 142, 143, 144, 145, 146, 147, 148, 148, 149, 150, 151),
        (152, 153, 154, 155, 155, 156, 157, 158, 159, 159, 160, 161, 162, 163, 163, 164),
        (165, 166, 167, 167, 168, 169, 170, 170, 171, 172, 173, 173, 174, 175, 175, 176),
        (177, 178, 178, 179, 180, 180, 181, 182, 182, 183, 184, 185, 185, 186, 187, 187),
        (188, 189, 189, 190, 190, 191, 192, 192, 193, 194, 194, 195, 196, 196, 197, 197),
        (198, 199, 199, 200, 200, 201, 202, 202, 203, 203, 204, 205, 205, 206, 206, 207),
        (208, 208, 209, 209, 210, 210, 211, 212, 212, 213, 213, 214, 214, 215, 215, 216),
        (216, 217, 218, 218, 219, 219, 220, 220, 221, 221, 222, 222, 223, 223, 224, 224),
        (225, 226, 226, 227, 227, 228, 228, 229, 229, 230, 230, 231, 231, 232, 232, 233),
        (233, 234, 234, 235, 235, 236, 236, 237, 237, 238, 238, 238, 239, 239, 240, 240),
        (241, 241, 242, 242, 243, 243, 244, 244, 245, 245, 246, 246, 246, 247, 247, 248),
        (248, 249, 249, 250, 250, 251, 251, 251, 252, 252, 253, 253, 254, 254, 255, 255),
    )
    table = ''.join('    ' + ','.join(str(v) for v in row) + ',\n' for row in srgb_rows)
    srgb_helper = (
        '// pl126: sRGB encoding in the scanout copy (boot-arg fb-gamma, see below).\n'
        '// The 256 entries are the exact sRGB transfer function, rounded: v<=0.0031308\n'
        '// is v*12.92, everything else 1.055*v^(1/2.4)-0.055. The kernel has no pow(),\n'
        '// so the table is written out instead of computed.\n'
        'static const uint8_t native_legacy_srgb_table[256]={\n' + table + '};\n'
        '// 0 or absent: off, the previous behaviour. 1: encode the copy here. 2: leave the\n'
        '// copy alone and advertise DefaultColorSpaceIsSRGB instead, so the render server\n'
        '// encodes before it hands the surface over. The two are exclusive: asking for both\n'
        '// would encode twice, which is why one boot-arg selects one of the three.\n'
        'static inline unsigned native_legacy_gamma_mode(void) {\n'
        '    static unsigned mode=0xffffffffu;\n'
        '    if(mode==0xffffffffu){unsigned v=2u;PE_parse_boot_argn("fb-gamma",&v,sizeof v);mode=v;}\n'
        '    return mode;\n'
        '}\n'
        'static inline uint32_t native_legacy_srgb_pixel(uint32_t p) {\n'
        '    return (p&0xff000000u)|((uint32_t)native_legacy_srgb_table[(p>>16)&0xff]<<16)|\n'
        '        ((uint32_t)native_legacy_srgb_table[(p>>8)&0xff]<<8)|(uint32_t)native_legacy_srgb_table[p&0xff];\n'
        '}\n'
        '// Same layout and validation as native_legacy_copy_pixels; only the colour channels\n'
        '// go through the table. Alpha is copied through untouched, as the plain path does.\n'
        'static inline int native_legacy_copy_pixels_srgb(volatile void *destination,\n'
        '    uint64_t destinationBytes, uint64_t destinationStride, const void *source,\n'
        '    uint64_t sourceBytes, uint64_t sourceStride, uint32_t width, uint32_t height) {\n'
        '    if (!native_legacy_copy_layout(destination,destinationBytes,destinationStride,\n'
        '        source,sourceBytes,sourceStride,width,height)) return 0;\n'
        '    uintptr_t dst=(uintptr_t)destination, src=(uintptr_t)source;\n'
        '    int wide=!(dst&7) && !(destinationStride&7);\n'
        '    for (uint32_t row=0;row<height;++row) {\n'
        '        volatile uint32_t *out=(volatile uint32_t *)(dst+row*destinationStride);\n'
        '        const unsigned char *in=(const unsigned char *)(src+row*sourceStride);\n'
        '        uint32_t column=0;\n'
        '        if (wide) {\n'
        '            volatile uint64_t *out64=(volatile uint64_t *)out;\n'
        '            for (;column+2<=width;column+=2) {\n'
        '                uint32_t a,b;\n'
        '                __builtin_memcpy(&a,in+(uint64_t)column*4,4);__builtin_memcpy(&b,in+(uint64_t)column*4+4,4);\n'
        '                out64[column/2]=((uint64_t)native_legacy_srgb_pixel(b)<<32)|native_legacy_srgb_pixel(a);\n'
        '            }\n'
        '        }\n'
        '        for (;column<width;++column) {\n'
        '            uint32_t value;\n'
        '            __builtin_memcpy(&value,in+(uint64_t)column*4,4);\n'
        '            out[column]=native_legacy_srgb_pixel(value);\n'
        '        }\n'
        '    }\n'
        '    return 1;\n'
        '}\n'
        '// Boot-arg baldur-rotate=<0|90|180|270>: logical scanout rotation onto physical GOP.\n'
        'static inline unsigned native_legacy_rotate_mode(void) {\n'
        '    static unsigned rot=0xffffffffu;\n'
        '    if(rot==0xffffffffu){unsigned v=0u;PE_parse_boot_argn("baldur-rotate",&v,sizeof v);rot=(v==90u||v==180u||v==270u)?v:0u;}\n'
        '    return rot;\n'
        '}\n'
        'static inline uint32_t native_legacy_logical_width(uint32_t physW,uint32_t physH) {\n'
        '    const unsigned r=native_legacy_rotate_mode();\n'
        '    return (r==90u||r==270u)?physH:physW;\n'
        '}\n'
        'static inline uint32_t native_legacy_logical_height(uint32_t physW,uint32_t physH) {\n'
        '    const unsigned r=native_legacy_rotate_mode();\n'
        '    return (r==90u||r==270u)?physW:physH;\n'
        '}\n'
        'static inline int native_legacy_scanout_layout(volatile void *destination,\n'
        '    uint64_t destinationBytes,uint64_t destinationStride,const void *source,\n'
        '    uint64_t sourceBytes,uint64_t sourceStride,uint32_t width,uint32_t height) {\n'
        '    const unsigned rot=native_legacy_rotate_mode();\n'
        '    if(rot==0u) return native_legacy_copy_layout(destination,destinationBytes,\n'
        '        destinationStride,source,sourceBytes,sourceStride,width,height);\n'
        '    if(!destination || !source || !width || !height || width>16384u || height>16384u) return 0;\n'
        '    const uint32_t physW=(rot==90u||rot==270u)?height:width;\n'
        '    const uint32_t physH=(rot==90u||rot==270u)?width:height;\n'
        '    const uint64_t dstRow=(uint64_t)physW*4ull;\n'
        '    const uint64_t srcRow=(uint64_t)width*4ull;\n'
        '    if(destinationStride<dstRow || destinationStride>UINT64_MAX/physH ||\n'
        '       destinationBytes<(uint64_t)physH*destinationStride) return 0;\n'
        '    if(sourceStride<srcRow || sourceStride>UINT64_MAX/height ||\n'
        '       sourceBytes<(uint64_t)height*sourceStride) return 0;\n'
        '    return 1;\n'
        '}\n'
        'extern "C" void baldur_gop_flush_dcache_mt(const void *addr,uint64_t bytes);\n'
        'extern "C" int baldur_gop_copy_scanout_mt(volatile void *destination,uint64_t destinationBytes,\n'
        '    uint64_t destinationStride,const void *source,uint64_t sourceBytes,uint64_t sourceStride,\n'
        '    uint32_t width,uint32_t height,uint32_t rot,uint32_t useSrgb,const uint8_t *srgbTbl);\n'
        'extern "C" int baldur_gop_convert_half_scanout_mt(volatile void *destination,uint64_t destinationBytes,\n'
        '    uint64_t destinationStride,const void *source,uint64_t sourceBytes,uint64_t sourceStride,\n'
        '    uint32_t width,uint32_t height,uint32_t rot,const uint8_t *halfTbl);\n'
        '// What the swap path calls: multi-threaded striped copy/rotation into the WC GOP.\n'
        'static inline int native_legacy_copy_scanout(volatile void *destination,uint64_t destinationBytes,\n'
        '    uint64_t destinationStride,const void *source,uint64_t sourceBytes,uint64_t sourceStride,\n'
        '    uint32_t width,uint32_t height) {\n'
        '    const unsigned rot=native_legacy_rotate_mode();\n'
        '    const bool useSrgb=(native_legacy_gamma_mode()==1u);\n'
        '    return baldur_gop_copy_scanout_mt(destination,destinationBytes,destinationStride,\n'
        '        source,sourceBytes,sourceStride,width,height,rot,useSrgb?1u:0u,\n'
        '        useSrgb?native_legacy_srgb_table:nullptr);\n'
        '}\n'
        '// Rotation-aware FP16 full-frame scanout (multi-threaded striped onto WC GOP).\n'
        'static inline uint32_t native_legacy_pack_half_px(const uint16_t *h,const uint8_t *tbl) {\n'
        '    return 0xff000000u | ((uint32_t)tbl[h[0]]<<16) | ((uint32_t)tbl[h[1]]<<8) | (uint32_t)tbl[h[2]];\n'
        '}\n'
        'static inline int native_legacy_convert_half_scanout(volatile void *destination,uint64_t destinationBytes,\n'
        '    uint64_t destinationStride,const void *source,uint64_t sourceBytes,uint64_t sourceStride,\n'
        '    uint32_t width,uint32_t height,const uint8_t *tbl) {\n'
        '    return baldur_gop_convert_half_scanout_mt(destination,destinationBytes,destinationStride,\n'
        '        source,sourceBytes,sourceStride,width,height,native_legacy_rotate_mode(),tbl);\n'
        '}\n'
        '// Rotation-aware scaled/partial blit (both 8-bit BGRA and FP16).\n'
        'static inline int native_legacy_blit_scaled_scanout(volatile void *destination,uint64_t destinationBytes,\n'
        '    uint64_t destinationStride,uint32_t width,uint32_t height,\n'
        '    const void *source,uint64_t sourceBytes,uint64_t sourceStride,\n'
        '    const uint32_t *srcRect,const uint32_t *dstRect,int half,const uint8_t *tbl,uint32_t alphaMask) {\n'
        '    const unsigned rot=native_legacy_rotate_mode();\n'
        '    if (rot==0u) return 0;\n'
        '    if (!destination || !source || !srcRect || !dstRect || !width || !height || width>16384u || height>16384u) return 0;\n'
        '    if (half && !tbl) return 0;\n'
        '    const uint32_t physW=(rot==90u||rot==270u)?height:width;\n'
        '    const uint32_t physH=(rot==90u||rot==270u)?width:height;\n'
        '    const uint64_t dstRow=(uint64_t)physW*4ull;\n'
        '    if (destinationStride<dstRow || destinationStride>UINT64_MAX/physH ||\n'
        '        destinationBytes<(uint64_t)physH*destinationStride) return 0;\n'
        '    const uint32_t sx0=srcRect[0], sy0=srcRect[1], sw=srcRect[2], sh=srcRect[3];\n'
        '    const uint32_t dx0=dstRect[0], dy0=dstRect[1], dw=dstRect[2], dh=dstRect[3];\n'
        '    if (!sw || !sh || !dw || !dh || dx0+dw>width || dy0+dh>height) return 0;\n'
        '    const uint64_t bpp=half?8ull:4ull;\n'
        '    if ((uint64_t)(sx0+sw)*bpp>sourceStride || (uint64_t)(sy0+sh)*sourceStride>sourceBytes) return 0;\n'
        '    const uintptr_t dst=(uintptr_t)destination, src=(uintptr_t)source;\n'
        '    const bool useSrgb=(!half && native_legacy_gamma_mode()==1u);\n'
        '    for (uint32_t j=0;j<dh;++j) {\n'
        '        const uint32_t ly=dy0+j;\n'
        '        const uint32_t sy=sy0+(uint32_t)(((uint64_t)j*sh)/dh);\n'
        '        const unsigned char *srow=(const unsigned char *)(src+(uint64_t)sy*sourceStride);\n'
        '        for (uint32_t i=0;i<dw;++i) {\n'
        '            const uint32_t lx=dx0+i;\n'
        '            const uint32_t sx=sx0+(uint32_t)(((uint64_t)i*sw)/dw);\n'
        '            uint32_t v;\n'
        '            if (half) {\n'
        '                uint16_t h[4];\n'
        '                __builtin_memcpy(h,srow+(uint64_t)sx*8ull,8);\n'
        '                v=native_legacy_pack_half_px(h,tbl);\n'
        '            } else {\n'
        '                __builtin_memcpy(&v,srow+(uint64_t)sx*4ull,4);\n'
        '                if (useSrgb) v=native_legacy_srgb_pixel(v);\n'
        '                v|=alphaMask;\n'
        '            }\n'
        '            uint32_t px, py;\n'
        '            if (rot==90u) { px=ly; py=(width-1u)-lx; }\n'
        '            else if (rot==270u) { px=(height-1u)-ly; py=lx; }\n'
        '            else { px=(width-1u)-lx; py=(height-1u)-ly; }\n'
        '            ((volatile uint32_t *)(dst+(uint64_t)py*destinationStride))[px]=v;\n'
        '        }\n'
        '    }\n'
        '    return 1;\n'
        '}\n')
    color_patches = (
        ('#include <libkern/OSKextLib.h>\n#endif\n',
         '#include <libkern/OSKextLib.h>\n#endif\n' + srgb_helper),
        ('!attributes->setObject("DefaultColorSpaceIsSRGB",kOSBooleanFalse) ||',
         '!attributes->setObject("DefaultColorSpaceIsSRGB",native_legacy_gamma_mode()>=2?kOSBooleanTrue:kOSBooleanFalse) ||'),
        ('edid[24]=0x02;', 'edid[24]=0x06;'),
        ('*source=OSDictionary::withCapacity(5),', '*source=OSDictionary::withCapacity(7),'),
        ('!putNumber(source,"IOMFBMaxCompressedSizeInBytes",0)',
         '!putNumber(source,"IOMFBMaxCompressedSizeInBytes",0) ||\n'
         '               !putNumber(source,"IOMFBCompressionSupport",0) ||\n'
         '               !putNumber(source,"IOMFBAsyncRGBCompressionSupport",0)'),
        # M13.6: Keep 4x IOMFBScalingLimits by default so macOS HDMI display
        # mirroring (e.g. 1920x1080 -> 1904x3040 on internal panel) passes
        # IOMobileFramebuffer verify_swap instead of failing with e00002c2.
        # Boot-arg baldur-fb-scale=1 remains available as a 1:1 scaling escape hatch.
        ('if(!putNumber(scaling,"RGBLayer_MinScaleFraction",4) || !putNumber(scaling,"RGBLayer_MaxScale",4))break;',
         'unsigned scaleLimit=4;PE_parse_boot_argn("baldur-fb-scale",&scaleLimit,sizeof(scaleLimit));\n'
         '            if(scaleLimit<1 || scaleLimit>4)scaleLimit=4;\n'
         '            if(!putNumber(scaling,"RGBLayer_MinScaleFraction",scaleLimit) || !putNumber(scaling,"RGBLayer_MaxScale",scaleLimit))break;'),
        ('if(!native_legacy_copy_pixels(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),',
         'if(!native_legacy_copy_scanout(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),'),
        # The differential copy stores only the bytes that differ, straight from the source:
        # with the table on it would leave the first frame encoded and every later one raw.
        ('if(diffOff<0){unsigned v=0;PE_parse_boot_argn("fb-diff",&v,sizeof v);diffOff=(v!=1);}\n',
         'if(diffOff<0){unsigned v=0;PE_parse_boot_argn("fb-diff",&v,sizeof v);diffOff=(v!=1)||native_legacy_gamma_mode()==1||native_legacy_rotate_mode()!=0;}\n'),
    )
    for before, after in color_patches:
        if text.count(before) != 1:
            raise SystemExit('NativeLegacyDisplay.cpp color patch anchor changed: ' + before.split('\n')[0])
        text = text.replace(before, after, 1)

    # M17: Wire BALDUR DPU13 multi-layer + hardware cursor cleanly into 9c23b508:
    # 1. Rename native_ufs_dpu_{state,map} -> display-owned baldur_dpu_ml_{state,map} (zero UFS collision).
    # 2. Never map SM8650 0x0ae01000 MMIO; on start() failure disable direct cleanly and fall back.
    # 3. Respect baldur-rotate, baldur-fullframe, baldur-dpu-layers (clamped to hw_max), baldur-hw-cursor,
    #    and 8192-page (32 MiB) slot cap matching SC_SLOT_BYTES.
    # 4. Propagate bool flip() failures (never silently ignore null mdp) and carry baseOffset in both
    #    normal multi-layer and pipelined staged submit paths.
    direct_patches = (
        ('// (NativeUfs native_ufs_dpu_map). [0] flips, [1] surfaces mapped, [2] map failures, [3] latches that took over 50 ms, [4] longest latch (us),\n',
         '// (BaldurDpu baldur_dpu_ml_map). [0] flips, [1] surfaces mapped, [2] map failures, [3] latches that took over 50 ms, [4] longest latch (us),\n'),
        ('extern "C" uint32_t native_ufs_dpu_map(unsigned slot,const uint64_t *pages,unsigned count) __attribute__((weak_import));\n'
         'extern "C" volatile uint32_t native_ufs_dpu_state __attribute__((weak_import));\n',
         'extern "C" uint32_t baldur_dpu_ml_map(unsigned slot,const uint64_t *pages,unsigned count) __attribute__((weak_import));\n'
         'extern "C" volatile uint32_t baldur_dpu_ml_state __attribute__((weak_import));\n'),
        ('    bool isSlotPinned(int k) const {\n'
         '        if(k>=0 && k<32 && (unconfirmedSlotMask & (1u<<unsigned(k))))return true;\n',
         '    uint32_t currentQuarantinedMask() const {\n'
         '        uint32_t m=directQuarantinedMask;\n'
         '        if(&baldur_dpu_quarantined_slot_mask)m|=baldur_dpu_quarantined_slot_mask();\n'
         '        return m;\n'
         '    }\n'
         '    void quarantineActiveSlots() {\n'
         '        uint32_t m=unconfirmedSlotMask|currentQuarantinedMask();\n'
         '        if(shownSlot>=0 && shownSlot<32)m|=(1u<<unsigned(shownSlot));\n'
         '        if(pendingSlot>=0 && pendingSlot<32)m|=(1u<<unsigned(pendingSlot));\n'
         '        if(stagedSlot>=0 && stagedSlot<32)m|=(1u<<unsigned(stagedSlot));\n'
         '        if(ml) {\n'
         '            const IOInterruptState st=mlLock();\n'
         '            m|=ml->allocatingSlotMask|ml->reservedSlotMask;\n'
         '            for(unsigned l=0;l<native_dpu::kMaxLayers;++l) {\n'
         '                if(ml->shownSlots[l]>=0 && ml->shownSlots[l]<32)m|=(1u<<unsigned(ml->shownSlots[l]));\n'
         '                if(ml->pendingSlots[l]>=0 && ml->pendingSlots[l]<32)m|=(1u<<unsigned(ml->pendingSlots[l]));\n'
         '                if(ml->stagedSlots[l]>=0 && ml->stagedSlots[l]<32)m|=(1u<<unsigned(ml->stagedSlots[l]));\n'
         '            }\n'
         '            mlUnlock(st);\n'
         '        }\n'
         '        directQuarantinedMask|=m;\n'
         '        unconfirmedSlotMask|=m;\n'
         '    }\n'
         '    bool isSlotPinned(int k) const {\n'
         '        if(k>=0 && k<32 && ((unconfirmedSlotMask | currentQuarantinedMask()) & (1u<<unsigned(k))))return true;\n'),
        ('    uint32_t unconfirmedSlotMask;           // no initializer: zero-allocated by IOKit\n',
         '    uint32_t unconfirmedSlotMask;           // no initializer: zero-allocated by IOKit\n'
         '    uint32_t directQuarantinedMask;         // sticky DMA-quarantined slot bitmask; never cleared\n'),
        ('        uint32_t stride;\n'
         '        native_dpu::Geometry geom;\n'
         '        native_dpu::VideoInfo video;\n'
         '        native_dpu::UbwcInfo ubwc;\n'
         '    };\n'
         '    struct ValidatedPlan {',
         '        uint32_t stride;\n'
         '        uint64_t baseOffset;\n'
         '        native_dpu::Geometry geom;\n'
         '        native_dpu::VideoInfo video;\n'
         '        native_dpu::UbwcInfo ubwc;\n'
         '    };\n'
         '    struct ValidatedPlan {'),
        ('    struct LayerCurState {\n'
         '        bool active;\n'
         '        uint32_t format;\n'
         '        uint8_t transfer;\n'
         '        uint32_t stride;\n'
         '        native_dpu::Geometry geom;\n'
         '        native_dpu::VideoInfo video;\n'
         '        native_dpu::UbwcInfo ubwc;\n'
         '    };\n',
         '    struct LayerCurState {\n'
         '        bool active;\n'
         '        uint32_t format;\n'
         '        uint8_t transfer;\n'
         '        uint32_t stride;\n'
         '        native_dpu::Geometry geom;\n'
         '        native_dpu::VideoInfo video;\n'
         '        native_dpu::UbwcInfo ubwc;\n'
         '        uint64_t baseOffset;\n'
         '    };\n'),
        ('                ml->valLayerState[l]={true,lp.format,lp.transfer,\n'
         '                    lp.ubwc.active?lp.ubwc.pixelPitch:lp.stride,lp.geom,lp.video,lp.ubwc};\n',
         '                ml->valLayerState[l]={true,lp.format,lp.transfer,\n'
         '                    lp.ubwc.active?lp.ubwc.pixelPitch:lp.stride,lp.geom,lp.video,lp.ubwc,lp.baseOffset};\n'),
        ('    uint32_t shownStride=0,stagedStride=0;\n',
         '    uint32_t shownStride=0,stagedStride=0;\n'
         '    uint64_t stagedBaseOffset=0;\n'),
        ('        stagedRequest=nullptr;stagedSlot=-1;stagedStride=0;stagedReady=false;\n',
         '        stagedRequest=nullptr;stagedSlot=-1;stagedStride=0;stagedBaseOffset=0;stagedReady=false;\n'),
        ('    uint32_t desiredDirectLayers(const NativeDpuBackendOps **outOps=nullptr) const {\n'
         '        if(outOps)*outOps=nullptr;\n'
         '        unsigned mode=2;PE_parse_boot_argn("dpu-scanout",&mode,sizeof(mode));\n'
         '        if(mode<2 || !&native_ufs_dpu_map || !&native_ufs_dpu_state || !(native_ufs_dpu_state>>31) || !primary)return 1u;\n'
         '        const NativeDpuBackendOps *ops=__atomic_load_n(&gDpuBackendOps,__ATOMIC_ACQUIRE);\n'
         '        if(!ops || !(ops->capabilities & native_dpu::kCapMultiLayer))return 1u;\n'
         '        unsigned dpuLayers=0;\n'
         '        const bool hasDpuLayersArg=PE_parse_boot_argn("dpu-layers",&dpuLayers,sizeof(dpuLayers));\n'
         '        if(!hasDpuLayersArg)dpuLayers=nativeDpuBackendDefaultLayers(ops);\n'
         '        if(dpuLayers>native_dpu::kMaxLayers)dpuLayers=native_dpu::kMaxLayers;\n',
         '    uint32_t desiredDirectLayers(const NativeDpuBackendOps **outOps=nullptr) const {\n'
         '        if(outOps)*outOps=nullptr;\n'
         '        if(native_legacy_rotate_mode()!=0u)return 1u;\n'
         '        unsigned explicitFull=0;\n'
         '        if(PE_parse_boot_argn("baldur-fullframe",&explicitFull,sizeof(explicitFull)) && explicitFull!=0u)return 1u;\n'
         '        unsigned mode=2;PE_parse_boot_argn("dpu-scanout",&mode,sizeof(mode));\n'
         '        if(mode<2 || !&baldur_dpu_ml_map || !&baldur_dpu_ml_state || !(baldur_dpu_ml_state>>31) || !primary)return 1u;\n'
         '        const NativeDpuBackendOps *ops=__atomic_load_n(&gDpuBackendOps,__ATOMIC_ACQUIRE);\n'
         '        if(!ops || !(ops->capabilities & native_dpu::kCapMultiLayer))return 1u;\n'
         '        const uint32_t hwMax=(&baldur_dpu_ml_max_layers)?baldur_dpu_ml_max_layers():nativeDpuBackendDefaultLayers(ops);\n'
         '        unsigned dpuLayers=0;\n'
         '        bool hasDpuLayersArg=PE_parse_boot_argn("baldur-dpu-layers",&dpuLayers,sizeof(dpuLayers));\n'
         '        if(!hasDpuLayersArg)hasDpuLayersArg=PE_parse_boot_argn("dpu-layers",&dpuLayers,sizeof(dpuLayers));\n'
         '        if(!hasDpuLayersArg)dpuLayers=nativeDpuBackendDefaultLayers(ops);\n'
         '        if(dpuLayers>hwMax)dpuLayers=hwMax;\n'
         '        if(dpuLayers>native_dpu::kMaxLayers)dpuLayers=native_dpu::kMaxLayers;\n'),
        ('            // QuartzCore reads "CursorPlane" when CADeviceIsVirtualized == 1 (vmm-present);\n'
         '            // without it cursor_plane stays 0 and WindowServer submits the cursor on layer 0,\n'
         '            // overwriting the desktop surface.\n'
         '            setProperty("CursorPlane",1ULL,32);\n',
         '            // QuartzCore reads "CursorPlane" when CADeviceIsVirtualized == 1 (vmm-present);\n'
         '            // respect baldur-hw-cursor=0 opt-out cleanly.\n'
         '            if(!&baldur_dpu_hw_cursor_enabled || baldur_dpu_hw_cursor_enabled())setProperty("CursorPlane",1ULL,32);\n'
         '            else removeProperty("CursorPlane");\n'),
        ('        setProperty("IOMFBDisableFlip",kOSBooleanTrue);\n'
         '#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS\n'
         '        setProperty("CursorPlane",1ULL,32);\n',
         '        setProperty("IOMFBDisableFlip",kOSBooleanTrue);\n'
         '#if defined(NATIVE_LEGACY_MACOS) && NATIVE_LEGACY_MACOS\n'
         '        if(!&baldur_dpu_hw_cursor_enabled || baldur_dpu_hw_cursor_enabled())setProperty("CursorPlane",1ULL,32);\n'
         '        else removeProperty("CursorPlane");\n'),
        ('        if(mode<2 || !&native_ufs_dpu_map || !&native_ufs_dpu_state || !(native_ufs_dpu_state>>31) || !primary) {\n'
         '            publishOneLayer();return;\n'
         '        }\n'
         '        IODeviceMemory *memory=IODeviceMemory::withRange(0xae01000,0x8f000);\n'
         '        mdpMap=memory?memory->map(kIOMapAnywhere|kIOMapInhibitCache):nullptr;\n'
         '        if(memory)memory->release();\n'
         '        IOWorkLoop *loop=getWorkLoop();\n'
         '        latchTimer=loop?IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::latchFired):nullptr;\n'
         '        fenceTimer=loop?IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::fenceFired):nullptr;\n'
         '        const bool addedFence=fenceTimer && loop && loop->addEventSource(fenceTimer)==kIOReturnSuccess;\n'
         '        const bool addedLatch=addedFence && latchTimer && loop->addEventSource(latchTimer)==kIOReturnSuccess;\n'
         '        if(!mdpMap || !addedLatch) {\n'
         '            if(addedLatch)loop->removeEventSource(latchTimer);\n'
         '            if(addedFence)loop->removeEventSource(fenceTimer);\n'
         '            OSSafeReleaseNULL(mdpMap);OSSafeReleaseNULL(latchTimer);OSSafeReleaseNULL(fenceTimer);\n'
         '            publishOneLayer();return;\n'
         '        }\n'
         '        mdp=reinterpret_cast<volatile uint32_t *>(mdpMap->getVirtualAddress());\n'
         '        const NativeDpuBackendOps *ops=__atomic_load_n(&gDpuBackendOps,__ATOMIC_ACQUIRE);\n',
         '        if(mode<2 || !&baldur_dpu_ml_map || !&baldur_dpu_ml_state || !(baldur_dpu_ml_state>>31) || !primary) {\n'
         '            if(mode<2 && &baldur_dpu_direct_disable)baldur_dpu_direct_disable();\n'
         '            publishOneLayer();return;\n'
         '        }\n'
         '        // SM8850P (TB323FU) MDSS lives at 0x09800000 (owned by BaldurDpu); NEVER touch SM8650 0x0ae01000.\n'
         '        const NativeDpuBackendOps *ops=__atomic_load_n(&gDpuBackendOps,__ATOMIC_ACQUIRE);\n'
         '        if(!ops) {\n'
         '            if(&baldur_dpu_direct_disable)baldur_dpu_direct_disable();\n'
         '            publishOneLayer();return;\n'
         '        }\n'
         '        IOWorkLoop *loop=getWorkLoop();\n'
         '        latchTimer=loop?IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::latchFired):nullptr;\n'
         '        fenceTimer=loop?IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::fenceFired):nullptr;\n'
         '        const bool addedFence=fenceTimer && loop && loop->addEventSource(fenceTimer)==kIOReturnSuccess;\n'
         '        const bool addedLatch=addedFence && latchTimer && loop->addEventSource(latchTimer)==kIOReturnSuccess;\n'
         '        if(!addedLatch) {\n'
         '            if(addedLatch)loop->removeEventSource(latchTimer);\n'
         '            if(addedFence)loop->removeEventSource(fenceTimer);\n'
         '            OSSafeReleaseNULL(latchTimer);OSSafeReleaseNULL(fenceTimer);\n'
         '            if(&baldur_dpu_direct_disable)baldur_dpu_direct_disable();\n'
         '            publishOneLayer();return;\n'
         '        }\n'
         '        mdp=nullptr;\n'),
        ('        unsigned dpuLayers=0;\n'
         '        const bool hasDpuLayersArg=PE_parse_boot_argn("dpu-layers",&dpuLayers,sizeof(dpuLayers));\n'
         '        if(!hasDpuLayersArg)dpuLayers=(backendActive && ops)?nativeDpuBackendDefaultLayers(ops):1u;\n'
         '        if(dpuLayers>native_dpu::kMaxLayers)dpuLayers=native_dpu::kMaxLayers;\n'
         '        const bool wantMulti=backendActive && ops && (ops->capabilities & native_dpu::kCapMultiLayer) && dpuLayers>1u;\n'
         '        const uint32_t pagesCap=wantMulti?native_dpu::kMaxSlotPages:8192u;\n'
         '        directPages=static_cast<uint64_t *>(IOMallocData(size_t(pagesCap)*sizeof(uint64_t)));\n'
         '        if(!directPages) {\n'
         '            if(backendActive && ops && ops->stop)ops->stop(ops->context);\n'
         '            backendActive=false;\n'
         '            loop->removeEventSource(latchTimer);\n'
         '            loop->removeEventSource(fenceTimer);\n'
         '            OSSafeReleaseNULL(mdpMap);OSSafeReleaseNULL(latchTimer);OSSafeReleaseNULL(fenceTimer);\n'
         '            mdp=nullptr;\n'
         '            publishOneLayer();return;\n'
         '        }\n'
         '        directPagesCap=pagesCap;\n'
         '        if(wantMulti) {\n'
         '            MultiLayerState *state=static_cast<MultiLayerState *>(IOMallocZero(sizeof(MultiLayerState)));\n'
         '            IOSimpleLock *lock=state?IOSimpleLockAlloc():nullptr;\n'
         '            if(state && lock) {\n'
         '                state->maxLayers=dpuLayers;\n'
         '                state->slotMask=nativeDpuBackendSlotMask(ops,true);\n'
         '                state->ubwcEnabled=(&native_dpu_ubwc_ready && native_dpu_ubwc_ready());\n'
         '                state->yuvEnabled=((ops->capabilities & native_dpu::kCapYuvNv12P010)!=0) && nativeYuvPlaneBindingsPresent();\n'
         '                state->fp16Enabled=((ops->capabilities & native_dpu::kCapFp16Rgha)!=0);\n'
         '                state->tenBitEnabled=((ops->capabilities & native_dpu::kCap10BitL10r)!=0);\n'
         '                state->planLock=lock;\n'
         '                for(unsigned l=0;l<native_dpu::kMaxLayers;++l) {\n'
         '                    state->shownSlots[l]=-1;\n'
         '                    state->pendingSlots[l]=-1;\n'
         '                    state->stagedSlots[l]=-1;\n'
         '                }\n'
         '                ml=state;\n'
         '                publishMultiLayerProperties();\n'
         '            } else {\n'
         '                if(lock)IOSimpleLockFree(lock);\n'
         '                if(state)IOFree(state,sizeof(MultiLayerState));\n'
         '                publishOneLayer();\n'
         '            }\n'
         '        } else {\n'
         '            publishOneLayer();\n'
         '        }\n',
         '        const uint32_t hwMax=(&baldur_dpu_ml_max_layers)?baldur_dpu_ml_max_layers():((backendActive && ops)?nativeDpuBackendDefaultLayers(ops):1u);\n'
         '        unsigned dpuLayers=0;\n'
         '        bool hasDpuLayersArg=PE_parse_boot_argn("baldur-dpu-layers",&dpuLayers,sizeof(dpuLayers));\n'
         '        if(!hasDpuLayersArg)hasDpuLayersArg=PE_parse_boot_argn("dpu-layers",&dpuLayers,sizeof(dpuLayers));\n'
         '        if(!hasDpuLayersArg)dpuLayers=(backendActive && ops)?nativeDpuBackendDefaultLayers(ops):1u;\n'
         '        unsigned explicitFull=0;\n'
         '        if(native_legacy_rotate_mode()!=0u || (PE_parse_boot_argn("baldur-fullframe",&explicitFull,sizeof(explicitFull)) && explicitFull!=0u))dpuLayers=1u;\n'
         '        if(dpuLayers>hwMax)dpuLayers=hwMax;\n'
         '        if(dpuLayers>native_dpu::kMaxLayers)dpuLayers=native_dpu::kMaxLayers;\n'
         '        const bool wantMulti=backendActive && ops && (ops->capabilities & native_dpu::kCapMultiLayer) && dpuLayers>1u;\n'
         '        if(!wantMulti) {\n'
         '            if(backendActive && ops && ops->stop)ops->stop(ops->context);\n'
         '            backendActive=false;\n'
         '            loop->removeEventSource(latchTimer);\n'
         '            loop->removeEventSource(fenceTimer);\n'
         '            OSSafeReleaseNULL(latchTimer);OSSafeReleaseNULL(fenceTimer);\n'
         '            if(&baldur_dpu_direct_disable)baldur_dpu_direct_disable();\n'
         '            publishOneLayer();return;\n'
         '        }\n'
         '        const uint32_t pagesCap=8192u;\n'
         '        directPages=static_cast<uint64_t *>(IOMallocData(size_t(pagesCap)*sizeof(uint64_t)));\n'
         '        if(!directPages) {\n'
         '            if(backendActive && ops && ops->stop)ops->stop(ops->context);\n'
         '            backendActive=false;\n'
         '            loop->removeEventSource(latchTimer);\n'
         '            loop->removeEventSource(fenceTimer);\n'
         '            OSSafeReleaseNULL(mdpMap);OSSafeReleaseNULL(latchTimer);OSSafeReleaseNULL(fenceTimer);\n'
         '            mdp=nullptr;\n'
         '            if(&baldur_dpu_direct_disable)baldur_dpu_direct_disable();\n'
         '            publishOneLayer();return;\n'
         '        }\n'
         '        directPagesCap=pagesCap;\n'
         '        MultiLayerState *state=static_cast<MultiLayerState *>(IOMallocZero(sizeof(MultiLayerState)));\n'
         '        IOSimpleLock *lock=state?IOSimpleLockAlloc():nullptr;\n'
         '        if(!state || !lock) {\n'
         '            if(lock)IOSimpleLockFree(lock);\n'
         '            if(state)IOFree(state,sizeof(MultiLayerState));\n'
         '            IOFreeData(directPages,size_t(pagesCap)*sizeof(uint64_t));directPages=nullptr;directPagesCap=0;\n'
         '            if(backendActive && ops && ops->stop)ops->stop(ops->context);\n'
         '            backendActive=false;\n'
         '            loop->removeEventSource(latchTimer);\n'
         '            loop->removeEventSource(fenceTimer);\n'
         '            OSSafeReleaseNULL(latchTimer);OSSafeReleaseNULL(fenceTimer);\n'
         '            if(&baldur_dpu_direct_disable)baldur_dpu_direct_disable();\n'
         '            publishOneLayer();return;\n'
         '        }\n'
         '        state->maxLayers=dpuLayers;\n'
         '        state->slotMask=nativeDpuBackendSlotMask(ops,true);\n'
         '        state->ubwcEnabled=(&native_dpu_ubwc_ready && native_dpu_ubwc_ready());\n'
         '        state->yuvEnabled=((ops->capabilities & native_dpu::kCapYuvNv12P010)!=0) && nativeYuvPlaneBindingsPresent();\n'
         '        state->fp16Enabled=((ops->capabilities & native_dpu::kCapFp16Rgha)!=0);\n'
         '        state->tenBitEnabled=((ops->capabilities & native_dpu::kCap10BitL10r)!=0);\n'
         '        state->planLock=lock;\n'
         '        for(unsigned l=0;l<native_dpu::kMaxLayers;++l) {\n'
         '            state->shownSlots[l]=-1;\n'
         '            state->pendingSlots[l]=-1;\n'
         '            state->stagedSlots[l]=-1;\n'
         '        }\n'
         '        ml=state;\n'
         '        publishMultiLayerProperties();\n'),
        ('    void flip(uint32_t iova,uint32_t stride,const DirectSlot *slot=nullptr) {\n',
         '    bool flip(uint32_t iova,uint32_t stride,const DirectSlot *slot=nullptr) {\n'),
        ('        if(ubwc.active) {\n'
         '            // Never scan out compressed UBWC pixels on the linear fallback register path.\n'
         '            return;\n'
         '        }\n'
         '        for(uint32_t vig:kVig){mdp[(vig+0x14)/4]=iova;mdp[(vig+0x24)/4]=effStride&0xffff;}\n',
         '        if(ubwc.active || !mdp) {\n'
         '            // Never scan out compressed UBWC or silently succeed when mdp is null.\n'
         '            hasBackendLayout=false;\n'
         '            return false;\n'
         '        }\n'
         '        for(uint32_t vig:kVig){mdp[(vig+0x14)/4]=iova;mdp[(vig+0x24)/4]=effStride&0xffff;}\n'),
        ('        for(unsigned k=0;k<maxSlots;++k) {\n'
         '            if(!(allowedMask & (1u<<k)))continue;\n'
         '            if(pool[k].surface==surface && pool[k].memory==memory) {\n',
         '        const uint32_t qMask0=currentQuarantinedMask();\n'
         '        for(unsigned k=0;k<maxSlots;++k) {\n'
         '            if(!(allowedMask & (1u<<k)))continue;\n'
         '            if(qMask0 & (1u<<k))continue;\n'
         '            if(pool[k].surface==surface && pool[k].memory==memory && pool[k].iova!=0u) {\n'),
        ('        if(pick<0)return -1;\n'
         '        DirectSlot &slot=pool[pick];\n'
         '        if(slot.surface) {\n'
         '            if(ml)mlClearSlotAnchor(unsigned(pick));\n'
         '            if(&native_dpu_set_scanout_slot)native_dpu_set_scanout_slot(unsigned(pick),0u);\n'
         '            if(slot.compMemory){slot.compMemory->complete();OSSafeReleaseNULL(slot.compMemory);}\n'
         '            else if(slot.memory){slot.memory->complete();}\n'
         '            OSSafeReleaseNULL(slot.memory);OSSafeReleaseNULL(slot.surface);\n'
         '            slot={};\n'
         '            native_legacy_direct[6]=native_legacy_direct[6]+1;\n'
         '        }\n',
         '        if(pick<0 || isSlotPinned(pick))return -1;\n'
         '        DirectSlot &slot=pool[pick];\n'
         '        DirectSlot oldSlot=slot;\n'),
        ('        const uint32_t iova=ok?native_ufs_dpu_map(unsigned(pick),directPages,count):0;\n'
         '        if(!iova) {\n'
         '            if(compMem){compMem->complete();compMem->release();}\n'
         '            else memory->complete();\n'
         '            native_legacy_direct[2]=native_legacy_direct[2]+1;\n'
         '            return ubwc.active?-2:-1;\n'
         '        }\n'
         '        surface->retain();memory->retain();\n',
         '        const uint32_t iova=ok?baldur_dpu_ml_map(unsigned(pick),directPages,count):0;\n'
         '        if(!iova) {\n'
         '            if(&baldur_dpu_quarantined_slot_mask)directQuarantinedMask|=baldur_dpu_quarantined_slot_mask();\n'
         '            const bool pickQuarantined=(currentQuarantinedMask() & (1u<<unsigned(pick)))!=0u;\n'
         '            slot.iova=0u;\n'
         '            if(!pickQuarantined && oldSlot.surface) {\n'
         '                if(ml)mlClearSlotAnchor(unsigned(pick));\n'
         '                if(&native_dpu_set_scanout_slot)native_dpu_set_scanout_slot(unsigned(pick),0u);\n'
         '                if(oldSlot.compMemory){oldSlot.compMemory->complete();OSSafeReleaseNULL(oldSlot.compMemory);}\n'
         '                else if(oldSlot.memory){oldSlot.memory->complete();}\n'
         '                OSSafeReleaseNULL(oldSlot.memory);OSSafeReleaseNULL(oldSlot.surface);\n'
         '                slot={};\n'
         '            }\n'
         '            if(compMem){compMem->complete();compMem->release();}\n'
         '            else memory->complete();\n'
         '            native_legacy_direct[2]=native_legacy_direct[2]+1;\n'
         '            return ubwc.active?-2:-1;\n'
         '        }\n'
         '        surface->retain();memory->retain();\n'
         '        if(oldSlot.surface) {\n'
         '            if(ml)mlClearSlotAnchor(unsigned(pick));\n'
         '            if(&native_dpu_set_scanout_slot)native_dpu_set_scanout_slot(unsigned(pick),0u);\n'
         '            if(oldSlot.compMemory){oldSlot.compMemory->complete();OSSafeReleaseNULL(oldSlot.compMemory);}\n'
         '            else if(oldSlot.memory){oldSlot.memory->complete();}\n'
         '            OSSafeReleaseNULL(oldSlot.memory);OSSafeReleaseNULL(oldSlot.surface);\n'
         '            native_legacy_direct[6]=native_legacy_direct[6]+1;\n'
         '        }\n'),
        ('        const int slot=stagedSlot;\n'
         '        const uint32_t stride=stagedStride;\n'
         '        if(phase1) {\n'
         '            pendingContentHash=stagedContentHash;\n'
         '            pendingObs5FrameId=stagedObs5FrameId;\n'
         '            pendingDigestFlags=stagedDigestFlags;\n'
         '            pendingFlipSubmitUs=nowUs();\n'
         '            pendingFenceWaitUs=stagedFenceWaitUs;\n'
         '        }\n'
         '        pendingE1=stagedE1;\n'
         '        clearStaged();\n'
         '        native_legacy_swap_stage(1);\n'
         '        flip(directSlots[slot].iova,stride,&directSlots[slot]);directBoot=false;\n',
         '        const int slot=stagedSlot;\n'
         '        const uint32_t stride=stagedStride;\n'
         '        const uint64_t baseOffset=stagedBaseOffset;\n'
         '        if(phase1) {\n'
         '            pendingContentHash=stagedContentHash;\n'
         '            pendingObs5FrameId=stagedObs5FrameId;\n'
         '            pendingDigestFlags=stagedDigestFlags;\n'
         '            pendingFlipSubmitUs=nowUs();\n'
         '            pendingFenceWaitUs=stagedFenceWaitUs;\n'
         '        }\n'
         '        pendingE1=stagedE1;\n'
         '        clearStaged();\n'
         '        uint32_t planeIova=0;\n'
         '        const bool iovaOk=directSlots[slot].memory &&\n'
         '            baldur_gop_plane_iova(directSlots[slot].iova,baseOffset,directSlots[slot].memory->getLength(),&planeIova);\n'
         '        native_legacy_swap_stage(1);\n'
         '        if(!iovaOk || !flip(planeIova,stride,&directSlots[slot])) {\n'
         '            untake(request);\n'
         '            directOn=false;backendActive=false;\n'
         '            if(&baldur_dpu_direct_disable)baldur_dpu_direct_disable();\n'
         '            transferred=false;kickSwapQueue();return;\n'
         '        }\n'
         '        directBoot=false;\n'),
        ('        const uint64_t sourceStride=native_legacy_surface_stride(surface);\n'
         '        const uint64_t allocation=native_legacy_surface_allocation(surface);\n'
         '        const uint32_t format=native_legacy_surface_format(surface),planes=native_legacy_surface_planes(surface);\n'
         '        if(!memory || !memory->metaCast("IOMemoryDescriptor") ||\n'
         '           !native_legacy_surface_bounds(width,height,sourceStride,allocation,memory->getLength()) ||\n'
         '           native_legacy_surface_width(surface)<width || native_legacy_surface_height(surface)<height ||\n'
         '           !nativeBgra(format,planes))return;\n'
         '        const int slot=directSlot(surface,memory);\n'
         '        if(slot<0 || slot==shownSlot || slot==pendingSlot)return;\n'
         '        noteSurface(surface,memory);\n'
         '        stagedRequest=next;\n'
         '        stagedSlot=slot;\n'
         '        stagedStride=uint32_t(sourceStride);\n',
         '        const uint64_t sourceStride=native_legacy_surface_stride(surface);\n'
         '        const uint64_t sourceBaseOffset=native_legacy_surface_base_offset(surface);\n'
         '        const uint64_t allocation=native_legacy_surface_allocation(surface);\n'
         '        const uint32_t format=native_legacy_surface_format(surface),planes=native_legacy_surface_planes(surface);\n'
         '        if(!memory || !memory->metaCast("IOMemoryDescriptor") ||\n'
         '           sourceBaseOffset==UINT64_MAX || (sourceBaseOffset&3ull) ||\n'
         '           !native_legacy_surface_bounds(width,height,sourceStride,allocation,memory->getLength()) ||\n'
         '           !baldur_gop_plane_span(sourceBaseOffset,sourceStride,height,memory->getLength(),nullptr,nullptr) ||\n'
         '           native_legacy_surface_width(surface)<width || native_legacy_surface_height(surface)<height ||\n'
         '           !nativeBgra(format,planes))return;\n'
         '        const int slot=directSlot(surface,memory);\n'
         '        if(slot<0 || slot==shownSlot || slot==pendingSlot)return;\n'
         '        noteSurface(surface,memory);\n'
         '        stagedRequest=next;\n'
         '        stagedSlot=slot;\n'
         '        stagedStride=uint32_t(sourceStride);\n'
         '        stagedBaseOffset=sourceBaseOffset;\n'),
        ('        flip(bootIova,bootStride);\n'
         '        hasBackendLayout=false;\n'
         '        shownSlot=-1;\n',
         '        const NativeDpuBackendOps *toBootOps=__atomic_load_n(&gDpuBackendOps,__ATOMIC_ACQUIRE);\n'
         '        const bool toBootOk=(backendActive && toBootOps && toBootOps->blank)\n'
         '            ? toBootOps->blank(toBootOps->context,true)\n'
         '            : flip(bootIova,bootStride);\n'
         '        if(!toBootOk) {\n'
         '            quarantineActiveSlots();\n'
         '            hasBackendLayout=false;directOn=false;backendActive=false;\n'
         '            if(&baldur_dpu_direct_disable)baldur_dpu_direct_disable();\n'
         '            return;\n'
         '        }\n'
         '        if(&baldur_dpu_quarantined_slot_mask) {\n'
         '            const uint32_t q=baldur_dpu_quarantined_slot_mask();\n'
         '            directQuarantinedMask|=q;\n'
         '            unconfirmedSlotMask|=q;\n'
         '        }\n'
         '        hasBackendLayout=false;\n'
         '        shownSlot=-1;\n'),
        ('            if(stopDetachPending) {\n'
         '                for(unsigned k=0;k<MultiLayerState::kMaxSlots;++k)if(ml->slots[k].surface){hasPinned=true;break;}\n'
         '            }\n',
         '            if(stopDetachPending || currentQuarantinedMask()) {\n'
         '                for(unsigned k=0;k<MultiLayerState::kMaxSlots;++k)if(ml->slots[k].surface){hasPinned=true;break;}\n'
         '            }\n'),
        ('            if(d->backendActive && hwReady) {\n'
         '                if(const NativeDpuBackendOps *ops=__atomic_load_n(&gDpuBackendOps,__ATOMIC_ACQUIRE)) {\n'
         '                    if(ops->stop)ops->stop(ops->context);\n'
         '                }\n'
         '                d->backendActive=false;\n'
         '                d->hasBackendLayout=false;\n'
         '            }\n'
         '            const bool detached=(!d->backendActive && d->directBoot && !hadActiveLatch);\n'
         '            if(d->ml) {\n'
         '                d->resetMultiLayerOnCancel();\n'
         '                if(detached) {\n'
         '                    d->mlClearAllSlotAnchors();\n'
         '                    for(unsigned k=0;k<MultiLayerState::kMaxSlots;++k) {\n'
         '                        if(&native_dpu_set_scanout_slot)native_dpu_set_scanout_slot(k,0u);\n'
         '                        DirectSlot &s=d->ml->slots[k];\n'
         '                        if(s.surface) {\n'
         '                            if(s.compMemory){s.compMemory->complete();OSSafeReleaseNULL(s.compMemory);}\n'
         '                            else if(s.memory){s.memory->complete();}\n'
         '                            OSSafeReleaseNULL(s.memory);\n'
         '                            OSSafeReleaseNULL(s.surface);\n'
         '                            s={};\n'
         '                        }\n'
         '                    }\n'
         '                } else {\n'
         '                    d->stopDetachPending=true;\n'
         '                    IOLog("NativeLegacyDisplay: deferring slot release and backend stop while display is unready\\n");\n'
         '                }\n'
         '                const IOInterruptState st=d->mlLock();\n'
         '                for(unsigned l=0;l<native_dpu::kMaxLayers;++l) {\n'
         '                    if(detached)d->ml->shownSlots[l]=-1;\n'
         '                    d->ml->curLayerState[l]={};\n'
         '                    d->ml->nextLayerState[l]={};\n'
         '                    d->ml->valLayerState[l]={};\n'
         '                }\n'
         '                d->ml->curBackground=d->ml->nextBackground=d->ml->valBackground=0u;\n'
         '                d->mlUnlock(st);\n'
         '            } else if(detached) {\n'
         '                for(unsigned k=0;k<kDirectSlots;++k) {\n'
         '                    if(&native_dpu_set_scanout_slot)native_dpu_set_scanout_slot(k,0u);\n'
         '                }\n'
         '            } else {\n'
         '                d->stopDetachPending=true;\n'
         '            }\n'
         '            if(detached)d->unconfirmedSlotMask=0u;\n',
         '            if(d->backendActive && hwReady) {\n'
         '                if(const NativeDpuBackendOps *ops=__atomic_load_n(&gDpuBackendOps,__ATOMIC_ACQUIRE)) {\n'
         '                    if(ops->blank && !ops->blank(ops->context,true)) {\n'
         '                        d->quarantineActiveSlots();\n'
         '                        d->directBoot=false;\n'
         '                    }\n'
         '                    if(ops->stop)ops->stop(ops->context);\n'
         '                }\n'
         '                d->backendActive=false;\n'
         '                d->hasBackendLayout=false;\n'
         '            }\n'
         '            const uint32_t qMask=d->currentQuarantinedMask();\n'
         '            d->directQuarantinedMask|=qMask;\n'
         '            const bool detached=(!d->backendActive && d->directBoot && !hadActiveLatch);\n'
         '            if(d->ml) {\n'
         '                d->resetMultiLayerOnCancel();\n'
         '                if(detached) {\n'
         '                    bool keptQuarantined=false;\n'
         '                    for(unsigned k=0;k<MultiLayerState::kMaxSlots;++k) {\n'
         '                        if(qMask & (1u<<k)) {\n'
         '                            if(d->ml->slots[k].surface)keptQuarantined=true;\n'
         '                            continue;\n'
         '                        }\n'
         '                        d->mlClearSlotAnchor(k);\n'
         '                        if(&native_dpu_set_scanout_slot)native_dpu_set_scanout_slot(k,0u);\n'
         '                        DirectSlot &s=d->ml->slots[k];\n'
         '                        if(s.surface) {\n'
         '                            if(s.compMemory){s.compMemory->complete();OSSafeReleaseNULL(s.compMemory);}\n'
         '                            else if(s.memory){s.memory->complete();}\n'
         '                            OSSafeReleaseNULL(s.memory);\n'
         '                            OSSafeReleaseNULL(s.surface);\n'
         '                            s={};\n'
         '                        }\n'
         '                    }\n'
         '                    if(keptQuarantined) {\n'
         '                        d->stopDetachPending=true;\n'
         '                        IOLog("NativeLegacyDisplay: retaining quarantined multi-layer slots on stop (mask=0x%08x)\\n",qMask);\n'
         '                    }\n'
         '                } else {\n'
         '                    d->quarantineActiveSlots();\n'
         '                    d->stopDetachPending=true;\n'
         '                    IOLog("NativeLegacyDisplay: deferring slot release and backend stop while display is unready\\n");\n'
         '                }\n'
         '                const IOInterruptState st=d->mlLock();\n'
         '                for(unsigned l=0;l<native_dpu::kMaxLayers;++l) {\n'
         '                    if(detached && (d->ml->shownSlots[l]<0 || !(qMask & (1u<<unsigned(d->ml->shownSlots[l])))))d->ml->shownSlots[l]=-1;\n'
         '                    d->ml->curLayerState[l]={};\n'
         '                    d->ml->nextLayerState[l]={};\n'
         '                    d->ml->valLayerState[l]={};\n'
         '                }\n'
         '                d->ml->curBackground=d->ml->nextBackground=d->ml->valBackground=0u;\n'
         '                d->mlUnlock(st);\n'
         '            } else if(detached) {\n'
         '                for(unsigned k=0;k<kDirectSlots;++k) {\n'
         '                    if(qMask & (1u<<k))continue;\n'
         '                    if(&native_dpu_set_scanout_slot)native_dpu_set_scanout_slot(k,0u);\n'
         '                }\n'
         '                if(qMask)d->stopDetachPending=true;\n'
         '            } else {\n'
         '                d->quarantineActiveSlots();\n'
         '                d->stopDetachPending=true;\n'
         '            }\n'
         '            if(detached)d->unconfirmedSlotMask=d->directQuarantinedMask;\n'),
        ('                    (void)ops->blank(ops->context,true);\n'
         '                    shownSlot=-1;\n'
         '                    {\n'
         '                        const IOInterruptState st=mlLock();\n'
         '                        directBoot=true;\n'
         '                        for(unsigned l=0;l<native_dpu::kMaxLayers;++l) {\n'
         '                            ml->shownSlots[l]=-1;\n'
         '                            ml->pendingSlots[l]=-1;\n'
         '                            ml->stagedSlots[l]=-1;\n'
         '                            ml->curLayerState[l]={};\n'
         '                            ml->nextLayerState[l]={};\n'
         '                        }\n'
         '                        ml->curBackground=0u;\n'
         '                        ml->nextBackground=0u;\n'
         '                        ml->reservedSlotMask=0u;\n'
         '                        ml->pendingHasCounter=false;\n'
         '                        ml->pendingActiveCount=0u;\n'
         '                        ml->activeRequest=nullptr;\n'
         '                        mlSyncValidatedStateLocked();\n'
         '                        mlUnlock(st);\n'
         '                    }\n'
         '                    if(wasLive)native_legacy_direct[8]=native_legacy_direct[8]+1;\n',
         '                    if(!ops->blank(ops->context,true)) {\n'
         '                        quarantineActiveSlots();\n'
         '                        hasBackendLayout=false;directOn=false;backendActive=false;\n'
         '                        if(&baldur_dpu_direct_disable)baldur_dpu_direct_disable();\n'
         '                        native_legacy_transfer_observed(kIOReturnNotReady,request,0);\n'
         '                        transferred=true;finishTransfer(request,true,mach_absolute_time());\n'
         '                        mlSyncValidatedState();\n'
         '                        return true;\n'
         '                    }\n'
         '                    if(&baldur_dpu_quarantined_slot_mask) {\n'
         '                        const uint32_t q=baldur_dpu_quarantined_slot_mask();\n'
         '                        directQuarantinedMask|=q;\n'
         '                        unconfirmedSlotMask|=q;\n'
         '                    }\n'
         '                    shownSlot=-1;\n'
         '                    {\n'
         '                        const IOInterruptState st=mlLock();\n'
         '                        directBoot=true;\n'
         '                        for(unsigned l=0;l<native_dpu::kMaxLayers;++l) {\n'
         '                            ml->shownSlots[l]=-1;\n'
         '                            ml->pendingSlots[l]=-1;\n'
         '                            ml->stagedSlots[l]=-1;\n'
         '                            ml->curLayerState[l]={};\n'
         '                            ml->nextLayerState[l]={};\n'
         '                        }\n'
         '                        ml->curBackground=0u;\n'
         '                        ml->nextBackground=0u;\n'
         '                        ml->reservedSlotMask=0u;\n'
         '                        ml->pendingHasCounter=false;\n'
         '                        ml->pendingActiveCount=0u;\n'
         '                        ml->activeRequest=nullptr;\n'
         '                        mlSyncValidatedStateLocked();\n'
         '                        mlUnlock(st);\n'
         '                    }\n'
         '                    if(wasLive)native_legacy_direct[8]=native_legacy_direct[8]+1;\n'),
        ('    bool kickOnceMultiLayer(const OriginalLegacySwapRequest *request) {\n'
         '        if(!ml || !request)return false;\n'
         '        if(latchRequest){stat(5);return true;}\n'
         '        ValidatedPlan plan={};\n'
         '        if(!mlCopyValidatedPlan(request,&plan)) {\n'
         '            if(!mlAdoptUnvalidatedSwap(request) || !mlCopyValidatedPlan(request,&plan)) {\n'
         '                native_legacy_transfer_observed(kIOReturnSuccess,request,0);\n'
         '                transferred=true;\n'
         '                finishTransfer(request,true,mach_absolute_time());\n'
         '                return true;\n'
         '            }\n'
         '        }\n',
         '    bool handleUnadoptedMlSwap(const OriginalLegacySwapRequest *request) {\n'
         '        if(!request)return false;\n'
         '        auto bytes=reinterpret_cast<const unsigned char *>(request);\n'
         '        OSObject *surfaces[4]={};memcpy(surfaces,bytes+kRequestSurfaces,sizeof(surfaces));\n'
         '        const bool noSurfaces=!surfaces[0] && !surfaces[1] && !surfaces[2] && !surfaces[3];\n'
         '        uint32_t updated=0u,background=0u;\n'
         '        memcpy(&updated,bytes+kRequestMasks,4);\n'
         '        memcpy(&background,bytes+kRequestMasks+8,4);\n'
         '        uint32_t resolvedBg=(updated & 0x80000000u)?background:(ml?ml->curBackground:0u);\n'
         '        bool anyActiveLayer=false;\n'
         '        if(ml && noSurfaces) {\n'
         '            for(unsigned l=0;l<native_dpu::kMaxLayers;++l) {\n'
         '                const bool disableLayer=(((updated>>l)&1u)!=0u);\n'
         '                if(!disableLayer && ml->curLayerState[l].active)anyActiveLayer=true;\n'
         '            }\n'
         '        }\n'
         '        if(noSurfaces && !anyActiveLayer && (resolvedBg & 0x00ffffffu)!=0u) {\n'
         '            PE_Video solid={};\n'
         '            uint32_t sw=0,sh=0;getDisplayDimensions(&sw,&sh);\n'
         '            const uint32_t bgPx=0xff000000u | (resolvedBg & 0x00ffffffu);\n'
         '            const bool solidReady=bootMapping && !PE_current_console(&solid) &&\n'
         '                solid.v_baseAddr==bootMapping->getPhysicalAddress() &&\n'
         '                native_legacy_logical_width((uint32_t)solid.v_width,(uint32_t)solid.v_height)==sw &&\n'
         '                native_legacy_logical_height((uint32_t)solid.v_width,(uint32_t)solid.v_height)==sh &&\n'
         '                solid.v_depth==32 && !solid.v_rotate &&\n'
         '                native_legacy_surface_bounds((uint32_t)solid.v_width,(uint32_t)solid.v_height,solid.v_rowBytes,bootMapping->getLength(),bootMapping->getLength()) &&\n'
         '                native_legacy_fill_pixels(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
         '                    bootMapping->getLength(),solid.v_rowBytes,(uint32_t)solid.v_width,(uint32_t)solid.v_height,bgPx);\n'
         '            if(solidReady) {\n'
         '                __asm__ volatile("dsb sy" ::: "memory");\n'
         '                directToBoot();\n'
         '                if(directBoot) {\n'
         '                    hasBackendLayout=false;shadowValid=false;\n'
         '                    if(ml)ml->curBackground=resolvedBg;\n'
         '                    noteScanTaken(request,&scanBlank);\n'
         '                    transferred=true;\n'
         '                    native_legacy_transfer_observed(kIOReturnSuccess,request,uint64_t(sw)*sh*4);\n'
         '                    finishTransfer(request,false,mach_absolute_time());\n'
         '                    return true;\n'
         '                }\n'
         '            }\n'
         '            native_legacy_direct[7]=native_legacy_direct[7]+1;\n'
         '            native_legacy_transfer_observed(kIOReturnUnsupported,request,0);\n'
         '            transferred=true;\n'
         '            finishTransfer(request,true,mach_absolute_time());\n'
         '            return true;\n'
         '        }\n'
         '        native_legacy_transfer_observed(kIOReturnSuccess,request,0);\n'
         '        transferred=true;\n'
         '        finishTransfer(request,true,mach_absolute_time());\n'
         '        return true;\n'
         '    }\n'
         '    bool kickOnceMultiLayer(const OriginalLegacySwapRequest *request) {\n'
         '        if(!ml || !request)return false;\n'
         '        if(latchRequest){stat(5);return true;}\n'
         '        ValidatedPlan plan={};\n'
         '        if(!mlCopyValidatedPlan(request,&plan)) {\n'
         '            if(!mlAdoptUnvalidatedSwap(request) || !mlCopyValidatedPlan(request,&plan)) {\n'
         '                return handleUnadoptedMlSwap(request);\n'
         '            }\n'
         '        }\n'),
        ('        if(!isValidated(request)) {\n'
         '            if(!ml){stat(4);return;}\n'
         '            if(!mlAdoptUnvalidatedSwap(request)) {\n'
         '                stat(4);\n'
         '                native_legacy_transfer_observed(kIOReturnSuccess,request,0);\n'
         '                transferred=true;\n'
         '                finishTransfer(request,true,mach_absolute_time());\n'
         '                return;\n'
         '            }\n'
         '        }\n',
         '        if(!isValidated(request)) {\n'
         '            if(!ml){stat(4);return;}\n'
         '            if(!mlAdoptUnvalidatedSwap(request)) {\n'
         '                stat(4);\n'
         '                (void)handleUnadoptedMlSwap(request);\n'
         '                return;\n'
         '            }\n'
         '        }\n'),
        ('            ml->pendingHasCounter=false;\n'
         '            ml->pendingStartCounter=0u;\n'
         '            if(armedVblankForCounter && !vsyncWanted() && !latchRequest) {\n'
         '                (void)armVblankFor(vblankOwnerId,false);\n'
         '            }\n'
         '            transferred=true;finishTransfer(request,true,mach_absolute_time());\n'
         '            mlSyncValidatedState();\n'
         '            return true;\n',
         '            ml->pendingHasCounter=false;\n'
         '            ml->pendingStartCounter=0u;\n'
         '            if(armedVblankForCounter && !vsyncWanted() && !latchRequest) {\n'
         '                (void)armVblankFor(vblankOwnerId,false);\n'
         '            }\n'
         '            // Fallback for 0-layer non-black solid color when backend present() rejected count=0:\n'
         '            // draw the solid color onto the boot framebuffer and withdraw to boot panel instead of\n'
         '            // silently claiming finishTransfer success while dropping the frame.\n'
         '            PE_Video solid={};\n'
         '            uint32_t sw=0,sh=0;getDisplayDimensions(&sw,&sh);\n'
         '            const uint32_t bgPx=0xff000000u | (plan.background & 0x00ffffffu);\n'
         '            const bool solidReady=bootMapping && !PE_current_console(&solid) &&\n'
         '                solid.v_baseAddr==bootMapping->getPhysicalAddress() &&\n'
         '                native_legacy_logical_width((uint32_t)solid.v_width,(uint32_t)solid.v_height)==sw &&\n'
         '                native_legacy_logical_height((uint32_t)solid.v_width,(uint32_t)solid.v_height)==sh &&\n'
         '                solid.v_depth==32 && !solid.v_rotate &&\n'
         '                native_legacy_surface_bounds((uint32_t)solid.v_width,(uint32_t)solid.v_height,solid.v_rowBytes,bootMapping->getLength(),bootMapping->getLength()) &&\n'
         '                native_legacy_fill_pixels(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
         '                    bootMapping->getLength(),solid.v_rowBytes,(uint32_t)solid.v_width,(uint32_t)solid.v_height,bgPx);\n'
         '            if(solidReady) {\n'
         '                __asm__ volatile("dsb sy" ::: "memory");\n'
         '                directToBoot();\n'
         '                if(directBoot) {\n'
         '                    hasBackendLayout=false;shadowValid=false;\n'
         '                    noteScanTaken(request,&scanBlank);\n'
         '                    transferred=true;\n'
         '                    native_legacy_transfer_observed(kIOReturnSuccess,request,uint64_t(sw)*sh*4);\n'
         '                    finishTransfer(request,false,mach_absolute_time());\n'
         '                    return true;\n'
         '                }\n'
         '            }\n'
         '            native_legacy_direct[7]=native_legacy_direct[7]+1;\n'
         '            native_legacy_transfer_observed(kIOReturnUnsupported,request,0);\n'
         '            transferred=true;finishTransfer(request,true,mach_absolute_time());\n'
         '            mlSyncValidatedState();\n'
         '            return true;\n'),
        ('                        if(plan.blank) {\n'
         '                            if(updated & 0x8000000fu) {\n'
         '                                // Only a black 0-layer blank signals panel-off (reason 5); non-black solid\n'
         '                                // background wakes must keep backlight on and clear native_legacy_panel_off.\n'
         '                                reason=((plan.background & 0x00ffffffu)==0u)?5u:0u;\n'
         '                                accepted=true;\n'
         '                            } else {\n'
         '                                reason=2;\n'
         '                            }\n'
         '                        } else {\n',
         '                        if(plan.blank) {\n'
         '                            if(updated & 0x8000000fu) {\n'
         '                                if((plan.background & 0x00ffffffu)==0u) {\n'
         '                                    // Only a black 0-layer blank signals panel-off (reason 5).\n'
         '                                    reason=5u;\n'
         '                                    accepted=true;\n'
         '                                } else {\n'
         '                                    // Reject 0-layer non-black solid color frames from direct ML scanout\n'
         '                                    // so WindowServer composes a real surface / CPU fallback instead of\n'
         '                                    // submitting count=0 to Present and dropping the frame.\n'
         '                                    reason=3u;\n'
         '                                    accepted=false;\n'
         '                                }\n'
         '                            } else {\n'
         '                                reason=2;\n'
         '                            }\n'
         '                        } else {\n'),
        ('            plan.blank=(plan.activeMask==0u);\n'
         '            if(!plan.blank) {\n',
         '            plan.blank=(plan.activeMask==0u);\n'
         '            if(plan.blank && (plan.background & 0x00ffffffu)!=0u)return false;\n'
         '            if(!plan.blank) {\n'),
        ('                plan.layers[l].stride=cur.stride;\n'
         '                plan.layers[l].geom=cur.geom;\n',
         '                plan.layers[l].stride=cur.stride;\n'
         '                plan.layers[l].baseOffset=cur.baseOffset;\n'
         '                plan.layers[l].geom=cur.geom;\n'),
        ('                ld.stride=cur.stride;\n'
         '                ld.iova=ds.iova;\n',
         '                ld.stride=cur.stride;\n'
         '                uint32_t curIova=ds.iova;\n'
         '                if(cur.baseOffset && (!ds.memory || !baldur_gop_plane_iova(ds.iova,cur.baseOffset,ds.memory->getLength(),&curIova))){ok=false;break;}\n'
         '                ld.iova=curIova;\n'),
        ('            ld.iova=ds.iova;\n'
         '            const bool pitchOk=ds.compMemory?(plan.layers[l].stride<=ds.ubwc.pixelPitch):(plan.layers[l].stride==ds.ubwc.pixelPitch);\n',
         '            uint32_t layerIova=ds.iova;\n'
         '            if(!isVid && plan.layers[l].baseOffset && !baldur_gop_plane_iova(ds.iova,plan.layers[l].baseOffset,mem->getLength(),&layerIova)){ok=false;break;}\n'
         '            ld.iova=layerIova;\n'
         '            const bool pitchOk=ds.compMemory?(plan.layers[l].stride<=ds.ubwc.pixelPitch):(plan.layers[l].stride==ds.ubwc.pixelPitch);\n'),
        ('                        ml->nextLayerState[l]={true,descs[l].format,descs[l].transfer,descs[l].stride,\n'
         '                                               descs[l].geom,descs[l].video,descs[l].ubwc};\n',
         '                        ml->nextLayerState[l]={true,descs[l].format,descs[l].transfer,descs[l].stride,\n'
         '                                               descs[l].geom,descs[l].video,descs[l].ubwc,plan.layers[l].baseOffset};\n'),
        ('                            plan.layers[l].stride=prevState[l].stride;\n'
         '                            plan.layers[l].geom=prevState[l].geom;\n',
         '                            plan.layers[l].stride=prevState[l].stride;\n'
         '                            plan.layers[l].baseOffset=prevState[l].baseOffset;\n'
         '                            plan.layers[l].geom=prevState[l].geom;\n'),
        ('                            const bool fmtOk=nativeDirectRgbFormat(format,planes,ml->tenBitEnabled,ml->fp16Enabled);\n'
         '                            const uint32_t bpp=nativeHalf(format,planes)?8u:4u;\n'
         '                            if(!fmtOk || stride>0xffffu || (stride&3u) ||\n'
         '                               stride*(uint64_t(srect[1])+srect[3])>UINT32_MAX ||\n'
         '                               memory->getLength()>uint64_t(native_dpu::kMaxSlotPages)*4096ull ||\n'
         '                               !native_legacy_surface_bounds_bpp(srect[0]+srect[2],srect[1]+srect[3],bpp,stride,alloc,memory->getLength())) {\n',
         '                            const bool fmtOk=nativeDirectRgbFormat(format,planes,ml->tenBitEnabled,ml->fp16Enabled);\n'
         '                            const uint32_t bpp=nativeHalf(format,planes)?8u:4u;\n'
         '                            const uint64_t layerBaseOff=native_legacy_surface_base_offset(surf);\n'
         '                            if(!fmtOk || stride>0xffffu || (stride&3u) || layerBaseOff==UINT64_MAX || (layerBaseOff&3ull) ||\n'
         '                               stride*(uint64_t(srect[1])+srect[3])>UINT32_MAX ||\n'
         '                               memory->getLength()>8192ull*4096ull ||\n'
         '                               !native_legacy_surface_bounds_bpp(srect[0]+srect[2],srect[1]+srect[3],bpp,stride,alloc,memory->getLength()) ||\n'
         '                               !baldur_gop_plane_span(layerBaseOff,stride,srect[1]+srect[3],memory->getLength(),nullptr,nullptr)) {\n'),
        ('                                        const uint32_t maxPages=directPagesCap?directPagesCap:native_dpu::kMaxSlotPages;\n',
         '                                        const uint32_t maxPages=directPagesCap?directPagesCap:8192u;\n'),
        ('                            plan.layers[l].stride=uint32_t(stride);\n'
         '                            plan.layers[l].geom=geom;\n',
         '                            plan.layers[l].stride=uint32_t(stride);\n'
         '                            plan.layers[l].baseOffset=layerBaseOff;\n'
         '                            plan.layers[l].geom=geom;\n'),
        ('                    plan.layers[l].stride=cur.stride;\n'
         '                    plan.layers[l].geom=cur.geom;\n',
         '                    plan.layers[l].stride=cur.stride;\n'
         '                    plan.layers[l].baseOffset=cur.baseOffset;\n'
         '                    plan.layers[l].geom=cur.geom;\n'),
    )
    for before, after in direct_patches:
        if text.count(before) != 1:
            raise SystemExit('NativeLegacyDisplay.cpp direct patch anchor changed: ' + before.split('\n')[0])
        text = text.replace(before, after, 1)

    # Fix two CPU-scanout defects observed on BALDUR Stage 4B v4:
    # 1. WindowServer submits swaps as soon as its Metal command buffer is scheduled,
    #    before the GPU finishes rendering. Upstream only called gpuWrote() on the
    #    directOn (DPU scanout) path, so the cpu8 copy read half-drawn / black HUDs.
    #    Create fenceTimer unconditionally and wait on gpuWrote(request) before copying.
    # 2. Upstream mapped and unmapped 6,400 pages (25.6 MB) on every swap, causing
    #    per-frame 8-CPU TLB shootdowns and severe animation stutter. Cache up to 4
    #    read-only IOMemoryMap views (matching WindowServer's swapchain) and release
    #    them on LRU eviction, stop(), and free(). Narrow flush_dcache64 to the active
    #    plane bytes.
    perf_patches = (
        ('    IOTimerEventSource *fenceTimer=nullptr;\n',
         '    IOTimerEventSource *fenceTimer=nullptr;\n'
         '    struct TbSourceView {IOMemoryDescriptor *memory;IOMemoryMap *view;uint64_t used;};\n'
         '    static constexpr unsigned kTbSources=4;\n'
         '    TbSourceView tbSources[kTbSources]={};\n'
         '    uint64_t tbSourceClock=0;\n'
         '    const void *tbFenceDeferReq=nullptr;\n'
         '    uint64_t tbFenceDeferStart=0;\n'
         '    uint64_t tbFenceDeferLimitTicks=0;\n'
         '    static bool tbGopFenceWaitEnabled() {\n'
         '        static int cached=-1;\n'
         '        if(cached<0) {\n'
         '            unsigned gpuMetal=0,wait=1;\n'
         '            PE_parse_boot_argn("gpu-metal",&gpuMetal,sizeof(gpuMetal));\n'
         '            PE_parse_boot_argn("baldur-gop-fence-wait",&wait,sizeof(wait));\n'
         '            cached=(gpuMetal!=0 && wait!=0)?1:0;\n'
         '        }\n'
         '        return cached!=0;\n'
         '    }\n'
         '    void tbClearSources() {\n'
         '        tbFenceDeferReq=nullptr;tbFenceDeferStart=0;\n'
         '        for(unsigned i=0;i<kTbSources;++i) {\n'
         '            OSSafeReleaseNULL(tbSources[i].view);\n'
         '            OSSafeReleaseNULL(tbSources[i].memory);\n'
         '            tbSources[i].used=0;\n'
         '        }\n'
         '    }\n'
         '    IOMemoryMap *tbMapSource(IOMemoryDescriptor *memory) {\n'
         '        if(!memory)return nullptr;\n'
         '        ++tbSourceClock;\n'
         '        for(unsigned i=0;i<kTbSources;++i) {\n'
         '            if(tbSources[i].memory==memory && tbSources[i].view) {\n'
         '                tbSources[i].used=tbSourceClock;\n'
         '                return tbSources[i].view;\n'
         '            }\n'
         '        }\n'
         '        unsigned pick=0;\n'
         '        for(unsigned i=0;i<kTbSources;++i) {\n'
         '            if(!tbSources[i].view){pick=i;break;}\n'
         '            if(tbSources[i].used<tbSources[pick].used)pick=i;\n'
         '        }\n'
         '        IOMemoryMap *view=memory->map(kIOMapAnywhere|kIOMapReadOnly|kIOMapCopybackCache);\n'
         '        if(!view || !view->getVirtualAddress()){OSSafeReleaseNULL(view);return nullptr;}\n'
         '        OSSafeReleaseNULL(tbSources[pick].view);\n'
         '        OSSafeReleaseNULL(tbSources[pick].memory);\n'
         '        memory->retain();\n'
         '        tbSources[pick]={memory,view,tbSourceClock};\n'
         '        return view;\n'
         '    }\n'),
        ('            known=&native_adreno_fences_detail?native_adreno_fences_detail(&submitted,&retired,detail):\n'
         '                (&native_adreno_fences && native_adreno_fences(&submitted,&retired));\n'
         '        }\n'
         '        if(known && !fenceCaptured) {\n'
         '            if(bothRings) {\n',
         '            known=&native_adreno_fences_detail?native_adreno_fences_detail(&submitted,&retired,detail):\n'
         '                (&native_adreno_fences && native_adreno_fences(&submitted,&retired));\n'
         '            if(!known && detail[2]==0 && !fenceCaptured){fenceFor=nullptr;return true;}\n'
         '        }\n'
         '        if(known && !fenceCaptured) {\n'
         '            if(bothRings) {\n'),
        ('        stopVsync();\n'
         '        if(wakeTimer){wakeTimer->cancelTimeout();if(IOWorkLoop *loop=getWorkLoop())loop->removeEventSource(wakeTimer);OSSafeReleaseNULL(wakeTimer);}\n',
         '        stopVsync();tbClearSources();\n'
         '        if(wakeTimer){wakeTimer->cancelTimeout();if(IOWorkLoop *loop=getWorkLoop())loop->removeEventSource(wakeTimer);OSSafeReleaseNULL(wakeTimer);}\n'),
        ('        stopVsync();\n'
         '        // If the display is not sleeping/powered-off and may still need MMIO to detach scanout,\n',
         '        stopVsync();tbClearSources();\n'
         '        // If the display is not sleeping/powered-off and may still need MMIO to detach scanout,\n'),
        ('        startVsync();startDirect();\n',
         '        startVsync();startDirect();\n'
         '        if(!fenceTimer) {\n'
         '            IOWorkLoop *loop=getWorkLoop();\n'
         '            IOTimerEventSource *timer=loop?IOTimerEventSource::timerEventSource(this,&NativeLegacyDisplay::fenceFired):nullptr;\n'
         '            if(timer && loop->addEventSource(timer)==kIOReturnSuccess)fenceTimer=timer;\n'
         '            else OSSafeReleaseNULL(timer);\n'
         '        }\n'),
        ('        IOMemoryMap *source=memory->map(kIOMapAnywhere|kIOMapReadOnly|kIOMapCopybackCache);\n'
         '        if(!source || !source->getVirtualAddress() || source->getLength()<allocation) {\n'
         '            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNoMemory,request,0);return;\n'
         '        }\n'
         '        uint64_t sourceOffset=0,sourceBytes=0;\n'
         '        const uintptr_t sourceAddress=(uintptr_t)source->getVirtualAddress();\n'
         '        if(!baldur_gop_plane_span(sourceBaseOffset,sourceStride,height,source->getLength(),&sourceOffset,&sourceBytes) ||\n'
         '           sourceOffset>UINTPTR_MAX-sourceAddress) {\n'
         '            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
         '        }\n'
         '        const void *sourcePixels=(const void *)(sourceAddress+sourceOffset);\n'
         '        flush_dcache64((addr64_t)source->getVirtualAddress(),(unsigned)source->getLength(),false);\n',
         '        if(fenceTimer && tbGopFenceWaitEnabled() && !gpuWrote(request)) {\n'
         '            if(!tbFenceDeferLimitTicks) nanoseconds_to_absolutetime(100ull*1000000ull,&tbFenceDeferLimitTicks);\n'
         '            const uint64_t nowTicks=mach_absolute_time();\n'
         '            if(tbFenceDeferReq!=request) { tbFenceDeferReq=request; tbFenceDeferStart=nowTicks; transferred=true; return; }\n'
         '            if((nowTicks-tbFenceDeferStart)<tbFenceDeferLimitTicks) { transferred=true; return; }\n'
         '        }\n'
         '        tbFenceDeferReq=nullptr;\n'
         '        IOMemoryMap *source=tbMapSource(memory);\n'
         '        if(!source || !source->getVirtualAddress() || source->getLength()<allocation) {\n'
         '            native_legacy_transfer_observed(kIOReturnNoMemory,request,0);return;\n'
         '        }\n'
         '        uint64_t sourceOffset=0,sourceBytes=0;\n'
         '        const uintptr_t sourceAddress=(uintptr_t)source->getVirtualAddress();\n'
         '        if(!baldur_gop_plane_span(sourceBaseOffset,sourceStride,height,source->getLength(),&sourceOffset,&sourceBytes) ||\n'
         '           sourceOffset>UINTPTR_MAX-sourceAddress) {\n'
         '            native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
         '        }\n'
         '        const void *sourcePixels=(const void *)(sourceAddress+sourceOffset);\n'
         '        baldur_gop_flush_dcache_mt(sourcePixels,sourceBytes);\n'),
        ('        if(!nativeFull) {\n'
         '            if(!native_legacy_prepare_scanout()) {OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;}\n'
         '            uint64_t copyStart;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyStart));\n'
         '            const int blitted=native_legacy_blit_scaled(\n'
         '                reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
         '                bootMapping->getLength(),video.v_rowBytes,width,height,\n'
         '                reinterpret_cast<const void *>(source->getVirtualAddress()),source->getLength(),sourceStride,\n'
         '                srcRect,dstRect,half?1:0,half?halfTable():nullptr,0xff000000U);\n'
         '            if(!blitted) {\n'
         '                OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
         '            }\n'
         '            __asm__ volatile("dsb sy" ::: "memory");\n'
         '            {uint64_t copyEnd;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyEnd));native_legacy_copy_timing_observed(copyEnd-copyStart,length);}\n'
         '            shadowValid=false;OSSafeReleaseNULL(source);transferred=true;countFormat(half?9:8);obsPath(half?5:4);\n',
         '        if(!nativeFull) {\n'
         '            if(!native_legacy_prepare_scanout()) {native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;}\n'
         '            uint64_t copyStart;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyStart));\n'
         '            const int blitted=(native_legacy_rotate_mode()==0u)\n'
         '                ? native_legacy_blit_scaled(\n'
         '                    reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
         '                    bootMapping->getLength(),video.v_rowBytes,width,height,\n'
         '                    sourcePixels,sourceBytes,sourceStride,\n'
         '                    srcRect,dstRect,half?1:0,half?halfTable():nullptr,0xff000000U)\n'
         '                : native_legacy_blit_scaled_scanout(\n'
         '                    reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
         '                    bootMapping->getLength(),video.v_rowBytes,width,height,\n'
         '                    sourcePixels,sourceBytes,sourceStride,\n'
         '                    srcRect,dstRect,half?1:0,half?halfTable():nullptr,0xff000000U);\n'
         '            if(!blitted) {\n'
         '                native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
         '            }\n'
         '            __asm__ volatile("dsb sy" ::: "memory");\n'
         '            {uint64_t copyEnd;__asm__ volatile("isb\\n\\tmrs %0, cntpct_el0":"=r"(copyEnd));native_legacy_copy_timing_observed(copyEnd-copyStart,length);}\n'
         '            shadowValid=false;transferred=true;countFormat(half?9:8);obsPath(half?5:4);\n'),
        ('        if(half) {\n'
         '            if(!native_legacy_prepare_scanout()) {OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;}\n',
         '        if(half) {\n'
         '            if(!native_legacy_prepare_scanout()) {native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;}\n'),
        ('            if(!convertHalfRows(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),bootMapping->getLength(),video.v_rowBytes,\n'
         '                sourcePixels,sourceBytes,sourceStride,width,height)) {\n'
         '                OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
         '            }\n',
         '            if(tbGopConsoleKeep()) {\n'
         '                static uint32_t diagHalf=0;\n'
         '                const uint32_t sn=++diagHalf;\n'
         '                if(sn<=5 || (sn%30)==0) printf("BALDUR GopDisplay: half-swap %u %ux%u fmt=0x%x\\n",sn,width,height,format);\n'
         '            } else if(!native_legacy_convert_half_scanout(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),bootMapping->getLength(),video.v_rowBytes,\n'
         '                    sourcePixels,sourceBytes,sourceStride,width,height,halfTable())) {\n'
         '                native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
         '            }\n'),
        ('            shadowValid=false;OSSafeReleaseNULL(source);transferred=true;countFormat(9);\n',
         '            shadowValid=false;transferred=true;countFormat(9);\n'),
        ('    void handOffConsole() {\n'
         '        if(consoleReleased)return;\n'
         '        consoleReleased=true;\n'
         '        vc_progress_set(FALSE,0);\n'
         '        PE_initialize_console(nullptr,kPEDisableScreen);\n'
         '    }\n',
         '    static bool tbGopConsoleKeep() {\n'
         '        static int keep=-1;\n'
         '        if(keep<0) {\n'
         '            unsigned v=0;\n'
         '            PE_parse_boot_argn("baldur-gop-console",&v,sizeof(v));\n'
         '            keep=(v>=2)?1:0;\n'
         '        }\n'
         '        return keep!=0;\n'
         '    }\n'
         '    void handOffConsole() {\n'
         '        if(consoleReleased)return;\n'
         '        consoleReleased=true;\n'
         '        vc_progress_set(FALSE,0);\n'
         '        if(!tbGopConsoleKeep())PE_initialize_console(nullptr,kPEDisableScreen);\n'
         '    }\n'),
        ('        if(!native_legacy_copy_layout(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
         '            bootMapping->getLength(),video.v_rowBytes,reinterpret_cast<const void *>(source->getVirtualAddress()),\n'
         '            source->getLength(),sourceStride,width,height)) {\n'
         '            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
         '        }\n'
         '        if(!native_legacy_prepare_scanout()) {\n'
         '            OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;\n'
         '        }\n',
         '        if(tbGopConsoleKeep()) {\n'
         '            static uint32_t diagSwaps=0;\n'
         '            const uint32_t sn=++diagSwaps;\n'
         '            if(sn<=5 || sn==10 || sn==20 || (sn%30)==0) {\n'
         '                const uint8_t *base=reinterpret_cast<const uint8_t *>(sourcePixels);\n'
         '                uint32_t nonBlack=0,samples=0,center=0;\n'
         '                for(uint32_t y=0;y<height;y+=32) {\n'
         '                    const uint32_t *row=reinterpret_cast<const uint32_t *>(base+(uint64_t)y*sourceStride);\n'
         '                    for(uint32_t x=0;x<width;x+=32) {\n'
         '                        const uint32_t px=row[x];\n'
         '                        if(px & 0x00ffffffu)++nonBlack;\n'
         '                        ++samples;\n'
         '                    }\n'
         '                }\n'
         '                if(height && width)center=reinterpret_cast<const uint32_t *>(base+(uint64_t)(height/2)*sourceStride)[width/2];\n'
         '                printf("BALDUR GopDisplay: swap %u %ux%u fmt=0x%x nonblack=%u/%u center=0x%08x\\n",\n'
         '                       sn,width,height,format,nonBlack,samples,center);\n'
         '            }\n'
         '            transferred=true;countFormat(8);obsPath(4);\n'
         '            native_legacy_transfer_observed(kIOReturnSuccess,request,length);\n'
         '            finishTransfer(request,false,mach_absolute_time());\n'
         '            return;\n'
         '        }\n'
         '        if(!native_legacy_scanout_layout(reinterpret_cast<volatile void *>(bootMapping->getVirtualAddress()),\n'
         '            bootMapping->getLength(),video.v_rowBytes,sourcePixels,\n'
         '            sourceBytes,sourceStride,width,height)) {\n'
         '            native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'
         '        }\n'
         '        if(!native_legacy_prepare_scanout()) {\n'
         '            native_legacy_transfer_observed(kIOReturnNotReady,request,0);return;\n'
         '        }\n'),
        ('                if(captureFrame)native_legacy_gop_frame_abort();\n'
         '                OSSafeReleaseNULL(source);native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n',
         '                if(captureFrame)native_legacy_gop_frame_abort();\n'
         '                native_legacy_transfer_observed(kIOReturnBadArgument,request,0);return;\n'),
        ('        OSSafeReleaseNULL(source);transferred=true;countFormat(8);obsPath(4);\n',
         '        transferred=true;countFormat(8);obsPath(4);\n'),
    )
    for before, after in perf_patches:
        if text.count(before) != 1:
            raise SystemExit('NativeLegacyDisplay.cpp perf patch anchor changed: ' + before.split('\n')[0])
        text = text.replace(before, after, 1)
    return text


def stage_pinned_gop_source(gop_dir: Path, expected_gop: str, output: Path) -> Path:
    """Return a directory containing the exact pinned GopFramebuffer tree.

    `unixnu fetch` and `unixnu build kernel` invoke `git submodule update`, which
    resets the live `drivers/GopFramebuffer` checkout back to UniXNU's gitlink.
    When HEAD differs from `expected_gop`, export the pinned commit directly from
    the submodule object store via `git archive` instead of mutating the checkout.
    """
    if revision(gop_dir) == expected_gop:
        return gop_dir
    probe = subprocess.run(
        ['git', '-C', str(gop_dir), 'cat-file', '-e', f'{expected_gop}^{{commit}}'],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    )
    if probe.returncode != 0:
        raise SystemExit(
            f'drivers/GopFramebuffer commit {expected_gop} not present in {gop_dir}; '
            f'run: git -C {gop_dir} fetch --depth 1 origin {expected_gop}'
        )
    staged = output / 'gop-pinned-src'
    if staged.exists():
        shutil.rmtree(staged)
    staged.mkdir(parents=True, exist_ok=True)
    raw_tar = subprocess.check_output(
        ['git', '-C', str(gop_dir), 'archive', '--format=tar', expected_gop]
    )
    with tarfile.open(fileobj=io.BytesIO(raw_tar), mode='r:') as tf:
        for member in tf.getmembers():
            rel = Path(member.name)
            if rel.is_absolute() or '..' in rel.parts:
                raise SystemExit(f'Unsafe path in pinned GopFramebuffer archive: {member.name}')
            if member.isdir():
                (staged / rel).mkdir(parents=True, exist_ok=True)
            elif member.isfile():
                dest = staged / rel
                dest.parent.mkdir(parents=True, exist_ok=True)
                src_f = tf.extractfile(member)
                if src_f is None:
                    raise SystemExit(f'Failed to extract {member.name} from pinned GopFramebuffer archive')
                dest.write_bytes(src_f.read())
            else:
                raise SystemExit(f'Unsupported entry type in pinned GopFramebuffer archive: {member.name}')
    return staged


def main():
    device, tree, framework, lock = resolve_context()
    if revision(framework) != lock['unixnu']['commit']:
        raise SystemExit('Framework revision differs from upstream.lock.json')

    gop_dir = framework / 'drivers/GopFramebuffer'
    expected_gop = (lock.get('gopframebuffer') or {}).get('commit') or '9c23b508716d5aef18e2cbc319fcb7c8c1e00444'

    records = tree / 'build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837'
    cpp_record_path = records / 'iokit/DEVELOPMENT/IOPlatformExpert.cpo.json'
    c_record_path = records / 'bsd/DEVELOPMENT/bsd_init.o.json'
    if not cpp_record_path.is_file():
        raise SystemExit(f'Missing compile record: {cpp_record_path}')
    if not c_record_path.is_file():
        raise SystemExit(f'Missing compile record: {c_record_path}')
    cpp_record = json.loads(cpp_record_path.read_text().strip().rstrip(','))
    c_record = json.loads(c_record_path.read_text().strip().rstrip(','))

    target = helper('baldur_gop_target', framework / 'scripts/kernel_target.py')

    fixture_path = device / 'scripts' / FIXTURE
    abi = json.loads(fixture_path.read_text())
    if abi['kernelcache_sha256'] != lock['ipsw']['kernelcache_sha256']:
        raise SystemExit('Fixture is not the pinned 26C5035r kernelcache')
    if len(abi['slots']) != 483 or abi['base_slots'] != 272 or int(abi['instance_size'], 16) != 0x23A0:
        raise SystemExit('Fixture shape does not match 26C5035r IOMobileFramebufferLegacy ABI')
    report = {
        'fixture_sha256': sha(fixture_path),
        'instance_size': abi['instance_size'],
        'slot_count': len(abi['slots']),
        'diversity': hashlib.sha256(json.dumps(abi['slots']).encode()).hexdigest(),
        'surface_accessors': {},
    }

    output = tree / 'build/baldur-gop-display'
    output.mkdir(parents=True, exist_ok=True)
    archive = output / 'libBaldurGopDisplay.a'
    archive.unlink(missing_ok=True)

    gop_src = stage_pinned_gop_source(gop_dir, expected_gop, output)

    generate_abi_header(output / 'OriginalLegacyFramebufferABI.h', abi)
    generate_ext_abi_header(output / 'OriginalExtFramebufferABI.h', abi)
    gen_display = output / DISPLAY_SOURCE
    gen_display.write_text(transform_display(gop_src / DISPLAY_SOURCE))
    ext_display = device / 'package/BaldurGopDisplay/BaldurExtDisplay.cpp'

    includes = [output, gop_src, device / 'package/BaldurGopDisplay',
                device / 'package/BaldurA840/vendor',
                device / 'package/BaldurMacos27Services/dp',
                device / 'package/BaldurMacos27Services/pmic',
                tree / '.cache/xnu-work/osfmk', tree / '.cache/xnu-work/libkern']
    objects = []
    for path, extra_flags in (
        (gen_display, ['-DNATIVE_LEGACY_MACOS=1']),
        (ext_display, ['-DNATIVE_LEGACY_MACOS=1']),
    ):
        obj = output / (path.stem + '.o')
        command = build_compile_cmd(cpp_record, path, obj, includes, extra_flags)
        command = ['--target=arm64e-apple-ios27.0' if v.startswith('--target=') else v for v in command]
        result = subprocess.run(command, cwd=cpp_record['directory'], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (output / (path.stem + '.log')).write_text(result.stdout)
        if result.returncode:
            raise SystemExit(f'{path.name}:\n{result.stdout[-8000:]}')
        target.check_object(obj.read_bytes(), path.name)
        init = '__GLOBAL__sub_I_' + path.name
        late = obj.with_suffix('.late.o')
        defer_constructor(obj, late, init)
        target.check_object(late.read_bytes(), path.name + ' deferred')
        undef = subprocess.check_output(['xcrun', 'nm', '-u', str(late)], text=True)
        bad = [line for line in undef.splitlines()
               if 'IOMobileFramebuffer' in line or 'IOAV' in line or 'IOAVElement' in line]
        if bad:
            raise SystemExit(f'{path.name} unexpected undefined IOMobileFramebuffer symbols:\n' + '\n'.join(bad))
        obj = late
        objects.append(obj)

    # Audit the compiled vtable slot by slot before the bootstrap is compiled: the
    # owned set and the IOService slot indices come from what clang actually emitted.
    data = objects[0].read_bytes()
    sections, symbols = object_layout(data)
    count = len(abi['slots'])
    entries = object_vtable(data, sections, symbols, '__ZTV19NativeLegacyDisplay', count)
    if any(entry is None for entry in entries):
        raise SystemExit('Owned vtable is not an exact authenticated-pointer array of 483 entries')
    diversities = [int(diversity, 16) for _, diversity in abi['slots']]
    owned, guards, ioservice, failures = [], [], {}, []
    ioservice_diversity = {}
    owned_labels = {abi['names'][name][0] if name in abi['names'] else name for name in abi['methods']}
    for index, (symbol, discriminator) in enumerate(entries):
        label = demangled_label(symbol)
        if index < abi['base_slots']:
            if label in IOSERVICE_SLOTS:
                # pl43 owned these six IOService slots without checking them. The
                # runtime re-signs their entries with baldur_gop_slot_diversity[index]
                # because every call site builds its PAC modifier from that slot
                # address and that 16-bit discriminator; if clang emitted anything
                # else for the override, the very first virtual call through
                # IOService (start/registerService/retain path) traps on the tablet.
                if label in ioservice:
                    raise SystemExit(f'IOService::{label} appears at slots '
                                     f'{ioservice[label]} and {index}')
                if not diversities[index]:
                    raise SystemExit(f'IOService::{label} slot {index}: fixture has no diversity')
                if discriminator != diversities[index]:
                    failures.append(
                        f'IOService::{label} slot {index}: compiled diversity '
                        f'{discriminator:#x} != fixture {diversities[index]:#x}')
                ioservice[label] = index
                ioservice_diversity[label] = diversities[index]
            continue
        if discriminator != diversities[index] and index not in REBOUND_SLOTS:
            failures.append(f'slot {index}: diversity {discriminator:#x} != {diversities[index]:#x}')
        if label is not None and label in owned_labels:
            owned.append(index)
        else:
            guards.append(index)
    if failures:
        raise SystemExit('\n'.join(failures[:8]))
    expected_owned = set(abi['methods'].values())
    if set(owned) != expected_owned:
        raise SystemExit(f'Owned slots {sorted(owned)} differ from the classified methods {sorted(expected_owned)}')
    if len(set(owned) | set(guards)) != count - abi['base_slots']:
        raise SystemExit('Legacy slot coverage is not exact')
    for name in IOSERVICE_SLOTS:
        if name not in ioservice:
            raise SystemExit(f'IOService::{name} slot was not located in the owned vtable')

    # Audit WujiExtDisplay (BaldurExtDisplay.cpp) vtable and collect its owned slots + IOService::probe slot.
    ext_data = objects[1].read_bytes()
    ext_sections, ext_symbols = object_layout(ext_data)
    ext_entries = object_vtable(ext_data, ext_sections, ext_symbols, '__ZTV14WujiExtDisplay', count)
    if any(entry is None for entry in ext_entries):
        raise SystemExit('WujiExtDisplay vtable is not an exact authenticated-pointer array of 483 entries')
    ext_expected_legacy = ({slot for name, slot in abi['methods'].items() if name not in EXT_UNOWNED_METHODS}
                           | {slot for slot, _, _ in EXT_EXTRA_METHODS.values()} | {296})
    ext_owned, ext_base_found, ext_failures = [], {}, []
    for index, (symbol, discriminator) in enumerate(ext_entries):
        label = demangled_label(symbol, 'WujiExtDisplay')
        if index < abi['base_slots']:
            if label in EXT_IOSERVICE_SLOTS:
                if discriminator != diversities[index]:
                    ext_failures.append(
                        f'WujiExtDisplay::{label} slot {index}: compiled diversity '
                        f'{discriminator:#x} != fixture {diversities[index]:#x}')
                ext_base_found[label] = index
                ext_owned.append(index)
                if label not in ioservice:
                    ioservice[label] = index
                    ioservice_diversity[label] = diversities[index]
            continue
        if discriminator != diversities[index] and index not in REBOUND_SLOTS:
            ext_failures.append(f'WujiExtDisplay slot {index}: diversity {discriminator:#x} != {diversities[index]:#x}')
        if index in ext_expected_legacy:
            if label is None:
                ext_failures.append(f'WujiExtDisplay slot {index}: expected override, got {symbol}')
            ext_owned.append(index)
    if ext_failures:
        raise SystemExit('\n'.join(ext_failures[:8]))
    for name in EXT_IOSERVICE_SLOTS:
        if name not in ext_base_found:
            raise SystemExit(f'WujiExtDisplay::{name} slot was not located in its vtable')

    generate_traits(output / 'GopDisplayTraits.h', abi, sorted(owned), sorted(ext_owned), ioservice)
    # M3 runs NativeSoftGpu + NativeSoftMetal only: there is no Adreno hardware
    # driver archive for the SM8850P, so no Adreno macro is defined and
    # GopDisplaySupport.cpp owns the fallback fence/trace stubs.
    stage_flags = []
    for source, is_c in (
        (device / 'package/BaldurGopDisplay/GopDisplayStart.cpp', False),
        (device / 'package/BaldurGopDisplay/GopDisplaySupport.cpp', False),
        (device / 'package/BaldurGopDisplay/BaldurDpu.c', True),
        (device / 'package/BaldurGopDisplay/BaldurDpuPresent.cpp', False),
        (output / 'GopDisplayTraits.cpp', False),
    ):
        obj = output / (source.stem + '.o')
        rec = c_record if is_c else cpp_record
        command = build_compile_cmd(rec, source, obj, includes, stage_flags, c_only=is_c)
        command = ['--target=arm64e-apple-ios27.0' if v.startswith('--target=') else v for v in command]
        result = subprocess.run(command, cwd=rec['directory'], text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (output / (source.stem + '.log')).write_text(result.stdout)
        if result.returncode:
            raise SystemExit(f'{source.name}:\n{result.stdout[-8000:]}')
        target.check_object(obj.read_bytes(), source.name)
        objects.append(obj)

    # No definition and no reference to any original class symbol may survive.
    undefined = subprocess.check_output(['xcrun', 'nm', '-gU', *map(str, objects)], text=True)
    for original in ('IOMobileFramebufferLegacy', 'IOMobileFramebuffer', 'IOAVElement',
                     'native_legacy_surface_create', 'native_legacy_surface_allocate'):
        if original in undefined:
            raise SystemExit(f'Archive references an original family symbol: {original}')
    defined = subprocess.check_output(['xcrun', 'nm', '-g', '-U', '-n', *map(str, objects)], text=True)
    all_syms = subprocess.check_output(['xcrun', 'nm', *map(str, objects)], text=True)
    if 'native_ufs_dpu_' in all_syms:
        raise SystemExit('Archive defines or references forbidden UFS-colliding symbol prefix: native_ufs_dpu_')
    for symbol in ('__ZTV19NativeLegacyDisplay', '__ZN19NativeLegacyDisplay10gMetaClassE',
                   '__ZTV14WujiExtDisplay', '__ZN14WujiExtDisplay10gMetaClassE',
                   'native_baldur_legacy_parent', 'native_baldur_gop_display_start',
                   'wuji_extdisp_start', 'baldur_dpu_ml_state', 'baldur_dpu_ml_map'):
        if defined.count(symbol) != 1:
            raise SystemExit(f'{symbol} is not defined exactly once in the archive')

    coalesce_weak_for_fixup_chains(tree, output, objects, 'baldur-gop-display')
    pack_archive_and_invalidate(tree, archive, objects, 'gop-display')
    digest = sha256_file(archive)

    (output / 'build-report.json').write_text(json.dumps({
        'archive': str(archive),
        'archive_sha256': digest,
        'layout_header_sha256': sha(device / 'package/BaldurGopDisplay/GopDisplayLayout.h'),
        'gop_revision': expected_gop,
        'fixture_sha256': report.get('fixture_sha256', sha(fixture_path)),
        'instance_size': report.get('instance_size', abi['instance_size']),
        'slot_count': report.get('slot_count', len(abi['slots'])),
        'diversity_sha256': report.get('diversity', ''),
        'owned_slots': sorted(owned),
        'guard_slots': len(guards),
        'ioservice_slots': ioservice,
        'ioservice_diversity': {name: f'{value:#06x}'
                                for name, value in sorted(ioservice_diversity.items())},
        'rebound_slots': list(REBOUND_SLOTS),
        'surface_accessors': report.get('surface_accessors', {}),
        'objects_sha256': {o.name: sha(o) for o in objects},
    }, indent=2) + '\n')

    print(f'BALDUR GopFramebuffer archive passed: {archive} ({digest[:12]})')


if __name__ == '__main__':
    main()
