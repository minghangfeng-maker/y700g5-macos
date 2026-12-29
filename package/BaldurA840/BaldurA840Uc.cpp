// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BALDUR (TB323FU / SM8850P) Adreno 840v2 IOKit UserClient (NativeAdreno ABI v2).
 * Ported from UniXNU-pudding pudding_adreno_uc.cpp against pinned NativeAdrenoABI.h.
 */
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IORegistryEntry.h>
#include <kern/task.h>
#include <libkern/c++/OSData.h>
#include <stdarg.h>
#include <stddef.h>
#include <string.h>
#include <sys/errno.h>
#include <pexpert/pexpert.h>
#include <kern/thread.h>

#include "BaldurA840.h"
#include "NativeAdrenoABI.h"

extern "C" void proc_selfname(char *, int);

#define BALDUR_GPU_OPEN_TYPE      0x4147u
#define BALDUR_GPU_TUNNEL         0x4e544e4cu  /* 'NTNL' */
#define BALDUR_GPU_PROBE          0xffffffffu
#define BALDUR_GPU_SUBMIT16_BYTES (offsetof(NativeAdrenoAbiSubmit, buffers) + 16u * sizeof(NativeAdrenoAbiSubmitBuffer))
#define BALDUR_GPU_TOKENS         16384u
#define BALDUR_MAX_BO_BYTES       (256ull << 20)

static_assert(offsetof(NativeAdrenoAbiSubmit, buffers) == offsetof(NativeAdrenoAbiSubmitScoped, buffers),
              "NativeAdrenoAbiSubmit and NativeAdrenoAbiSubmitScoped headers must match");

static void
uc_log(const char *fmt, ...)
{
	char buf[256];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (n > 0) {
		printf("%s", buf);
	}
}

static IOReturn
baldur_gpu_ret(int err)
{
	switch (err) {
	case 0: return kIOReturnSuccess;
	case EINVAL: return kIOReturnBadArgument;
	case ENOMEM: return kIOReturnNoMemory;
	case EBUSY: return kIOReturnBusy;
	case ETIMEDOUT: return kIOReturnTimeout;
	case ENXIO: return kIOReturnNotReady;
	case EEXIST: return kIOReturnBadArgument;
	default: return kIOReturnError;
	}
}

class AGXDeviceUserClient : public IOUserClient {
	OSDeclareDefaultStructors(AGXDeviceUserClient);

public:
	int client_ = -1;
	task_t task_ = TASK_NULL;
	IOMemoryDescriptor **views_ = nullptr;
	uint64_t queue_mask_ = 0; /* bit (q - 1) set for open NativeAdreno queue id q in 1..64 */

	void free(void) override;
	IOReturn clientClose(void) override;
	IOReturn clientMemoryForType(UInt32 type, IOOptionBits *options,
	    IOMemoryDescriptor **memory) override;
	IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
	    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference) override;
	IOReturn method(uint32_t m, const uint8_t *in, uint32_t in_len, uint8_t *out, uint32_t out_len);
};

OSDefineMetaClassAndStructors(AGXDeviceUserClient, IOUserClient);

void
AGXDeviceUserClient::free(void)
{
	if (views_ != nullptr) {
		for (unsigned i = 0; i < BALDUR_GPU_TOKENS; i++) {
			if (views_[i] != nullptr) {
				views_[i]->release();
			}
		}
		IOFree(views_, BALDUR_GPU_TOKENS * sizeof(views_[0]));
		views_ = nullptr;
	}
	IOUserClient::free();
}

IOReturn
AGXDeviceUserClient::clientClose(void)
{
	__atomic_store_n(&queue_mask_, 0ull, __ATOMIC_RELEASE);
	if (client_ >= 0) {
		baldur_a840_close(client_);
		client_ = -1;
	}
	terminate();
	return kIOReturnSuccess;
}

IOReturn
AGXDeviceUserClient::clientMemoryForType(UInt32 type, IOOptionBits *options,
    IOMemoryDescriptor **memory)
{
	if (memory) {
		*memory = nullptr;
	}
	if (!memory || !options) {
		return kIOReturnBadArgument;
	}
	uint64_t pa = 0, bytes = 0;
	if (client_ < 0 || type < 1 || type > BALDUR_GPU_TOKENS ||
	    baldur_a840_token_phys(client_, type, &pa, &bytes)) {
		return kIOReturnBadArgument;
	}
	IOMemoryDescriptor *md = views_[type - 1];
	if (md == nullptr) {
		md = IOMemoryDescriptor::withPhysicalAddress((IOPhysicalAddress)pa, (IOByteCount)bytes,
		    kIODirectionInOut);
		if (md == nullptr) {
			return kIOReturnNoMemory;
		}
		views_[type - 1] = md;
	}
	md->retain();
	*memory = md;
	static int uc_wc = -1;
	if (uc_wc < 0) {
		int v = 0;
		(void)PE_parse_boot_argn("baldur-a840-uc-wc", &v, sizeof(v));
		uc_wc = v != 0;
	}
	if (uc_wc) {
		*options = (*options & ~kIOMapCacheMask) | kIOMapWriteCombineCache;
	}
	return kIOReturnSuccess;
}

/* Exact input and output sizes per method (NativeAdrenoABI.h v2); 0xffff = not supported. */
static const uint16_t baldur_gpu_sizes[19][2] = {
	{ 0xffff, 0xffff },
	{ 0, sizeof(NativeAdrenoAbiParams) },
	{ sizeof(NativeAdrenoAbiBoAlloc), sizeof(NativeAdrenoAbiBoAllocReply) },
	{ sizeof(NativeAdrenoAbiBoMap), sizeof(NativeAdrenoAbiBoMapReply) },
	{ sizeof(NativeAdrenoAbiBoFree), 0 },
	{ sizeof(NativeAdrenoAbiSubmit), sizeof(NativeAdrenoAbiSubmitReply) },
	{ sizeof(NativeAdrenoAbiWaitFence), 0 },
	{ 0, sizeof(NativeAdrenoAbiTimestamp) },
	{ 0, sizeof(NativeAdrenoAbiStatus) },
	{ sizeof(NativeAdrenoAbiMetadata), 0 },
	{ sizeof(NativeAdrenoAbiMetadata), sizeof(NativeAdrenoAbiMetadata) },
	{ sizeof(NativeAdrenoAbiQueue), sizeof(NativeAdrenoAbiQueueReply) },
	{ sizeof(NativeAdrenoAbiQueue), 0 },
	{ sizeof(NativeAdrenoAbiBoCpuMap), sizeof(NativeAdrenoAbiBoCpuMapReply) },
	{ sizeof(NativeAdrenoAbiBoCpuUnmap), 0 },
	{ 0, sizeof(NativeAdrenoAbiDeviceInfo) },
	{ sizeof(NativeAdrenoAbiBoImport), sizeof(NativeAdrenoAbiBoAllocReply) },
	{ sizeof(NativeAdrenoAbiPriority), 0 },
	{ sizeof(NativeAdrenoAbiNote), 0 },
};

IOReturn
AGXDeviceUserClient::method(uint32_t m, const uint8_t *in, uint32_t in_len, uint8_t *out, uint32_t out_len)
{
	if (m > 18 || baldur_gpu_sizes[m][0] == 0xffff) {
		return kIOReturnUnsupported;
	}
	const bool submitAlt = (m == NativeAdrenoMethodSubmit) &&
	    (in_len == sizeof(NativeAdrenoAbiSubmitScoped) || in_len == BALDUR_GPU_SUBMIT16_BYTES);
	if ((in_len != baldur_gpu_sizes[m][0] && !submitAlt) || out_len != baldur_gpu_sizes[m][1]) {
		return kIOReturnBadArgument;
	}
	switch (m) {
	case NativeAdrenoMethodQuery: {
		NativeAdrenoAbiParams p = {
			NativeAdrenoAbiVersion,
			baldur_a840_input_bits(),
			36u,
			NativeAdrenoParamsHostImport |
			    (baldur_a840_owned_coherent() ? NativeAdrenoParamsOwnedCoherent : 0u),
			BALDUR_MAX_BO_BYTES
		};
		memcpy(out, &p, sizeof(p));
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodBoAlloc: {
		NativeAdrenoAbiBoAlloc a;
		NativeAdrenoAbiBoAllocReply r = { 0 };
		memcpy(&a, in, sizeof(a));
		if (a.contiguous > 1) {
			return kIOReturnBadArgument;
		}
		int err = baldur_a840_bo_alloc(client_, a.bytes, a.align_log2, &r.handle);
		memcpy(out, &r, sizeof(r));
		return baldur_gpu_ret(err);
	}
	case NativeAdrenoMethodBoMap: {
		NativeAdrenoAbiBoMap a;
		memcpy(&a, in, sizeof(a));
		if (a.reserved || a.writeback > 1 || (a.shareability != 2 && a.shareability != 3)) {
			return kIOReturnUnsupported;
		}
		NativeAdrenoAbiBoMapReply r = { a.iova };
		memcpy(out, &r, sizeof(r));
		return baldur_gpu_ret(baldur_a840_bo_map(client_, a.handle, a.iova, a.permissions));
	}
	case NativeAdrenoMethodBoFree: {
		NativeAdrenoAbiBoFree a;
		memcpy(&a, in, sizeof(a));
		return baldur_gpu_ret(baldur_a840_bo_free(client_, a.handle));
	}
	case NativeAdrenoMethodSubmit: {
		NativeAdrenoAbiSubmit a;
		const size_t head = offsetof(NativeAdrenoAbiSubmit, buffers);
		memcpy(&a, in, head);
		const uint32_t max = (uint32_t)((in_len - head) / sizeof(NativeAdrenoAbiSubmitBuffer));
		const uint64_t qmask = __atomic_load_n(&queue_mask_, __ATOMIC_ACQUIRE);
		const bool valid_queue = (a.queue == 0ull) ||
		    (a.queue <= 64ull && (qmask & (1ull << (a.queue - 1ull))) != 0ull);
		if (!a.buffer_count || a.buffer_count > max || !valid_queue) {
			return kIOReturnBadArgument;
		}
		if (a.reserved != 0) {
			if ((a.reserved & NativeAdrenoSubmitScopedImports) == 0 ||
			    (a.reserved & ~(NativeAdrenoSubmitScopedImports | NativeAdrenoSubmitScopedImportMask)) != 0) {
				return kIOReturnBadArgument;
			}
			const uint32_t import_count = a.reserved & NativeAdrenoSubmitScopedImportMask;
			if (import_count > max - a.buffer_count) {
				return kIOReturnBadArgument;
			}
		}
		if (a.wait_fence && baldur_a840_wait(a.wait_fence, a.wait_timeout_ns)) {
			return kIOReturnTimeout;
		}
		const vm_size_t list = a.buffer_count * sizeof(uint64_t);
		uint64_t *iova = (uint64_t *)IOMallocData(list);
		uint64_t *bytes = (uint64_t *)IOMallocData(list);
		uint64_t *handle = (uint64_t *)IOMallocData(list);
		int err = ENOMEM;
		NativeAdrenoAbiSubmitReply r = { 0 };
		if (iova != nullptr && bytes != nullptr && handle != nullptr) {
			for (unsigned i = 0; i < a.buffer_count; i++) {
				NativeAdrenoAbiSubmitBuffer b;
				memcpy(&b, in + head + i * sizeof(b), sizeof(b));
				iova[i] = b.iova;
				bytes[i] = b.bytes;
				handle[i] = b.handle;
			}
			baldur_a840_check_handles(client_, handle, iova, bytes, a.buffer_count);
			err = baldur_a840_submit(client_, iova, bytes, a.buffer_count, &r.fence);
		}
		if (iova != nullptr) {
			IOFreeData(iova, list);
		}
		if (bytes != nullptr) {
			IOFreeData(bytes, list);
		}
		if (handle != nullptr) {
			IOFreeData(handle, list);
		}
		memcpy(out, &r, sizeof(r));
		return baldur_gpu_ret(err);
	}
	case NativeAdrenoMethodWaitFence: {
		NativeAdrenoAbiWaitFence a;
		memcpy(&a, in, sizeof(a));
		return baldur_gpu_ret(baldur_a840_wait(a.fence, a.timeout_ns));
	}
	case NativeAdrenoMethodGetStatus: {
		NativeAdrenoAbiStatus r = { 0, 0 };
		memcpy(out, &r, sizeof(r));
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodGetTimestamp: {
		NativeAdrenoAbiTimestamp r = { baldur_a840_timestamp() };
		memcpy(out, &r, sizeof(r));
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodSetMetadata:
	case NativeAdrenoMethodGetMetadata: {
		NativeAdrenoAbiMetadata a;
		memcpy(&a, in, sizeof(a));
		bool set = m == NativeAdrenoMethodSetMetadata;
		if (a.reserved || (set && a.bytes > NativeAdrenoAbiMetadataBytes)) {
			return kIOReturnBadArgument;
		}
		uint32_t len = set ? a.bytes : 0;
		int err = baldur_a840_bo_meta(client_, a.handle, set, a.text, &len);
		if (set && err == EINVAL && a.bytes > 0) {
			static uint32_t meta_logs = 0;
			if (++meta_logs <= 128u) {
				char pname[32] = {};
				proc_selfname(pname, sizeof(pname));
				uc_log("[BALDUR-A840-META] %s: %.*s\n", pname, (int)a.bytes, a.text);
			}
		}
		if (!set && !err) {
			if (len > a.bytes) {
				return kIOReturnNoSpace;
			}
			a.bytes = len;
			memcpy(out, &a, sizeof(a));
		}
		return baldur_gpu_ret(err);
	}
	case NativeAdrenoMethodCreateQueue: {
		NativeAdrenoAbiQueue a;
		NativeAdrenoAbiQueueReply r = { 0 };
		memcpy(&a, in, sizeof(a));
		if (a.queue != 0ull) {
			return kIOReturnBadArgument;
		}
		uint64_t mask = __atomic_load_n(&queue_mask_, __ATOMIC_ACQUIRE);
		for (;;) {
			if (mask == ~0ull) {
				return kIOReturnNoResources;
			}
			const unsigned bit = (unsigned)__builtin_ctzll(~mask);
			const uint64_t next = mask | (1ull << bit);
			if (__atomic_compare_exchange_n(&queue_mask_, &mask, next, false,
			    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
				r.queue = (uint64_t)bit + 1ull;
				memcpy(out, &r, sizeof(r));
				return kIOReturnSuccess;
			}
		}
	}
	case NativeAdrenoMethodCloseQueue: {
		NativeAdrenoAbiQueue a;
		memcpy(&a, in, sizeof(a));
		if (a.queue == 0ull || a.queue > 64ull) {
			return kIOReturnBadArgument;
		}
		const uint64_t bit = 1ull << (a.queue - 1ull);
		uint64_t mask = __atomic_load_n(&queue_mask_, __ATOMIC_ACQUIRE);
		for (;;) {
			if ((mask & bit) == 0ull) {
				return kIOReturnBadArgument;
			}
			const uint64_t next = mask & ~bit;
			if (__atomic_compare_exchange_n(&queue_mask_, &mask, next, false,
			    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
				return kIOReturnSuccess;
			}
		}
	}
	case NativeAdrenoMethodBoCpuMap: {
		NativeAdrenoAbiBoCpuMap a;
		NativeAdrenoAbiBoCpuMapReply r = { 0, 0, 0 };
		uint32_t leases = 0;
		memcpy(&a, in, sizeof(a));
		int err = baldur_a840_bo_lease(client_, a.handle, 1, &r.token, &r.bytes, &leases);
		memcpy(out, &r, sizeof(r));
		return baldur_gpu_ret(err);
	}
	case NativeAdrenoMethodBoCpuUnmap: {
		NativeAdrenoAbiBoCpuUnmap a;
		uint32_t token = 0, leases = 0;
		uint64_t bytes = 0;
		memcpy(&a, in, sizeof(a));
		if (a.reserved || baldur_a840_bo_lease(client_, a.handle, 0, &token, &bytes, &leases) ||
		    token != a.token || !leases) {
			return kIOReturnBadArgument;
		}
		int err = baldur_a840_bo_lease(client_, a.handle, -1, &token, &bytes, &leases);
		if (!err && !leases && views_[token - 1] != nullptr) {
			views_[token - 1]->release();
			views_[token - 1] = nullptr;
		}
		return baldur_gpu_ret(err);
	}
	case NativeAdrenoMethodBoImport: {
		NativeAdrenoAbiBoImport a;
		NativeAdrenoAbiBoAllocReply r = { 0 };
		memcpy(&a, in, sizeof(a));
		if (!a.bytes || ((a.address | a.bytes) & 0xfff) || a.bytes > BALDUR_MAX_BO_BYTES) {
			return kIOReturnBadArgument;
		}
		IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange((mach_vm_address_t)a.address,
		    (mach_vm_size_t)a.bytes, kIODirectionInOut, task_);
		if (md == nullptr) {
			return kIOReturnNoMemory;
		}
		IOReturn ret = md->prepare();
		bool readonly = false;
		if (ret == KERN_PROTECTION_FAILURE) {
			md->release();
			md = IOMemoryDescriptor::withAddressRange((mach_vm_address_t)a.address,
			    (mach_vm_size_t)a.bytes, kIODirectionOut, task_);
			if (md == nullptr) {
				return kIOReturnNoMemory;
			}
			ret = md->prepare();
			readonly = true;
		}
		if (ret != kIOReturnSuccess) {
			md->release();
			return ret;
		}
		const uint32_t n = (uint32_t)(a.bytes >> 12);
		uint64_t *pages = (uint64_t *)IOMallocData(n * sizeof(uint64_t));
		bool whole = pages != nullptr;
		for (uint32_t i = 0; whole && i < n; i++) {
			IOByteCount len = 0;
			pages[i] = md->getPhysicalSegment((IOByteCount)i << 12, &len, kIOMemoryMapperNone);
			whole = pages[i] && !(pages[i] & 0xfff) && len >= 0x1000;
		}
		int err = whole ? baldur_a840_bo_import(client_, pages, n, md, readonly, &r.handle) : EINVAL;
		if (pages != nullptr) {
			IOFreeData(pages, n * sizeof(uint64_t));
		}
		if (err) {
			md->complete();
			md->release();
		}
		memcpy(out, &r, sizeof(r));
		return baldur_gpu_ret(err);
	}
	case NativeAdrenoMethodGetDeviceInfo: {
		NativeAdrenoAbiDeviceInfo d = {};
		d.chip_id = baldur_a840_chip_id();
		d.gmem_bytes = 18u << 20;
		d.gmem_base = 64ull << 20;
		d.uche_trap_base = 0x1fffffffff000ull;
		baldur_a840_window(client_, &d.va_start, &d.va_size);
		d.highest_bank_bit = 16;
		d.ubwc_swizzle = 6;
		d.macrotile_mode = 1;
		d.ubwc_version = 6;
		d.flags = NativeAdrenoDeviceClientIova |
		    (baldur_a840_owned_coherent() ? NativeAdrenoDeviceCachedCoherent : 0u);
		memcpy(out, &d, sizeof(d));
		return kIOReturnSuccess;
	}
	case NativeAdrenoMethodSetPriority:
	case NativeAdrenoMethodNote:
		return kIOReturnSuccess;
	}
	return kIOReturnUnsupported;
}

IOReturn
AGXDeviceUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *args,
    __unused IOExternalMethodDispatch *dispatch, __unused OSObject *target, __unused void *reference)
{
	if (client_ < 0 || !args || args->scalarInputCount || args->scalarOutputCount ||
	    args->structureInputDescriptor != nullptr || args->structureOutputDescriptor != nullptr) {
		return kIOReturnBadArgument;
	}
	const uint8_t *in = (const uint8_t *)args->structureInput;
	uint32_t in_len = args->structureInputSize, m = selector, magic = 0;
	if (in_len >= 8) {
		memcpy(&magic, in, 4);
	}
	if (magic == BALDUR_GPU_TUNNEL) {
		memcpy(&m, in + 4, 4);
		in += 8;
		in_len -= 8;
		if (m == BALDUR_GPU_PROBE) {
			args->structureOutputSize = 0;
			return kIOReturnSuccess;
		}
	}
	uint8_t out[sizeof(NativeAdrenoAbiMetadata)];
	uint32_t out_len = args->structureOutputSize;
	if (out_len > sizeof(out)) {
		return kIOReturnBadArgument;
	}
	IOReturn ret = method(m, in, in_len, out, out_len);
	if (ret == kIOReturnSuccess && out_len) {
		memcpy(args->structureOutput, out, out_len);
	}
	if (ret == kIOReturnTimeout && m == NativeAdrenoMethodWaitFence) {
		NativeAdrenoAbiWaitFence w = { 0, 0 };
		if (in_len >= sizeof(w)) {
			memcpy(&w, in, sizeof(w));
		}
		static uint32_t polls, waits;
		if (w.timeout_ns <= 2000000ull) {
			if ((++polls % 1000) == 1) {
				uc_log("[BALDUR-A840-UC] client %d short fence polls timed out %u times\n", client_, polls);
			}
		} else if (++waits <= 20 || (waits % 100) == 0) {
			uc_log("[BALDUR-A840-UC] client %d fence %llu timeout %llu ms (%u long waits)\n",
			    client_, (unsigned long long)w.fence,
			    (unsigned long long)(w.timeout_ns / 1000000ull), waits);
		}
	} else if (ret != kIOReturnSuccess) {
		static uint32_t err_logs;
		const uint32_t n = ++err_logs;
		if (n <= 32u || (n & 0xffu) == 0u) {
			uc_log("[BALDUR-A840-UC] client %d method %u in %u out %u -> 0x%x (#%u)\n", client_, m,
			    in_len, out_len, (unsigned)ret, n);
		}
	}
	return ret;
}

class BaldurAdrenoGpu : public IOService {
	OSDeclareDefaultStructors(BaldurAdrenoGpu);

public:
	bool start(IOService *provider) override;
	IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties,
	    IOUserClient **handler) override;
};

OSDefineMetaClassAndStructors(BaldurAdrenoGpu, IOService);

static BaldurAdrenoGpu *gPublishedGpu = nullptr;

bool
BaldurAdrenoGpu::start(IOService *provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	setName("NativeAdrenoGpu");
	uint32_t coherentImports = 0u;
	(void)PE_parse_boot_argn("baldur-a840-coherent-imports", &coherentImports, sizeof(coherentImports));
	setProperty("NativeAdrenoCoherentImports", coherentImports ? 1ULL : 0ULL, 32);
	setProperty("NativeAdrenoImportClean", coherentImports ? 0ULL : 1ULL, 32);
	registerService();
	uc_log("[BALDUR-A840-UC] BaldurAdrenoGpu registered as NativeAdrenoGpu (ABI v%u, 128/160-IB)\n",
	    (unsigned)NativeAdrenoAbiVersion);
	return true;
}

IOReturn
BaldurAdrenoGpu::newUserClient(task_t owningTask, void *securityID, UInt32 type,
    OSDictionary *properties, IOUserClient **handler)
{
	return baldur_a840_new_client(this, owningTask, securityID, type, properties, handler);
}

extern "C" IOService *
baldur_a840_published_service(void)
{
	return __atomic_load_n(&gPublishedGpu, __ATOMIC_ACQUIRE);
}

extern "C" IOReturn
baldur_a840_new_client(IOService *owner, task_t owningTask, void *securityID,
    UInt32 type, OSDictionary *properties, IOUserClient **handler)
{
	(void)properties;
	if (handler) {
		*handler = nullptr;
	} else {
		return kIOReturnBadArgument;
	}
	if ((type & 0xffff0000u) == 0x41470000u) {
		const uint32_t v = type & 0xffffu;
		static char txt_buf[128];
		static char txt_who[24];
		static uint32_t txt_len = 0;
		static uint32_t txt_lines = 0;
		static char row_buf[128];
		static uint32_t row_id = 0xffffffffu;
		static uint32_t row_len = 0;
		static uint32_t row_lines = 0;
		static uint32_t mark_logs = 0;
		char mname[24] = {};
		proc_selfname(mname, sizeof(mname));
		if (v >= 0x8000u) {
			if (v >= 0xc000u) {
				if (row_len > 0 && row_lines < 64u) {
					row_buf[row_len] = '\0';
					uc_log("[BALDUR-A840-ROW%u] %s: %s\n", row_id, mname, row_buf);
					row_lines++;
				}
				row_id = v & 0x3fu;
				row_len = 0;
			} else if (row_id != 0xffffffffu) {
				const char pair[2] = { (char)((v >> 7) & 0x7fu), (char)(v & 0x7fu) };
				for (unsigned i = 0; i < 2; i++) {
					if (pair[i] >= 0x20 && pair[i] < 0x7f && row_len < sizeof(row_buf) - 1) {
						row_buf[row_len++] = pair[i];
					}
				}
			}
			return kIOReturnUnsupported;
		}
		if (v >= 0x7000u && v < 0x8000u) {
			if (v == 0x7fffu || v == 0x7ffeu) {
				if (txt_len > 0 && txt_lines < 64u) {
					txt_buf[txt_len] = '\0';
					uc_log("[BALDUR-A840-TXT] %s: %s\n", txt_who, txt_buf);
					txt_lines++;
				}
				strlcpy(txt_who, mname, sizeof(txt_who));
				txt_len = 0;
			} else if (v < 0x7100u && txt_len < sizeof(txt_buf) - 1) {
				const char ch = (char)(v & 0xffu);
				if (ch >= 0x20 && ch < 0x7f) {
					txt_buf[txt_len++] = ch;
				} else if (ch == '\n' && txt_len > 0 && txt_lines < 64u) {
					txt_buf[txt_len] = '\0';
					uc_log("[BALDUR-A840-TXT] %s: %s\n", txt_who, txt_buf);
					txt_lines++;
					txt_len = 0;
				}
			}
			return kIOReturnUnsupported;
		}
		if (txt_len > 0 && txt_lines < 64u) {
			txt_buf[txt_len] = '\0';
			uc_log("[BALDUR-A840-TXT] %s: %s\n", txt_who, txt_buf);
			txt_lines++;
			txt_len = 0;
		}
		if (++mark_logs <= 48u) {
			uc_log("[BALDUR-A840-MARK] %s 0x%04x\n", mname, (unsigned)v);
		}
		return kIOReturnUnsupported;
	}
	if (type != BALDUR_GPU_OPEN_TYPE) {
		return kIOReturnUnsupported;
	}
	int c = baldur_a840_open();
	if (c < 0) {
		uc_log("[BALDUR-A840-UC] open refused (GPU not ready or no free window)\n");
		return kIOReturnNotReady;
	}
	AGXDeviceUserClient *uc = OSTypeAlloc(AGXDeviceUserClient);
	void *views = IOMallocZero(BALDUR_GPU_TOKENS * sizeof(IOMemoryDescriptor *));
	if (uc == nullptr || views == nullptr || !uc->initWithTask(owningTask, securityID, type)) {
		if (views != nullptr) {
			IOFree(views, BALDUR_GPU_TOKENS * sizeof(IOMemoryDescriptor *));
		}
		if (uc != nullptr) {
			uc->release();
		}
		baldur_a840_close(c);
		return kIOReturnNoMemory;
	}
	uc->client_ = c;
	uc->task_ = owningTask;
	uc->views_ = (IOMemoryDescriptor **)views;
	if (!uc->attach(owner) || !uc->start(owner)) {
		uc->detach(owner);
		uc->clientClose();
		uc->release();
		return kIOReturnError;
	}
	char name[32] = {};
	proc_selfname(name, sizeof(name));
	uc_log("[BALDUR-A840-UC] client %d opened by %s through %s\n", c, name, owner->getMetaClass()->getClassName());
	*handler = uc;
	return kIOReturnSuccess;
}

extern "C" void
baldur_a840_uc_publish(void)
{
	static uint32_t started = 0;
	if (__atomic_exchange_n(&started, 1u, __ATOMIC_ACQ_REL)) {
		return;
	}
	IOService *root = IOService::getServiceRoot();
	BaldurAdrenoGpu *gpu = OSTypeAlloc(BaldurAdrenoGpu);
	if (gpu != nullptr) {
		if (!gpu->init() || root == nullptr || !gpu->attach(root) || !gpu->start(root)) {
			uc_log("[BALDUR-A840-UC] BaldurAdrenoGpu start failed\n");
			gpu->release();
		} else {
			__atomic_store_n(&gPublishedGpu, gpu, __ATOMIC_RELEASE);
		}
	}
}

extern "C" void
baldur_a840_release_ref(void *ref)
{
	IOMemoryDescriptor *md = (IOMemoryDescriptor *)ref;
	if (md != nullptr) {
		md->complete();
		md->release();
	}
}

extern "C" void
baldur_a840_io_free_data(void *ptr, uint32_t len)
{
	if (ptr && len) {
		IOFreeData(ptr, (vm_size_t)len);
	}
}

extern "C" uint64_t
baldur_a840_alloc_contig(uint64_t bytes, uint64_t *pa)
{
	if (!bytes || !pa) {
		return 0;
	}
	const uint64_t allocBytes = (bytes + 4095ull) & ~4095ull;
	/* Keep below XNU k27 vm_map_kernel_max_simple_mappable_size (2 GiB - 4 KiB) and within 36-bit SMMU OAS. */
	if (allocBytes == 0 || allocBytes >= ((UINT64_C(2) << 30) - 4096ull)) {
		return 0;
	}
	const uint64_t limit = UINT64_C(1) << 36;
	IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
	    kernel_task,
	    static_cast<IOOptionBits>(kIODirectionInOut) |
	        static_cast<IOOptionBits>(kIOMemoryMapperNone) |
	        static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
	    static_cast<mach_vm_size_t>(allocBytes),
	    (limit - 1ull) & ~UINT64_C(4095));
	if (desc == nullptr) {
		return 0;
	}
	if (desc->prepare() != kIOReturnSuccess) {
		desc->release();
		return 0;
	}
	IOByteCount segLen = 0, tailLen = 0;
	const addr64_t first = desc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
	const addr64_t last = desc->getPhysicalSegment(static_cast<IOByteCount>(allocBytes - 4096ull),
	    &tailLen, kIOMemoryMapperNone);
	void *virt = desc->getBytesNoCopy();
	if (!first || (first & 4095ull) || !virt || (reinterpret_cast<uintptr_t>(virt) & 4095ull) ||
	    last != first + allocBytes - 4096ull || first >= limit || allocBytes > limit - first ||
	    desc->getLength() != allocBytes) {
		(void)desc->complete();
		desc->release();
		return 0;
	}
	bzero(virt, static_cast<size_t>(allocBytes));
	/* Permanently wired for the lifetime of the kernel GPU driver (mirrors KMA_PERMANENT). */
	*pa = static_cast<uint64_t>(first);
	return static_cast<uint64_t>(reinterpret_cast<uintptr_t>(virt));
}
