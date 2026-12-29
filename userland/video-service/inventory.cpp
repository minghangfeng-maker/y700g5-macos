// SPDX-License-Identifier: BSD-2-Clause-Patent
// Writes to stdout, as a binary property list, the decoder inventory BaldurVideoVTHost.cpp
// advertises to VideoToolbox, each entry paired with its codec short name: [{Codec, Entry}].
// tools/ci_video_service.py generates BaldurVideoService.bundle/Contents/Info.plist from it.
#include "BaldurVideoVTContract.h"
#include <cstdio>

int main()
{
    using namespace baldurvideo;
    vtwire::Plist p;
    int items[caps::kCodecCount];
    for (uint32_t i = 0; i < caps::kCodecCount; ++i) {
        const int keys[] = {p.string("Codec"), p.string("Entry")};
        const int values[] = {p.string(caps::kCodecs[i].shortName), vtcontract::inventoryEntry(p, caps::kCodecs[i])};
        items[i] = p.dict(keys, values, 2);
    }
    static uint8_t out[16384];
    const uint32_t size = p.write(p.array(items, caps::kCodecCount), out, sizeof out);
    return size && fwrite(out, 1, size, stdout) == size ? 0 : 1;
}
