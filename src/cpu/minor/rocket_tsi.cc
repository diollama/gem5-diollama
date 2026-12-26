#include "cpu/minor/rocket_tsi.hh"

#include <algorithm>
#include <memory>

#include "base/loader/object_file.hh"
#include "base/trace.hh"
#include "cpu/minor/lsq.hh"
#include "cpu/thread_context.hh"
#include "debug/MinorMem.hh"
#include "debug/RocketTsi.hh"
#include "mem/cache/tags/base.hh"
#include "params/RocketProbeDomain.hh"
#include "params/RocketTsiCache.hh"
#include "params/RocketTsiRP.hh"
#include "sim/byteswap.hh"
#include "sim/core.hh"
#include "sim/system.hh"

namespace gem5
{
namespace minor
{

RocketProbeDomain::RocketProbeDomain(const RocketProbeDomainParams &p)
    : CoherentXBar(p), caches(p.caches)
{}

bool
RocketProbeDomain::recvTimingReq(PacketPtr pkt, PortID port)
{
    // DCache.scala:743-747. Classic snoops cannot nack once broadcast.
    // Retry the initiator before acquiring a layer or looking up snoops.
    // Writebacks, snoop responses and grants never depend on this hold.
    if (!pkt->isExpressSnoop() && !pkt->isEviction() &&
        !pkt->isWriteback() && pkt->needsResponse()) {
        auto *src = cpuSidePorts[port];
        for (auto *cache : caches) {
            if (cache->blocksProbe(pkt, src->getPeer())) {
                DPRINTF(MinorMem, "Defer probe from %s for %#x\n",
                        src->getPeer().name(), pkt->getAddr());
                schedule(new EventFunctionWrapper(
                    [src] { src->sendRetryReq(); }, name() + ".probeRetry",
                    true), clockEdge(Cycles(1)));
                return false;
            }
        }
    }
    return CoherentXBar::recvTimingReq(pkt, port);
}

RocketTsiRP::RocketTsiRP(const RocketTsiRPParams &p)
    : replacement_policy::Random(p), instruction(p.instruction)
{
    // Before the MSIP, the waiting hart refills one boot ROM line.
    // The ROM isn't in the semihosted address map.
    if (instruction && !p.boot_rom)
        advance();
}

void
RocketTsiRP::advance() const
{
    const unsigned bit = (state >> 15) ^ (state >> 13) ^
                         (state >> 12) ^ (state >> 10);
    state = (state << 1) | (bit & 1);
}

void
RocketTsiRP::touch(
    const std::shared_ptr<replacement_policy::ReplacementData> &) const
{
    // Directory.scala:115 advances even on a hit. ICache.scala:399
    // advances on refill only, not on instruction hits.
    if (!instruction)
        advance();
}

ReplaceableEntry *
RocketTsiRP::getVictim(const ReplacementCandidates &ways) const
{
    fatal_if(ways.size() != (instruction ? 4 : 8), "Unexpected Rocket ways");
    // The registered directory result sees the advanced 10-bit sample.
    // During serial TSI loading there is no intervening lookup. In timing
    // mode classic cache selects on allocation, not on TL A acceptance.
    advance();
    return ways[instruction ? state & 3 : (state >> 7) & 7];
}

RocketTsiCache::RocketTsiCache(const RocketTsiCacheParams &p)
    : Cache(p), image(p.tsi_image), bootRom(p.boot_rom)
{}

void
RocketTsiCache::transfer(Addr addr, unsigned size, bool write)
{
    // The two runtimes have different code and stacks. Replay ownership
    // and addresses, never copy RTL bytes over the executable BM image.
    uint8_t bytes[8];
    auto req = std::make_shared<Request>(addr, size, 0, Request::funcRequestorId);
    Packet pkt(req, write ? MemCmd::WriteReq : MemCmd::ReadReq);
    if (write)
        system->physProxy.readBlob(addr, bytes, size);
    pkt.dataStatic(bytes);
    // Non-caching serial master, below L1. Use the normal miss, dirty
    // eviction and snoop-filter paths, with no simulated boot time.
    recvAtomic(&pkt);
    fatal_if(!pkt.isResponse() || pkt.isError(), "TSI access failed at %#x", addr);
}

void
RocketTsiCache::loadRange(Addr addr, Addr size)
{
    if (!size)
        return;
    const Addr end = addr + size;
    fatal_if(end <= addr || !system->isMemAddr(addr) ||
             !system->isMemAddr(end - 1), "Invalid TSI ELF range");

    // fesvr/memif.cc: partial words are read-modify-written before
    // the aligned middle. tsi.h: 4-byte words, 1024-byte chunks.
    auto partial = [this](Addr word) {
        transfer(word, 4, false);
        transfer(word, 4, true);
    };
    if (addr & 3) {
        partial(addr & ~Addr(3));
        addr = (addr + 3) & ~Addr(3);
        if (addr >= end)
            return;
    }
    const Addr aligned = end & ~Addr(3);
    if (aligned != end)
        partial(aligned);
    while (addr < aligned) {
        const Addr limit = addr + std::min<Addr>(aligned - addr, 1024);
        while (addr < limit) {
            // TSIToTileLink.scala:65-86,152-175: masked 8-byte Put.
            const unsigned len = std::min<Addr>(limit - addr, 8 - (addr & 7));
            transfer(addr, len, true);
            addr += len;
        }
    }
}

void
RocketTsiCache::startup()
{
    Cache::startup();
    fatal_if(curTick() != 0 || blkSize != 64, "TSI requires a fresh 64B system");
    if (!bootRom) {
        loadImage();
        return;
    }
    // Functional bootstrap, not serial-link timing. Separate reset and
    // completion so the hart runs the waiting path before MSIP arrives.
    schedule(new EventFunctionWrapper([this] {
        fatal_if(system->threads[0]->status() != ThreadContext::Suspended,
                 "ROM did not reach WFI before loader completion");
        loadImage();
        const uint8_t msip[] = {1, 0, 0, 0};
        system->physProxy.writeBlob(0x2000000, msip, sizeof(msip));
        inform("TSI completed, MSIP posted at %llu", curTick());
    }, name() + ".finishLoading", true), clockEdge(Cycles(1024)));
}

void
RocketTsiCache::loadImage()
{
    std::unique_ptr<loader::ObjectFile> elf(loader::createObjectFile(image));
    fatal_if(!elf, "Cannot load TSI reference ELF %s", image);
    // ElfObject splits PT_LOAD into file bytes and zero fill, in PHDR
    // order. BareMetal::initState has already installed the BM bytes.
    const auto layout = elf->buildImage();
    for (const auto &segment : layout.segments())
        loadRange(segment.base, segment.size);

    tags->forEachBlk([this](CacheBlk &blk) {
        if (blk.isValid()) {
            blk.setWhenReady(curTick());
            DPRINTF(RocketTsi, "resident %x %u %u %u\n",
                    tags->regenerateBlkAddr(&blk), blk.getSet(), blk.getWay(),
                    unsigned(blk.isSet(CacheBlk::DirtyBit)));
        }
    });
}

} // namespace minor
} // namespace gem5
