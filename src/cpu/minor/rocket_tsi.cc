/*
 * Copyright (c) 2026 Jung Youngshin
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met: redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer;
 * redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution;
 * neither the name of the copyright holders nor the names of its
 * contributors may be used to endorse or promote products derived from
 * this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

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
#include "params/RocketL2Cache.hh"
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
{
    // InclusiveCache Scheduler.scala:164–169 and Directory.scala:89–110:
    // one A request can enter the directory per cycle. Reserve the layer,
    // not an extra latency on the winning request or on D-channel beats.
    minRequestOccupancy = Cycles(1);
}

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
    : replacement_policy::Random(p), instruction(p.instruction),
      state(p.initial_state)
{
    fatal_if(!state, "Rocket replacement requires a nonzero LFSR");
}

void
RocketTsiRP::serialize(CheckpointOut &cp) const
{
    SERIALIZE_SCALAR(state);
}

void
RocketTsiRP::unserialize(CheckpointIn &cp)
{
    // Old checkpoints did not record a replacement phase.
    optParamIn(cp, "state", state, false);
    fatal_if(!state, "Invalid Rocket replacement checkpoint");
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

RocketL2Cache::RocketL2Cache(const RocketL2CacheParams &p)
    : Cache(p), cleanCopies(p.clean_copies)
{}

void
RocketL2Cache::handleTimingReqMiss(PacketPtr pkt, CacheBlk *blk,
                                   Tick forward_time, Tick request_time)
{
    // forward_time already includes the inner bus and directory read.
    // MSHR.scala:539-541 registers the metadata before scheduling;
    // SourceA.scala:40-47 buffers the outer A, then the bridge drives AR.
    if (!pkt->req->isUncacheable() && !pkt->isEviction() &&
        !pkt->isWriteback() && !pkt->isUpgrade() &&
        (pkt->isRead() || pkt->isWrite()) && pkt->cmd != MemCmd::WriteLineReq) {
        constexpr Cycles metadata(1), outerA(1), axiAddress(1);
        forward_time += cyclesToTicks(metadata + outerA + axiAddress);
    }
    Cache::handleTimingReqMiss(pkt, blk, forward_time, request_time);
}

void
RocketL2Cache::serviceMSHRTargets(MSHR *mshr, PacketPtr pkt, CacheBlk *blk)
{
    if (!blk || !pkt->hasData() || pkt->isError() ||
        pkt->req->isUncacheable() || pkt->getSize() != blkSize) {
        Cache::serviceMSHRTargets(mshr, pkt, blk);
        return;
    }
    // MSHR.scala:482-490 allows the first beat to start SourceD. The
    // response bus and responseLatency already cover SinkD and dispatch.
    // SourceD.scala:110-122 reads the banks through a two-stage pipeline.
    // Four 16-byte inner beats consume pairs of 8-byte outer beats. Only
    // the intervals after the first pair remain. BaseXBar::calcPacketTiming
    // takes max(payloadDelay, link time), not their sum.
    constexpr unsigned outerBytes = 8, innerBytes = 16;
    const Cycles tail((divCeil(blkSize, innerBytes) - 1) *
                      (innerBytes / outerBytes));
    serviceFillTargets(mshr, pkt, blk, cyclesToTicks(dataLatency),
                       cyclesToTicks(tail));
}

void
RocketL2Cache::satisfyRequest(PacketPtr pkt, CacheBlk *blk,
                             bool deferred_response, bool pending_downgrade)
{
    // InclusiveCache MSHR.scala:228-241, DCache.scala:787-797. A read
    // does not make L1 responsible for writing back L2's dirty data.
    // Unlike an RTL promotion to T, a later write must transfer ownership via
    // UpgradeReq, not silently create a second dirty owner above L2.
    if (cleanCopies && pkt->cmd == MemCmd::ReadSharedReq &&
        blk->isSet(CacheBlk::DirtyBit))
        pkt->setHasSharers();

    Cache::satisfyRequest(pkt, blk, deferred_response, pending_downgrade);
}

bool
RocketL2Cache::hold(Addr line)
{
    fatal_if(!mshrQueue.isEmpty() || !writeBuffer.isEmpty(),
             "%s must be drained", name());
    const CacheBlk::KeyType key{line, false};
    if (tags->findBlock(key))
        return true;
    Packet pkt(std::make_shared<Request>(line, blkSize, 0,
                                         Request::funcRequestorId),
               MemCmd::ReadReq);
    pkt.allocate();
    recvAtomic(&pkt);
    // The fill is stamped with a memory delay that nobody waited for.
    if (auto *blk = tags->findBlock(key))
        blk->setWhenReady(curTick());
    return false;
}

RocketTsiCache::RocketTsiCache(const RocketTsiCacheParams &p)
    : RocketL2Cache(p), image(p.tsi_image), bootRom(p.boot_rom),
      tohost(p.tohost), pollPort(this, system),
      pollRequest([this] {
          pollPort.dmaAction(MemCmd::ReadReq, tohost, sizeof(mailbox),
              &pollResponse, reinterpret_cast<uint8_t *>(&mailbox), 0);
      }, name() + ".pollRequest"),
      pollResponse([this] { completeGet(); }, name() + ".pollResponse")
{}

Port &
RocketTsiCache::getPort(const std::string &if_name, PortID idx)
{
    if (if_name == "poll_port")
        return pollPort;
    return RocketL2Cache::getPort(if_name, idx);
}

// Testchipip serial link: 32-bit words on the 100 MHz host side of
// the 1 GHz calibration system. A 164-bit frame takes six transfers.
static constexpr unsigned HostPeriod = 10;
static constexpr unsigned FrameWords = (164 + 31) / 32;
static constexpr unsigned CommandWords = 1 + 2 + 2;

void
RocketTsiCache::scheduleGet(Tick issue)
{
    // Serdes.scala:165-212. Two setup edges and the frame, followed
    // by the synchronizer and dequeue on the core side.
    hostIssue = issue;
    const Cycles forward((2 + FrameWords) * HostPeriod + 4);
    schedule(pollRequest, issue + cyclesToTicks(forward));
}

void
RocketTsiCache::completeGet()
{
    // AsyncQueue.scala:81-92,144-162. Publish the registered response
    // and write pointer. A coincident host edge sees the old pointer.
    const auto d = uint64_t(ticksToCycles(curTick() - hostIssue));
    const auto receive = (d + 2) / HostPeriod + 1 + 3 + FrameWords + 1;
    hostReady = hostIssue + cyclesToTicks(Cycles(receive * HostPeriod));
    DPRINTF(RocketTsi, "Rocket poll addr=%#x host=%llu bus=%llu "
            "response=%llu ready=%llu nonzero=%u\n", tohost,
            (hostIssue - msipTick) / clockPeriod(),
            (pollRequest.when() - msipTick) / clockPeriod(),
            (curTick() - msipTick) / clockPeriod(),
            (hostReady - msipTick) / clockPeriod(), unsigned(mailbox != 0));
    // TSIToTileLink.scala:103-152. Return the two body words and
    // turn the host around before sending the next read command.
    if (!mailbox) {
        const Cycles next((1 + 2 + 1 + CommandWords) * HostPeriod);
        scheduleGet(hostReady + cyclesToTicks(next));
    }
}

uint64_t
RocketTsiCache::htifCommand() const
{
    return !pollPort.dmaPending() && !pollResponse.scheduled() &&
        curTick() >= hostReady ? letoh(mailbox) : 0;
}

void
RocketTsiCache::resumeHtif()
{
    fatal_if(!htifCommand(), "HTIF resumed without a completed request");
    mailbox = 0;
    // The functional syscall has posted fromhost. Start on the next
    // host edge, retaining the phase of the serial clock across calls.
    const Tick period = cyclesToTicks(Cycles(HostPeriod));
    const Tick elapsed = curTick() - hostIssue;
    scheduleGet(hostIssue + (elapsed / period + 1 + CommandWords) * period);
}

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
    RocketL2Cache::startup();
    fatal_if(bootRom != bool(tohost) || bool(tohost) != pollPort.isConnected(),
             "HTIF requires a connected poll port and a mailbox");
    if (image.empty()) {
        fatal_if(bootRom, "HTIF requires a TSI image");
        return;
    }
    fatal_if(curTick() != 0 || blkSize != 64, "TSI requires a fresh 64B system");
    if (!bootRom) {
        loadImage();
        return;
    }
    const bool oneGHz = sim_clock::Frequency % 1000000000 == 0 &&
        clockPeriod() == sim_clock::Frequency / 1000000000;
    fatal_if(!oneGHz, "Timed HTIF requires a 1 GHz clock");
    // Functional bootstrap, not serial-link timing. Separate reset and
    // completion so the hart runs the waiting path before MSIP arrives.
    schedule(new EventFunctionWrapper([this] {
        fatal_if(system->threads[0]->status() != ThreadContext::Suspended,
                 "ROM did not reach WFI before loader completion");
        loadImage();
        const uint8_t msip[] = {1, 0, 0, 0};
        system->physProxy.writeBlob(0x2000000, msip, sizeof(msip));
        // MSIP D is one core edge later. Its return crosses the same
        // serial link, followed by the first command and state transition.
        msipTick = curTick();
        const auto host = 1 + 3 + FrameWords + 1 + CommandWords + 1;
        scheduleGet(msipTick + cyclesToTicks(Cycles(1 + host * HostPeriod)));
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
